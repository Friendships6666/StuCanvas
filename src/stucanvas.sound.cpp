module;

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavformat/avio.h>
#include <libavutil/channel_layout.h>
#include <libavutil/error.h>
#include <libavutil/mem.h>
#include <libavutil/opt.h>
#include <libswresample/swresample.h>
}

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

module stucanvas.sound;

namespace stucanvas::sound {

namespace {

std::string ffErrStr(int err) {
    char buf[AV_ERROR_MAX_STRING_SIZE]{};
    av_strerror(err, buf, sizeof(buf));
    return std::string(buf);
}

struct MemoryReadState {
    const std::uint8_t* data{nullptr};
    std::size_t size{0};
    std::size_t pos{0};
};

int readMemoryPacket(void* opaque, uint8_t* buf, int bufSize) {
    auto* state = static_cast<MemoryReadState*>(opaque);
    if (state == nullptr || state->pos >= state->size) {
        return AVERROR_EOF;
    }
    const std::size_t avail = state->size - state->pos;
    const std::size_t toCopy = std::min<std::size_t>(avail, static_cast<std::size_t>(std::max(bufSize, 0)));
    if (toCopy == 0) {
        return AVERROR_EOF;
    }
    std::memcpy(buf, state->data + state->pos, toCopy);
    state->pos += toCopy;
    return static_cast<int>(toCopy);
}

int64_t seekMemoryPacket(void* opaque, int64_t offset, int whence) {
    auto* state = static_cast<MemoryReadState*>(opaque);
    if (state == nullptr) {
        return AVERROR(EINVAL);
    }
    if (whence == AVSEEK_SIZE) {
        return static_cast<int64_t>(state->size);
    }
    int64_t base = 0;
    if (whence == SEEK_SET) {
        base = 0;
    } else if (whence == SEEK_CUR) {
        base = static_cast<int64_t>(state->pos);
    } else if (whence == SEEK_END) {
        base = static_cast<int64_t>(state->size);
    } else {
        return AVERROR(EINVAL);
    }
    const int64_t target = base + offset;
    if (target < 0 || static_cast<std::size_t>(target) > state->size) {
        return AVERROR(EINVAL);
    }
    state->pos = static_cast<std::size_t>(target);
    return target;
}

struct DecodedBuffer {
    std::uint32_t sampleRate{48000};
    std::uint32_t channels{2};
    std::uint64_t frameCount{0};
    std::vector<float> interleaved{};
};

DecodedBuffer decodeFromFormatContext(AVFormatContext* fmtCtx,
                                      std::uint32_t targetSampleRate,
                                      std::uint32_t targetChannels) {
    int rc = avformat_find_stream_info(fmtCtx, nullptr);
    if (rc < 0) {
        throw std::runtime_error("stucanvas.sound: avformat_find_stream_info failed: " + ffErrStr(rc));
    }

    const AVCodec* decoder = nullptr;
    const int streamIdx = av_find_best_stream(fmtCtx, AVMEDIA_TYPE_AUDIO, -1, -1, &decoder, 0);
    if (streamIdx < 0 || decoder == nullptr) {
        throw std::runtime_error("stucanvas.sound: no decodable audio stream found");
    }

    AVStream* audioStream = fmtCtx->streams[streamIdx];
    AVCodecContext* codecCtx = avcodec_alloc_context3(decoder);
    if (codecCtx == nullptr) {
        throw std::runtime_error("stucanvas.sound: avcodec_alloc_context3 failed");
    }
    struct CodecGuard {
        AVCodecContext* ctx{nullptr};
        ~CodecGuard() {
            if (ctx != nullptr) {
                avcodec_free_context(&ctx);
            }
        }
    } codecGuard{codecCtx};

    rc = avcodec_parameters_to_context(codecCtx, audioStream->codecpar);
    if (rc < 0) {
        throw std::runtime_error("stucanvas.sound: avcodec_parameters_to_context failed: " + ffErrStr(rc));
    }
    rc = avcodec_open2(codecCtx, decoder, nullptr);
    if (rc < 0) {
        throw std::runtime_error("stucanvas.sound: avcodec_open2 failed: " + ffErrStr(rc));
    }

    const std::uint32_t outRate = targetSampleRate > 0 ? targetSampleRate : 48000U;
    const std::uint32_t outCh = targetChannels > 0 ? targetChannels : 2U;

    AVChannelLayout outLayout{};
    av_channel_layout_default(&outLayout, static_cast<int>(outCh));
    struct LayoutGuard {
        AVChannelLayout* layout{nullptr};
        ~LayoutGuard() {
            if (layout != nullptr) {
                av_channel_layout_uninit(layout);
            }
        }
    } outLayoutGuard{&outLayout};

    AVChannelLayout inLayout{};
    if (codecCtx->ch_layout.nb_channels > 0) {
        av_channel_layout_copy(&inLayout, &codecCtx->ch_layout);
    } else {
        av_channel_layout_default(&inLayout, 2);
    }
    LayoutGuard inLayoutGuard{&inLayout};

    SwrContext* swr = nullptr;
    rc = swr_alloc_set_opts2(
        &swr,
        &outLayout,
        AV_SAMPLE_FMT_FLT,
        static_cast<int>(outRate),
        &inLayout,
        codecCtx->sample_fmt,
        codecCtx->sample_rate > 0 ? codecCtx->sample_rate : static_cast<int>(outRate),
        0,
        nullptr);
    if (rc < 0 || swr == nullptr) {
        throw std::runtime_error("stucanvas.sound: swr_alloc_set_opts2 failed: " + ffErrStr(rc));
    }
    struct SwrGuard {
        SwrContext* ctx{nullptr};
        ~SwrGuard() {
            if (ctx != nullptr) {
                swr_free(&ctx);
            }
        }
    } swrGuard{swr};

    rc = swr_init(swr);
    if (rc < 0) {
        throw std::runtime_error("stucanvas.sound: swr_init failed: " + ffErrStr(rc));
    }

    AVPacket* pkt = av_packet_alloc();
    AVFrame* frame = av_frame_alloc();
    if (pkt == nullptr || frame == nullptr) {
        if (pkt != nullptr) av_packet_free(&pkt);
        if (frame != nullptr) av_frame_free(&frame);
        throw std::runtime_error("stucanvas.sound: failed to allocate AVPacket/AVFrame");
    }
    struct PktFrameGuard {
        AVPacket* p{nullptr};
        AVFrame* f{nullptr};
        ~PktFrameGuard() {
            if (p != nullptr) av_packet_free(&p);
            if (f != nullptr) av_frame_free(&f);
        }
    } pfGuard{pkt, frame};

    DecodedBuffer out{};
    out.sampleRate = outRate;
    out.channels = outCh;

    auto drainConvertedFrames = [&](bool flushDecoder) {
        if (flushDecoder) {
            avcodec_send_packet(codecCtx, nullptr);
        }
        while (true) {
            const int recvRc = avcodec_receive_frame(codecCtx, frame);
            if (recvRc == AVERROR(EAGAIN) || recvRc == AVERROR_EOF) {
                break;
            }
            if (recvRc < 0) {
                throw std::runtime_error("stucanvas.sound: avcodec_receive_frame failed: " + ffErrStr(recvRc));
            }
            const int dstSamples = static_cast<int>(swr_get_out_samples(swr, frame->nb_samples)) + 32;
            const std::size_t oldSamples = out.interleaved.size();
            out.interleaved.resize(oldSamples + static_cast<std::size_t>(dstSamples) * outCh);
            uint8_t* outPtr = reinterpret_cast<uint8_t*>(out.interleaved.data() + oldSamples);
            const int converted = swr_convert(
                swr,
                &outPtr,
                dstSamples,
                const_cast<const uint8_t**>(frame->extended_data),
                frame->nb_samples);
            if (converted < 0) {
                throw std::runtime_error("stucanvas.sound: swr_convert failed: " + ffErrStr(converted));
            }
            out.interleaved.resize(oldSamples + static_cast<std::size_t>(converted) * outCh);
            out.frameCount += static_cast<std::uint64_t>(converted);
            av_frame_unref(frame);
        }
    };

    while (av_read_frame(fmtCtx, pkt) >= 0) {
        if (pkt->stream_index == streamIdx) {
            const int sendRc = avcodec_send_packet(codecCtx, pkt);
            if (sendRc < 0 && sendRc != AVERROR(EAGAIN) && sendRc != AVERROR_EOF) {
                av_packet_unref(pkt);
                throw std::runtime_error("stucanvas.sound: avcodec_send_packet failed: " + ffErrStr(sendRc));
            }
            drainConvertedFrames(false);
        }
        av_packet_unref(pkt);
    }

    drainConvertedFrames(true);

    // Flush remaining resampler delay samples
    while (true) {
        const int rem = static_cast<int>(swr_get_out_samples(swr, 0));
        if (rem <= 0) {
            break;
        }
        const std::size_t oldSamples = out.interleaved.size();
        out.interleaved.resize(oldSamples + static_cast<std::size_t>(rem) * outCh);
        uint8_t* outPtr = reinterpret_cast<uint8_t*>(out.interleaved.data() + oldSamples);
        const int converted = swr_convert(swr, &outPtr, rem, nullptr, 0);
        if (converted <= 0) {
            out.interleaved.resize(oldSamples);
            break;
        }
        out.interleaved.resize(oldSamples + static_cast<std::size_t>(converted) * outCh);
        out.frameCount += static_cast<std::uint64_t>(converted);
    }

    return out;
}

// 4-point Catmull-Rom cubic Hermite interpolation at fractional sample index `pos` (f64)
[[nodiscard]] inline float sampleCubicCatmullRom(const float* samples,
                                                 std::size_t frameCount,
                                                 std::uint32_t channels,
                                                 std::uint32_t channel,
                                                 double pos) noexcept {
    if (frameCount == 0 || channels == 0) {
        return 0.0f;
    }
    const double maxIdx = static_cast<double>(frameCount - 1U);
    if (pos <= 0.0) {
        return samples[channel];
    }
    if (pos >= maxIdx) {
        return samples[(frameCount - 1U) * channels + channel];
    }

    const auto i1 = static_cast<std::size_t>(std::floor(pos));
    const double t = pos - static_cast<double>(i1);
    const std::size_t i0 = i1 > 0 ? (i1 - 1U) : 0U;
    const std::size_t i2 = std::min<std::size_t>(i1 + 1U, frameCount - 1U);
    const std::size_t i3 = std::min<std::size_t>(i1 + 2U, frameCount - 1U);

    const double p0 = static_cast<double>(samples[i0 * channels + channel]);
    const double p1 = static_cast<double>(samples[i1 * channels + channel]);
    const double p2 = static_cast<double>(samples[i2 * channels + channel]);
    const double p3 = static_cast<double>(samples[i3 * channels + channel]);

    const double t2 = t * t;
    const double t3 = t2 * t;
    const double val = 0.5 * ((2.0 * p1) +
                              (-p0 + p2) * t +
                              (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2 +
                              (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3);
    return static_cast<float>(val);
}

} // namespace

struct SoundHub::Impl : public std::enable_shared_from_this<SoundHub::Impl> {
    struct SoundSlot {
        bool alive{false};
        std::uint32_t generation{1};
        std::shared_ptr<const DecodedBuffer> buffer{};
    };

    struct ActiveVoice {
        std::uint32_t slot{0};
        std::uint32_t generation{0};
        std::shared_ptr<const DecodedBuffer> buffer{};
        long double outputStartSample{0.0L};
        double startOffsetSec{0.0};
        double playbackRate{1.0};  // f64 rate multiplier
        float gainLeft{1.0f};
        float gainRight{1.0f};
        bool loop{false};
    };

    SoundHubConfig config{};
    mutable std::mutex mutex{};
    std::vector<SoundSlot> slots{};
    std::vector<ActiveVoice> activeVoices{};
    long double requestedOutputSamples{0.0L};
    std::uint64_t renderedOutputSamples{0};
    float masterVolume{1.0f};
    bool sdlPlaybackEnabled{true};

    stucanvas::graphics::GraphicsHub* boundHub{nullptr};
    bool hasLastPresentTime{false};
    std::chrono::steady_clock::time_point lastPresentTime{};

    explicit Impl(SoundHubConfig cfg)
        : config(std::move(cfg)) {
        if (config.outputSampleRate == 0) {
            config.outputSampleRate = 48000U;
        }
        if (config.outputChannels == 0) {
            config.outputChannels = 2U;
        }
        if (config.fallbackFrameStepSec <= 0.0) {
            config.fallbackFrameStepSec = 1.0 / 60.0;
        }
        masterVolume = std::max(0.0f, config.masterVolume);
        sdlPlaybackEnabled = config.enableSdlPlayback;
    }

    ~Impl() {
        if (boundHub != nullptr) {
            boundHub->setAudioFrameHook({});
            boundHub = nullptr;
        }
    }

    SoundHandle storeBuffer(DecodedBuffer&& rawBuf) {
        auto sharedBuf = std::make_shared<const DecodedBuffer>(std::move(rawBuf));
        std::lock_guard<std::mutex> lock(mutex);
        std::uint32_t slotIdx = 0;
        for (std::size_t i = 0; i < slots.size(); ++i) {
            if (!slots[i].alive) {
                slots[i].alive = true;
                slots[i].buffer = std::move(sharedBuf);
                slotIdx = static_cast<std::uint32_t>(i + 1U);
                return SoundHandle{
                    .slot = slotIdx,
                    .generation = slots[i].generation,
                    .owner = shared_from_this(),
                };
            }
        }
        SoundSlot ns{};
        ns.alive = true;
        ns.generation = 1U;
        ns.buffer = std::move(sharedBuf);
        slots.push_back(std::move(ns));
        slotIdx = static_cast<std::uint32_t>(slots.size());
        return SoundHandle{
            .slot = slotIdx,
            .generation = 1U,
            .owner = shared_from_this(),
        };
    }

    std::shared_ptr<const DecodedBuffer> resolveSoundLocked(const SoundHandle& handle) const {
        if (handle.slot == 0 || handle.slot > slots.size()) {
            throw std::invalid_argument("SoundHub: invalid SoundHandle");
        }
        if (handle.owner.get() != static_cast<const void*>(this)) {
            throw std::invalid_argument("SoundHub: SoundHandle belongs to another SoundHub");
        }
        const auto& s = slots[handle.slot - 1U];
        if (!s.alive || s.generation != handle.generation || !s.buffer) {
            throw std::invalid_argument("SoundHub: stale or destroyed SoundHandle");
        }
        return s.buffer;
    }

    std::vector<float> renderStepInternal(long double dtSec) {
        std::lock_guard<std::mutex> lock(mutex);
        const std::uint32_t outRate = config.outputSampleRate;
        const std::uint32_t outCh = config.outputChannels;
        if (!std::isfinite(dtSec)) {
            throw std::invalid_argument("SoundHub::renderStep: duration must be finite");
        }
        if (dtSec <= 0.0 || outRate == 0 || outCh == 0) {
            return {};
        }

        // Round the cumulative endpoint, not each block independently.
        const long double requested = requestedOutputSamples + dtSec * outRate;
        const long double end = std::round(requested);
        if (end >= static_cast<long double>(std::numeric_limits<std::uint64_t>::max())) {
            throw std::length_error("SoundHub::renderStep: sample position out of range");
        }
        const auto firstSample = renderedOutputSamples;
        const auto endSample = static_cast<std::uint64_t>(end);
        const auto frameCount = endSample - firstSample;
        std::vector<float> mix;
        if (frameCount > mix.max_size() / outCh) {
            throw std::length_error("SoundHub::renderStep: too many samples");
        }
        mix.resize(static_cast<std::size_t>(frameCount) * outCh, 0.0f);
        requestedOutputSamples = requested;
        renderedOutputSamples = endSample;
        if (frameCount == 0 || activeVoices.empty()) {
            return mix;
        }

        const double invOutRate = 1.0 / static_cast<double>(outRate);
        const float master = masterVolume;

        std::size_t writeIdx = 0;
        for (std::size_t vIdx = 0; vIdx < activeVoices.size(); ++vIdx) {
            ActiveVoice& voice = activeVoices[vIdx];
            const DecodedBuffer& buf = *voice.buffer;
            if (buf.frameCount == 0 || buf.channels == 0 || buf.sampleRate == 0) {
                continue;
            }

            const double srcDurationSec =
                static_cast<double>(buf.frameCount) / static_cast<double>(buf.sampleRate);
            const double srcRate = static_cast<double>(buf.sampleRate);
            const double rate = voice.playbackRate;
            bool finished = false;
            const auto sourceSecAt = [&](std::uint64_t sample) {
                return voice.startOffsetSec + static_cast<double>(
                    static_cast<long double>(sample) - voice.outputStartSample) * invOutRate * rate;
            };
            const long double start = std::ceil(voice.outputStartSample);
            std::size_t firstVoiceFrame = 0;
            if (start >= static_cast<long double>(endSample) || master <= 0.0f) {
                firstVoiceFrame = static_cast<std::size_t>(frameCount);
            } else if (start > static_cast<long double>(firstSample)) {
                firstVoiceFrame = static_cast<std::size_t>(start - firstSample);
            }
            for (std::size_t f = firstVoiceFrame; f < frameCount; ++f) {
                double evalSec = sourceSecAt(firstSample + f);
                if (evalSec >= srcDurationSec) {
                    if (voice.loop && srcDurationSec > 0.0) {
                        evalSec = std::fmod(evalSec, srcDurationSec);
                    } else {
                        finished = true;
                        break;
                    }
                }

                const double srcSamplePos = evalSec * srcRate;
                if (outCh == 1U) {
                    float mono = 0.0f;
                    for (std::uint32_t c = 0; c < buf.channels; ++c) {
                        mono += sampleCubicCatmullRom(
                            buf.interleaved.data(),
                            static_cast<std::size_t>(buf.frameCount),
                            buf.channels,
                            c,
                            srcSamplePos);
                    }
                    mono /= static_cast<float>(buf.channels);
                    mix[f] += mono * voice.gainLeft * master;
                } else {
                    const float sL = sampleCubicCatmullRom(
                        buf.interleaved.data(),
                        static_cast<std::size_t>(buf.frameCount),
                        buf.channels,
                        0U,
                        srcSamplePos);
                    const std::uint32_t rightCh = buf.channels > 1U ? 1U : 0U;
                    const float sR = sampleCubicCatmullRom(
                        buf.interleaved.data(),
                        static_cast<std::size_t>(buf.frameCount),
                        buf.channels,
                        rightCh,
                        srcSamplePos);
                    mix[f * outCh + 0U] += sL * voice.gainLeft * master;
                    mix[f * outCh + 1U] += sR * voice.gainRight * master;
                    for (std::uint32_t c = 2U; c < outCh; ++c) {
                        const float sC = (c < buf.channels)
                            ? sampleCubicCatmullRom(
                                  buf.interleaved.data(),
                                  static_cast<std::size_t>(buf.frameCount),
                                  buf.channels,
                                  c,
                                  srcSamplePos)
                            : 0.5f * (sL + sR);
                        mix[f * outCh + c] += sC * 0.5f * (voice.gainLeft + voice.gainRight) * master;
                    }
                }
            }

            if (!voice.loop && voice.outputStartSample < endSample && sourceSecAt(endSample) >= srcDurationSec) {
                finished = true;
            }
            if (!finished) {
                if (writeIdx != vIdx) {
                    activeVoices[writeIdx] = std::move(voice);
                }
                ++writeIdx;
            }
        }
        activeVoices.resize(writeIdx);

        // Soft limiter to prevent hard digital clipping when multiple sounds overlap
        for (float& sample : mix) {
            if (sample > 1.0f || sample < -1.0f) {
                sample = std::tanh(sample);
            }
        }
        return mix;
    }

    void onGraphicsFrame(std::uint32_t videoSessionId,
                         std::uint32_t videoFps,
                         std::int64_t /*videoPts*/,
                         stucanvas::graphics::PresentWindowHandle presentWindow) {
        bool playPreview = false;
        if (presentWindow.windowId != 0) {
            std::lock_guard<std::mutex> lock(mutex);
            playPreview = sdlPlaybackEnabled;
        }
        if (videoSessionId == 0 && !playPreview) return;

        long double dtSec = config.fallbackFrameStepSec;
        if (videoSessionId != 0 && videoFps > 0) {
            dtSec = 1.0L / videoFps;
        } else if (presentWindow.windowId != 0) {
            const auto now = std::chrono::steady_clock::now();
            if (hasLastPresentTime) {
                const double elapsed = std::chrono::duration<double>(now - lastPresentTime).count();
                if (elapsed > 1e-6 && elapsed < 0.25) {
                    dtSec = elapsed;
                }
            }
            lastPresentTime = now;
            hasLastPresentTime = true;
        }

        const std::vector<float> pcm = renderStepInternal(dtSec);
        if (pcm.empty() || boundHub == nullptr) {
            return;
        }
        const std::size_t frameCount = pcm.size() / static_cast<std::size_t>(config.outputChannels);
        if (videoSessionId != 0) {
            boundHub->submitVideoEncoderAudioSamples(
                videoSessionId,
                pcm.data(),
                frameCount,
                config.outputSampleRate,
                config.outputChannels);
        }
        if (playPreview) {
            boundHub->pushSdlAudioSamples(
                pcm.data(),
                frameCount,
                config.outputSampleRate,
                config.outputChannels);
        }
    }
};

SoundHub::SoundHub(SoundHubConfig config)
    : impl_(std::make_shared<Impl>(std::move(config))) {}

SoundHub::SoundHub(stucanvas::graphics::GraphicsHub& graphicsHub, SoundHubConfig config)
    : impl_(std::make_shared<Impl>(std::move(config))) {
    attachGraphicsHub(graphicsHub);
}

SoundHub::SoundHub(SoundHub&&) noexcept = default;
SoundHub& SoundHub::operator=(SoundHub&&) noexcept = default;

SoundHub::~SoundHub() {
    detachGraphicsHub();
}

void SoundHub::attachGraphicsHub(stucanvas::graphics::GraphicsHub& graphicsHub) {
    if (!impl_) {
        return;
    }
    detachGraphicsHub();
    impl_->boundHub = &graphicsHub;
    impl_->hasLastPresentTime = false;
    std::weak_ptr<Impl> weakImpl = impl_;
    graphicsHub.setAudioFrameHook(
        [weakImpl](std::uint32_t videoSessionId,
                   std::uint32_t videoFps,
                   std::int64_t videoPts,
                   stucanvas::graphics::PresentWindowHandle presentWindow) {
            if (auto locked = weakImpl.lock()) {
                locked->onGraphicsFrame(videoSessionId, videoFps, videoPts, presentWindow);
            }
        });
}

void SoundHub::detachGraphicsHub() {
    if (!impl_) {
        return;
    }
    if (impl_->boundHub != nullptr) {
        impl_->boundHub->setAudioFrameHook({});
        impl_->boundHub = nullptr;
    }
}

SoundHandle SoundHub::cmdCreateSound(std::string_view filePath) {
    if (!impl_) {
        throw std::runtime_error("SoundHub::cmdCreateSound: null hub");
    }
    if (filePath.empty()) {
        throw std::invalid_argument("SoundHub::cmdCreateSound: filePath must not be empty");
    }
    const std::string pathStr(filePath);
    AVFormatContext* fmtCtx = nullptr;
    const int rc = avformat_open_input(&fmtCtx, pathStr.c_str(), nullptr, nullptr);
    if (rc < 0 || fmtCtx == nullptr) {
        throw std::runtime_error("SoundHub::cmdCreateSound: avformat_open_input('" + pathStr + "') failed: " + ffErrStr(rc));
    }
    struct FormatGuard {
        AVFormatContext* ctx{nullptr};
        ~FormatGuard() {
            if (ctx != nullptr) {
                avformat_close_input(&ctx);
            }
        }
    } fmtGuard{fmtCtx};

    DecodedBuffer decoded = decodeFromFormatContext(
        fmtCtx, impl_->config.outputSampleRate, impl_->config.outputChannels);
    return impl_->storeBuffer(std::move(decoded));
}

SoundHandle SoundHub::cmdCreateSoundFromMemory(const SoundFromMemoryDesc& desc) {
    if (!impl_) {
        throw std::runtime_error("SoundHub::cmdCreateSoundFromMemory: null hub");
    }
    if (desc.encodedBytes.empty()) {
        throw std::invalid_argument("SoundHub::cmdCreateSoundFromMemory: encodedBytes must not be empty");
    }

    constexpr int kAvioBufSize = 32768;
    auto* avioBuffer = static_cast<uint8_t*>(av_malloc(kAvioBufSize));
    if (avioBuffer == nullptr) {
        throw std::bad_alloc();
    }

    MemoryReadState memState{
        .data = desc.encodedBytes.data(),
        .size = desc.encodedBytes.size(),
        .pos = 0,
    };

    AVIOContext* avioCtx = avio_alloc_context(
        avioBuffer,
        kAvioBufSize,
        0,
        &memState,
        &readMemoryPacket,
        nullptr,
        &seekMemoryPacket);
    if (avioCtx == nullptr) {
        av_free(avioBuffer);
        throw std::runtime_error("SoundHub::cmdCreateSoundFromMemory: avio_alloc_context failed");
    }

    AVFormatContext* fmtCtx = avformat_alloc_context();
    if (fmtCtx == nullptr) {
        av_freep(&avioCtx->buffer);
        avio_context_free(&avioCtx);
        throw std::runtime_error("SoundHub::cmdCreateSoundFromMemory: avformat_alloc_context failed");
    }
    fmtCtx->pb = avioCtx;
    fmtCtx->flags |= AVFMT_FLAG_CUSTOM_IO;

    const AVInputFormat* inputFmt = nullptr;
    std::string hintStr;
    if (!desc.formatHint.empty()) {
        hintStr.assign(desc.formatHint);
        inputFmt = av_find_input_format(hintStr.c_str());
    }

    const int rc = avformat_open_input(&fmtCtx, nullptr, inputFmt, nullptr);
    if (rc < 0 || fmtCtx == nullptr) {
        if (fmtCtx != nullptr) {
            avformat_close_input(&fmtCtx);
        }
        if (avioCtx != nullptr) {
            av_freep(&avioCtx->buffer);
            avio_context_free(&avioCtx);
        }
        throw std::runtime_error("SoundHub::cmdCreateSoundFromMemory: avformat_open_input failed: " + ffErrStr(rc));
    }

    struct MemFormatGuard {
        AVFormatContext* fmt{nullptr};
        AVIOContext* avio{nullptr};
        ~MemFormatGuard() {
            if (fmt != nullptr) {
                avformat_close_input(&fmt);
            }
            if (avio != nullptr) {
                av_freep(&avio->buffer);
                avio_context_free(&avio);
            }
        }
    } guard{fmtCtx, avioCtx};

    DecodedBuffer decoded = decodeFromFormatContext(
        fmtCtx, impl_->config.outputSampleRate, impl_->config.outputChannels);
    return impl_->storeBuffer(std::move(decoded));
}

SoundHandle SoundHub::cmdCreateSoundFromPcm(const SoundFromPcmDesc& desc) {
    if (!impl_) {
        throw std::runtime_error("SoundHub::cmdCreateSoundFromPcm: null hub");
    }
    if (desc.sampleRate == 0 || desc.channels == 0) {
        throw std::invalid_argument("SoundHub::cmdCreateSoundFromPcm: sampleRate and channels must be non-zero");
    }
    if (desc.interleavedSamples.size() % static_cast<std::size_t>(desc.channels) != 0) {
        throw std::invalid_argument("SoundHub::cmdCreateSoundFromPcm: sample count must be divisible by channels");
    }
    DecodedBuffer buf{};
    buf.sampleRate = desc.sampleRate;
    buf.channels = desc.channels;
    buf.frameCount = desc.interleavedSamples.size() / static_cast<std::size_t>(desc.channels);
    buf.interleaved.assign(desc.interleavedSamples.begin(), desc.interleavedSamples.end());
    return impl_->storeBuffer(std::move(buf));
}

SoundInfo SoundHub::soundInfo(SoundHandle sound) const {
    if (!impl_) {
        throw std::runtime_error("SoundHub::soundInfo: null hub");
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    const auto buf = impl_->resolveSoundLocked(sound);
    const double dur = buf->sampleRate > 0
        ? (static_cast<double>(buf->frameCount) / static_cast<double>(buf->sampleRate))
        : 0.0;
    return SoundInfo{
        .sampleRate = buf->sampleRate,
        .channels = buf->channels,
        .frameCount = buf->frameCount,
        .durationSeconds = dur,
    };
}

void SoundHub::destroySound(SoundHandle sound) {
    if (!impl_ || sound.slot == 0) {
        return;
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (sound.owner.get() != static_cast<const void*>(impl_.get()) || sound.slot > impl_->slots.size()) {
        return;
    }
    auto& slot = impl_->slots[sound.slot - 1U];
    if (slot.alive && slot.generation == sound.generation) {
        slot.alive = false;
        slot.buffer.reset();
        ++slot.generation;
    }
}

void SoundHub::playSound(SoundHandle sound, const SoundPlayOptions& options) {
    if (!impl_) {
        throw std::runtime_error("SoundHub::playSound: null hub");
    }
    if (options.playbackRate <= 0.0 || !std::isfinite(options.playbackRate)) {
        throw std::invalid_argument("SoundHub::playSound: playbackRate must be finite and > 0");
    }
    if (!std::isfinite(options.startOffsetSec)) {
        throw std::invalid_argument("SoundHub::playSound: startOffsetSec must be finite");
    }

    std::lock_guard<std::mutex> lock(impl_->mutex);
    const auto outputRate = impl_->config.outputSampleRate;
    long double outputStart = impl_->renderedOutputSamples;
    if (options.atTimeSec) {
        const double seconds = *options.atTimeSec;
        if (!std::isfinite(seconds) || seconds < 0.0) {
            throw std::invalid_argument("SoundHub::playSound: atTimeSec must be finite and non-negative");
        }
        outputStart = seconds * outputRate;
        if (std::ceil(outputStart) < impl_->renderedOutputSamples) {
            throw std::invalid_argument("SoundHub::playSound: atTimeSec is before the next output sample");
        }
    }
    if (outputStart >= static_cast<long double>(std::numeric_limits<std::uint64_t>::max())) {
        throw std::invalid_argument("SoundHub::playSound: start sample is out of range");
    }
    const auto buf = impl_->resolveSoundLocked(sound);

    const float clampedPan = std::clamp(options.pan, -1.0f, 1.0f);
    const float angle = (clampedPan + 1.0f) * 0.25f * 3.14159265358979323846f;
    const float gain = std::max(0.0f, options.gain);

    Impl::ActiveVoice voice{};
    voice.slot = sound.slot;
    voice.generation = sound.generation;
    voice.buffer = buf;
    voice.outputStartSample = outputStart;
    voice.startOffsetSec = std::max(0.0, options.startOffsetSec);
    voice.playbackRate = options.playbackRate;
    voice.gainLeft = gain * std::cos(angle) * 1.41421356237309504880f;
    voice.gainRight = gain * std::sin(angle) * 1.41421356237309504880f;
    voice.loop = options.loop;
    impl_->activeVoices.push_back(std::move(voice));
}

void SoundHub::setMasterVolume(float volume) noexcept {
    if (!impl_) {
        return;
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->masterVolume = std::max(0.0f, volume);
}

float SoundHub::masterVolume() const noexcept {
    if (!impl_) {
        return 0.0f;
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->masterVolume;
}

void SoundHub::setSdlPlaybackEnabled(bool enabled) noexcept {
    if (!impl_) {
        return;
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->sdlPlaybackEnabled = enabled;
}

bool SoundHub::sdlPlaybackEnabled() const noexcept {
    if (!impl_) {
        return false;
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->sdlPlaybackEnabled;
}

void SoundHub::stopSound(SoundHandle sound) {
    if (!impl_ || sound.slot == 0) {
        return;
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    std::erase_if(impl_->activeVoices, [&](const Impl::ActiveVoice& v) {
        return v.slot == sound.slot && v.generation == sound.generation;
    });
}

void SoundHub::stopAll() {
    if (!impl_) {
        return;
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->activeVoices.clear();
}

std::size_t SoundHub::activeVoiceCount() const noexcept {
    if (!impl_) {
        return 0;
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->activeVoices.size();
}

std::vector<float> SoundHub::renderStep(double dtSec) {
    if (!impl_) {
        return {};
    }
    return impl_->renderStepInternal(dtSec);
}

} // namespace stucanvas::sound
