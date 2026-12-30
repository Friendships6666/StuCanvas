#include "graphics_ffmpeg.h"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/audio_fifo.h>
#include <libavutil/channel_layout.h>
#include <libavutil/hwcontext.h>
#include <libavutil/hwcontext_vulkan.h>
#include <libavutil/opt.h>
#include <libavutil/pixfmt.h>
#include <libswresample/swresample.h>
}

#include <algorithm>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <vector>

namespace stucanvas::graphics::detail::ffmpeg {

namespace {

std::string avErrStr(int err) {
    char buf[AV_ERROR_MAX_STRING_SIZE]{};
    av_strerror(err, buf, sizeof(buf));
    return std::string(buf);
}

const char* codecNameForKind(VideoCodecKind kind) noexcept {
    switch (kind) {
        case VideoCodecKind::HEVC: return "hevc_vulkan";
        case VideoCodecKind::AV1: return "av1_vulkan";
        case VideoCodecKind::H264:
        default: return "h264_vulkan";
    }
}

struct EncodeSession {
    std::uint32_t id{0};
    VideoSessionConfig config{};
    AVBufferRef* hwFramesCtx{nullptr};
    AVCodecContext* codecCtx{nullptr};
    AVCodecContext* audioCodecCtx{nullptr};
    AVFormatContext* fmtCtx{nullptr};
    AVStream* stream{nullptr};
    AVStream* audioStream{nullptr};
    AVAudioFifo* audioFifo{nullptr};
    SwrContext* audioSwr{nullptr};
    std::uint32_t audioSwrInRate{0};
    std::uint32_t audioSwrInChannels{0};
    std::int64_t nextAudioPts{0};

    std::mutex mtx;
    std::mutex muxMutex;
    std::mutex audioMutex;
    std::condition_variable cv;
    std::condition_variable spaceCv;
    std::deque<AVFrame*> queue;
    bool stopRequested{false};
    bool finished{false};
    std::string workerError{};
    std::uint64_t submittedCount{0};
    std::uint64_t packetCount{0};
    std::thread worker;

    void releaseResources() noexcept {
        stopWorker();
        if (audioSwr != nullptr) {
            swr_free(&audioSwr);
        }
        if (audioFifo != nullptr) {
            av_audio_fifo_free(audioFifo);
            audioFifo = nullptr;
        }
        if (fmtCtx != nullptr) {
            if (fmtCtx->oformat != nullptr &&
                (fmtCtx->oformat->flags & AVFMT_NOFILE) == 0 &&
                fmtCtx->pb != nullptr) {
                avio_closep(&fmtCtx->pb);
            }
            avformat_free_context(fmtCtx);
            fmtCtx = nullptr;
            stream = nullptr;
            audioStream = nullptr;
        }
        if (audioCodecCtx != nullptr) {
            avcodec_free_context(&audioCodecCtx);
        }
        if (codecCtx != nullptr) {
            avcodec_free_context(&codecCtx);
        }
        if (hwFramesCtx != nullptr) {
            av_buffer_unref(&hwFramesCtx);
        }
    }

    ~EncodeSession() {
        releaseResources();
    }

    void drainPackets(bool flush) {
        if (flush) {
            const int rc = avcodec_send_frame(codecCtx, nullptr);
            if (rc < 0 && rc != AVERROR_EOF) {
                throw std::runtime_error("avcodec_send_frame(flush) failed: " + avErrStr(rc));
            }
        }
        AVPacket* pkt = av_packet_alloc();
        if (pkt == nullptr) {
            throw std::runtime_error("av_packet_alloc failed");
        }
        while (true) {
            const int rc = avcodec_receive_packet(codecCtx, pkt);
            if (rc == AVERROR(EAGAIN) || rc == AVERROR_EOF) {
                break;
            }
            if (rc < 0) {
                av_packet_free(&pkt);
                throw std::runtime_error("avcodec_receive_packet failed: " + avErrStr(rc));
            }
            // A missing duration on the final packet can exclude it from the MP4 track.
            if (pkt->duration <= 0) pkt->duration = 1;
            av_packet_rescale_ts(pkt, codecCtx->time_base, stream->time_base);
            pkt->stream_index = stream->index;
            int wrc = 0;
            {
                std::lock_guard<std::mutex> muxLock(muxMutex);
                wrc = av_interleaved_write_frame(fmtCtx, pkt);
            }
            av_packet_unref(pkt);
            if (wrc < 0) {
                av_packet_free(&pkt);
                throw std::runtime_error("av_interleaved_write_frame failed: " + avErrStr(wrc));
            }
            ++packetCount;
        }
        av_packet_free(&pkt);
    }

    void drainAudioPackets(bool flush) {
        if (audioCodecCtx == nullptr || audioStream == nullptr) {
            return;
        }
        if (flush) {
            const int rc = avcodec_send_frame(audioCodecCtx, nullptr);
            if (rc < 0 && rc != AVERROR_EOF) {
                throw std::runtime_error("avcodec_send_frame(audio flush) failed: " + avErrStr(rc));
            }
        }
        AVPacket* pkt = av_packet_alloc();
        if (pkt == nullptr) {
            throw std::runtime_error("av_packet_alloc(audio) failed");
        }
        while (true) {
            const int rc = avcodec_receive_packet(audioCodecCtx, pkt);
            if (rc == AVERROR(EAGAIN) || rc == AVERROR_EOF) {
                break;
            }
            if (rc < 0) {
                av_packet_free(&pkt);
                throw std::runtime_error("avcodec_receive_packet(audio) failed: " + avErrStr(rc));
            }
            av_packet_rescale_ts(pkt, audioCodecCtx->time_base, audioStream->time_base);
            pkt->stream_index = audioStream->index;
            int wrc = 0;
            {
                std::lock_guard<std::mutex> muxLock(muxMutex);
                wrc = av_interleaved_write_frame(fmtCtx, pkt);
            }
            av_packet_unref(pkt);
            if (wrc < 0) {
                av_packet_free(&pkt);
                throw std::runtime_error("av_interleaved_write_frame(audio) failed: " + avErrStr(wrc));
            }
        }
        av_packet_free(&pkt);
    }

    void encodeAudioFifoChunks(bool flushAll) {
        if (audioCodecCtx == nullptr || audioFifo == nullptr) {
            return;
        }
        const int frameSize = audioCodecCtx->frame_size > 0 ? audioCodecCtx->frame_size : 1024;
        while (true) {
            const int avail = av_audio_fifo_size(audioFifo);
            if (avail <= 0) {
                break;
            }
            if (!flushAll && avail < frameSize) {
                break;
            }
            const int toRead = std::min(avail, frameSize);
            AVFrame* aframe = av_frame_alloc();
            if (aframe == nullptr) {
                throw std::runtime_error("av_frame_alloc(audio) failed");
            }
            aframe->nb_samples = toRead;
            aframe->format = audioCodecCtx->sample_fmt;
            aframe->sample_rate = audioCodecCtx->sample_rate;
            if (av_channel_layout_copy(&aframe->ch_layout, &audioCodecCtx->ch_layout) < 0) {
                av_frame_free(&aframe);
                throw std::runtime_error("av_channel_layout_copy(audio) failed");
            }
            if (av_frame_get_buffer(aframe, 0) < 0) {
                av_frame_free(&aframe);
                throw std::runtime_error("av_frame_get_buffer(audio) failed");
            }
            if (av_audio_fifo_read(audioFifo, reinterpret_cast<void**>(aframe->data), toRead) < toRead) {
                av_frame_free(&aframe);
                throw std::runtime_error("av_audio_fifo_read failed");
            }
            aframe->pts = nextAudioPts;
            nextAudioPts += toRead;
            const int rc = avcodec_send_frame(audioCodecCtx, aframe);
            av_frame_free(&aframe);
            if (rc < 0) {
                throw std::runtime_error("avcodec_send_frame(audio) failed: " + avErrStr(rc));
            }
            drainAudioPackets(false);
        }
        if (flushAll) {
            drainAudioPackets(true);
        }
    }

    void startWorker() {
        worker = std::thread([this]() {
            try {
                while (true) {
                    AVFrame* frame = nullptr;
                    {
                        std::unique_lock<std::mutex> lock(mtx);
                        cv.wait(lock, [this]() { return !queue.empty() || stopRequested; });
                        if (queue.empty()) {
                            lock.unlock();
                            drainPackets(true);
                            break;
                        }
                        frame = queue.front();
                        queue.pop_front();
                    }
                    spaceCv.notify_one();
                    const int rc = avcodec_send_frame(codecCtx, frame);
                    av_frame_free(&frame);
                    if (rc < 0) {
                        throw std::runtime_error("avcodec_send_frame failed: " + avErrStr(rc));
                    }
                    drainPackets(false);
                }
            } catch (const std::exception& e) {
                std::lock_guard<std::mutex> lock(mtx);
                workerError = e.what();
                while (!queue.empty()) {
                    AVFrame* f = queue.front();
                    queue.pop_front();
                    if (f != nullptr) {
                        av_frame_free(&f);
                    }
                }
                spaceCv.notify_all();
            }
        });
    }

    void stopWorker() {
        if (worker.joinable()) {
            {
                std::lock_guard<std::mutex> lock(mtx);
                stopRequested = true;
            }
            cv.notify_one();
            spaceCv.notify_all();
            worker.join();
        }
    }
};

} // namespace

struct FfmpegVulkanEncoderContext::Impl {
    FfmpegVulkanInitInfo info{};
    std::vector<std::string> instExtStorage;
    std::vector<std::string> devExtStorage;
    std::vector<const char*> instExtPtrs;
    std::vector<const char*> devExtPtrs;
    AVBufferRef* hwDeviceCtx{nullptr};
    std::uint32_t nextSessionId{1};
    std::unordered_map<std::uint32_t, std::unique_ptr<EncodeSession>> sessions;

    explicit Impl(const FfmpegVulkanInitInfo& in)
        : info(in) {
        if (info.videoEncodeQueueFamily == UINT32_MAX || info.videoEncodeQueueCount == 0) {
            return;
        }
        instExtStorage.reserve(info.instanceExtensions.size());
        instExtPtrs.reserve(info.instanceExtensions.size());
        for (const char* s : info.instanceExtensions) {
            if (s != nullptr) {
                instExtStorage.emplace_back(s);
                instExtPtrs.push_back(instExtStorage.back().c_str());
            }
        }
        devExtStorage.reserve(info.deviceExtensions.size());
        devExtPtrs.reserve(info.deviceExtensions.size());
        for (const char* s : info.deviceExtensions) {
            if (s != nullptr) {
                devExtStorage.emplace_back(s);
                devExtPtrs.push_back(devExtStorage.back().c_str());
            }
        }
        hwDeviceCtx = av_hwdevice_ctx_alloc(AV_HWDEVICE_TYPE_VULKAN);
        if (hwDeviceCtx == nullptr) {
            throw std::runtime_error("av_hwdevice_ctx_alloc(VULKAN) failed");
        }
        auto* devCtx = reinterpret_cast<AVHWDeviceContext*>(hwDeviceCtx->data);
        auto* vkCtx = static_cast<AVVulkanDeviceContext*>(devCtx->hwctx);
        vkCtx->get_proc_addr = vkGetInstanceProcAddr;
        vkCtx->inst = static_cast<VkInstance>(info.instance);
        vkCtx->phys_dev = static_cast<VkPhysicalDevice>(info.physicalDevice);
        vkCtx->act_dev = static_cast<VkDevice>(info.device);
        vkCtx->enabled_inst_extensions = instExtPtrs.empty() ? nullptr : instExtPtrs.data();
        vkCtx->nb_enabled_inst_extensions = static_cast<int>(instExtPtrs.size());
        vkCtx->enabled_dev_extensions = devExtPtrs.empty() ? nullptr : devExtPtrs.data();
        vkCtx->nb_enabled_dev_extensions = static_cast<int>(devExtPtrs.size());

        int qfCount = 0;
        vkCtx->qf[qfCount++] = AVVulkanDeviceQueueFamily{
            .idx = static_cast<int>(info.graphicsQueueFamily),
            .num = static_cast<int>(info.graphicsQueueCount),
            .flags = static_cast<VkQueueFlagBits>(
                VK_QUEUE_GRAPHICS_BIT | VK_QUEUE_COMPUTE_BIT | VK_QUEUE_TRANSFER_BIT),
            .video_caps = static_cast<VkVideoCodecOperationFlagBitsKHR>(0),
        };
        vkCtx->qf[qfCount++] = AVVulkanDeviceQueueFamily{
            .idx = static_cast<int>(info.videoEncodeQueueFamily),
            .num = static_cast<int>(info.videoEncodeQueueCount),
            .flags = static_cast<VkQueueFlagBits>(VK_QUEUE_VIDEO_ENCODE_BIT_KHR | VK_QUEUE_TRANSFER_BIT),
            .video_caps = static_cast<VkVideoCodecOperationFlagBitsKHR>(
                VK_VIDEO_CODEC_OPERATION_ENCODE_H264_BIT_KHR |
                VK_VIDEO_CODEC_OPERATION_ENCODE_H265_BIT_KHR |
                VK_VIDEO_CODEC_OPERATION_ENCODE_AV1_BIT_KHR),
        };
        vkCtx->nb_qf = qfCount;

        const int rc = av_hwdevice_ctx_init(hwDeviceCtx);
        if (rc < 0) {
            av_buffer_unref(&hwDeviceCtx);
            throw std::runtime_error("av_hwdevice_ctx_init(VULKAN) failed: " + avErrStr(rc));
        }
    }

    ~Impl() {
        sessions.clear();
        if (hwDeviceCtx != nullptr) {
            av_buffer_unref(&hwDeviceCtx);
        }
    }

    EncodeSession& getSession(std::uint32_t id) {
        auto it = sessions.find(id);
        if (it == sessions.end()) {
            throw std::runtime_error("FfmpegVulkanEncoderContext: invalid session id");
        }
        return *it->second;
    }
};

FfmpegVulkanEncoderContext::FfmpegVulkanEncoderContext(const FfmpegVulkanInitInfo& info)
    : impl_(new Impl(info)) {}

FfmpegVulkanEncoderContext::~FfmpegVulkanEncoderContext() {
    delete impl_;
}

bool FfmpegVulkanEncoderContext::isHardwareEncodeSupported() const noexcept {
    return impl_ != nullptr && impl_->hwDeviceCtx != nullptr;
}

std::uint32_t FfmpegVulkanEncoderContext::createSession(const VideoSessionConfig& config) {
    if (!isHardwareEncodeSupported()) {
        throw std::runtime_error("FfmpegVulkanEncoderContext: Vulkan Video hardware encode not available");
    }
    if (config.width == 0 || config.height == 0 || (config.width & 1U) != 0 || (config.height & 1U) != 0) {
        throw std::runtime_error("FfmpegVulkanEncoderContext: width and height must be non-zero even numbers");
    }

    auto sess = std::make_unique<EncodeSession>();
    sess->id = impl_->nextSessionId++;
    sess->config = config;

    const char* cname = codecNameForKind(config.codec);
    const AVCodec* codec = avcodec_find_encoder_by_name(cname);
    if (codec == nullptr) {
        throw std::runtime_error(std::string("FfmpegVulkanEncoderContext: encoder not found: ") + cname);
    }

    sess->hwFramesCtx = av_hwframe_ctx_alloc(impl_->hwDeviceCtx);
    if (sess->hwFramesCtx == nullptr) {
        throw std::runtime_error("av_hwframe_ctx_alloc failed");
    }
    auto* framesCtx = reinterpret_cast<AVHWFramesContext*>(sess->hwFramesCtx->data);
    framesCtx->format = AV_PIX_FMT_VULKAN;
    framesCtx->sw_format = AV_PIX_FMT_NV12;
    framesCtx->width = static_cast<int>(config.width);
    framesCtx->height = static_cast<int>(config.height);
    framesCtx->initial_pool_size = 6;

    auto* vkFrames = static_cast<AVVulkanFramesContext*>(framesCtx->hwctx);
    vkFrames->tiling = VK_IMAGE_TILING_OPTIMAL;
    vkFrames->usage = static_cast<VkImageUsageFlagBits>(
        VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT |
        VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_VIDEO_ENCODE_SRC_BIT_KHR);
    vkFrames->img_flags = VK_IMAGE_CREATE_MUTABLE_FORMAT_BIT | VK_IMAGE_CREATE_EXTENDED_USAGE_BIT;

    int rc = av_hwframe_ctx_init(sess->hwFramesCtx);
    if (rc < 0) {
        throw std::runtime_error("av_hwframe_ctx_init failed: " + avErrStr(rc));
    }

    sess->codecCtx = avcodec_alloc_context3(codec);
    if (sess->codecCtx == nullptr) {
        throw std::runtime_error("avcodec_alloc_context3 failed");
    }
    sess->codecCtx->width = static_cast<int>(config.width);
    sess->codecCtx->height = static_cast<int>(config.height);
    sess->codecCtx->time_base = AVRational{1, static_cast<int>(std::max<std::uint32_t>(config.fps, 1U))};
    sess->codecCtx->framerate = AVRational{static_cast<int>(std::max<std::uint32_t>(config.fps, 1U)), 1};
    sess->codecCtx->pix_fmt = AV_PIX_FMT_VULKAN;
    sess->codecCtx->bit_rate = static_cast<int64_t>(config.bitrate);
    sess->codecCtx->gop_size = static_cast<int>(std::max<std::uint32_t>(config.gopSize, 1U));
    sess->codecCtx->max_b_frames = 0;
    sess->codecCtx->color_primaries = AVCOL_PRI_BT709;
    sess->codecCtx->color_trc = AVCOL_TRC_BT709;
    sess->codecCtx->colorspace = AVCOL_SPC_BT709;
    sess->codecCtx->color_range = AVCOL_RANGE_MPEG;
    sess->codecCtx->hw_frames_ctx = av_buffer_ref(sess->hwFramesCtx);

    rc = avformat_alloc_output_context2(&sess->fmtCtx, nullptr, nullptr, config.outputPath.c_str());
    if (rc < 0 || sess->fmtCtx == nullptr) {
        throw std::runtime_error("avformat_alloc_output_context2 failed: " + avErrStr(rc));
    }
    if ((sess->fmtCtx->oformat->flags & AVFMT_GLOBALHEADER) != 0) {
        sess->codecCtx->flags |= AV_CODEC_FLAG_GLOBAL_HEADER;
    }

    rc = avcodec_open2(sess->codecCtx, codec, nullptr);
    if (rc < 0) {
        throw std::runtime_error("avcodec_open2(" + std::string(cname) + ") failed: " + avErrStr(rc));
    }

    sess->stream = avformat_new_stream(sess->fmtCtx, nullptr);
    if (sess->stream == nullptr) {
        throw std::runtime_error("avformat_new_stream failed");
    }
    sess->stream->time_base = sess->codecCtx->time_base;
    rc = avcodec_parameters_from_context(sess->stream->codecpar, sess->codecCtx);
    if (rc < 0) {
        throw std::runtime_error("avcodec_parameters_from_context failed: " + avErrStr(rc));
    }
    const std::string_view fmtName =
        (sess->fmtCtx->oformat != nullptr && sess->fmtCtx->oformat->name != nullptr)
            ? std::string_view(sess->fmtCtx->oformat->name)
            : std::string_view{};
    const bool isMp4OrMov = (fmtName.find("mp4") != std::string_view::npos ||
                             fmtName.find("mov") != std::string_view::npos);
    if (isMp4OrMov && config.codec == VideoCodecKind::HEVC) {
        sess->stream->codecpar->codec_tag = MKTAG('h', 'v', 'c', '1');
    }

    if (config.enableAudio) {
        const AVCodec* audioCodec = avcodec_find_encoder(AV_CODEC_ID_AAC);
        if (audioCodec == nullptr) {
            throw std::runtime_error("FfmpegVulkanEncoderContext: AAC audio encoder not found");
        }
        sess->audioCodecCtx = avcodec_alloc_context3(audioCodec);
        if (sess->audioCodecCtx == nullptr) {
            throw std::runtime_error("avcodec_alloc_context3(audio) failed");
        }
        const int targetRate = static_cast<int>(config.audioSampleRate > 0 ? config.audioSampleRate : 48000U);
        const int targetChannels = static_cast<int>(config.audioChannels > 0 ? config.audioChannels : 2U);
        sess->audioCodecCtx->sample_rate = targetRate;
        sess->audioCodecCtx->time_base = AVRational{1, targetRate};
        sess->audioCodecCtx->bit_rate = static_cast<int64_t>(config.audioBitrate > 0 ? config.audioBitrate : 192000ULL);
        sess->audioCodecCtx->sample_fmt = AV_SAMPLE_FMT_FLTP;
        av_channel_layout_default(&sess->audioCodecCtx->ch_layout, targetChannels);
        if ((sess->fmtCtx->oformat->flags & AVFMT_GLOBALHEADER) != 0) {
            sess->audioCodecCtx->flags |= AV_CODEC_FLAG_GLOBAL_HEADER;
        }
        // FFmpeg 9.1's default AAC NMR coder can stall on sparse mono PCM
        // at high bitrates. Keep the requested bitrate and use the fast coder for mono.
        if (targetChannels == 1 && std::string_view(audioCodec->name) == "aac") {
            rc = av_opt_set(sess->audioCodecCtx->priv_data, "aac_coder", "fast", 0);
            if (rc < 0) {
                throw std::runtime_error("Cannot select the mono AAC fast coder: " + avErrStr(rc));
            }
        }
        rc = avcodec_open2(sess->audioCodecCtx, audioCodec, nullptr);
        if (rc < 0) {
            throw std::runtime_error("avcodec_open2(aac) failed: " + avErrStr(rc));
        }
        sess->audioStream = avformat_new_stream(sess->fmtCtx, nullptr);
        if (sess->audioStream == nullptr) {
            throw std::runtime_error("avformat_new_stream(audio) failed");
        }
        sess->audioStream->time_base = sess->audioCodecCtx->time_base;
        rc = avcodec_parameters_from_context(sess->audioStream->codecpar, sess->audioCodecCtx);
        if (rc < 0) {
            throw std::runtime_error("avcodec_parameters_from_context(audio) failed: " + avErrStr(rc));
        }
        const int fifoCap = std::max(sess->audioCodecCtx->frame_size * 4, 4096);
        sess->audioFifo = av_audio_fifo_alloc(sess->audioCodecCtx->sample_fmt, targetChannels, fifoCap);
        if (sess->audioFifo == nullptr) {
            throw std::runtime_error("av_audio_fifo_alloc failed");
        }
    }

    if ((sess->fmtCtx->oformat->flags & AVFMT_NOFILE) == 0) {
        rc = avio_open(&sess->fmtCtx->pb, config.outputPath.c_str(), AVIO_FLAG_WRITE);
        if (rc < 0) {
            throw std::runtime_error("avio_open failed: " + avErrStr(rc));
        }
    }
    AVDictionary* muxOpts = nullptr;
    if (isMp4OrMov) {
        av_dict_set(&muxOpts, "movflags", "+faststart", 0);
    }
    rc = avformat_write_header(sess->fmtCtx, &muxOpts);
    av_dict_free(&muxOpts);
    if (rc < 0) {
        throw std::runtime_error("avformat_write_header failed: " + avErrStr(rc));
    }

    sess->startWorker();
    const std::uint32_t id = sess->id;
    impl_->sessions.emplace(id, std::move(sess));
    return id;
}

void FfmpegVulkanEncoderContext::validateFrameSize(std::uint32_t sessionId,
                                                  std::uint32_t width,
                                                  std::uint32_t height) const {
    const auto& config = impl_->getSession(sessionId).config;
    if (width != config.width || height != config.height) {
        throw std::invalid_argument("Video encoder input dimensions must match the encoder dimensions");
    }
}

std::shared_ptr<void> FfmpegVulkanEncoderContext::retainNv12Frame(const AcquiredNv12Frame& frame) const {
    auto* ref = av_frame_clone(static_cast<const AVFrame*>(frame.avFramePtr));
    if (ref == nullptr) throw std::bad_alloc();
    return std::shared_ptr<void>(ref, [](void* ptr) {
        auto* avFrame = static_cast<AVFrame*>(ptr);
        av_frame_free(&avFrame);
    });
}

AcquiredNv12Frame FfmpegVulkanEncoderContext::acquireNv12Frame(std::uint32_t sessionId, std::int64_t pts) {
    auto& sess = impl_->getSession(sessionId);
    {
        std::unique_lock<std::mutex> lock(sess.mtx);
        sess.spaceCv.wait(lock, [&sess]() {
            return sess.queue.size() < 4U || sess.finished || !sess.workerError.empty();
        });
        if (!sess.workerError.empty()) {
            throw std::runtime_error("Video encoder worker error: " + sess.workerError);
        }
        if (sess.finished) {
            throw std::runtime_error("Video encoder session already finished");
        }
    }

    AVFrame* frame = av_frame_alloc();
    if (frame == nullptr) {
        throw std::runtime_error("av_frame_alloc failed");
    }
    const int rc = av_hwframe_get_buffer(sess.hwFramesCtx, frame, 0);
    if (rc < 0) {
        av_frame_free(&frame);
        throw std::runtime_error("av_hwframe_get_buffer failed: " + avErrStr(rc));
    }
    frame->pts = pts;
    frame->duration = 1; // One frame in the codec time base (1/fps).

    auto* framesCtx = reinterpret_cast<AVHWFramesContext*>(sess.hwFramesCtx->data);
    auto* vkFrames = static_cast<AVVulkanFramesContext*>(framesCtx->hwctx);
    auto* vkf = reinterpret_cast<AVVkFrame*>(frame->data[0]);
    if (vkFrames->lock_frame != nullptr) {
        vkFrames->lock_frame(framesCtx, vkf);
    }

    AcquiredNv12Frame out{};
    out.avFramePtr = frame;
    out.vkFramePtr = vkf;
    out.img0 = reinterpret_cast<std::uint64_t>(vkf->img[0]);
    out.img1 = reinterpret_cast<std::uint64_t>(vkf->img[1]);
    out.format0 = static_cast<std::uint32_t>(vkFrames->format[0]);
    out.format1 = static_cast<std::uint32_t>(vkFrames->format[1]);
    out.layout0 = static_cast<std::uint32_t>(vkf->layout[0]);
    out.layout1 = static_cast<std::uint32_t>(vkf->layout[1]);
    out.sem0 = reinterpret_cast<std::uint64_t>(vkf->sem[0]);
    out.sem1 = reinterpret_cast<std::uint64_t>(vkf->sem[1]);
    out.semValue0 = vkf->sem_value[0];
    out.semValue1 = vkf->sem_value[1];
    out.multiplaneSingleImage = (vkf->img[1] == VK_NULL_HANDLE);
    return out;
}

void FfmpegVulkanEncoderContext::commitNv12Frame(std::uint32_t sessionId,
                                                 AcquiredNv12Frame& frame,
                                                 std::uint32_t newLayout0,
                                                 std::uint32_t newLayout1,
                                                 std::uint64_t newSemValue0,
                                                 std::uint64_t newSemValue1) {
    auto& sess = impl_->getSession(sessionId);
    auto* avf = static_cast<AVFrame*>(frame.avFramePtr);
    auto* vkf = static_cast<AVVkFrame*>(frame.vkFramePtr);
    if (avf == nullptr || vkf == nullptr || avf->hw_frames_ctx == nullptr) {
        throw std::invalid_argument("Video encoder frame was not acquired or was already committed");
    }
    auto* framesCtx = reinterpret_cast<AVHWFramesContext*>(avf->hw_frames_ctx->data);
    auto* vkFrames = static_cast<AVVulkanFramesContext*>(framesCtx->hwctx);
    vkf->layout[0] = static_cast<VkImageLayout>(newLayout0);
    vkf->access[0] = static_cast<VkAccessFlagBits2>(VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
    vkf->sem_value[0] = newSemValue0;
    if (!frame.multiplaneSingleImage) {
        vkf->layout[1] = static_cast<VkImageLayout>(newLayout1);
        vkf->access[1] = static_cast<VkAccessFlagBits2>(VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
        vkf->sem_value[1] = newSemValue1;
    }
    if (vkFrames->unlock_frame != nullptr) {
        vkFrames->unlock_frame(framesCtx, vkf);
    }
    frame.avFramePtr = nullptr;
    frame.vkFramePtr = nullptr;
    const auto freeFrame = [](AVFrame* ownedFrame) { av_frame_free(&ownedFrame); };
    std::unique_ptr<AVFrame, decltype(freeFrame)> owned(avf, freeFrame);

    {
        std::lock_guard<std::mutex> lock(sess.mtx);
        if (!sess.workerError.empty()) {
            throw std::runtime_error("Video encoder worker error: " + sess.workerError);
        }
        if (sess.finished || sess.stopRequested) {
            throw std::runtime_error("Video encoder session already finished");
        }
        sess.queue.push_back(owned.get());
        static_cast<void>(owned.release());
        ++sess.submittedCount;
    }
    sess.cv.notify_one();
}

void FfmpegVulkanEncoderContext::releaseUnusedFrame(AcquiredNv12Frame& frame) {
    if (frame.avFramePtr != nullptr) {
        auto* avf = static_cast<AVFrame*>(frame.avFramePtr);
        if (avf->hw_frames_ctx != nullptr && frame.vkFramePtr != nullptr) {
            auto* framesCtx = reinterpret_cast<AVHWFramesContext*>(avf->hw_frames_ctx->data);
            auto* vkFrames = static_cast<AVVulkanFramesContext*>(framesCtx->hwctx);
            auto* vkf = static_cast<AVVkFrame*>(frame.vkFramePtr);
            if (vkFrames != nullptr && vkFrames->unlock_frame != nullptr) {
                vkFrames->unlock_frame(framesCtx, vkf);
            }
        }
        av_frame_free(&avf);
        frame.avFramePtr = nullptr;
        frame.vkFramePtr = nullptr;
    }
}

void FfmpegVulkanEncoderContext::finishSession(std::uint32_t sessionId) {
    auto& sess = impl_->getSession(sessionId);
    {
        std::lock_guard<std::mutex> lock(sess.mtx);
        if (sess.finished) {
            return;
        }
        sess.finished = true;
    }
    struct ResourceCleanupGuard {
        EncodeSession& s;
        ~ResourceCleanupGuard() { s.releaseResources(); }
    } cleanupGuard{sess};
    sess.stopWorker();
    if (!sess.workerError.empty()) {
        throw std::runtime_error("Video encoder worker error: " + sess.workerError);
    }
    if (sess.audioCodecCtx != nullptr) {
        std::lock_guard<std::mutex> audioLock(sess.audioMutex);
        sess.encodeAudioFifoChunks(true);
    }
    const int rc = av_write_trailer(sess.fmtCtx);
    if (rc < 0) {
        throw std::runtime_error("av_write_trailer failed: " + avErrStr(rc));
    }
}

void FfmpegVulkanEncoderContext::drainAndStopWorkers() {
    for (auto& [id, session] : impl_->sessions) {
        static_cast<void>(id);
        session->stopWorker();
    }
}

std::uint64_t FfmpegVulkanEncoderContext::encodedFrameCount(std::uint32_t sessionId) const noexcept {
    auto it = impl_->sessions.find(sessionId);
    if (it == impl_->sessions.end()) {
        return 0;
    }
    std::lock_guard<std::mutex> lock(it->second->mtx);
    return it->second->submittedCount;
}

std::uint32_t FfmpegVulkanEncoderContext::sessionFps(std::uint32_t sessionId) const noexcept {
    auto it = impl_->sessions.find(sessionId);
    if (it == impl_->sessions.end()) {
        return 0;
    }
    return it->second->config.fps;
}

void FfmpegVulkanEncoderContext::submitAudioSamples(std::uint32_t sessionId,
                                                    const float* interleavedSamples,
                                                    std::size_t frameCount,
                                                    std::uint32_t sampleRate,
                                                    std::uint32_t channels) {
    if (interleavedSamples == nullptr || frameCount == 0 || sampleRate == 0 || channels == 0) {
        return;
    }
    auto& sess = impl_->getSession(sessionId);
    if (!sess.config.enableAudio || sess.audioCodecCtx == nullptr || sess.audioFifo == nullptr) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(sess.mtx);
        if (sess.finished || sess.stopRequested) {
            return;
        }
    }

    std::lock_guard<std::mutex> audioLock(sess.audioMutex);
    const int dstRate = sess.audioCodecCtx->sample_rate;
    const int dstChannels = sess.audioCodecCtx->ch_layout.nb_channels;
    const int srcRate = static_cast<int>(sampleRate);
    const int srcChannels = static_cast<int>(channels);

    if (sess.audioSwr == nullptr ||
        sess.audioSwrInRate != sampleRate ||
        sess.audioSwrInChannels != channels) {
        if (sess.audioSwr != nullptr) {
            swr_free(&sess.audioSwr);
        }
        AVChannelLayout inLayout{};
        av_channel_layout_default(&inLayout, srcChannels);
        const int rc = swr_alloc_set_opts2(
            &sess.audioSwr,
            &sess.audioCodecCtx->ch_layout,
            sess.audioCodecCtx->sample_fmt,
            dstRate,
            &inLayout,
            AV_SAMPLE_FMT_FLT,
            srcRate,
            0,
            nullptr);
        av_channel_layout_uninit(&inLayout);
        if (rc < 0 || sess.audioSwr == nullptr) {
            throw std::runtime_error("swr_alloc_set_opts2(encoder) failed: " + avErrStr(rc));
        }
        if (const int initRc = swr_init(sess.audioSwr); initRc < 0) {
            swr_free(&sess.audioSwr);
            throw std::runtime_error("swr_init(encoder) failed: " + avErrStr(initRc));
        }
        sess.audioSwrInRate = sampleRate;
        sess.audioSwrInChannels = channels;
    }

    const int maxOutSamples = static_cast<int>(swr_get_out_samples(sess.audioSwr, static_cast<int>(frameCount))) + 32;
    std::vector<std::vector<float>> planarBufs(
        static_cast<std::size_t>(dstChannels),
        std::vector<float>(static_cast<std::size_t>(maxOutSamples), 0.0f));
    std::vector<uint8_t*> outPtrs(static_cast<std::size_t>(dstChannels), nullptr);
    for (int ch = 0; ch < dstChannels; ++ch) {
        outPtrs[static_cast<std::size_t>(ch)] =
            reinterpret_cast<uint8_t*>(planarBufs[static_cast<std::size_t>(ch)].data());
    }
    const auto* inPtr = reinterpret_cast<const uint8_t*>(interleavedSamples);
    const int converted = swr_convert(
        sess.audioSwr,
        outPtrs.data(),
        maxOutSamples,
        &inPtr,
        static_cast<int>(frameCount));
    if (converted < 0) {
        throw std::runtime_error("swr_convert(encoder) failed: " + avErrStr(converted));
    }
    if (converted > 0) {
        const int newSize = av_audio_fifo_size(sess.audioFifo) + converted;
        if (av_audio_fifo_realloc(sess.audioFifo, newSize) < 0) {
            throw std::runtime_error("av_audio_fifo_realloc failed");
        }
        if (av_audio_fifo_write(sess.audioFifo, reinterpret_cast<void**>(outPtrs.data()), converted) < converted) {
            throw std::runtime_error("av_audio_fifo_write failed");
        }
        sess.encodeAudioFifoChunks(false);
    }
}

} // namespace stucanvas::graphics::detail::ffmpeg
