#include "stucanvas.ffmpeg_impl.h"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/hwcontext.h>
#include <libavutil/hwcontext_vulkan.h>
#include <libavutil/opt.h>
#include <libavutil/pixfmt.h>
}

#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>

namespace stucanvas::graphics::ffmpeg_bridge {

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
    AVFormatContext* fmtCtx{nullptr};
    AVStream* stream{nullptr};

    std::mutex mtx;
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
        if (fmtCtx != nullptr) {
            if (fmtCtx->oformat != nullptr &&
                (fmtCtx->oformat->flags & AVFMT_NOFILE) == 0 &&
                fmtCtx->pb != nullptr) {
                avio_closep(&fmtCtx->pb);
            }
            avformat_free_context(fmtCtx);
            fmtCtx = nullptr;
            stream = nullptr;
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
            const int wrc = av_interleaved_write_frame(fmtCtx, pkt);
            av_packet_unref(pkt);
            if (wrc < 0) {
                av_packet_free(&pkt);
                throw std::runtime_error("av_interleaved_write_frame failed: " + avErrStr(wrc));
            }
            ++packetCount;
        }
        av_packet_free(&pkt);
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

    if ((sess->fmtCtx->oformat->flags & AVFMT_NOFILE) == 0) {
        rc = avio_open(&sess->fmtCtx->pb, config.outputPath.c_str(), AVIO_FLAG_WRITE);
        if (rc < 0) {
            throw std::runtime_error("avio_open failed: " + avErrStr(rc));
        }
    }
    rc = avformat_write_header(sess->fmtCtx, nullptr);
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

} // namespace stucanvas::graphics::ffmpeg_bridge
