#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace stucanvas::graphics::detail::ffmpeg {

enum class VideoCodecKind : std::uint8_t {
    H264 = 0,
    HEVC = 1,
    AV1 = 2
};

struct FfmpegVulkanInitInfo {
    void* instance{nullptr};
    void* physicalDevice{nullptr};
    void* device{nullptr};
    std::uint32_t graphicsQueueFamily{0};
    std::uint32_t graphicsQueueCount{1};
    std::uint32_t videoEncodeQueueFamily{UINT32_MAX};
    std::uint32_t videoEncodeQueueCount{0};
    std::vector<const char*> instanceExtensions{};
    std::vector<const char*> deviceExtensions{};
};

struct VideoSessionConfig {
    std::string outputPath{};
    std::uint32_t width{0};
    std::uint32_t height{0};
    std::uint32_t fps{30};
    std::uint64_t bitrate{8000000};
    std::uint32_t gopSize{30};
    VideoCodecKind codec{VideoCodecKind::H264};
    bool enableAudio{false};
    std::uint32_t audioSampleRate{48000};
    std::uint32_t audioChannels{2};
    std::uint64_t audioBitrate{192000};
};

struct AcquiredNv12Frame {
    void* avFramePtr{nullptr};
    void* vkFramePtr{nullptr};
    std::uint64_t img0{0};
    std::uint64_t img1{0};
    std::uint32_t format0{0};
    std::uint32_t format1{0};
    std::uint32_t layout0{0};
    std::uint32_t layout1{0};
    std::uint64_t sem0{0};
    std::uint64_t sem1{0};
    std::uint64_t semValue0{0};
    std::uint64_t semValue1{0};
    bool multiplaneSingleImage{false};
};

class FfmpegVulkanEncoderContext {
public:
    explicit FfmpegVulkanEncoderContext(const FfmpegVulkanInitInfo& info);
    ~FfmpegVulkanEncoderContext();

    FfmpegVulkanEncoderContext(const FfmpegVulkanEncoderContext&) = delete;
    FfmpegVulkanEncoderContext& operator=(const FfmpegVulkanEncoderContext&) = delete;

    [[nodiscard]] bool isHardwareEncodeSupported() const noexcept;

    [[nodiscard]] std::uint32_t createSession(const VideoSessionConfig& config);
    void validateFrameSize(std::uint32_t sessionId, std::uint32_t width, std::uint32_t height) const;
    [[nodiscard]] std::shared_ptr<void> retainNv12Frame(const AcquiredNv12Frame& frame) const;
    [[nodiscard]] AcquiredNv12Frame acquireNv12Frame(std::uint32_t sessionId, std::int64_t pts);
    void commitNv12Frame(std::uint32_t sessionId,
                         AcquiredNv12Frame& frame,
                         std::uint32_t newLayout0,
                         std::uint32_t newLayout1,
                         std::uint64_t newSemValue0,
                         std::uint64_t newSemValue1);
    void releaseUnusedFrame(AcquiredNv12Frame& frame);
    void finishSession(std::uint32_t sessionId);
    void drainAndStopWorkers();
    [[nodiscard]] std::uint64_t encodedFrameCount(std::uint32_t sessionId) const noexcept;
    [[nodiscard]] std::uint32_t sessionFps(std::uint32_t sessionId) const noexcept;
    void submitAudioSamples(std::uint32_t sessionId,
                            const float* interleavedSamples,
                            std::size_t frameCount,
                            std::uint32_t sampleRate,
                            std::uint32_t channels);

private:
    struct Impl;
    Impl* impl_{nullptr};
};

} // namespace stucanvas::graphics::detail::ffmpeg
