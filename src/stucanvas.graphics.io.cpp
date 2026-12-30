module;

#include "graphics_vma.h"
#include "utils/pinned_vector.hpp"
#include "graphics_stb.h"
#include "graphics_ffmpeg.h"
#include "image_blend_spv.h"
#include "rgba_to_nv12_spv.h"
#include "vector_sdf_points_vert_spv.h"
#include "vector_sdf_points_frag_spv.h"
#include "vector_sdf_lines_vert_spv.h"
#include "vector_sdf_lines_frag_spv.h"
#include "vector_mesh_vert_spv.h"
#include "vector_mesh_frag_spv.h"
#include "vector_path_fill_vert_spv.h"
#include "vector_path_fill_frag_spv.h"
#include "vector_path_sample_spv.h"

#include <cerrno>
#include <chrono>
#include <climits>
#include <condition_variable>
#include <csignal>
#include <deque>
#include <dlfcn.h>
#include <fcntl.h>
#include <mutex>
#include <poll.h>
#include <pwd.h>
#include <thread>
#include <variant>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <SDL3/SDL.h>
#include <SDL3/SDL_vulkan.h>

#include "nanovdb_tools_impl.h"

#include <imgui.h>
#include <imgui_impl_sdl3.h>
#include <map>
#include <imgui_impl_vulkan.h>

#include "include/core/SkAlphaType.h"
#include "include/core/SkBlendMode.h"
#include "include/core/SkBlurTypes.h"
#include "include/core/SkCanvas.h"
#include "include/core/SkColor.h"
#include "include/core/SkColorFilter.h"
#include "include/core/SkColorSpace.h"
#include "include/core/SkM44.h"
#include "include/core/SkColorType.h"
#include "include/core/SkData.h"
#include "include/core/SkImage.h"
#include "include/core/SkImageFilter.h"
#include "include/core/SkImageInfo.h"
#include "include/core/SkMaskFilter.h"
#include "include/core/SkMatrix.h"
#include "include/core/SkPaint.h"
#include "include/core/SkPath.h"
#include "include/core/SkPathBuilder.h"
#include "include/core/SkPathEffect.h"
#include "include/core/SkPathTypes.h"
#include "include/core/SkPicture.h"
#include "include/core/SkPictureRecorder.h"
#include "include/core/SkPoint.h"
#include "include/core/SkRect.h"
#include "include/core/SkRefCnt.h"
#include "include/core/SkSamplingOptions.h"
#include "include/core/SkScalar.h"
#include "include/core/SkShader.h"
#include "include/core/SkSpan.h"
#include "include/core/SkSurface.h"
#include "include/core/SkTileMode.h"
#include "include/effects/SkCornerPathEffect.h"
#include "include/effects/SkDashPathEffect.h"
#include "include/effects/SkDiscretePathEffect.h"
#include "include/effects/SkGradient.h"
#include "include/effects/SkHighContrastFilter.h"
#include "include/effects/SkImageFilters.h"
#include "include/effects/SkLumaColorFilter.h"
#include "include/effects/SkPerlinNoiseShader.h"
#include "include/effects/SkRuntimeEffect.h"
#include "include/effects/SkTrimPathEffect.h"
#include "include/gpu/GpuTypes.h"
#include "include/gpu/ganesh/GrBackendSurface.h"
#include "include/gpu/ganesh/GrDirectContext.h"
#include "include/gpu/ganesh/GrTypes.h"
#include "include/gpu/ganesh/SkSurfaceGanesh.h"
#include "include/gpu/ganesh/vk/GrVkBackendSurface.h"
#include "include/gpu/ganesh/vk/GrVkDirectContext.h"
#include "include/gpu/ganesh/vk/GrVkTypes.h"
#include "include/gpu/vk/VulkanBackendContext.h"
#include "include/gpu/vk/VulkanExtensions.h"
#include "include/gpu/vk/VulkanMemoryAllocator.h"
#include "include/gpu/vk/VulkanTypes.h"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

module stucanvas.graphics;

import vortex;


#include "graphics_hub_internal.h"

namespace stucanvas::graphics {

GraphicsHub::GraphicsHub(GraphicsHubConfig config)
    : impl_(std::make_shared<Impl>(config)) {}

GraphicsHub::GraphicsHub(GraphicsHub&& other) noexcept = default;

GraphicsHub& GraphicsHub::operator=(GraphicsHub&& other) noexcept = default;

GraphicsHub::~GraphicsHub() = default;

bool GraphicsHub::validationLayerActive() const noexcept {
    return impl_ != nullptr && impl_->validationActive;
}

bool GraphicsHub::debugMessengerActive() const noexcept {
    return impl_ != nullptr && impl_->messengerActive;
}

bool GraphicsHub::shaderObjectActive() const noexcept {
    return impl_ != nullptr && impl_->shaderObjectEnabled && impl_->blendShader != VK_NULL_HANDLE;
}

std::string_view GraphicsHub::deviceName() const noexcept {
    if (impl_ == nullptr) {
        return {};
    }
    return impl_->deviceNameStr;
}

std::string_view GraphicsHub::shaderCacheDir() const noexcept {
    if (impl_ == nullptr) {
        return {};
    }
    return impl_->cacheDirStr;
}

bool GraphicsHub::hardwareVideoEncodeActive() const noexcept {
    return impl_ != nullptr && impl_->ffmpegCtx && impl_->ffmpegCtx->isHardwareEncodeSupported() &&
           impl_->shaderObjectEnabled && impl_->nv12Shader != VK_NULL_HANDLE;
}

GraphicsHub::GraphicsHub(std::shared_ptr<Impl> existingImpl) noexcept
    : impl_(std::move(existingImpl)) {}

VideoEncoder GraphicsHub::createVideoEncoder(const VideoEncodeConfig& config) {
    if (!hardwareVideoEncodeActive()) {
        throw std::runtime_error("GraphicsHub::createVideoEncoder: Vulkan Video hardware encode not active");
    }
    detail::ffmpeg::VideoSessionConfig vc{};
    vc.outputPath = config.outputPath;
    vc.width = config.width;
    vc.height = config.height;
    vc.fps = config.fps;
    vc.bitrate = config.bitrate;
    vc.gopSize = config.gopSize;
    vc.codec = static_cast<detail::ffmpeg::VideoCodecKind>(config.codec);
    vc.enableAudio = config.enableAudio;
    vc.audioSampleRate = config.audioSampleRate;
    vc.audioChannels = config.audioChannels;
    vc.audioBitrate = config.audioBitrate;
    const std::uint32_t sid = impl_->ffmpegCtx->createSession(vc);
    VideoEncoder enc{};
    enc.sessionId_ = sid;
    std::weak_ptr<Impl> weakImpl = impl_;
    enc.lifetime_ = std::shared_ptr<void>(reinterpret_cast<void*>(1), [weakImpl, sid](void*) noexcept {
        try {
            if (auto locked = weakImpl.lock()) {
                if (locked->ffmpegCtx && sid != 0) {
                    if (!locked->pendingTasks.empty()) {
                        GraphicsHub tempHub(locked);
                        tempHub.submitAndReclaim();
                    }
                    locked->drainGpuWorker();
                    locked->waitTimelineCounter(locked->lastSubmittedSignal);
                    locked->reclaimCompleted(false);
                    locked->ffmpegCtx->finishSession(sid);
                }
            }
        } catch (...) {
            // Never let exceptions escape a shared_ptr deleter.
        }
    });
    return enc;
}

void GraphicsHub::cmdEncodeVideoFrame(const VideoEncoder& encoder, GpuImageHandle frameImage, std::int64_t pts) {
    if (!encoder.valid()) {
        throw std::runtime_error("GraphicsHub::cmdEncodeVideoFrame: invalid VideoEncoder");
    }
    const std::uint32_t sid = encoder.sessionId();
    const std::uint32_t fps = impl_->ffmpegCtx ? impl_->ffmpegCtx->sessionFps(sid) : 0U;
    AudioFrameHook hookCopy;
    {
        std::lock_guard<std::mutex> lock(impl_->audioBridgeMutex);
        hookCopy = impl_->audioFrameHook;
    }
    if (hookCopy) {
        hookCopy(sid, fps, pts, PresentWindowHandle{0});
    }
    encodeVideoFrame(VideoEncoderHandle{sid}, frameImage, pts);
}

void GraphicsHub::encodeVideoFrame(VideoEncoderHandle encoder, GpuImageHandle frameImage, std::int64_t pts) {
    if (!hardwareVideoEncodeActive() || encoder.sessionId == 0) {
        throw std::runtime_error("GraphicsHub::encodeVideoFrame: invalid encoder or hardware encode inactive");
    }
    const auto& source = impl_->getImageSlot(frameImage);
    impl_->ffmpegCtx->validateFrameSize(encoder.sessionId, source.width, source.height);

    const std::uint64_t signalVal = impl_->nextTimelineVal.fetch_add(1, std::memory_order_relaxed) + 1;

    Impl::PendingTask task{};
    task.kind = Impl::PendingTask::Kind::EncodeVideoFrame;
    task.target = frameImage;
    task.videoEncoder = encoder;
    task.videoPts = pts;
    task.assignedTimeline = signalVal;
    impl_->pendingTasks.push_back(std::move(task));
}

void GraphicsHub::finishVideoEncoder(VideoEncoderHandle encoder) {
    if (impl_ == nullptr || !impl_->ffmpegCtx || encoder.sessionId == 0) {
        return;
    }
    if (!impl_->pendingTasks.empty()) {
        submitAndReclaim();
    }
    impl_->drainGpuWorker();
    waitTimeline(impl_->lastSubmittedSignal);
    impl_->reclaimCompleted(false);
    impl_->ffmpegCtx->finishSession(encoder.sessionId);
}

std::uint64_t GraphicsHub::encodedVideoFrameCount(VideoEncoderHandle encoder) const noexcept {
    if (impl_ == nullptr || !impl_->ffmpegCtx || encoder.sessionId == 0) {
        return 0;
    }
    return impl_->ffmpegCtx->encodedFrameCount(encoder.sessionId);
}

bool GraphicsHub::windowPresentationActive() const noexcept {
    return impl_ != nullptr && impl_->windowPresentationEnabled;
}

PresentWindowHandle GraphicsHub::createPresentWindow(const PresentWindowConfig& config) {
    if (!windowPresentationActive()) {
        throw std::runtime_error(
            "GraphicsHub::createPresentWindow: enableWindowPresentation=true required");
    }
    if (config.width == 0 || config.height == 0) {
        throw std::runtime_error("GraphicsHub::createPresentWindow: non-zero dimensions required");
    }

    SDL_WindowFlags flags = SDL_WINDOW_VULKAN;
    if (config.resizable) {
        flags |= SDL_WINDOW_RESIZABLE;
    }
    SDL_Window* sdlWin = SDL_CreateWindow(
        config.title.c_str(),
        static_cast<int>(config.width),
        static_cast<int>(config.height),
        flags);
    if (sdlWin == nullptr) {
        throw std::runtime_error(
            std::string("GraphicsHub::createPresentWindow: SDL_CreateWindow failed: ") + SDL_GetError());
    }

    VkSurfaceKHR surface = VK_NULL_HANDLE;
    if (!SDL_Vulkan_CreateSurface(sdlWin, impl_->instance, nullptr, &surface)) {
        SDL_DestroyWindow(sdlWin);
        throw std::runtime_error(
            std::string("GraphicsHub::createPresentWindow: SDL_Vulkan_CreateSurface failed: ") + SDL_GetError());
    }

    VkBool32 surfaceSupported = VK_FALSE;
    vkGetPhysicalDeviceSurfaceSupportKHR(
        impl_->physicalDevice, impl_->graphicsQueueFamily, surface, &surfaceSupported);
    if (surfaceSupported != VK_TRUE) {
        vkDestroySurfaceKHR(impl_->instance, surface, nullptr);
        SDL_DestroyWindow(sdlWin);
        throw std::runtime_error(
            "GraphicsHub::createPresentWindow: graphics queue family does not support surface");
    }

    Impl::PresentWindowSlot slot{};
    slot.alive = true;
    slot.sdlWindow = sdlWin;
    slot.sdlWindowId = SDL_GetWindowID(sdlWin);
    slot.surface = surface;
    slot.presentMode = config.presentMode;
    try {
        impl_->createSwapchainResources(slot);
    } catch (...) {
        impl_->destroySwapchainResources(slot);
        vkDestroySurfaceKHR(impl_->instance, surface, nullptr);
        SDL_DestroyWindow(sdlWin);
        throw;
    }

    std::uint32_t assignedId = 0;
    for (std::size_t i = 0; i < impl_->presentWindows.size(); ++i) {
        if (!impl_->presentWindows[i].alive) {
            impl_->presentWindows[i] = std::move(slot);
            assignedId = static_cast<std::uint32_t>(i + 1U);
            break;
        }
    }
    if (assignedId == 0) {
        impl_->presentWindows.push_back(std::move(slot));
        assignedId = static_cast<std::uint32_t>(impl_->presentWindows.size());
    }
    return PresentWindowHandle{assignedId};
}

void GraphicsHub::destroyPresentWindow(PresentWindowHandle window) {
    if (impl_ == nullptr || window.windowId == 0 || window.windowId > impl_->presentWindows.size()) {
        return;
    }
    auto& ws = impl_->presentWindows[window.windowId - 1];
    if (!ws.alive) {
        return;
    }
    if (!impl_->pendingTasks.empty()) {
        submitAndReclaim();
    }
    impl_->drainGpuWorker();
    if (impl_->device != VK_NULL_HANDLE) {
        vkDeviceWaitIdle(impl_->device);
    }
    impl_->destroySwapchainResources(ws);
    if (ws.surface != VK_NULL_HANDLE && impl_->instance != VK_NULL_HANDLE) {
        vkDestroySurfaceKHR(impl_->instance, ws.surface, nullptr);
        ws.surface = VK_NULL_HANDLE;
    }
    if (ws.sdlWindow != nullptr) {
        SDL_DestroyWindow(ws.sdlWindow);
        ws.sdlWindow = nullptr;
    }
    ws = Impl::PresentWindowSlot{};
}

bool GraphicsHub::presentWindowAlive(PresentWindowHandle window) const noexcept {
    if (impl_ == nullptr || window.windowId == 0 || window.windowId > impl_->presentWindows.size()) {
        return false;
    }
    const auto& ws = impl_->presentWindows[window.windowId - 1];
    return ws.alive && !ws.closedByUser;
}

std::vector<WindowEvent> GraphicsHub::pollWindowEvents() {
    std::vector<WindowEvent> out;
    if (impl_ == nullptr || !impl_->sdlInitialized) {
        return out;
    }
    auto findBySdlId = [&](SDL_WindowID sdlId) -> std::uint32_t {
        for (std::size_t i = 0; i < impl_->presentWindows.size(); ++i) {
            if (impl_->presentWindows[i].alive && impl_->presentWindows[i].sdlWindowId == sdlId) {
                return static_cast<std::uint32_t>(i + 1U);
            }
        }
        return 0;
    };

    if (impl_->imguiInitialized) {
        impl_->drainGpuWorker();
    }
    SDL_Event ev{};
    while (SDL_PollEvent(&ev)) {
        if (impl_->imguiInitialized) {
            ImGui_ImplSDL3_ProcessEvent(&ev);
        }
        if (ev.type == SDL_EVENT_QUIT) {
            std::vector<std::uint32_t> toDestroy;
            for (std::size_t i = 0; i < impl_->presentWindows.size(); ++i) {
                auto& ws = impl_->presentWindows[i];
                if (ws.alive && !ws.closedByUser) {
                    ws.closedByUser = true;
                    const std::uint32_t wid = static_cast<std::uint32_t>(i + 1U);
                    WindowEvent we{};
                    we.window = PresentWindowHandle{wid};
                    we.closed = true;
                    out.push_back(we);
                    toDestroy.push_back(wid);
                }
            }
            for (const std::uint32_t wid : toDestroy) {
                destroyPresentWindow(PresentWindowHandle{wid});
            }
        } else if (ev.type == SDL_EVENT_WINDOW_CLOSE_REQUESTED) {
            const std::uint32_t wid = findBySdlId(ev.window.windowID);
            if (wid != 0) {
                auto& ws = impl_->presentWindows[wid - 1];
                ws.closedByUser = true;
                WindowEvent we{};
                we.window = PresentWindowHandle{wid};
                we.closed = true;
                out.push_back(we);
                destroyPresentWindow(PresentWindowHandle{wid});
            }
        } else if (ev.type == SDL_EVENT_WINDOW_RESIZED ||
                   ev.type == SDL_EVENT_WINDOW_PIXEL_SIZE_CHANGED) {
            const std::uint32_t wid = findBySdlId(ev.window.windowID);
            if (wid != 0) {
                auto& ws = impl_->presentWindows[wid - 1];
                ws.needsRecreate = true;
                int pixW = 0;
                int pixH = 0;
                if (ws.sdlWindow != nullptr) {
                    SDL_GetWindowSizeInPixels(ws.sdlWindow, &pixW, &pixH);
                }
                WindowEvent we{};
                we.window = PresentWindowHandle{wid};
                we.resized = true;
                we.width = static_cast<std::uint32_t>(std::max(0, pixW));
                we.height = static_cast<std::uint32_t>(std::max(0, pixH));
                out.push_back(we);
            }
        }
    }
    return out;
}

void GraphicsHub::presentImage(PresentWindowHandle window, GpuImageHandle image) {
    if (!windowPresentationActive()) {
        throw std::runtime_error("GraphicsHub::presentImage: window presentation inactive");
    }
    static_cast<void>(impl_->getPresentWindowSlot(window));
    static_cast<void>(impl_->getImageSlot(image));

    const std::uint64_t signalVal = impl_->nextTimelineVal.fetch_add(1, std::memory_order_relaxed) + 1;
    Impl::PendingTask task{};
    task.kind = Impl::PendingTask::Kind::PresentWindow;
    task.target = image;
    task.presentWindow = window;
    task.assignedTimeline = signalVal;
    impl_->pendingTasks.push_back(std::move(task));
}

GpuImageHandle GraphicsHub::drawImGui(PresentWindowHandle window,
                                      std::uint32_t width,
                                      std::uint32_t height,
                                      std::function<void()> uiCallback,
                                      std::uint8_t msaaSamples) {
    if (!windowPresentationActive()) {
        throw std::runtime_error("GraphicsHub::drawImGui: window presentation inactive");
    }
    if (width == 0 || height == 0) {
        throw std::invalid_argument("GraphicsHub::drawImGui: width and height must be positive");
    }
    static_cast<void>(impl_->getPresentWindowSlot(window));
    const GpuImageHandle target = impl_->acquirePooledImage(width, height, 1);

    const std::uint64_t signalVal = impl_->nextTimelineVal.fetch_add(1, std::memory_order_relaxed) + 1;
    Impl::PendingTask task{};
    task.kind = Impl::PendingTask::Kind::DrawImGui;
    task.msaaSamples = impl_->resolveMsaaSamples(msaaSamples);
    task.target = target;
    task.presentWindow = window;
    task.imGuiCallback = std::move(uiCallback);
    task.assignedTimeline = signalVal;
    impl_->pendingTasks.push_back(std::move(task));
    return target;
}

std::uint8_t GraphicsHub::defaultMsaaSamples() const noexcept {
    if (impl_ == nullptr) return 1U;
    return impl_->defaultMsaaSamples.load(std::memory_order_relaxed);
}

void GraphicsHub::setDefaultMsaaSamples(std::uint8_t samples) noexcept {
    if (impl_ == nullptr) return;
    const std::uint8_t clamped = impl_->clampMsaaSamples(samples == 0U ? 8U : samples);
    impl_->defaultMsaaSamples.store(clamped, std::memory_order_relaxed);
}

std::uint8_t GraphicsHub::maxSupportedMsaaSamples() const noexcept {
    if (impl_ == nullptr) return 1U;
    return impl_->maxSupportedMsaaSamples;
}

VramStats GraphicsHub::vramStats() const {
    if (impl_ == nullptr) {
        return {};
    }
    VramStats stats{};
    {
        std::lock_guard<std::mutex> lock(impl_->poolMutex);
        for (const auto& img : impl_->images) {
            if (img.alive) {
                if (img.inPool) {
                    ++stats.pooledImages;
                } else {
                    ++stats.activeImages;
                }
            }
        }
        for (const auto& buf : impl_->buffers) {
            if (buf.alive) {
                if (buf.inPool) {
                    ++stats.pooledBuffers;
                } else {
                    ++stats.activeBuffers;
                }
            }
        }
    }
    std::uint64_t blockBytes = 0;
    std::uint64_t allocBytes = 0;
    std::uint64_t allocCount = 0;
    detail::vma::calculateStatistics(impl_->allocator, &blockBytes, &allocBytes, &allocCount);
    stats.allocationCount = allocCount;
    stats.allocationBytes = allocBytes;
    stats.validationErrors = impl_->validationErrorCount.load(std::memory_order_relaxed);
    return stats;
}

// Automatic epoch GC handles all image lifetimes internally without user intervention.


GpuImageHandle GraphicsHub::cmdDraw(const DrawRequest& request) {
    if (request.items.empty() && request.objects.empty() && request.imguiCallback) {
        return drawImGui(request.imguiWindow, request.width, request.height, request.imguiCallback, request.msaaSamples);
    }
    const GpuImageHandle sceneImg = draw(request);
    if (request.imguiCallback) {
        const GpuImageHandle uiOverlay = drawImGui(request.imguiWindow, request.width, request.height, request.imguiCallback, request.msaaSamples);
        return blendImages(sceneImg, {{.image = uiOverlay}});
    }
    return sceneImg;
}

void GraphicsHub::cmdPresentImage(PresentWindowHandle window, GpuImageHandle image) {
    AudioFrameHook hookCopy;
    if (impl_ != nullptr) {
        std::lock_guard<std::mutex> lock(impl_->audioBridgeMutex);
        hookCopy = impl_->audioFrameHook;
    }
    if (hookCopy) {
        hookCopy(0, 0, 0, window);
    }
    presentImage(window, image);
}

void GraphicsHub::setAudioFrameHook(AudioFrameHook hook) {
    if (impl_ == nullptr) {
        return;
    }
    std::lock_guard<std::mutex> lock(impl_->audioBridgeMutex);
    impl_->audioFrameHook = std::move(hook);
}

void GraphicsHub::submitVideoEncoderAudioSamples(std::uint32_t videoSessionId,
                                                 const float* interleavedSamples,
                                                 std::size_t frameCount,
                                                 std::uint32_t sampleRate,
                                                 std::uint32_t channels) {
    if (impl_ == nullptr || !impl_->ffmpegCtx || videoSessionId == 0) {
        return;
    }
    impl_->ffmpegCtx->submitAudioSamples(videoSessionId, interleavedSamples, frameCount, sampleRate, channels);
}

void GraphicsHub::pushSdlAudioSamples(const float* interleavedSamples,
                                      std::size_t frameCount,
                                      std::uint32_t sampleRate,
                                      std::uint32_t channels) {
    if (impl_ == nullptr || interleavedSamples == nullptr || frameCount == 0 || sampleRate == 0 || channels == 0) {
        return;
    }
    std::lock_guard<std::mutex> lock(impl_->audioBridgeMutex);
    if (!impl_->sdlAudioSubsysInitialized) {
        if (!SDL_InitSubSystem(SDL_INIT_AUDIO)) {
            return;
        }
        impl_->sdlAudioSubsysInitialized = true;
    }
    if (impl_->sdlAudioStream == nullptr ||
        impl_->sdlAudioSampleRate != sampleRate ||
        impl_->sdlAudioChannels != channels) {
        if (impl_->sdlAudioStream != nullptr) {
            SDL_DestroyAudioStream(impl_->sdlAudioStream);
            impl_->sdlAudioStream = nullptr;
        }
        SDL_AudioSpec spec{};
        spec.format = SDL_AUDIO_F32;
        spec.channels = static_cast<int>(channels);
        spec.freq = static_cast<int>(sampleRate);
        impl_->sdlAudioStream = SDL_OpenAudioDeviceStream(
            SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK, &spec, nullptr, nullptr);
        if (impl_->sdlAudioStream == nullptr) {
            return;
        }
        SDL_ResumeAudioStreamDevice(impl_->sdlAudioStream);
        impl_->sdlAudioSampleRate = sampleRate;
        impl_->sdlAudioChannels = channels;
    }
    const std::size_t byteCount = frameCount * static_cast<std::size_t>(channels) * sizeof(float);
    SDL_PutAudioStreamData(impl_->sdlAudioStream, interleavedSamples, static_cast<int>(byteCount));
}

GpuImageHandle GraphicsHub::draw(const DrawRequest& request) {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::draw: null hub");
    }

    auto buildVpFromCamera = [&](const Camera3DConfig& cam) -> Mat4dColMajor {
        double fx = cam.targetPositionMeters.x - cam.eyePositionMeters.x;
        double fy = cam.targetPositionMeters.y - cam.eyePositionMeters.y;
        double fz = cam.targetPositionMeters.z - cam.eyePositionMeters.z;
        const double fLen = std::sqrt(fx * fx + fy * fy + fz * fz);
        if (fLen < 1e-12) {
            fx = 0.0; fy = 0.0; fz = -1.0;
        } else {
            fx /= fLen; fy /= fLen; fz /= fLen;
        }
        double rx = fy * cam.upDirection.z - fz * cam.upDirection.y;
        double ry = fz * cam.upDirection.x - fx * cam.upDirection.z;
        double rz = fx * cam.upDirection.y - fy * cam.upDirection.x;
        const double rLen = std::sqrt(rx * rx + ry * ry + rz * rz);
        if (rLen < 1e-12) {
            rx = 1.0; ry = 0.0; rz = 0.0;
        } else {
            rx /= rLen; ry /= rLen; rz /= rLen;
        }
        const double ux = ry * fz - rz * fy;
        const double uy = rz * fx - rx * fz;
        const double uz = rx * fy - ry * fx;

        Mat4dColMajor view{.cols = {
            rx,  ux,  -fx, 0.0,
            ry,  uy,  -fy, 0.0,
            rz,  uz,  -fz, 0.0,
            -(rx * cam.eyePositionMeters.x + ry * cam.eyePositionMeters.y + rz * cam.eyePositionMeters.z),
            -(ux * cam.eyePositionMeters.x + uy * cam.eyePositionMeters.y + uz * cam.eyePositionMeters.z),
            (fx * cam.eyePositionMeters.x + fy * cam.eyePositionMeters.y + fz * cam.eyePositionMeters.z),
            1.0
        }};

        const double aspect = static_cast<double>(std::max(1U, request.width)) /
                              static_cast<double>(std::max(1U, request.height));
        const double f = 1.0 / std::tan((cam.verticalFovDegrees * 0.5) * (3.14159265358979323846 / 180.0));
        const double n = std::max(1e-4, static_cast<double>(cam.nearClipPlaneMeters));
        const double farP = std::max(n + 1.0, static_cast<double>(cam.farClipPlaneMeters));
        Mat4dColMajor proj{.cols = {
            f / aspect, 0.0, 0.0,                  0.0,
            0.0,        -f,  0.0,                  0.0,
            0.0,        0.0, farP / (n - farP),   -1.0,
            0.0,        0.0, (n * farP) / (n - farP), 0.0
        }};

        Mat4dColMajor vp{};
        for (int col = 0; col < 4; ++col) {
            for (int row = 0; row < 4; ++row) {
                double s = 0.0;
                for (int k = 0; k < 4; ++k) {
                    s += proj.cols[static_cast<std::size_t>(k * 4 + row)] *
                         view.cols[static_cast<std::size_t>(col * 4 + k)];
                }
                vp.cols[static_cast<std::size_t>(col * 4 + row)] = s;
            }
        }
        return vp;
    };

    if (request.items.empty() && request.objects.empty()) {
        throw std::invalid_argument("GraphicsHub::draw: items and objects must not both be empty");
    }

    static const stucanvas::art::ArtStore kEmptyArt{};
    const auto& art = request.art ? *request.art : kEmptyArt;

    enum class TargetEngine : std::uint8_t { Unset, SvgX, Vortex, Vector };
    TargetEngine chosenEngine = TargetEngine::Unset;
    auto bindEngine = [&](TargetEngine eng) {
        if (chosenEngine == TargetEngine::Unset) {
            chosenEngine = eng;
        } else if (chosenEngine != eng) {
            throw std::invalid_argument(
                "GraphicsHub::draw: all items in a single draw() call must target the same render engine");
        }
    };

    std::vector<GeometryRenderItem> pbrItems;
    std::vector<VectorSceneItem> vectorItems;
    std::vector<std::size_t> svgxIndices;

    // Unpack stateless Resource-Art-Binding RenderObjects into unified DrawItems
    auto rowMajorToColMajor = [](const stucanvas::modeling::Mat4d& matRowMajor) -> Mat4dColMajor {
        Mat4dColMajor matColMajor = Mat4dColMajor::identity();
        for (std::size_t row = 0; row < 4U; ++row) {
            for (std::size_t col = 0; col < 4U; ++col) {
                matColMajor.cols[col * 4U + row] = matRowMajor.rows[row * 4U + col];
            }
        }
        return matColMajor;
    };

    for (const auto& obj : request.objects) {
        if (obj.empty()) {
            throw std::invalid_argument("GraphicsHub::draw: RenderObject resource must not be empty");
        }
        const Mat4dColMajor modelMat = rowMajorToColMajor(obj.modelMatrix());
        const auto& b = obj.binding();
        const std::uint32_t boundArtId = (b.customShaderArtId != 0U)
            ? b.customShaderArtId
            : ((b.vectorArtId != 0U) ? b.vectorArtId : b.materialId);

        std::visit([&](const auto& res) {
            using R = std::decay_t<decltype(res)>;
            if constexpr (std::is_same_v<R, std::monostate>) {
                return;
            } else if constexpr (std::is_same_v<R, stucanvas::modeling::Vector>) {
                bindEngine(TargetEngine::Vector);
                stucanvas::modeling::Vector v = res;
                if (obj.art().has_value() && std::holds_alternative<stucanvas::art::VectorArtNode>(*obj.art())) {
                    v = std::move(v).withVectorArt(std::get<stucanvas::art::VectorArtNode>(*obj.art()));
                }
                vectorItems.push_back(VectorSceneItem{
                    .geometry = std::move(v),
                    .modelMatrixColMajor = modelMat,
                    .overrideVectorArtId = obj.art().has_value() ? 0U : boundArtId,
                });
            } else {
                RenderPayloadFormat fmt = RenderPayloadFormat::Mesh3d;
                if constexpr (std::is_same_v<R, stucanvas::modeling::Volume3d>) fmt = RenderPayloadFormat::Volume3d;
                else if constexpr (std::is_same_v<R, stucanvas::modeling::Brep3d>) fmt = RenderPayloadFormat::Brep3d;
                else if constexpr (std::is_same_v<R, stucanvas::modeling::PointCloud3d>) fmt = RenderPayloadFormat::PointCloud3d;
                else if constexpr (std::is_same_v<R, stucanvas::modeling::Polyline3d>) fmt = RenderPayloadFormat::Polyline3d;

                if (obj.art().has_value()) {
                    std::visit([&](const auto& artNode) {
                        using A = std::decay_t<decltype(artNode)>;
                        if constexpr (std::is_same_v<A, stucanvas::art::VectorArtNode>) {
                            bindEngine(TargetEngine::Vector);
                            R copy = res;
                            copy = std::move(copy).withVectorArt(artNode);
                            vectorItems.push_back(VectorSceneItem{
                                .geometry = std::move(copy),
                                .modelMatrixColMajor = modelMat,
                            });
                        } else if constexpr (std::is_same_v<A, stucanvas::art::OpenPbrMaterialNode>) {
                            if constexpr (std::is_same_v<R, stucanvas::modeling::Mesh3d> ||
                                          std::is_same_v<R, stucanvas::modeling::Brep3d>) {
                                bindEngine(TargetEngine::Vortex);
                                R copy = res;
                                copy = std::move(copy).withOpenPbr(artNode);
                                pbrItems.push_back(GeometryRenderItem{
                                    .geometry = std::move(copy),
                                    .modelMatrixColMajor = modelMat,
                                    .formatHint = fmt,
                                });
                            } else {
                                throw std::invalid_argument("GraphicsHub::draw: OpenPbrMaterialNode requires Mesh3d or Brep3d");
                            }
                        } else if constexpr (std::is_same_v<A, stucanvas::art::AnimeMaterialNode>) {
                            if constexpr (std::is_same_v<R, stucanvas::modeling::Mesh3d> ||
                                          std::is_same_v<R, stucanvas::modeling::Brep3d>) {
                                bindEngine(TargetEngine::Vortex);
                                R copy = res;
                                copy = std::move(copy).withAnimeMaterial(artNode);
                                pbrItems.push_back(GeometryRenderItem{
                                    .geometry = std::move(copy),
                                    .modelMatrixColMajor = modelMat,
                                    .formatHint = fmt,
                                });
                            } else {
                                throw std::invalid_argument("GraphicsHub::draw: AnimeMaterialNode requires Mesh3d or Brep3d");
                            }
                        } else if constexpr (std::is_same_v<A, stucanvas::art::VolumeMaterialNode>) {
                            if constexpr (std::is_same_v<R, stucanvas::modeling::Volume3d>) {
                                bindEngine(TargetEngine::Vortex);
                                R copy = res;
                                copy = std::move(copy).withVolumeMaterial(artNode);
                                pbrItems.push_back(GeometryRenderItem{
                                    .geometry = std::move(copy),
                                    .modelMatrixColMajor = modelMat,
                                    .formatHint = fmt,
                                });
                            } else {
                                throw std::invalid_argument("GraphicsHub::draw: VolumeMaterialNode requires Volume3d");
                            }
                        } else {
                            throw std::invalid_argument("GraphicsHub::draw: CustomShaderArtNode must be registered in ArtStore and bound by ID");
                        }
                    }, *obj.art());
                    return;
                }

                if (boundArtId == 0U) {
                    throw std::invalid_argument("GraphicsHub::draw: RenderObject has neither inline art nor ArtStore binding");
                }
                const auto artOpt = art.findArt(boundArtId);
                if (!artOpt.has_value()) {
                    throw std::invalid_argument("GraphicsHub::draw: RenderObject ArtId not found in ArtStore");
                }
                std::visit([&](const auto& artVal) {
                    using A = std::decay_t<decltype(artVal)>;
                    if constexpr (std::is_same_v<A, stucanvas::art::VectorArtNode> ||
                                  std::is_same_v<A, stucanvas::art::CustomShaderArtNode>) {
                        bindEngine(TargetEngine::Vector);
                        vectorItems.push_back(VectorSceneItem{
                            .geometry = res,
                            .modelMatrixColMajor = modelMat,
                            .overrideVectorArtId = boundArtId,
                        });
                    } else {
                        bindEngine(TargetEngine::Vortex);
                        pbrItems.push_back(GeometryRenderItem{
                            .geometry = res,
                            .modelMatrixColMajor = modelMat,
                            .overrideMaterialId = boundArtId,
                            .formatHint = fmt,
                        });
                    }
                }, *artOpt);
            }
        }, obj.resource());
    }

    for (std::size_t idx = 0; idx < request.items.size(); ++idx) {
        const auto& item = request.items[idx];
        std::visit([&](const auto& g) {
            using T = std::decay_t<decltype(g)>;
            if constexpr (std::is_same_v<T, std::monostate>) {
                throw std::invalid_argument("GraphicsHub::draw: DrawItem geometry must not be empty");
            } else if constexpr (std::is_same_v<T, stucanvas::modeling::SvgX2d>) {
                bindEngine(TargetEngine::SvgX);
                svgxIndices.push_back(idx);
            } else if constexpr (std::is_same_v<T, stucanvas::modeling::Vector>) {
                bindEngine(TargetEngine::Vector);
                vectorItems.push_back(VectorSceneItem{
                    .geometry = g,
                    .modelMatrixColMajor = item.modelMatrixColMajor,
                    .overrideVectorArtId = item.overrideMaterialId,
                });
            } else {
                const stucanvas::modeling::ArtBinding& binding = g.art();
                RenderPayloadFormat fmt = item.formatHint;
                if (fmt == RenderPayloadFormat::Auto) {
                    if constexpr (std::is_same_v<T, stucanvas::modeling::Volume3d>) fmt = RenderPayloadFormat::Volume3d;
                    else if constexpr (std::is_same_v<T, stucanvas::modeling::Brep3d>) fmt = RenderPayloadFormat::Brep3d;
                    else if constexpr (std::is_same_v<T, stucanvas::modeling::PointCloud3d>) fmt = RenderPayloadFormat::PointCloud3d;
                    else if constexpr (std::is_same_v<T, stucanvas::modeling::Polyline3d>) fmt = RenderPayloadFormat::Polyline3d;
                    else fmt = RenderPayloadFormat::Mesh3d;
                }
                if (item.overrideMaterialId == 0U && binding.inlineVectorArt.has_value()) {
                    bindEngine(TargetEngine::Vector);
                    vectorItems.push_back(VectorSceneItem{
                        .geometry = g,
                        .modelMatrixColMajor = item.modelMatrixColMajor,
                    });
                    return;
                }
                if (item.overrideMaterialId == 0U &&
                    (binding.inlineOpenPbr.has_value() || binding.inlineAnime.has_value() || binding.inlineVolume.has_value())) {
                    bindEngine(TargetEngine::Vortex);
                    pbrItems.push_back(GeometryRenderItem{
                        .geometry = g,
                        .modelMatrixColMajor = item.modelMatrixColMajor,
                        .overrideMaterialId = 0U,
                        .formatHint = fmt,
                        .castShadows = item.castShadows,
                        .receiveShadows = item.receiveShadows,
                        .customUvs = item.customUvs,
                        .customVertexColors = item.customVertexColors,
                        .customAttributes = item.customAttributes,
                        .objectColor = item.objectColor,
                        .objectPassId = item.objectPassId,
                        .objectRandomId = item.objectRandomId,
                    });
                    return;
                }
                const std::uint32_t artId = (item.overrideMaterialId != 0U)
                    ? item.overrideMaterialId
                    : ((binding.customShaderArtId != 0U)
                        ? binding.customShaderArtId
                        : ((binding.vectorArtId != 0U) ? binding.vectorArtId : binding.materialId));
                if (artId == 0U) {
                    throw std::invalid_argument(
                        "GraphicsHub::draw: geometry has no Art mounted; call .withMaterial()/.withOpenPbr()/.withVectorArt()/.withCustomShader()");
                }
                const auto artOpt = art.findArt(artId);
                if (!artOpt.has_value()) {
                    throw std::invalid_argument("GraphicsHub::draw: mounted ArtId not found in ArtStore");
                }
                std::visit([&](const auto& artVal) {
                    using A = std::decay_t<decltype(artVal)>;
                    if constexpr (std::is_same_v<A, stucanvas::art::VectorArtNode> ||
                                  std::is_same_v<A, stucanvas::art::CustomShaderArtNode>) {
                        bindEngine(TargetEngine::Vector);
                        vectorItems.push_back(VectorSceneItem{
                            .geometry = g,
                            .modelMatrixColMajor = item.modelMatrixColMajor,
                            .overrideVectorArtId = artId,
                        });
                    } else if constexpr (std::is_same_v<A, stucanvas::art::OpenPbrMaterialNode> ||
                                         std::is_same_v<A, stucanvas::art::AnimeMaterialNode> ||
                                         std::is_same_v<A, stucanvas::art::VolumeMaterialNode>) {
                        bindEngine(TargetEngine::Vortex);
                        pbrItems.push_back(GeometryRenderItem{
                            .geometry = g,
                            .modelMatrixColMajor = item.modelMatrixColMajor,
                            .overrideMaterialId = artId,
                            .formatHint = fmt,
                            .castShadows = item.castShadows,
                            .receiveShadows = item.receiveShadows,
                            .customUvs = item.customUvs,
                            .customVertexColors = item.customVertexColors,
                            .customAttributes = item.customAttributes,
                            .objectColor = item.objectColor,
                            .objectPassId = item.objectPassId,
                            .objectRandomId = item.objectRandomId,
                        });
                    }
                }, *artOpt);
            }
        }, item.geometry);
    }

    if (chosenEngine == TargetEngine::SvgX) {
        std::vector<GpuImageHandle> layers;
        layers.reserve(svgxIndices.size());
        for (const std::size_t idx : svgxIndices) {
            const auto& item = request.items[idx];
            const std::uint8_t reqMsaa = (item.msaaSamples != 0U) ? item.msaaSamples : request.msaaSamples;
            const GpuImageHandle target = impl_->acquirePooledImage(request.width, request.height, 1);
            Impl::PendingTask task{};
            task.kind = Impl::PendingTask::Kind::RenderSvgX;
            task.msaaSamples = impl_->resolveMsaaSamples(reqMsaa);
            task.target = target;
            task.svgDoc = std::make_shared<const stucanvas::svgx::SvgXDocument>(
                std::get<stucanvas::modeling::SvgX2d>(item.geometry).document());
            if (item.perspectiveMatrixColMajor.cols != Mat4dColMajor::identity().cols) {
                task.svgPerspective = item.perspectiveMatrixColMajor;
                task.hasSvgPerspective = true;
            }
            task.assignedTimeline = ++impl_->nextTimelineVal;
            impl_->pendingTasks.push_back(std::move(task));
            layers.push_back(target);
        }
        if (layers.size() == 1U) {
            return layers.front();
        }
        std::vector<BlendLayer> overlays;
        overlays.reserve(layers.size() - 1U);
        for (std::size_t i = 1U; i < layers.size(); ++i) {
            BlendLayer layer{};
            layer.image = layers[i];
            overlays.push_back(layer);
        }
        return blendImages(layers.front(), overlays, request.width, request.height);
    }

    if (chosenEngine == TargetEngine::Vector) {
        VectorSceneConfig vecCfg{};
        if (request.useExplicitViewProjection) {
            vecCfg.viewProjectionMatrixColMajor = request.viewProjectionMatrixColMajor;
        } else {
            vecCfg.viewProjectionMatrixColMajor = buildVpFromCamera(request.camera);
        }
        vecCfg.cameraPosition = request.camera.eyePositionMeters;
        vecCfg.lightDirection = request.lightDirection;
        vecCfg.ambientColorLinearRgb = request.ambientColorLinearRgb;
        vecCfg.ambientIntensityScale = request.ambientIntensityScale;
        vecCfg.lights = request.vectorLights;
        vecCfg.clearColor = request.clearColor;
        vecCfg.msaaSamples = request.msaaSamples;
        vecCfg.items = std::move(vectorItems);
        return drawVector(request.width, request.height, request.art, vecCfg);
    }

    ArtScene3DConfig pbrCfg{};
    pbrCfg.backend = Scene3DBackend::Vortex;
    pbrCfg.camera = request.camera;
    pbrCfg.clearColor = request.clearColor;
    pbrCfg.sceneSettings = request.sceneSettings;
    pbrCfg.rayTraceSamplesPerPixelOverride = request.rayTraceSamplesPerPixelOverride;
    pbrCfg.rayTraceMaxTotalBouncesOverride = request.rayTraceMaxTotalBouncesOverride;
    pbrCfg.rayTraceDenoiseEnabledOverride = request.rayTraceDenoiseEnabledOverride;
    pbrCfg.items = std::move(pbrItems);
    return renderGeometryScene3D(request.width, request.height, request.art, pbrCfg);
}

GpuImageHandle GraphicsHub::renderSvgX(std::uint32_t width,
                                         std::uint32_t height,
                                         const stucanvas::svgx::SvgXDocument& doc,
                                         std::uint8_t msaaSamples,
                                         const Mat4dColMajor& perspectiveMatrixColMajor) {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::renderSvgX: null hub");
    }
    const GpuImageHandle target = impl_->acquirePooledImage(width, height, 1);

    Impl::PendingTask task{};
    task.kind = Impl::PendingTask::Kind::RenderSvgX;
    task.msaaSamples = impl_->resolveMsaaSamples(msaaSamples);
    task.target = target;
    task.svgDoc = std::make_shared<const stucanvas::svgx::SvgXDocument>(doc);
    if (perspectiveMatrixColMajor.cols != Mat4dColMajor::identity().cols) {
        task.svgPerspective = perspectiveMatrixColMajor;
        task.hasSvgPerspective = true;
    }
    task.assignedTimeline = ++impl_->nextTimelineVal;
    impl_->pendingTasks.push_back(std::move(task));
    return target;
}

GpuImageHandle GraphicsHub::drawSvgX(std::uint32_t width,
                                       std::uint32_t height,
                                       const stucanvas::svgx::SvgXDocument& doc,
                                       const Mat4dColMajor& perspectiveMatrixColMajor,
                                       std::uint8_t msaaSamples) {
    return renderSvgX(width, height, doc, msaaSamples, perspectiveMatrixColMajor);
}

GpuImageHandle GraphicsHub::renderScene3D(std::uint32_t /*width*/,
                                            std::uint32_t /*height*/,
                                            const Scene3DConfig& /*scene*/) {
    throw std::runtime_error("GraphicsHub::renderScene3D: Filament backend has been removed; use Vortex via cmdDraw/drawScene3D");
}

GpuImageHandle GraphicsHub::drawScene3D(
    std::uint32_t width,
    std::uint32_t height,
    const stucanvas::art::ArtStore* art,
    const ArtScene3DConfig& config) {
    return renderGeometryScene3D(width, height, art, config);
}

GpuImageHandle GraphicsHub::renderGeometryScene3D(
    std::uint32_t width,
    std::uint32_t height,
    const stucanvas::art::ArtStore* art,
    const ArtScene3DConfig& config) {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::renderGeometryScene3D: null hub");
    }
    return impl_->dispatchVortexScene3D(width, height, art, config);
}


std::size_t GraphicsHub::pendingTaskCount() const noexcept {
    return impl_ == nullptr ? 0 : impl_->pendingTasks.size();
}

std::uint64_t GraphicsHub::currentTimelineValue() const noexcept {
    if (impl_ == nullptr || impl_->timelineSemaphore == VK_NULL_HANDLE) {
        return 0;
    }
    std::uint64_t val = 0;
    vkGetSemaphoreCounterValue(impl_->device, impl_->timelineSemaphore, &val);
    return val;
}

void GraphicsHub::waitTimeline(std::uint64_t value) {
    if (impl_ == nullptr || value == 0 || impl_->timelineSemaphore == VK_NULL_HANDLE) {
        return;
    }
    VkSemaphoreWaitInfo waitInfo{};
    waitInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_WAIT_INFO;
    waitInfo.semaphoreCount = 1;
    waitInfo.pSemaphores = &impl_->timelineSemaphore;
    waitInfo.pValues = &value;
    if (vkWaitSemaphores(impl_->device, &waitInfo, UINT64_MAX) != VK_SUCCESS) {
        throw std::runtime_error("GraphicsHub::waitTimeline: vkWaitSemaphores failed");
    }
}

GpuImageHandle GraphicsHub::reduceCompositeDag(const std::vector<CompositeNode>& nodes,
                                               std::uint32_t rootNodeId) {
    if (impl_ == nullptr || nodes.empty()) {
        throw std::runtime_error("GraphicsHub::reduceCompositeDag: empty DAG or null hub");
    }

    std::unordered_map<std::uint32_t, const CompositeNode*> nodeMap;
    std::unordered_map<std::uint32_t, std::size_t> remainingUses;
    nodeMap.reserve(nodes.size());
    remainingUses.reserve(nodes.size());
    for (const auto& n : nodes) {
        nodeMap[n.nodeId] = &n;
        if (n.backgroundNodeId != 0) {
            ++remainingUses[n.backgroundNodeId];
        }
        for (std::uint32_t lid : n.layerNodeIds) {
            ++remainingUses[lid];
        }
    }

    struct EvalResult {
        GpuImageHandle image{};
        std::uint64_t timeline{0};
        bool ownedIntermediate{false};
    };
    std::unordered_map<std::uint32_t, EvalResult> cache;
    std::unordered_set<std::uint32_t> visiting;

    auto releaseIfDead = [&](std::uint32_t childId) {
        auto cit = cache.find(childId);
        if (cit == cache.end() || !cit->second.ownedIntermediate) {
            return;
        }
        auto uit = remainingUses.find(childId);
        if (uit != remainingUses.end() && uit->second > 0) {
            --uit->second;
            if (uit->second == 0) {
                Impl::PendingTask retireTask{};
                retireTask.kind = Impl::PendingTask::Kind::RetireImage;
                retireTask.target = cit->second.image;
                impl_->pendingTasks.push_back(std::move(retireTask));
                cit->second.ownedIntermediate = false;
            }
        }
    };

    auto eval = [&](auto& self, std::uint32_t id) -> EvalResult {
        if (auto it = cache.find(id); it != cache.end()) {
            return it->second;
        }
        if (!visiting.insert(id).second) {
            throw std::runtime_error("GraphicsHub::reduceCompositeDag: cycle detected");
        }
        auto mapIt = nodeMap.find(id);
        if (mapIt == nodeMap.end()) {
            throw std::runtime_error("GraphicsHub::reduceCompositeDag: missing nodeId");
        }
        const CompositeNode* node = mapIt->second;

        EvalResult res{};
        if (node->kind == CompositeOpKind::LeafImage) {
            res.image = node->leafImage;
            res.timeline = 0;
            res.ownedIntermediate = false;
        } else if (node->kind == CompositeOpKind::DrawSvgX) {
            if (node->outputWidth == 0 || node->outputHeight == 0) {
                throw std::runtime_error("GraphicsHub::reduceCompositeDag: DrawSvgX requires non-zero outputWidth/outputHeight");
            }
            GpuImageHandle outHandle = renderSvgX(
                node->outputWidth, node->outputHeight, node->svgDoc, node->outputMsaaSamples);
            res.image = outHandle;
            res.timeline = 0;
            res.ownedIntermediate = (id != rootNodeId);
        } else if (node->kind == CompositeOpKind::DrawGeometry3D) {
            if (node->outputWidth == 0 || node->outputHeight == 0) {
                throw std::runtime_error("GraphicsHub::reduceCompositeDag: DrawGeometry3D requires non-zero size");
            }
            GpuImageHandle outHandle = renderGeometryScene3D(
                node->outputWidth, node->outputHeight, node->art, node->scene3dConfig);
            res.image = outHandle;
            res.timeline = 0;
            res.ownedIntermediate = (id != rootNodeId);
        } else if (node->kind == CompositeOpKind::VideoEncode) {
            if (node->backgroundNodeId == 0) {
                throw std::runtime_error("GraphicsHub::reduceCompositeDag: VideoEncode requires backgroundNodeId");
            }
            EvalResult srcRes = self(self, node->backgroundNodeId);
            encodeVideoFrame(node->videoEncoder, srcRes.image, node->videoPts);
            releaseIfDead(node->backgroundNodeId);
            res.image = srcRes.image;
            res.timeline = srcRes.timeline;
            res.ownedIntermediate = false;
        } else if (node->kind == CompositeOpKind::PresentWindow) {
            if (node->backgroundNodeId == 0) {
                throw std::runtime_error("GraphicsHub::reduceCompositeDag: PresentWindow requires backgroundNodeId");
            }
            EvalResult srcRes = self(self, node->backgroundNodeId);
            presentImage(node->presentWindow, srcRes.image);
            releaseIfDead(node->backgroundNodeId);
            res.image = srcRes.image;
            res.timeline = srcRes.timeline;
            res.ownedIntermediate = false;
        } else {
            GpuImageHandle bgHandle{};
            std::uint32_t outW = 0;
            std::uint32_t outH = 0;
            if (node->backgroundNodeId != 0) {
                EvalResult bgRes = self(self, node->backgroundNodeId);
                bgHandle = bgRes.image;
                auto& bgSlot = impl_->getImageSlot(bgHandle);
                outW = bgSlot.width;
                outH = bgSlot.height;
            }

            std::vector<BlendLayer> resolvedLayers;
            resolvedLayers.reserve(node->layerNodeIds.size());
            for (std::size_t i = 0; i < node->layerNodeIds.size(); ++i) {
                EvalResult layerRes = self(self, node->layerNodeIds[i]);
                BlendLayer desc = i < node->layerDescs.size() ? node->layerDescs[i] : BlendLayer{};
                desc.image = layerRes.image;
                desc.waitTimelineValue = std::max(desc.waitTimelineValue, layerRes.timeline);
                if (outW == 0 || outH == 0) {
                    auto& lSlot = impl_->getImageSlot(layerRes.image);
                    outW = lSlot.width;
                    outH = lSlot.height;
                }
                resolvedLayers.push_back(desc);
            }

            if (outW == 0 || outH == 0) {
                throw std::runtime_error("GraphicsHub::reduceCompositeDag: blend node has no valid inputs");
            }

            GpuImageHandle outHandle = blendImages(bgHandle, resolvedLayers, outW, outH, node->outputMsaaSamples);
            if (node->backgroundNodeId != 0) {
                releaseIfDead(node->backgroundNodeId);
            }
            for (std::uint32_t lid : node->layerNodeIds) {
                releaseIfDead(lid);
            }
            res.image = outHandle;
            res.timeline = impl_->nextTimelineVal.load(std::memory_order_relaxed);
            res.ownedIntermediate = (id != rootNodeId);
        }

        visiting.erase(id);
        cache[id] = res;
        return res;
    };

    const EvalResult rootRes = eval(eval, rootNodeId);
    const auto rootIt = nodeMap.find(rootNodeId);
    if (rootIt != nodeMap.end() &&
        (rootIt->second->kind == CompositeOpKind::VideoEncode ||
         rootIt->second->kind == CompositeOpKind::PresentWindow)) {
        return GpuImageHandle{};
    }
    return rootRes.image;
}


void GraphicsHub::submitAndReclaim() {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::submitAndReclaim: null hub");
    }
    if (std::this_thread::get_id() == impl_->gpuWorkerThread.get_id()) {
        throw std::logic_error("GraphicsHub::submitAndReclaim: cannot be called from inside gpuWorkerThread callback");
    }
    std::unique_lock lock(impl_->batchSyncMutex);
    impl_->batchSyncCv.wait(lock, [&] {
        return impl_->workerStopRequested.load(std::memory_order_acquire) || impl_->workerException ||
            impl_->batchQueue.size() < impl_->batchQueueCapacity;
    });
    if (impl_->workerException) {
        auto err = std::exchange(impl_->workerException, nullptr);
        std::rethrow_exception(err);
    }
    if (impl_->workerStopRequested.load(std::memory_order_acquire)) {
        throw std::runtime_error("GraphicsHub::submitAndReclaim: worker stopped");
    }
    auto& batch = impl_->batchQueue.emplace_back();
    batch.batchId = ++impl_->nextBatchId;
    batch.epoch = ++impl_->currentEpoch;
    batch.tasks = std::move(impl_->pendingTasks);
    impl_->pendingTasks.clear();
    lock.unlock();
    impl_->batchSyncCv.notify_all();
}

void GraphicsHub::waitIdle() {
    if (impl_ == nullptr) {
        return;
    }
    if (std::this_thread::get_id() == impl_->gpuWorkerThread.get_id()) {
        throw std::logic_error("GraphicsHub::waitIdle: cannot be called from inside gpuWorkerThread callback");
    }
    if (!impl_->pendingTasks.empty()) {
        submitAndReclaim();
    }
    impl_->drainGpuWorker();
    if (impl_->device != VK_NULL_HANDLE) {
        vkDeviceWaitIdle(impl_->device);
    }
    impl_->reclaimCompleted(false);
}

std::vector<std::uint8_t> GraphicsHub::readbackRgba(GpuImageHandle target) {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::readbackRgba: null hub");
    }
    if (!impl_->pendingTasks.empty()) {
        submitAndReclaim();
    }
    impl_->drainGpuWorker();
    auto& slot = impl_->getImageSlot(target);
    if (slot.lastSignalVal > 0) {
        waitTimeline(slot.lastSignalVal);
        impl_->reclaimCompleted(false);
    }
    auto surface = impl_->wrapImageSurface(slot);
    if (!surface) {
        throw std::runtime_error("GraphicsHub::readbackRgba: failed to wrap VkImage in SkSurface");
    }

    std::vector<std::uint8_t> pixels(static_cast<std::size_t>(slot.width) * slot.height * 4U, 0);
    const SkImageInfo info = SkImageInfo::Make(static_cast<int>(slot.width),
                                               static_cast<int>(slot.height),
                                               kRGBA_8888_SkColorType,
                                               kPremul_SkAlphaType);
    if (!surface->readPixels(info, pixels.data(), static_cast<std::size_t>(slot.width) * 4U, 0, 0)) {
        throw std::runtime_error("GraphicsHub::readbackRgba: SkSurface::readPixels failed");
    }
    impl_->syncImageLayoutFromSurface(slot, surface.get());
    return pixels;
}

std::vector<float> GraphicsHub::readbackRgba32f(GpuImageHandle target) {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::readbackRgba32f: null hub");
    }
    if (!impl_->pendingTasks.empty()) {
        submitAndReclaim();
    }
    impl_->drainGpuWorker();
    auto& slot = impl_->getImageSlot(target);
    if (slot.lastSignalVal > 0) {
        waitTimeline(slot.lastSignalVal);
        impl_->reclaimCompleted(false);
    }
    if (!slot.rawLinearRgba32f.empty()) {
        return slot.rawLinearRgba32f;
    }
    auto surface = impl_->wrapImageSurface(slot);
    if (!surface) {
        throw std::runtime_error("GraphicsHub::readbackRgba32f: failed to wrap VkImage in SkSurface");
    }

    std::vector<float> pixels(static_cast<std::size_t>(slot.width) * slot.height * 4U, 0.0f);
    const SkImageInfo info = SkImageInfo::Make(static_cast<int>(slot.width),
                                               static_cast<int>(slot.height),
                                               kRGBA_F32_SkColorType,
                                               kUnpremul_SkAlphaType);
    if (!surface->readPixels(info, pixels.data(), static_cast<std::size_t>(slot.width) * 4U * sizeof(float), 0, 0)) {
        throw std::runtime_error("GraphicsHub::readbackRgba32f: SkSurface::readPixels failed");
    }
    impl_->syncImageLayoutFromSurface(slot, surface.get());
    return pixels;
}

void GraphicsHub::exportPng(GpuImageHandle target, std::string_view filePath) {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::exportPng: null hub");
    }
    if (!impl_->pendingTasks.empty()) {
        submitAndReclaim();
    }
    impl_->drainGpuWorker();
    auto& slot = impl_->getImageSlot(target);
    if (slot.lastSignalVal > 0) {
        waitTimeline(slot.lastSignalVal);
        impl_->reclaimCompleted(false);
    }
    auto surface = impl_->wrapImageSurface(slot);
    if (!surface) {
        throw std::runtime_error("GraphicsHub::exportPng: failed to wrap VkImage in SkSurface");
    }

    std::vector<std::uint8_t> pixels(static_cast<std::size_t>(slot.width) * slot.height * 4U, 0);
    const SkImageInfo info = SkImageInfo::Make(static_cast<int>(slot.width),
                                               static_cast<int>(slot.height),
                                               kRGBA_8888_SkColorType,
                                               kUnpremul_SkAlphaType);
    if (!surface->readPixels(info, pixels.data(), static_cast<std::size_t>(slot.width) * 4U, 0, 0)) {
        throw std::runtime_error("GraphicsHub::exportPng: SkSurface::readPixels failed");
    }
    impl_->syncImageLayoutFromSurface(slot, surface.get());
    exportRgbaToPng(slot.width, slot.height, pixels.data(), filePath);
}

void GraphicsHub::exportRgbaToPng(std::uint32_t width,
                                  std::uint32_t height,
                                  const std::uint8_t* rgbaPixels,
                                  std::string_view filePath) {
    const std::string pathStr(filePath);
    if (!detail::stb::writePng(pathStr.c_str(), width, height, rgbaPixels)) {
        throw std::runtime_error("GraphicsHub::exportRgbaToPng: stbi_write_png failed");
    }
}


} // namespace stucanvas::graphics
