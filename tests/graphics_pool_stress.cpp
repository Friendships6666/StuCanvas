#include <array>
#include <atomic>
#include <cassert>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <thread>
#include <vector>

import stucanvas;

using namespace stucanvas::modeling;
using namespace stucanvas::art;
using namespace stucanvas::graphics;
using namespace stucanvas::shadow;
using namespace stucanvas::shadow::literals;

int main() {
    using Clock = std::chrono::steady_clock;

    // -------------------------------------------------------------------------
    // Stress 1: 300-frame pipelined burst (maxFramesInFlight=3, 8x MSAA Vector +
    //           8x MSAA Skia + masked BlendImages + future waitTimelineValue guard)
    //           with Vulkan Validation Layers ON and concurrent vramStats polling
    // -------------------------------------------------------------------------
    {
        GraphicsHub hub({.enableValidation = true, .maxFramesInFlight = 3U, .msaaSamples = 8U});
        const auto boxMesh = Mesh3d::box({.x = 1.2, .y = 0.8, .z = 1.0}, true).rotate({.x = 24.0, .y = 32.0});
        const auto boxArt = VectorArtNode{}.primary({0.25F, 0.78F, 0.98F, 1.0F}).shading(VectorShadingMode::Lit);
        const auto vecObj = Vector::fromMesh(boxMesh, boxArt).toRenderObject();

        const auto uiDoc = Box(Text("STRESS").fontSize(26_px).color("#F8FAFC"))
            .padding(14_px).radius(10_px).background("#1E293B")
            .toSvgX2d({.widthPx = 640.0, .heightPx = 360.0});
        const auto maskDoc = Box(Text("M").fontSize(36_px).color("#FFFFFF"))
            .padding(20_px).radius(16_px).background("#FFFFFF")
            .toSvgX2d({.widthPx = 640.0, .heightPx = 360.0});

        std::atomic<bool> stopPolling{false};
        std::atomic<std::uint64_t> pollCount{0};
        std::jthread statsPoller([&](std::stop_token) {
            while (!stopPolling.load(std::memory_order_relaxed)) {
                const VramStats s = hub.vramStats();
                assert(s.validationErrors == 0ULL);
                pollCount.fetch_add(1U, std::memory_order_relaxed);
            }
        });

        const auto t0 = Clock::now();
        std::uint64_t imgsAt30 = 0;
        std::uint64_t bufsAt30 = 0;
        GpuImageHandle lastComp{};

        constexpr int kFrames = 300;
        for (int f = 0; f < kFrames; ++f) {
            const GpuImageHandle vImg = hub.cmdDraw({
                .width = 640U,
                .height = 360U,
                .objects = {vecObj},
                .camera = {.eyePositionMeters = {0.0, 0.8, 3.0}, .targetPositionMeters = {0.0, 0.0, 0.0}},
                .clearColor = {0.04F, 0.06F, 0.12F, 1.0F},
            });
            const GpuImageHandle sImg = hub.cmdDraw({
                .width = 640U,
                .height = 360U,
                .items = {{.geometry = uiDoc}},
            });
            const GpuImageHandle mImg = hub.cmdDraw({
                .width = 640U,
                .height = 360U,
                .items = {{.geometry = maskDoc}},
            });

            // Exercise masked BlendImages + deliberately bogus future waitTimelineValue
            // to verify the self-deadlock guard prevents hanging on timelineSemaphore.
            BlendLayer layer{};
            layer.image = sImg;
            layer.maskImage = mImg;
            layer.maskMode = BlendMaskMode::Alpha;
            layer.opacity = 0.9F;
            layer.waitTimelineValue = (f % 50 == 0) ? 999999999ULL : 0ULL;

            lastComp = hub.cmdBlendImages(vImg, {layer}, 640U, 360U);
            assert(static_cast<bool>(lastComp));
            hub.submitAndReclaim();

            if (f == 149) {
                const VramStats mid = hub.vramStats();
                imgsAt30 = mid.activeImages + mid.pooledImages;
                bufsAt30 = mid.activeBuffers + mid.pooledBuffers;
            }
        }
        const auto pixels = hub.readbackRgba(lastComp);
        const double elapsedMs = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
        stopPolling.store(true, std::memory_order_relaxed);
        statsPoller.join();

        assert(pixels.size() == 640U * 360U * 4U);
        std::uint64_t nonZero = 0;
        for (std::size_t i = 0; i < pixels.size(); i += 4U) {
            if (pixels[i] > 20 || pixels[i + 1] > 20 || pixels[i + 2] > 20) ++nonZero;
        }
        assert(nonZero > 1000U);

        const VramStats endStats = hub.vramStats();
        const std::uint64_t imgsAtEnd = endStats.activeImages + endStats.pooledImages;
        const std::uint64_t bufsAtEnd = endStats.activeBuffers + endStats.pooledBuffers;
        std::cout << "[INFO] Stress 1 (300-frame 8x MSAA + Mask + Concurrent vramStats): "
                  << elapsedMs << " ms (" << (elapsedMs / kFrames) << " ms/frame), "
                  << "imgs=" << imgsAt30 << "->" << imgsAtEnd
                  << " (active=" << endStats.activeImages << ", pooled=" << endStats.pooledImages << ")"
                  << ", bufs=" << bufsAt30 << "->" << bufsAtEnd
                  << ", vmaAllocs=" << endStats.allocationCount
                  << ", vramMB=" << (static_cast<double>(endStats.allocationBytes) / (1024.0 * 1024.0))
                  << ", polls=" << pollCount.load()
                  << ", validationErrors=" << endStats.validationErrors << "\n";
        assert(endStats.validationErrors == 0ULL);
        // 300 frames x 7 images/frame = 2100 acquisitions; triple-buffered async pipeline ceiling <= 48 (>= 97.7% reuse).
        assert(imgsAtEnd <= 48ULL);
        assert(bufsAtEnd > 0ULL && bufsAtEnd <= 32ULL);
    }

    // -------------------------------------------------------------------------
    // Stress 2: Single-batch Descriptor Pool Saturation (300 BlendImages in 1 batch > 256 maxSets)
    // -------------------------------------------------------------------------
    {
        GraphicsHub hub({.enableValidation = true, .maxFramesInFlight = 2U, .msaaSamples = 4U});
        const auto doc = Box(Text("BATCH").fontSize(20_px).color("#38BDF8"))
            .padding(8_px).background("#0F172A").toSvgX2d({.widthPx = 256.0, .heightPx = 144.0});
        const GpuImageHandle base = hub.cmdDraw({.width = 256U, .height = 144U, .items = {{.geometry = doc}}});
        const GpuImageHandle over = hub.cmdDraw({.width = 256U, .height = 144U, .items = {{.geometry = doc}}});

        const auto t0 = Clock::now();
        GpuImageHandle cur = base;
        constexpr int kChain = 300;
        for (int i = 0; i < kChain; ++i) {
            cur = hub.cmdBlendImages(cur, {{.image = over, .opacity = 0.5F}}, 256U, 144U);
        }
        hub.submitAndReclaim();
        const auto px = hub.readbackRgba(cur);
        const double elapsedMs = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();

        const VramStats stats = hub.vramStats();
        assert(stats.validationErrors == 0ULL);
        assert(px.size() == 256U * 144U * 4U);
        std::cout << "[PASS] Stress 2 (300 BlendImages in 1 batch > 256 descSets): "
                  << elapsedMs << " ms, imgs=" << (stats.activeImages + stats.pooledImages)
                  << ", bufs=" << (stats.activeBuffers + stats.pooledBuffers)
                  << ", validationErrors=0\n";
    }

    // -------------------------------------------------------------------------
    // Stress 3: Multi-Resolution & Multi-MSAA Churn (EpochGC + 256 MiB Budget Eviction)
    // -------------------------------------------------------------------------
    {
        GraphicsHub hub({.enableValidation = true, .maxFramesInFlight = 2U, .msaaSamples = 8U});
        const auto boxMesh = Mesh3d::box({.x = 1.0, .y = 1.0, .z = 1.0}, true);
        const auto boxArt = VectorArtNode{}.primary({0.95F, 0.45F, 0.25F, 1.0F});
        const auto vecObj = Vector::fromMesh(boxMesh, boxArt).toRenderObject();

        constexpr std::array<std::pair<std::uint32_t, std::uint32_t>, 8> kResolutions{{
            {320U, 180U}, {640U, 360U}, {800U, 450U}, {1024U, 576U},
            {1280U, 720U}, {1600U, 900U}, {1920U, 1080U}, {2560U, 1440U},
        }};
        constexpr std::array<std::uint8_t, 4> kMsaaLevels{1U, 2U, 4U, 8U};

        const auto t0 = Clock::now();
        std::uint64_t peakVramBytes = 0;
        GpuImageHandle lastImg{};
        for (int f = 0; f < 96; ++f) {
            const auto [w, h] = kResolutions[static_cast<std::size_t>(f) % kResolutions.size()];
            const std::uint8_t msaa = kMsaaLevels[static_cast<std::size_t>(f / 8) % kMsaaLevels.size()];
            hub.setDefaultMsaaSamples(msaa);
            lastImg = hub.cmdDraw({
                .width = w,
                .height = h,
                .objects = {vecObj},
                .camera = {.eyePositionMeters = {0.0, 1.0, 3.0}, .targetPositionMeters = {0.0, 0.0, 0.0}},
                .clearColor = {0.05F, 0.05F, 0.08F, 1.0F},
            });
            assert(static_cast<bool>(lastImg));
            hub.submitAndReclaim();
            if ((f % 16) == 15) {
                const VramStats s = hub.vramStats();
                peakVramBytes = std::max(peakVramBytes, s.allocationBytes);
            }
        }
        const auto finalPx = hub.readbackRgba(lastImg);
        assert(!finalPx.empty());
        const double elapsedMs = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();

        const VramStats stats = hub.vramStats();
        assert(stats.validationErrors == 0ULL);
        // Idle pool budget is 256 MiB; even with VMA block granularity, total VRAM must stay well-bounded.
        assert(stats.allocationBytes < 1024ULL * 1024ULL * 1024ULL);
        std::cout << "[PASS] Stress 3 (96-frame 8-res x 4-MSAA churn + 256 MiB eviction): "
                  << elapsedMs << " ms, finalImgs=" << (stats.activeImages + stats.pooledImages)
                  << ", peakVramMB=" << (static_cast<double>(peakVramBytes) / (1024.0 * 1024.0))
                  << ", finalVramMB=" << (static_cast<double>(stats.allocationBytes) / (1024.0 * 1024.0))
                  << ", validationErrors=0\n";
    }

    std::cout << "[ALL PASS] GraphicsHub Resource Pool & Semaphore Stress Tests Passed!\n";
    return 0;
}
