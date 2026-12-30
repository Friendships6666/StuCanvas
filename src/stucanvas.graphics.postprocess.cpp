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

namespace {

[[nodiscard]] inline float srgbToLinearScalar(float c) noexcept {
    if (c <= 0.04045f) return c / 12.92f;
    return std::pow((c + 0.055f) / 1.055f, 2.4f);
}

[[nodiscard]] inline float linearToSrgbScalar(float c) noexcept {
    const float clamped = std::clamp(c, 0.0f, 1.0f);
    if (clamped <= 0.0031308f) return clamped * 12.92f;
    return 1.055f * std::pow(clamped, 1.0f / 2.4f) - 0.055f;
}

[[nodiscard]] inline std::array<float, 3> applyTonemapCpu(
    std::array<float, 3> rgb, ToneMapOperator op) noexcept {
    auto clamp0 = [](float v) { return std::max(0.0f, v); };
    float r = clamp0(rgb[0]);
    float g = clamp0(rgb[1]);
    float b = clamp0(rgb[2]);
    switch (op) {
        case ToneMapOperator::ACES: {
            auto aces = [](float x) noexcept {
                const float a = 2.51f;
                const float b_ = 0.03f;
                const float c = 2.43f;
                const float d = 0.59f;
                const float e = 0.14f;
                return std::clamp((x * (a * x + b_)) / (x * (c * x + d) + e), 0.0f, 1.0f);
            };
            return {aces(r), aces(g), aces(b)};
        }
        case ToneMapOperator::Reinhard:
            return {r / (1.0f + r), g / (1.0f + g), b / (1.0f + b)};
        case ToneMapOperator::Filmic: {
            auto filmic = [](float x) noexcept {
                const float v = std::max(0.0f, x - 0.004f);
                return (v * (6.2f * v + 0.5f)) / (v * (6.2f * v + 1.7f) + 0.06f);
            };
            // Uncharted/Jim Hejl approximation already includes ~gamma, convert back to linear
            return {
                srgbToLinearScalar(std::clamp(filmic(r), 0.0f, 1.0f)),
                srgbToLinearScalar(std::clamp(filmic(g), 0.0f, 1.0f)),
                srgbToLinearScalar(std::clamp(filmic(b), 0.0f, 1.0f))
            };
        }
        case ToneMapOperator::LinearClamp:
            return {std::clamp(r, 0.0f, 1.0f), std::clamp(g, 0.0f, 1.0f), std::clamp(b, 0.0f, 1.0f)};
        case ToneMapOperator::AgX:
        default: {
            // Minimal AgX inset + sigmoid + outset
            const float ir = 0.84247906f * r + 0.07843360f * g + 0.07922375f * b;
            const float ig = 0.04232824f * r + 0.87846864f * g + 0.07916613f * b;
            const float ib = 0.04237565f * r + 0.07843360f * g + 0.87914297f * b;
            auto agxCurve = [](float x) noexcept {
                const float l = std::clamp((std::log2(std::max(x, 1e-6f)) + 12.47393f) / 16.5f, 0.0f, 1.0f);
                const float l2 = l * l;
                const float l4 = l2 * l2;
                const float y = 15.5f * l4 * l2 - 40.14f * l4 * l + 31.96f * l4 - 6.868f * l2 * l + 0.4298f * l2 + 0.1191f * l - 0.00232f;
                return std::clamp(y, 0.0f, 1.0f);
            };
            const float cr = agxCurve(ir);
            const float cg = agxCurve(ig);
            const float cb = agxCurve(ib);
            const float or_ =  1.19687900f * cr - 0.09802088f * cg - 0.09902974f * cb;
            const float og_ = -0.05289685f * cr + 1.15190313f * cg - 0.09896118f * cb;
            const float ob_ = -0.05297163f * cr - 0.09804345f * cg + 1.15107368f * cb;
            return {
                srgbToLinearScalar(std::clamp(or_, 0.0f, 1.0f)),
                srgbToLinearScalar(std::clamp(og_, 0.0f, 1.0f)),
                srgbToLinearScalar(std::clamp(ob_, 0.0f, 1.0f))
            };
        }
    }
}

void separableGaussianRgb(std::vector<float>& buf,
                          std::vector<float>& tmp,
                          std::uint32_t w,
                          std::uint32_t h,
                          float sigmaX,
                          float sigmaY) {
    const int rx = std::clamp(static_cast<int>(std::ceil(sigmaX * 2.5f)), 0, 64);
    const int ry = std::clamp(static_cast<int>(std::ceil(sigmaY * 2.5f)), 0, 64);

    if (rx > 0) {
        std::vector<float> kx(static_cast<std::size_t>(rx) * 2U + 1U, 0.0f);
        float sum = 0.0f;
        const float inv2s2 = 1.0f / (2.0f * sigmaX * sigmaX);
        for (int i = -rx; i <= rx; ++i) {
            const float val = std::exp(-static_cast<float>(i * i) * inv2s2);
            kx[static_cast<std::size_t>(i + rx)] = val;
            sum += val;
        }
        for (float& v : kx) v /= sum;

        for (std::uint32_t y = 0; y < h; ++y) {
            for (std::uint32_t x = 0; x < w; ++x) {
                float r = 0.0f, g = 0.0f, b = 0.0f;
                for (int i = -rx; i <= rx; ++i) {
                    const int sx = std::clamp(static_cast<int>(x) + i, 0, static_cast<int>(w) - 1);
                    const std::size_t idx = (static_cast<std::size_t>(y) * w + static_cast<std::size_t>(sx)) * 3U;
                    const float wt = kx[static_cast<std::size_t>(i + rx)];
                    r += buf[idx + 0U] * wt;
                    g += buf[idx + 1U] * wt;
                    b += buf[idx + 2U] * wt;
                }
                const std::size_t oidx = (static_cast<std::size_t>(y) * w + x) * 3U;
                tmp[oidx + 0U] = r;
                tmp[oidx + 1U] = g;
                tmp[oidx + 2U] = b;
            }
        }
    } else {
        tmp = buf;
    }

    if (ry > 0) {
        std::vector<float> ky(static_cast<std::size_t>(ry) * 2U + 1U, 0.0f);
        float sum = 0.0f;
        const float inv2s2 = 1.0f / (2.0f * sigmaY * sigmaY);
        for (int i = -ry; i <= ry; ++i) {
            const float val = std::exp(-static_cast<float>(i * i) * inv2s2);
            ky[static_cast<std::size_t>(i + ry)] = val;
            sum += val;
        }
        for (float& v : ky) v /= sum;

        for (std::uint32_t y = 0; y < h; ++y) {
            for (std::uint32_t x = 0; x < w; ++x) {
                float r = 0.0f, g = 0.0f, b = 0.0f;
                for (int i = -ry; i <= ry; ++i) {
                    const int sy = std::clamp(static_cast<int>(y) + i, 0, static_cast<int>(h) - 1);
                    const std::size_t idx = (static_cast<std::size_t>(sy) * w + x) * 3U;
                    const float wt = ky[static_cast<std::size_t>(i + ry)];
                    r += tmp[idx + 0U] * wt;
                    g += tmp[idx + 1U] * wt;
                    b += tmp[idx + 2U] * wt;
                }
                const std::size_t oidx = (static_cast<std::size_t>(y) * w + x) * 3U;
                buf[oidx + 0U] = r;
                buf[oidx + 1U] = g;
                buf[oidx + 2U] = b;
            }
        }
    } else {
        buf = tmp;
    }
}

} // namespace

GpuImageHandle GraphicsHub::cmdPostProcess(GpuImageHandle input, const PostProcessConfig& config) {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::cmdPostProcess: null hub");
    }
    if (!config.enabled) {
        return input;
    }
    if (!impl_->pendingTasks.empty()) {
        submitAndReclaim();
    }
    impl_->drainGpuWorker();
    auto& srcSlot = impl_->getImageSlot(input);
    if (srcSlot.lastSignalVal > 0) {
        waitTimeline(srcSlot.lastSignalVal);
        impl_->reclaimCompleted(false);
    }

    const std::uint32_t w = srcSlot.width;
    const std::uint32_t h = srcSlot.height;
    const std::size_t pixelCount = static_cast<std::size_t>(w) * h;

    std::vector<float> linearRgba(pixelCount * 4U, 0.0f);
    if (!srcSlot.rawLinearRgba32f.empty() && srcSlot.rawLinearRgba32f.size() == pixelCount * 4U) {
        linearRgba = srcSlot.rawLinearRgba32f;
    } else {
        const auto srgbBytes = readbackRgba(input);
        for (std::size_t i = 0; i < pixelCount; ++i) {
            linearRgba[i * 4U + 0U] = srgbToLinearScalar(static_cast<float>(srgbBytes[i * 4U + 0U]) / 255.0f);
            linearRgba[i * 4U + 1U] = srgbToLinearScalar(static_cast<float>(srgbBytes[i * 4U + 1U]) / 255.0f);
            linearRgba[i * 4U + 2U] = srgbToLinearScalar(static_cast<float>(srgbBytes[i * 4U + 2U]) / 255.0f);
            linearRgba[i * 4U + 3U] = static_cast<float>(srgbBytes[i * 4U + 3U]) / 255.0f;
        }
    }

    std::vector<float> bloomBuf;
    std::vector<float> glareBuf;
    std::vector<float> tmpBuf;

    if (config.bloomIntensity > 0.0f) {
        bloomBuf.assign(pixelCount * 3U, 0.0f);
        tmpBuf.assign(pixelCount * 3U, 0.0f);
        const float thresh = std::max(0.0f, config.bloomThreshold);
        const float knee = std::max(0.15f, thresh * 0.5f);
        for (std::size_t i = 0; i < pixelCount; ++i) {
            const float r = linearRgba[i * 4U + 0U];
            const float g = linearRgba[i * 4U + 1U];
            const float b = linearRgba[i * 4U + 2U];
            const float lum = 0.2126f * r + 0.7152f * g + 0.0722f * b;
            float soft = lum - thresh + knee;
            soft = std::clamp(soft, 0.0f, 2.0f * knee);
            soft = (soft * soft) / (4.0f * knee + 1e-6f);
            const float contrib = std::max(soft, lum - thresh) / std::max(lum, 1e-6f);
            if (contrib > 0.0f) {
                bloomBuf[i * 3U + 0U] = r * contrib;
                bloomBuf[i * 3U + 1U] = g * contrib;
                bloomBuf[i * 3U + 2U] = b * contrib;
            }
        }
        const float sigma = std::clamp(config.bloomRadiusPx * 0.45f, 1.0f, 24.0f);
        separableGaussianRgb(bloomBuf, tmpBuf, w, h, sigma, sigma);
    }

    if (config.glareIntensity > 0.0f) {
        glareBuf.assign(pixelCount * 3U, 0.0f);
        if (tmpBuf.size() != pixelCount * 3U) {
            tmpBuf.assign(pixelCount * 3U, 0.0f);
        }
        const float thresh = std::max(0.0f, config.glareThreshold);
        for (std::size_t i = 0; i < pixelCount; ++i) {
            const float r = linearRgba[i * 4U + 0U];
            const float g = linearRgba[i * 4U + 1U];
            const float b = linearRgba[i * 4U + 2U];
            const float lum = 0.2126f * r + 0.7152f * g + 0.0722f * b;
            if (lum > thresh) {
                const float scale = (lum - thresh) / std::max(lum, 1e-6f);
                glareBuf[i * 3U + 0U] = r * scale;
                glareBuf[i * 3U + 1U] = g * scale;
                glareBuf[i * 3U + 2U] = b * scale;
            }
        }
        const float streakSigma = std::clamp(config.bloomRadiusPx * 1.3f, 2.0f, 32.0f);
        separableGaussianRgb(glareBuf, tmpBuf, w, h, streakSigma, 0.8f);
    }

    const float exposureScale = std::exp2(config.exposureEv);
    const float temp = std::clamp(config.temperature, -1.0f, 1.0f);
    const float tint = std::clamp(config.tint, -1.0f, 1.0f);
    const float wbR = std::max(0.2f, 1.0f + temp * 0.22f + tint * 0.08f);
    const float wbG = std::max(0.2f, 1.0f - tint * 0.14f);
    const float wbB = std::max(0.2f, 1.0f - temp * 0.22f + tint * 0.08f);

    std::vector<std::uint8_t> outRgba(pixelCount * 4U, 255U);
    auto sampleLin = [&](float fx, float fy, int ch) noexcept -> float {
        const int ix = std::clamp(static_cast<int>(std::round(fx)), 0, static_cast<int>(w) - 1);
        const int iy = std::clamp(static_cast<int>(std::round(fy)), 0, static_cast<int>(h) - 1);
        return linearRgba[(static_cast<std::size_t>(iy) * w + static_cast<std::size_t>(ix)) * 4U + static_cast<std::size_t>(ch)];
    };

    for (std::uint32_t y = 0; y < h; ++y) {
        const float ny = (static_cast<float>(y) + 0.5f) / static_cast<float>(h) * 2.0f - 1.0f;
        for (std::uint32_t x = 0; x < w; ++x) {
            const float nx = (static_cast<float>(x) + 0.5f) / static_cast<float>(w) * 2.0f - 1.0f;
            const std::size_t p = static_cast<std::size_t>(y) * w + x;

            float r = linearRgba[p * 4U + 0U];
            float g = linearRgba[p * 4U + 1U];
            float b = linearRgba[p * 4U + 2U];
            const float a = linearRgba[p * 4U + 3U];

            if (config.chromaticAberration > 0.0f) {
                const float caShift = config.chromaticAberration * 0.012f * static_cast<float>(w);
                r = sampleLin(static_cast<float>(x) + nx * caShift, static_cast<float>(y) + ny * caShift, 0);
                b = sampleLin(static_cast<float>(x) - nx * caShift, static_cast<float>(y) - ny * caShift, 2);
            }

            if (!bloomBuf.empty()) {
                r += bloomBuf[p * 3U + 0U] * config.bloomIntensity;
                g += bloomBuf[p * 3U + 1U] * config.bloomIntensity;
                b += bloomBuf[p * 3U + 2U] * config.bloomIntensity;
            }
            if (!glareBuf.empty()) {
                r += glareBuf[p * 3U + 0U] * config.glareIntensity * 0.85f;
                g += glareBuf[p * 3U + 1U] * config.glareIntensity * 0.95f;
                b += glareBuf[p * 3U + 2U] * config.glareIntensity * 1.15f;
            }

            r *= exposureScale * wbR;
            g *= exposureScale * wbG;
            b *= exposureScale * wbB;

            if (config.vignetteStrength > 0.0f) {
                const float r2 = nx * nx + ny * ny;
                const float vig = std::clamp(1.0f - config.vignetteStrength * 0.45f * r2, 0.0f, 1.0f);
                r *= vig;
                g *= vig;
                b *= vig;
            }

            auto tm = applyTonemapCpu({r, g, b}, config.tonemap);
            float sr = linearToSrgbScalar(tm[0]);
            float sg = linearToSrgbScalar(tm[1]);
            float sb = linearToSrgbScalar(tm[2]);

            // Contrast around mid-gray
            if (std::abs(config.contrast - 1.0f) > 1e-4f) {
                sr = std::clamp((sr - 0.5f) * config.contrast + 0.5f, 0.0f, 1.0f);
                sg = std::clamp((sg - 0.5f) * config.contrast + 0.5f, 0.0f, 1.0f);
                sb = std::clamp((sb - 0.5f) * config.contrast + 0.5f, 0.0f, 1.0f);
            }

            // Saturation
            if (std::abs(config.saturation - 1.0f) > 1e-4f) {
                const float luma = 0.2126f * sr + 0.7152f * sg + 0.0722f * sb;
                sr = std::clamp(luma + (sr - luma) * config.saturation, 0.0f, 1.0f);
                sg = std::clamp(luma + (sg - luma) * config.saturation, 0.0f, 1.0f);
                sb = std::clamp(luma + (sb - luma) * config.saturation, 0.0f, 1.0f);
            }

            // Deterministic photographic film grain
            if (config.filmGrainStrength > 0.0f) {
                std::uint32_t hsh = (x * 73856093U) ^ (y * 19349663U) ^ (config.filmGrainSeed * 83492791U);
                hsh ^= (hsh >> 16U);
                hsh *= 0x7feb352dU;
                hsh ^= (hsh >> 15U);
                hsh *= 0x846ca68bU;
                hsh ^= (hsh >> 16U);
                const float n = (static_cast<float>(hsh & 0xFFFFU) / 32767.5f - 1.0f) * config.filmGrainStrength;
                sr = std::clamp(sr + n, 0.0f, 1.0f);
                sg = std::clamp(sg + n, 0.0f, 1.0f);
                sb = std::clamp(sb + n, 0.0f, 1.0f);
            }

            outRgba[p * 4U + 0U] = static_cast<std::uint8_t>(std::round(std::clamp(sr, 0.0f, 1.0f) * 255.0f));
            outRgba[p * 4U + 1U] = static_cast<std::uint8_t>(std::round(std::clamp(sg, 0.0f, 1.0f) * 255.0f));
            outRgba[p * 4U + 2U] = static_cast<std::uint8_t>(std::round(std::clamp(sb, 0.0f, 1.0f) * 255.0f));
            outRgba[p * 4U + 3U] = static_cast<std::uint8_t>(std::round(std::clamp(a, 0.0f, 1.0f) * 255.0f));
        }
    }

    const GpuImageHandle target = impl_->acquirePooledImage(w, h, 1);
    auto& dstSlot = impl_->getImageSlot(target);
    auto surface = impl_->wrapImageSurface(dstSlot);
    if (!surface) {
        throw std::runtime_error("GraphicsHub::cmdPostProcess: failed to wrap destination VkImage");
    }
    const SkImageInfo info = SkImageInfo::Make(static_cast<int>(w),
                                               static_cast<int>(h),
                                               kRGBA_8888_SkColorType,
                                               kUnpremul_SkAlphaType);
    const SkPixmap pixmap(info, outRgba.data(), static_cast<std::size_t>(w) * 4U);
    surface->writePixels(pixmap, 0, 0);
    impl_->syncImageLayoutFromSurface(dstSlot, surface.get());
    impl_->grContext->flushAndSubmit(GrSyncCpu::kYes);
    return target;
}

void applyThreePointStudioLighting(SceneSettings3D& settings) {
    settings.lights.clear();

    SceneLight3D key{};
    key.id = 1U;
    key.kind = LightKind::Directional;
    key.travelDirection = {-0.6, -1.0, -0.5};
    key.colorLinearRgb = {1.0f, 0.97f, 0.92f};
    key.intensityInSelectedUnit = 115000.0f;
    key.castShadows = true;
    settings.lights.push_back(key);

    SceneLight3D fill{};
    fill.id = 2U;
    fill.kind = LightKind::Point;
    fill.positionMeters = {-3.0, 1.8, 2.8};
    fill.colorLinearRgb = {0.55f, 0.78f, 1.0f};
    fill.intensityInSelectedUnit = 75000.0f;
    settings.lights.push_back(fill);

    SceneLight3D rim{};
    rim.id = 3U;
    rim.kind = LightKind::Spot;
    rim.positionMeters = {2.5, 2.6, -2.8};
    rim.travelDirection = {-0.6, -0.5, 0.65};
    rim.colorLinearRgb = {1.0f, 0.82f, 0.65f};
    rim.intensityInSelectedUnit = 95000.0f;
    rim.spotInnerConeRad = 0.30f;
    rim.spotOuterConeRad = 0.72f;
    settings.lights.push_back(rim);

    SceneEnvironment3D env{};
    env.kind = EnvironmentKind::Procedural;
    env.zenithColorLinearRgb = {0.36f, 0.48f, 0.68f};
    env.horizonColorLinearRgb = {0.26f, 0.30f, 0.36f};
    env.groundColorLinearRgb = {0.14f, 0.12f, 0.11f};
    env.environmentIntensityScale = 38000.0f;
    settings.environment = env;
}

void applyOutdoorSunLighting(SceneSettings3D& settings) {
    settings.lights.clear();

    SceneLight3D sun{};
    sun.id = 1U;
    sun.kind = LightKind::Directional;
    sun.travelDirection = {-0.45, -0.88, -0.35};
    sun.colorLinearRgb = {1.0f, 0.95f, 0.86f};
    sun.intensityInSelectedUnit = 130000.0f;
    sun.castShadows = true;
    settings.lights.push_back(sun);

    SceneEnvironment3D env{};
    env.kind = EnvironmentKind::PhysicalSky;
    env.zenithColorLinearRgb = {0.42f, 0.66f, 0.98f};
    env.horizonColorLinearRgb = {0.68f, 0.78f, 0.90f};
    env.groundColorLinearRgb = {0.22f, 0.20f, 0.16f};
    env.environmentIntensityScale = 45000.0f;
    settings.environment = env;
}

GpuImageHandle GraphicsHub::cmdBlendImages(GpuImageHandle background,
                                           const std::vector<BlendLayer>& layers,
                                           std::uint32_t width,
                                           std::uint32_t height,
                                           std::uint8_t msaaSamples,
                                           const BlendCustomShader* customShader) {
    return blendImages(background, layers, width, height, msaaSamples, customShader);
}

GpuImageHandle GraphicsHub::blendImages(GpuImageHandle background,
                                          const std::vector<BlendLayer>& layers,
                                          std::uint32_t width,
                                          std::uint32_t height,
                                          std::uint8_t msaaSamples,
                                          const BlendCustomShader* customShader) {
    if (impl_ == nullptr || !impl_->shaderObjectEnabled || impl_->blendShader == VK_NULL_HANDLE) {
        throw std::runtime_error("GraphicsHub::blendImages: VK_EXT_shader_object not active");
    }
    std::uint32_t outW = width;
    std::uint32_t outH = height;
    if (background.slot != 0) {
        auto& bgSlot = impl_->getImageSlot(background);
        bgSlot.lastUsedEpoch = impl_->currentEpoch;
        if (outW == 0 || outH == 0) {
            outW = bgSlot.width;
            outH = bgSlot.height;
        }
    }
    for (const auto& l : layers) {
        auto& lSlot = impl_->getImageSlot(l.image);
        lSlot.lastUsedEpoch = impl_->currentEpoch;
        if (l.maskMode != BlendMaskMode::None && l.maskImage.slot != 0) {
            auto& mSlot = impl_->getImageSlot(l.maskImage);
            mSlot.lastUsedEpoch = impl_->currentEpoch;
        }
        if (outW == 0 || outH == 0) {
            outW = lSlot.width;
            outH = lSlot.height;
        }
    }
    if (outW == 0 || outH == 0) {
        throw std::runtime_error("GraphicsHub::blendImages: non-zero output dimensions required");
    }

    // Stateless zIndex ordering (preserve submission order for equal zIndex)
    std::vector<BlendLayer> sortedLayers = layers;
    if (sortedLayers.size() > 1U) {
        std::stable_sort(sortedLayers.begin(), sortedLayers.end(), [](const BlendLayer& a, const BlendLayer& b) {
            return a.zIndex < b.zIndex;
        });
    }

    auto texturesForLayer = [](const BlendLayer& l) -> std::size_t {
        return (l.maskMode != BlendMaskMode::None && l.maskImage.slot != 0) ? 2U : 1U;
    };

    if (customShader != nullptr && !customShader->slangSource.empty()) {
        std::size_t totalTex = 0U;
        for (const auto& l : sortedLayers) totalTex += texturesForLayer(l);
        if (totalTex > 16U) {
            throw std::runtime_error("GraphicsHub::blendImages(customShader): max 16 sampled layer/mask textures per dispatch");
        }
        const GpuImageHandle target = impl_->acquirePooledImage(outW, outH, msaaSamples);
        const std::uint64_t signalVal = impl_->nextTimelineVal.fetch_add(1, std::memory_order_relaxed) + 1;
        Impl::PendingTask task{};
        task.kind = Impl::PendingTask::Kind::BlendImages;
        task.target = target;
        task.background = background;
        task.blendLayers = std::move(sortedLayers);
        task.blendCustomShader = *customShader;
        task.assignedTimeline = signalVal;
        impl_->pendingTasks.push_back(std::move(task));
        return target;
    }

    // Empty layers with background or multi-pass auto-chunking when > 16 sampled textures
    if (sortedLayers.empty()) {
        const GpuImageHandle target = impl_->acquirePooledImage(outW, outH, msaaSamples);
        const std::uint64_t signalVal = impl_->nextTimelineVal.fetch_add(1, std::memory_order_relaxed) + 1;
        Impl::PendingTask task{};
        task.kind = Impl::PendingTask::Kind::BlendImages;
        task.target = target;
        task.background = background;
        task.assignedTimeline = signalVal;
        impl_->pendingTasks.push_back(std::move(task));
        return target;
    }

    GpuImageHandle curBg = background;
    std::uint64_t curBgTimeline = 0U;
    std::size_t cursor = 0U;
    while (cursor < sortedLayers.size()) {
        std::vector<BlendLayer> batch;
        std::size_t texCount = 0U;
        while (cursor < sortedLayers.size()) {
            const std::size_t needed = texturesForLayer(sortedLayers[cursor]);
            if (!batch.empty() && texCount + needed > 16U) {
                break;
            }
            batch.push_back(sortedLayers[cursor]);
            if (curBgTimeline > 0U) {
                batch.back().waitTimelineValue = std::max(batch.back().waitTimelineValue, curBgTimeline);
            }
            texCount += needed;
            ++cursor;
        }
        const GpuImageHandle target = impl_->acquirePooledImage(outW, outH, msaaSamples);
        const std::uint64_t signalVal = impl_->nextTimelineVal.fetch_add(1, std::memory_order_relaxed) + 1;
        Impl::PendingTask task{};
        task.kind = Impl::PendingTask::Kind::BlendImages;
        task.target = target;
        task.background = curBg;
        task.blendLayers = std::move(batch);
        task.assignedTimeline = signalVal;
        impl_->pendingTasks.push_back(std::move(task));
        curBg = target;
        curBgTimeline = signalVal;
    }
    return curBg;
}

} // namespace stucanvas::graphics
