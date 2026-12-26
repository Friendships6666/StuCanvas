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

#define XXH_INLINE_ALL
#include <xxhash.h>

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

namespace stucanvas::graphics {

namespace {

constexpr const char* kValidationLayerName = "VK_LAYER_KHRONOS_validation";

VKAPI_ATTR VkBool32 VKAPI_CALL debugMessengerCallback(
    VkDebugUtilsMessageSeverityFlagBitsEXT severity,
    VkDebugUtilsMessageTypeFlagsEXT /*types*/,
    const VkDebugUtilsMessengerCallbackDataEXT* /*callbackData*/,
    void* userData) {
    if ((severity & VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT) != 0 && userData != nullptr) {
        auto* counter = static_cast<std::atomic<std::uint64_t>*>(userData);
        counter->fetch_add(1, std::memory_order_relaxed);
    }
    return VK_FALSE;
}

class SkiaVmaAllocator final : public skgpu::VulkanMemoryAllocator {
public:
    explicit SkiaVmaAllocator(void* allocator) noexcept : allocator_(allocator) {}

    VkResult allocateImageMemory(VkImage image,
                                 uint32_t allocationPropertyFlags,
                                 skgpu::VulkanBackendMemory* memory) override {
        const bool dedicated = (allocationPropertyFlags & kDedicatedAllocation_AllocationPropertyFlag) != 0;
        const bool lazy = (allocationPropertyFlags & kLazyAllocation_AllocationPropertyFlag) != 0;
        void* allocation = nullptr;
        const VkResult res = detail::vma::allocateMemoryForImage(allocator_, image, dedicated, lazy, &allocation);
        if (res == VK_SUCCESS) {
            *memory = reinterpret_cast<skgpu::VulkanBackendMemory>(allocation);
        }
        return res;
    }

    VkResult allocateBufferMemory(VkBuffer buffer,
                                  BufferUsage usage,
                                  uint32_t allocationPropertyFlags,
                                  skgpu::VulkanBackendMemory* memory) override {
        detail::vma::BufferAllocKind kind = detail::vma::BufferAllocKind::GpuOnly;
        switch (usage) {
            case BufferUsage::kGpuOnly:
                kind = detail::vma::BufferAllocKind::GpuOnly;
                break;
            case BufferUsage::kCpuWritesGpuReads:
                kind = detail::vma::BufferAllocKind::CpuWritesGpuReads;
                break;
            case BufferUsage::kTransfersFromCpuToGpu:
                kind = detail::vma::BufferAllocKind::TransfersFromCpuToGpu;
                break;
            case BufferUsage::kTransfersFromGpuToCpu:
                kind = detail::vma::BufferAllocKind::TransfersFromGpuToCpu;
                break;
        }
        const bool dedicated = (allocationPropertyFlags & kDedicatedAllocation_AllocationPropertyFlag) != 0;
        const bool mapped = (allocationPropertyFlags & kPersistentlyMapped_AllocationPropertyFlag) != 0;
        void* allocation = nullptr;
        const VkResult res = detail::vma::allocateMemoryForBuffer(
            allocator_, buffer, kind, dedicated, mapped, &allocation);
        if (res == VK_SUCCESS) {
            *memory = reinterpret_cast<skgpu::VulkanBackendMemory>(allocation);
        }
        return res;
    }

    void getAllocInfo(const skgpu::VulkanBackendMemory& memory, skgpu::VulkanAlloc* allocInfo) const override {
        void* allocation = reinterpret_cast<void*>(memory);
        VkDeviceMemory devMem = VK_NULL_HANDLE;
        VkDeviceSize offset = 0;
        VkDeviceSize size = 0;
        VkMemoryPropertyFlags memFlags = 0;
        detail::vma::getAllocationInfo(allocator_, allocation, &devMem, &offset, &size, &memFlags);

        allocInfo->fMemory = devMem;
        allocInfo->fOffset = offset;
        allocInfo->fSize = size;
        allocInfo->fBackendMemory = memory;
        allocInfo->fFlags = 0;
        if ((memFlags & VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) != 0) {
            allocInfo->fFlags |= skgpu::VulkanAlloc::kMappable_Flag;
        }
        if ((memFlags & VK_MEMORY_PROPERTY_HOST_COHERENT_BIT) == 0) {
            allocInfo->fFlags |= skgpu::VulkanAlloc::kNoncoherent_Flag;
        }
        if ((memFlags & VK_MEMORY_PROPERTY_LAZILY_ALLOCATED_BIT) != 0) {
            allocInfo->fFlags |= skgpu::VulkanAlloc::kLazilyAllocated_Flag;
        }
    }

    VkResult mapMemory(const skgpu::VulkanBackendMemory& memory, void** data) override {
        return detail::vma::mapMemory(allocator_, reinterpret_cast<void*>(memory), data);
    }

    void unmapMemory(const skgpu::VulkanBackendMemory& memory) override {
        detail::vma::unmapMemory(allocator_, reinterpret_cast<void*>(memory));
    }

    VkResult flushMemory(const skgpu::VulkanBackendMemory& memory,
                         VkDeviceSize offset,
                         VkDeviceSize size) override {
        return detail::vma::flushAllocation(allocator_, reinterpret_cast<void*>(memory), offset, size);
    }

    VkResult invalidateMemory(const skgpu::VulkanBackendMemory& memory,
                              VkDeviceSize offset,
                              VkDeviceSize size) override {
        return detail::vma::invalidateAllocation(allocator_, reinterpret_cast<void*>(memory), offset, size);
    }

    void freeMemory(const skgpu::VulkanBackendMemory& memory) override {
        detail::vma::freeMemory(allocator_, reinterpret_cast<void*>(memory));
    }

    std::pair<uint64_t, uint64_t> totalAllocatedAndUsedMemory() const override {
        std::uint64_t blockBytes = 0;
        std::uint64_t allocBytes = 0;
        std::uint64_t allocCount = 0;
        detail::vma::calculateStatistics(allocator_, &blockBytes, &allocBytes, &allocCount);
        return {blockBytes, allocBytes};
    }

private:
    void* allocator_{nullptr};
};

// =========================================================================
// SvgX -> Skia translation helpers
// =========================================================================

SkMatrix toSkMatrix(const stucanvas::svgx::SvgXTransform& t) noexcept {
    SkMatrix m;
    m.setAll(static_cast<SkScalar>(t.sx),
             static_cast<SkScalar>(t.kx),
             static_cast<SkScalar>(t.tx),
             static_cast<SkScalar>(t.ky),
             static_cast<SkScalar>(t.sy),
             static_cast<SkScalar>(t.ty),
             0.0f,
             0.0f,
             1.0f);
    return m;
}

SkBlendMode toSkBlendMode(stucanvas::svgx::SvgXBlendMode mode) noexcept {
    const auto idx = static_cast<int>(mode);
    if (idx >= 0 && idx <= static_cast<int>(SkBlendMode::kLastMode)) {
        return static_cast<SkBlendMode>(idx);
    }
    return SkBlendMode::kSrcOver;
}

SkTileMode toSkTileMode(stucanvas::svgx::SvgXTileMode mode) noexcept {
    switch (mode) {
        case stucanvas::svgx::SvgXTileMode::Clamp: return SkTileMode::kClamp;
        case stucanvas::svgx::SvgXTileMode::Repeat: return SkTileMode::kRepeat;
        case stucanvas::svgx::SvgXTileMode::Mirror: return SkTileMode::kMirror;
        case stucanvas::svgx::SvgXTileMode::Decal: return SkTileMode::kDecal;
    }
    return SkTileMode::kClamp;
}

SkTileMode toSkSpreadTileMode(stucanvas::svgx::SvgXSpreadMethod spread) noexcept {
    switch (spread) {
        case stucanvas::svgx::SvgXSpreadMethod::Pad: return SkTileMode::kClamp;
        case stucanvas::svgx::SvgXSpreadMethod::Reflect: return SkTileMode::kMirror;
        case stucanvas::svgx::SvgXSpreadMethod::Repeat: return SkTileMode::kRepeat;
    }
    return SkTileMode::kClamp;
}

SkColor4f toSkColor4f(const stucanvas::svgx::SvgXColor& c, double opacity) noexcept {
    const float alpha = std::clamp(static_cast<float>(c.a) / 255.0f * static_cast<float>(opacity), 0.0f, 1.0f);
    return SkColor4f{
        static_cast<float>(c.r) / 255.0f,
        static_cast<float>(c.g) / 255.0f,
        static_cast<float>(c.b) / 255.0f,
        alpha,
    };
}

[[nodiscard]] stucanvas::svgx::SvgXTransform concatTransformF64(
    const stucanvas::svgx::SvgXTransform& a,
    const stucanvas::svgx::SvgXTransform& b) noexcept {
    return stucanvas::svgx::SvgXTransform{
        .sx = a.sx * b.sx + a.kx * b.ky,
        .ky = a.ky * b.sx + a.sy * b.ky,
        .kx = a.sx * b.kx + a.kx * b.sy,
        .sy = a.ky * b.kx + a.sy * b.sy,
        .tx = a.sx * b.tx + a.kx * b.ty + a.tx,
        .ty = a.ky * b.tx + a.sy * b.ty + a.ty,
    };
}

[[nodiscard]] std::array<double, 2> applyTransformF64(
    const stucanvas::svgx::SvgXTransform& t, double x, double y) noexcept {
    return {t.sx * x + t.kx * y + t.tx, t.ky * x + t.sy * y + t.ty};
}

SkPath buildSkPath(const std::vector<stucanvas::svgx::SvgXPathSegment>& segments,
                   stucanvas::svgx::SvgXFillRule rule,
                   const stucanvas::svgx::SvgXTransform& absTransform = {}) {
    SkPathBuilder builder(rule == stucanvas::svgx::SvgXFillRule::EvenOdd
                              ? SkPathFillType::kEvenOdd
                              : SkPathFillType::kWinding);
    for (const auto& seg : segments) {
        switch (seg.verb) {
            case stucanvas::svgx::SvgXPathVerb::MoveTo: {
                const auto p0 = applyTransformF64(absTransform, seg.x0, seg.y0);
                builder.moveTo(static_cast<SkScalar>(p0[0]), static_cast<SkScalar>(p0[1]));
                break;
            }
            case stucanvas::svgx::SvgXPathVerb::LineTo: {
                const auto p0 = applyTransformF64(absTransform, seg.x0, seg.y0);
                builder.lineTo(static_cast<SkScalar>(p0[0]), static_cast<SkScalar>(p0[1]));
                break;
            }
            case stucanvas::svgx::SvgXPathVerb::QuadTo: {
                const auto p0 = applyTransformF64(absTransform, seg.x0, seg.y0);
                const auto p1 = applyTransformF64(absTransform, seg.x1, seg.y1);
                builder.quadTo(static_cast<SkScalar>(p0[0]), static_cast<SkScalar>(p0[1]),
                               static_cast<SkScalar>(p1[0]), static_cast<SkScalar>(p1[1]));
                break;
            }
            case stucanvas::svgx::SvgXPathVerb::CubicTo: {
                const auto p0 = applyTransformF64(absTransform, seg.x0, seg.y0);
                const auto p1 = applyTransformF64(absTransform, seg.x1, seg.y1);
                const auto p2 = applyTransformF64(absTransform, seg.x2, seg.y2);
                builder.cubicTo(static_cast<SkScalar>(p0[0]), static_cast<SkScalar>(p0[1]),
                                static_cast<SkScalar>(p1[0]), static_cast<SkScalar>(p1[1]),
                                static_cast<SkScalar>(p2[0]), static_cast<SkScalar>(p2[1]));
                break;
            }
            case stucanvas::svgx::SvgXPathVerb::ConicTo: {
                const auto p0 = applyTransformF64(absTransform, seg.x0, seg.y0);
                const auto p1 = applyTransformF64(absTransform, seg.x1, seg.y1);
                builder.conicTo(static_cast<SkScalar>(p0[0]), static_cast<SkScalar>(p0[1]),
                                static_cast<SkScalar>(p1[0]), static_cast<SkScalar>(p1[1]),
                                static_cast<SkScalar>(seg.weight));
                break;
            }
            case stucanvas::svgx::SvgXPathVerb::Close:
                builder.close();
                break;
        }
    }
    return builder.detach();
}

void collectClipPaths(const stucanvas::svgx::SvgXGroup& group,
                      const stucanvas::svgx::SvgXTransform& parentAbs,
                      SkPathBuilder& combined) {
    const auto nextAbs = concatTransformF64(parentAbs, group.transform);
    for (const auto& child : group.children) {
        if (const auto* pNode = child.tryPath()) {
            combined.addPath(buildSkPath(pNode->segments, pNode->fill.rule, nextAbs));
        } else if (const auto* gNode = child.tryGroup()) {
            collectClipPaths(*gNode, nextAbs, combined);
        } else if (const auto* tNode = child.tryText()) {
            collectClipPaths(tNode->flattened, nextAbs, combined);
        }
    }
}

SkGradient::Interpolation toSkGradientInterpolation(const stucanvas::svgx::SvgXSkiaAttrs& attrs) noexcept {
    SkGradient::Interpolation interp{};
    interp.fInPremul = attrs.gradientInPremul
        ? SkGradient::Interpolation::InPremul::kYes
        : SkGradient::Interpolation::InPremul::kNo;
    switch (attrs.gradientColorSpace) {
        case stucanvas::svgx::SvgXGradientColorSpace::Destination:
            interp.fColorSpace = SkGradient::Interpolation::ColorSpace::kDestination; break;
        case stucanvas::svgx::SvgXGradientColorSpace::SRGBLinear:
            interp.fColorSpace = SkGradient::Interpolation::ColorSpace::kSRGBLinear; break;
        case stucanvas::svgx::SvgXGradientColorSpace::Lab:
            interp.fColorSpace = SkGradient::Interpolation::ColorSpace::kLab; break;
        case stucanvas::svgx::SvgXGradientColorSpace::OKLab:
            interp.fColorSpace = SkGradient::Interpolation::ColorSpace::kOKLab; break;
        case stucanvas::svgx::SvgXGradientColorSpace::LCH:
            interp.fColorSpace = SkGradient::Interpolation::ColorSpace::kLCH; break;
        case stucanvas::svgx::SvgXGradientColorSpace::OKLCH:
            interp.fColorSpace = SkGradient::Interpolation::ColorSpace::kOKLCH; break;
        case stucanvas::svgx::SvgXGradientColorSpace::SRGB:
            interp.fColorSpace = SkGradient::Interpolation::ColorSpace::kSRGB; break;
        case stucanvas::svgx::SvgXGradientColorSpace::HSL:
            interp.fColorSpace = SkGradient::Interpolation::ColorSpace::kHSL; break;
        case stucanvas::svgx::SvgXGradientColorSpace::HWB:
            interp.fColorSpace = SkGradient::Interpolation::ColorSpace::kHWB; break;
        case stucanvas::svgx::SvgXGradientColorSpace::DisplayP3:
            interp.fColorSpace = SkGradient::Interpolation::ColorSpace::kDisplayP3; break;
    }
    return interp;
}

SkSamplingOptions toSkSamplingOptions(const stucanvas::svgx::SvgXSkiaAttrs& attrs) noexcept {
    if (attrs.maxAniso > 0) {
        return SkSamplingOptions::Aniso(attrs.maxAniso);
    }
    if (attrs.samplingFilter == stucanvas::svgx::SvgXSamplingFilter::Mitchell) {
        return SkSamplingOptions(SkCubicResampler::Mitchell());
    }
    if (attrs.samplingFilter == stucanvas::svgx::SvgXSamplingFilter::CatmullRom) {
        return SkSamplingOptions(SkCubicResampler::CatmullRom());
    }
    const SkFilterMode fm = (attrs.samplingFilter == stucanvas::svgx::SvgXSamplingFilter::Nearest)
        ? SkFilterMode::kNearest
        : SkFilterMode::kLinear;
    SkMipmapMode mm = SkMipmapMode::kNone;
    switch (attrs.mipmapMode) {
        case stucanvas::svgx::SvgXMipmapMode::None: mm = SkMipmapMode::kNone; break;
        case stucanvas::svgx::SvgXMipmapMode::Nearest: mm = SkMipmapMode::kNearest; break;
        case stucanvas::svgx::SvgXMipmapMode::Linear: mm = SkMipmapMode::kLinear; break;
    }
    return SkSamplingOptions(fm, mm);
}

sk_sp<SkShader> buildGradientShader(const stucanvas::svgx::SvgXPaint& paint,
                                    double combinedOpacity,
                                    const SkGradient::Interpolation& interp,
                                    const stucanvas::svgx::SvgXTransform& absTransform = {}) {
    if (paint.stops.empty()) {
        return nullptr;
    }
    std::vector<SkColor4f> colors;
    std::vector<float> pos;
    colors.reserve(paint.stops.size());
    pos.reserve(paint.stops.size());
    for (const auto& stop : paint.stops) {
        colors.push_back(toSkColor4f(stop.color, combinedOpacity));
        pos.push_back(static_cast<float>(stop.offset));
    }
    const SkGradient::Colors gradColors(
        SkSpan<const SkColor4f>(colors.data(), colors.size()),
        SkSpan<const float>(pos.data(), pos.size()),
        toSkSpreadTileMode(paint.spread));
    const SkGradient grad(gradColors, interp);
    const auto combinedTransform = concatTransformF64(absTransform, paint.transform);

    if (paint.kind == stucanvas::svgx::SvgXPaintKind::LinearGradient) {
        const auto p1 = applyTransformF64(combinedTransform, paint.x1, paint.y1);
        const auto p2 = applyTransformF64(combinedTransform, paint.x2, paint.y2);
        const SkPoint pts[2] = {
            SkPoint::Make(static_cast<SkScalar>(p1[0]), static_cast<SkScalar>(p1[1])),
            SkPoint::Make(static_cast<SkScalar>(p2[0]), static_cast<SkScalar>(p2[1])),
        };
        return SkShaders::LinearGradient(pts, grad);
    }
    if (paint.kind == stucanvas::svgx::SvgXPaintKind::RadialGradient) {
        const auto cF64 = applyTransformF64(combinedTransform, paint.cx, paint.cy);
        const auto fF64 = applyTransformF64(combinedTransform, paint.fx, paint.fy);
        const double sx = std::hypot(combinedTransform.sx, combinedTransform.ky);
        const double sy = std::hypot(combinedTransform.kx, combinedTransform.sy);
        const double rScale = 0.5 * (sx + sy);
        if (std::abs(sx - sy) <= 1e-6 * std::max(1.0, rScale) &&
            std::abs(combinedTransform.kx) <= 1e-9 && std::abs(combinedTransform.ky) <= 1e-9) {
            const SkPoint center = SkPoint::Make(static_cast<SkScalar>(cF64[0]), static_cast<SkScalar>(cF64[1]));
            const SkPoint focal = SkPoint::Make(static_cast<SkScalar>(fF64[0]), static_cast<SkScalar>(fF64[1]));
            const float r = std::max(0.0001f, static_cast<float>(paint.r * rScale));
            const float fr = static_cast<float>(paint.fr * rScale);
            if (paint.fx == paint.cx && paint.fy == paint.cy && fr <= 0.0f) {
                return SkShaders::RadialGradient(center, r, grad);
            }
            return SkShaders::TwoPointConicalGradient(focal, fr, center, r, grad);
        }
        // General anisotropic/skewed radial gradient: cancel translation in f64 around transformed center
        const SkMatrix linearOnly = toSkMatrix(stucanvas::svgx::SvgXTransform{
            .sx = combinedTransform.sx,
            .ky = combinedTransform.ky,
            .kx = combinedTransform.kx,
            .sy = combinedTransform.sy,
            .tx = cF64[0] - (combinedTransform.sx * paint.cx + combinedTransform.kx * paint.cy),
            .ty = cF64[1] - (combinedTransform.ky * paint.cx + combinedTransform.sy * paint.cy),
        });
        const SkPoint center = SkPoint::Make(static_cast<SkScalar>(paint.cx), static_cast<SkScalar>(paint.cy));
        const SkPoint focal = SkPoint::Make(static_cast<SkScalar>(paint.fx), static_cast<SkScalar>(paint.fy));
        const float r = std::max(0.0001f, static_cast<float>(paint.r));
        const float fr = static_cast<float>(paint.fr);
        if (paint.fx == paint.cx && paint.fy == paint.cy && fr <= 0.0f) {
            return SkShaders::RadialGradient(center, r, grad, &linearOnly);
        }
        return SkShaders::TwoPointConicalGradient(focal, fr, center, r, grad, &linearOnly);
    }
    return nullptr;
}

void applySkiaAttrsToPaint(const stucanvas::svgx::SvgXSkiaAttrs& attrs, SkPaint& paint) {
    paint.setAntiAlias(attrs.antiAlias);
    paint.setDither(attrs.dither);
    paint.setBlendMode(toSkBlendMode(attrs.blendMode));
    if (attrs.alpha < 1.0) {
        paint.setAlphaf(paint.getAlphaf() * static_cast<float>(std::clamp(attrs.alpha, 0.0, 1.0)));
    }

    // MaskFilter (fast blur styles: Normal/Solid/Outer/Inner)
    if (attrs.maskBlur.enabled && attrs.maskBlur.sigma > 0.0) {
        SkBlurStyle blurStyle = kNormal_SkBlurStyle;
        switch (attrs.maskBlur.style) {
            case stucanvas::svgx::SvgXMaskBlurStyle::Normal: blurStyle = kNormal_SkBlurStyle; break;
            case stucanvas::svgx::SvgXMaskBlurStyle::Solid: blurStyle = kSolid_SkBlurStyle; break;
            case stucanvas::svgx::SvgXMaskBlurStyle::Outer: blurStyle = kOuter_SkBlurStyle; break;
            case stucanvas::svgx::SvgXMaskBlurStyle::Inner: blurStyle = kInner_SkBlurStyle; break;
        }
        paint.setMaskFilter(SkMaskFilter::MakeBlur(
            blurStyle, static_cast<SkScalar>(attrs.maskBlur.sigma), attrs.maskBlur.respectCTM));
    }

    // ColorFilter chain
    sk_sp<SkColorFilter> cf;
    auto chainCf = [&](sk_sp<SkColorFilter> next) {
        if (next) {
            cf = cf ? SkColorFilters::Compose(next, cf) : std::move(next);
        }
    };
    if (attrs.srgbToLinearGamma) {
        chainCf(SkColorFilters::SRGBToLinearGamma());
    }
    if (attrs.colorMatrix.has_value()) {
        chainCf(SkColorFilters::Matrix(attrs.colorMatrix->data()));
    }
    if (attrs.colorBlend.enabled) {
        chainCf(SkColorFilters::Blend(
            toSkColor4f(attrs.colorBlend.color, 1.0), nullptr, toSkBlendMode(attrs.colorBlend.mode)));
    }
    if (attrs.lightingColorFilter.enabled) {
        const SkColor mul = SkColorSetARGB(attrs.lightingColorFilter.mul.a,
                                           attrs.lightingColorFilter.mul.r,
                                           attrs.lightingColorFilter.mul.g,
                                           attrs.lightingColorFilter.mul.b);
        const SkColor add = SkColorSetARGB(attrs.lightingColorFilter.add.a,
                                           attrs.lightingColorFilter.add.r,
                                           attrs.lightingColorFilter.add.g,
                                           attrs.lightingColorFilter.add.b);
        chainCf(SkColorFilters::Lighting(mul, add));
    }
    if (attrs.highContrast.enabled) {
        auto invert = SkHighContrastConfig::InvertStyle::kNoInvert;
        if (attrs.highContrast.invertStyle == 1) {
            invert = SkHighContrastConfig::InvertStyle::kInvertBrightness;
        } else if (attrs.highContrast.invertStyle == 2) {
            invert = SkHighContrastConfig::InvertStyle::kInvertLightness;
        }
        SkHighContrastConfig cfg(
            attrs.highContrast.grayscale, invert, static_cast<SkScalar>(attrs.highContrast.contrast));
        if (cfg.isValid()) {
            chainCf(SkHighContrastFilter::Make(cfg));
        }
    }
    if (attrs.lumaToAlpha) {
        chainCf(SkLumaColorFilter::Make());
    }
    if (attrs.linearToSrgbGamma) {
        chainCf(SkColorFilters::LinearToSRGBGamma());
    }
    if (cf) {
        paint.setColorFilter(cf);
    }

    // ImageFilter chain
    SkImageFilters::CropRect cropRect;
    if (attrs.imageFilterCrop.has_value()) {
        cropRect = SkRect::MakeLTRB(static_cast<SkScalar>(attrs.imageFilterCrop->minX),
                                    static_cast<SkScalar>(attrs.imageFilterCrop->minY),
                                    static_cast<SkScalar>(attrs.imageFilterCrop->maxX),
                                    static_cast<SkScalar>(attrs.imageFilterCrop->maxY));
    }

    sk_sp<SkImageFilter> filter;
    if (attrs.offsetDx != 0.0 || attrs.offsetDy != 0.0) {
        filter = SkImageFilters::Offset(static_cast<SkScalar>(attrs.offsetDx),
                                        static_cast<SkScalar>(attrs.offsetDy),
                                        filter,
                                        cropRect);
    }
    if (attrs.morphology.enabled && (attrs.morphology.radiusX > 0.0 || attrs.morphology.radiusY > 0.0)) {
        if (attrs.morphology.dilate) {
            filter = SkImageFilters::Dilate(static_cast<SkScalar>(attrs.morphology.radiusX),
                                            static_cast<SkScalar>(attrs.morphology.radiusY),
                                            filter,
                                            cropRect);
        } else {
            filter = SkImageFilters::Erode(static_cast<SkScalar>(attrs.morphology.radiusX),
                                           static_cast<SkScalar>(attrs.morphology.radiusY),
                                           filter,
                                           cropRect);
        }
    }
    if (attrs.convolveMatrix.enabled &&
        attrs.convolveMatrix.kernelWidth > 0 &&
        attrs.convolveMatrix.kernelHeight > 0 &&
        attrs.convolveMatrix.kernel.size() ==
            static_cast<std::size_t>(attrs.convolveMatrix.kernelWidth) *
            static_cast<std::size_t>(attrs.convolveMatrix.kernelHeight)) {
        filter = SkImageFilters::MatrixConvolution(
            SkISize::Make(attrs.convolveMatrix.kernelWidth, attrs.convolveMatrix.kernelHeight),
            attrs.convolveMatrix.kernel.data(),
            attrs.convolveMatrix.gain,
            attrs.convolveMatrix.bias,
            SkIPoint::Make(attrs.convolveMatrix.targetX, attrs.convolveMatrix.targetY),
            toSkTileMode(attrs.convolveMatrix.tileMode),
            attrs.convolveMatrix.convolveAlpha,
            filter,
            cropRect);
    }
    if (attrs.blurSigmaX > 0.0 || attrs.blurSigmaY > 0.0) {
        filter = SkImageFilters::Blur(static_cast<SkScalar>(attrs.blurSigmaX),
                                      static_cast<SkScalar>(attrs.blurSigmaY),
                                      toSkTileMode(attrs.blurTileMode),
                                      filter,
                                      cropRect);
    }
    if (attrs.magnifier.enabled) {
        const SkRect lens = SkRect::MakeLTRB(static_cast<SkScalar>(attrs.magnifier.lensBounds.minX),
                                             static_cast<SkScalar>(attrs.magnifier.lensBounds.minY),
                                             static_cast<SkScalar>(attrs.magnifier.lensBounds.maxX),
                                             static_cast<SkScalar>(attrs.magnifier.lensBounds.maxY));
        filter = SkImageFilters::Magnifier(lens,
                                             static_cast<SkScalar>(attrs.magnifier.zoomAmount),
                                             static_cast<SkScalar>(attrs.magnifier.inset),
                                             toSkSamplingOptions(attrs),
                                             filter,
                                             cropRect);
    }
    if (attrs.dropShadow.enabled) {
        const SkColor shadowColor = SkColorSetARGB(attrs.dropShadow.color.a,
                                                   attrs.dropShadow.color.r,
                                                   attrs.dropShadow.color.g,
                                                   attrs.dropShadow.color.b);
        if (attrs.dropShadow.shadowOnly) {
            filter = SkImageFilters::DropShadowOnly(static_cast<SkScalar>(attrs.dropShadow.dx),
                                                    static_cast<SkScalar>(attrs.dropShadow.dy),
                                                    static_cast<SkScalar>(attrs.dropShadow.sigmaX),
                                                    static_cast<SkScalar>(attrs.dropShadow.sigmaY),
                                                    shadowColor,
                                                    filter,
                                                    cropRect);
        } else {
            filter = SkImageFilters::DropShadow(static_cast<SkScalar>(attrs.dropShadow.dx),
                                                static_cast<SkScalar>(attrs.dropShadow.dy),
                                                static_cast<SkScalar>(attrs.dropShadow.sigmaX),
                                                static_cast<SkScalar>(attrs.dropShadow.sigmaY),
                                                shadowColor,
                                                filter,
                                                cropRect);
        }
    }
    if (filter) {
        paint.setImageFilter(filter);
    }

    // PathEffect chain (composed with any existing dash path effect on paint)
    sk_sp<SkPathEffect> pe = paint.refPathEffect();
    auto chainPe = [&](sk_sp<SkPathEffect> next) {
        if (next) {
            pe = pe ? SkPathEffect::MakeCompose(next, pe) : std::move(next);
        }
    };
    if (attrs.cornerRadius > 0.0) {
        chainPe(SkCornerPathEffect::Make(static_cast<SkScalar>(attrs.cornerRadius)));
    }
    if (attrs.discretePath.enabled && attrs.discretePath.segLength > 0.0) {
        chainPe(SkDiscretePathEffect::Make(static_cast<SkScalar>(attrs.discretePath.segLength),
                                           static_cast<SkScalar>(attrs.discretePath.deviation),
                                           attrs.discretePath.seedAssist));
    }
    if (attrs.trimPath.enabled &&
        (!attrs.trimPath.strokeOnly || paint.getStyle() == SkPaint::kStroke_Style)) {
        chainPe(SkTrimPathEffect::Make(
            static_cast<SkScalar>(attrs.trimPath.startT),
            static_cast<SkScalar>(attrs.trimPath.stopT),
            attrs.trimPath.inverted ? SkTrimPathEffect::Mode::kInverted : SkTrimPathEffect::Mode::kNormal));
    }
    if (pe) {
        paint.setPathEffect(pe);
    }

    // Mutually-exclusive custom shader override (SweepGradient / PerlinNoise / SkSL RuntimeEffect)
    std::visit(
        [&](const auto& cs) {
            using S = std::decay_t<decltype(cs)>;
            if constexpr (std::is_same_v<S, stucanvas::svgx::SvgXSweepGradient>) {
                if (cs.enabled && !cs.stops.empty()) {
                    std::vector<SkColor4f> colors;
                    std::vector<float> pos;
                    colors.reserve(cs.stops.size());
                    pos.reserve(cs.stops.size());
                    for (const auto& stop : cs.stops) {
                        colors.push_back(toSkColor4f(stop.color, 1.0));
                        pos.push_back(static_cast<float>(stop.offset));
                    }
                    const SkGradient::Colors gradColors(
                        SkSpan<const SkColor4f>(colors.data(), colors.size()),
                        SkSpan<const float>(pos.data(), pos.size()),
                        toSkTileMode(cs.tileMode));
                    const SkGradient grad(gradColors, toSkGradientInterpolation(attrs));
                    const SkMatrix lm = toSkMatrix(cs.transform);
                    if (auto shader = SkShaders::SweepGradient(
                            SkPoint::Make(static_cast<SkScalar>(cs.cx),
                                          static_cast<SkScalar>(cs.cy)),
                            static_cast<SkScalar>(cs.startAngle),
                            static_cast<SkScalar>(cs.endAngle),
                            grad,
                            &lm)) {
                        paint.setShader(shader);
                    }
                }
            } else if constexpr (std::is_same_v<S, stucanvas::svgx::SvgXPerlinNoise>) {
                if (cs.enabled) {
                    const SkISize tileSize = SkISize::Make(cs.tileWidth, cs.tileHeight);
                    const SkISize* tilePtr = (tileSize.width() > 0 && tileSize.height() > 0) ? &tileSize : nullptr;
                    sk_sp<SkShader> noiseShader = cs.fractal
                        ? SkShaders::MakeFractalNoise(static_cast<SkScalar>(cs.baseFreqX),
                                                      static_cast<SkScalar>(cs.baseFreqY),
                                                      cs.numOctaves,
                                                      static_cast<SkScalar>(cs.seed),
                                                      tilePtr)
                        : SkShaders::MakeTurbulence(static_cast<SkScalar>(cs.baseFreqX),
                                                    static_cast<SkScalar>(cs.baseFreqY),
                                                    cs.numOctaves,
                                                    static_cast<SkScalar>(cs.seed),
                                                    tilePtr);
                    if (noiseShader) {
                        paint.setShader(noiseShader);
                    }
                }
            } else if constexpr (std::is_same_v<S, stucanvas::svgx::SvgXSkiaAttrs::SvgXSkSLShader>) {
                if (!cs.source.empty()) {
                    auto result = SkRuntimeEffect::MakeForShader(SkString(cs.source.data(), cs.source.size()));
                    if (result.effect) {
                        sk_sp<SkData> uniformData;
                        if (!cs.uniforms.empty()) {
                            uniformData = SkData::MakeWithCopy(cs.uniforms.data(),
                                                               cs.uniforms.size() * sizeof(float));
                        }
                        if (auto shader = result.effect->makeShader(uniformData, {})) {
                            paint.setShader(shader);
                        }
                    }
                }
            }
        },
        attrs.customShader);
}

void renderGroup(SkCanvas* canvas,
                 const stucanvas::svgx::SvgXGroup& group,
                 const stucanvas::svgx::SvgXSkiaAttrs& skiaAttrs,
                 const stucanvas::svgx::SvgXTransform& parentAbs);

void renderSvgMask(SkCanvas* canvas,
                   const stucanvas::svgx::SvgXMask& mask,
                   const stucanvas::svgx::SvgXTransform& nextAbs) {
    if (!mask.present || mask.root.empty()) return;
    SkPaint maskLayerPaint;
    maskLayerPaint.setBlendMode(SkBlendMode::kDstIn);
    if (mask.kind == stucanvas::svgx::SvgXMaskKind::Luminance) {
        maskLayerPaint.setColorFilter(SkLumaColorFilter::Make());
    }
    canvas->saveLayer(nullptr, &maskLayerPaint);
    if (mask.rect.maxX > mask.rect.minX && mask.rect.maxY > mask.rect.minY) {
        const auto mMin = applyTransformF64(nextAbs, mask.rect.minX, mask.rect.minY);
        const auto mMax = applyTransformF64(nextAbs, mask.rect.maxX, mask.rect.maxY);
        canvas->clipRect(SkRect::MakeLTRB(
            static_cast<SkScalar>(std::min(mMin[0], mMax[0])),
            static_cast<SkScalar>(std::min(mMin[1], mMax[1])),
            static_cast<SkScalar>(std::max(mMin[0], mMax[0])),
            static_cast<SkScalar>(std::max(mMin[1], mMax[1]))), true);
    }
    for (const auto& maskGroup : mask.root) {
        renderGroup(canvas, maskGroup, stucanvas::svgx::SvgXSkiaAttrs{}, nextAbs);
    }
    for (const auto& nested : mask.nestedMask) {
        renderSvgMask(canvas, nested, nextAbs);
    }
    canvas->restore();
}

sk_sp<SkImageFilter> buildSvgGroupFilter(const std::vector<stucanvas::svgx::SvgXFilter>& filters) {
    sk_sp<SkImageFilter> chain;
    for (const auto& f : filters) {
        for (const auto& p : f.primitives) {
            using Kind = stucanvas::svgx::SvgXFilterKind;
            switch (p.kind) {
            case Kind::GaussianBlur:
                if (p.f0 > 0.0 || p.f1 > 0.0) {
                    chain = SkImageFilters::Blur(
                        static_cast<SkScalar>(p.f0), static_cast<SkScalar>(p.f1),
                        SkTileMode::kDecal, std::move(chain));
                }
                break;
            case Kind::DropShadow:
                chain = SkImageFilters::DropShadow(
                    static_cast<SkScalar>(p.f0), static_cast<SkScalar>(p.f1),
                    static_cast<SkScalar>(p.f2), static_cast<SkScalar>(p.f3),
                    SkColorSetARGB(p.color.a, p.color.r, p.color.g, p.color.b),
                    std::move(chain));
                break;
            case Kind::Offset:
                chain = SkImageFilters::Offset(
                    static_cast<SkScalar>(p.f0), static_cast<SkScalar>(p.f1), std::move(chain));
                break;
            case Kind::Morphology:
                if (p.modeOrOp == 0U) {
                    chain = SkImageFilters::Erode(
                        static_cast<SkScalar>(p.f0), static_cast<SkScalar>(p.f1), std::move(chain));
                } else {
                    chain = SkImageFilters::Dilate(
                        static_cast<SkScalar>(p.f0), static_cast<SkScalar>(p.f1), std::move(chain));
                }
                break;
            default:
                break;
            }
        }
    }
    return chain;
}

void applyPaintSource(const stucanvas::svgx::SvgXPaint& src,
                      double extraOpacity,
                      const stucanvas::svgx::SvgXSkiaAttrs& skiaAttrs,
                      SkPaint& paint,
                      const stucanvas::svgx::SvgXTransform& absTransform = {}) {
    const double combinedOpacity = std::clamp(src.opacity * extraOpacity, 0.0, 1.0);
    switch (src.kind) {
        case stucanvas::svgx::SvgXPaintKind::Color:
            paint.setColor4f(toSkColor4f(src.color, combinedOpacity));
            break;
        case stucanvas::svgx::SvgXPaintKind::LinearGradient:
        case stucanvas::svgx::SvgXPaintKind::RadialGradient: {
            if (auto shader = buildGradientShader(src, combinedOpacity, toSkGradientInterpolation(skiaAttrs), absTransform)) {
                paint.setShader(shader);
                paint.setDither(true);
            } else {
                paint.setColor4f(SkColor4f{0.0f, 0.0f, 0.0f, 0.0f});
            }
            break;
        }
        case stucanvas::svgx::SvgXPaintKind::Pattern: {
            if (src.patternRoot.empty()) {
                paint.setColor4f(SkColor4f{0.0f, 0.0f, 0.0f, 0.0f});
                break;
            }
            const double w = src.patternRect.maxX - src.patternRect.minX;
            const double h = src.patternRect.maxY - src.patternRect.minY;
            const SkRect tileRect = SkRect::MakeXYWH(
                static_cast<SkScalar>(src.patternRect.minX),
                static_cast<SkScalar>(src.patternRect.minY),
                static_cast<SkScalar>(w > 1e-6 ? w : 100.0),
                static_cast<SkScalar>(h > 1e-6 ? h : 100.0));
            SkPictureRecorder recorder;
            SkCanvas* patCanvas = recorder.beginRecording(tileRect);
            for (const auto& patGroup : src.patternRoot) {
                renderGroup(patCanvas, patGroup, stucanvas::svgx::SvgXSkiaAttrs{}, stucanvas::svgx::SvgXTransform{});
            }
            sk_sp<SkPicture> picture = recorder.finishRecordingAsPicture();
            const auto patMat = toSkMatrix(concatTransformF64(absTransform, src.transform));
            if (auto shader = picture->makeShader(SkTileMode::kRepeat, SkTileMode::kRepeat,
                                                  SkFilterMode::kLinear, &patMat, &tileRect)) {
                paint.setShader(shader);
                paint.setAlphaf(static_cast<float>(combinedOpacity));
            } else {
                paint.setColor4f(SkColor4f{0.0f, 0.0f, 0.0f, 0.0f});
            }
            break;
        }
        case stucanvas::svgx::SvgXPaintKind::None:
            paint.setColor4f(SkColor4f{0.0f, 0.0f, 0.0f, 0.0f});
            break;
    }
}

void renderNode(SkCanvas* canvas,
                const stucanvas::svgx::SvgXNode& node,
                const stucanvas::svgx::SvgXTransform& parentAbs);

void renderGroup(SkCanvas* canvas,
                 const stucanvas::svgx::SvgXGroup& group,
                 const stucanvas::svgx::SvgXSkiaAttrs& skiaAttrs,
                 const stucanvas::svgx::SvgXTransform& parentAbs) {
    canvas->save();
    const auto nextAbs = concatTransformF64(parentAbs, group.transform);

    if (group.clipPath.present && !group.clipPath.root.empty()) {
        const auto clipAbs = concatTransformF64(nextAbs, group.clipPath.transform);
        SkPathBuilder clipBuilder;
        for (const auto& clipGroup : group.clipPath.root) {
            collectClipPaths(clipGroup, clipAbs, clipBuilder);
        }
        canvas->clipPath(clipBuilder.detach(), SkClipOp::kIntersect, true);
    }

    if (skiaAttrs.clipRRect.enabled) {
        const auto pMin = applyTransformF64(nextAbs, skiaAttrs.clipRRect.rect.minX, skiaAttrs.clipRRect.rect.minY);
        const auto pMax = applyTransformF64(nextAbs, skiaAttrs.clipRRect.rect.maxX, skiaAttrs.clipRRect.rect.maxY);
        const SkRect r = SkRect::MakeLTRB(static_cast<SkScalar>(std::min(pMin[0], pMax[0])),
                                          static_cast<SkScalar>(std::min(pMin[1], pMax[1])),
                                          static_cast<SkScalar>(std::max(pMin[0], pMax[0])),
                                          static_cast<SkScalar>(std::max(pMin[1], pMax[1])));
        const double sx = std::hypot(nextAbs.sx, nextAbs.ky);
        const double sy = std::hypot(nextAbs.kx, nextAbs.sy);
        canvas->clipRRect(SkRRect::MakeRectXY(r,
                                              static_cast<SkScalar>(skiaAttrs.clipRRect.rx * sx),
                                              static_cast<SkScalar>(skiaAttrs.clipRRect.ry * sy)),
                          SkClipOp::kIntersect,
                          skiaAttrs.clipRRect.antiAlias);
    }

    const bool hasMask = group.mask.present && !group.mask.root.empty();
    const bool hasSvgFilters = !group.filters.empty();
    const bool hasBackdropBlur = skiaAttrs.backdropBlurSigmaX > 0.0 || skiaAttrs.backdropBlurSigmaY > 0.0;
    const bool needsLayer = hasMask ||
                            hasSvgFilters ||
                            group.shouldIsolate ||
                            group.isolate ||
                            group.opacity < 1.0 ||
                            group.blendMode != stucanvas::svgx::SvgXBlendMode::SrcOver ||
                            skiaAttrs.saveLayer ||
                            skiaAttrs.alpha < 1.0 ||
                            skiaAttrs.blendMode != stucanvas::svgx::SvgXBlendMode::SrcOver ||
                            skiaAttrs.blurSigmaX > 0.0 ||
                            skiaAttrs.blurSigmaY > 0.0 ||
                            hasBackdropBlur ||
                            skiaAttrs.offsetDx != 0.0 ||
                            skiaAttrs.offsetDy != 0.0 ||
                            skiaAttrs.dropShadow.enabled ||
                            skiaAttrs.morphology.enabled ||
                            skiaAttrs.magnifier.enabled ||
                            skiaAttrs.convolveMatrix.enabled ||
                            skiaAttrs.colorMatrix.has_value() ||
                            skiaAttrs.colorBlend.enabled ||
                            skiaAttrs.highContrast.enabled ||
                            skiaAttrs.lightingColorFilter.enabled ||
                            skiaAttrs.lumaToAlpha;

    int layerCount = 0;
    if (needsLayer) {
        SkPaint layerPaint;
        layerPaint.setAlphaf(static_cast<float>(std::clamp(group.opacity, 0.0, 1.0)));
        if (group.blendMode != stucanvas::svgx::SvgXBlendMode::SrcOver) {
            layerPaint.setBlendMode(toSkBlendMode(group.blendMode));
        }
        applySkiaAttrsToPaint(skiaAttrs, layerPaint);
        if (hasSvgFilters) {
            if (auto svgIf = buildSvgGroupFilter(group.filters)) {
                if (auto existing = layerPaint.refImageFilter()) {
                    layerPaint.setImageFilter(SkImageFilters::Compose(svgIf, existing));
                } else {
                    layerPaint.setImageFilter(svgIf);
                }
            }
        }
        sk_sp<SkImageFilter> backdropFilter;
        if (hasBackdropBlur) {
            backdropFilter = SkImageFilters::Blur(static_cast<SkScalar>(skiaAttrs.backdropBlurSigmaX),
                                                  static_cast<SkScalar>(skiaAttrs.backdropBlurSigmaY),
                                                  SkTileMode::kClamp,
                                                  nullptr);
        }
        SkCanvas::SaveLayerRec rec(nullptr, &layerPaint, backdropFilter.get(), 0);
        canvas->saveLayer(rec);
        layerCount = 1;
    }

    bool needsSort = false;
    for (const auto& child : group.children) {
        if (child.skia.zIndex != 0) {
            needsSort = true;
            break;
        }
    }

    if (!needsSort) {
        for (const auto& child : group.children) {
            renderNode(canvas, child, nextAbs);
        }
    } else {
        std::vector<std::size_t> order(group.children.size());
        std::iota(order.begin(), order.end(), 0);
        std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
            return group.children[a].skia.zIndex < group.children[b].skia.zIndex;
        });
        for (std::size_t idx : order) {
            renderNode(canvas, group.children[idx], nextAbs);
        }
    }

    if (hasMask) {
        renderSvgMask(canvas, group.mask, nextAbs);
    }

    if (layerCount > 0) {
        canvas->restore();
    }
    canvas->restore();
}

void renderPath(SkCanvas* canvas,
                const stucanvas::svgx::SvgXPath& pathData,
                const stucanvas::svgx::SvgXSkiaAttrs& skiaAttrs,
                const stucanvas::svgx::SvgXTransform& absTransform) {
    if (!pathData.visible || pathData.segments.empty()) {
        return;
    }

    const SkPath skPath = buildSkPath(pathData.segments, pathData.fill.rule, absTransform);
    const double strokeScale = 0.5 * (std::hypot(absTransform.sx, absTransform.ky) +
                                      std::hypot(absTransform.kx, absTransform.sy));

    auto drawFill = [&]() {
        if (!pathData.fill.present || pathData.fill.paint.kind == stucanvas::svgx::SvgXPaintKind::None) {
            return;
        }
        SkPaint paint;
        paint.setStyle(SkPaint::kFill_Style);
        applyPaintSource(pathData.fill.paint, pathData.fill.opacity, skiaAttrs, paint, absTransform);
        applySkiaAttrsToPaint(skiaAttrs, paint);
        canvas->drawPath(skPath, paint);
    };

    auto drawStroke = [&]() {
        if (!pathData.stroke.present ||
            pathData.stroke.paint.kind == stucanvas::svgx::SvgXPaintKind::None ||
            pathData.stroke.width <= 0.0) {
            return;
        }
        SkPaint paint;
        paint.setStyle(SkPaint::kStroke_Style);
        paint.setStrokeWidth(static_cast<SkScalar>(pathData.stroke.width * strokeScale));
        paint.setStrokeMiter(static_cast<SkScalar>(pathData.stroke.miterLimit));
        switch (pathData.stroke.lineCap) {
            case stucanvas::svgx::SvgXLineCap::Butt: paint.setStrokeCap(SkPaint::kButt_Cap); break;
            case stucanvas::svgx::SvgXLineCap::Round: paint.setStrokeCap(SkPaint::kRound_Cap); break;
            case stucanvas::svgx::SvgXLineCap::Square: paint.setStrokeCap(SkPaint::kSquare_Cap); break;
        }
        switch (pathData.stroke.lineJoin) {
            case stucanvas::svgx::SvgXLineJoin::Miter:
            case stucanvas::svgx::SvgXLineJoin::MiterClip: paint.setStrokeJoin(SkPaint::kMiter_Join); break;
            case stucanvas::svgx::SvgXLineJoin::Round: paint.setStrokeJoin(SkPaint::kRound_Join); break;
            case stucanvas::svgx::SvgXLineJoin::Bevel: paint.setStrokeJoin(SkPaint::kBevel_Join); break;
        }
        if (!pathData.stroke.dasharray.empty()) {
            std::vector<SkScalar> intervals;
            intervals.reserve(pathData.stroke.dasharray.size() * 2);
            for (double v : pathData.stroke.dasharray) {
                intervals.push_back(static_cast<SkScalar>(v * strokeScale));
            }
            if ((intervals.size() & 1U) != 0U) {
                const auto firstSize = intervals.size();
                for (std::size_t i = 0; i < firstSize; ++i) {
                    intervals.push_back(intervals[i]);
                }
            }
            paint.setPathEffect(SkDashPathEffect::Make(
                SkSpan<const SkScalar>(intervals.data(), intervals.size()),
                static_cast<SkScalar>(pathData.stroke.dashOffset * strokeScale)));
        }
        applyPaintSource(pathData.stroke.paint, pathData.stroke.opacity, skiaAttrs, paint, absTransform);
        applySkiaAttrsToPaint(skiaAttrs, paint);
        canvas->drawPath(skPath, paint);
    };

    if (pathData.paintOrder == stucanvas::svgx::SvgXPaintOrder::FillAndStroke) {
        drawFill();
        drawStroke();
    } else {
        drawStroke();
        drawFill();
    }
}

void renderImage(SkCanvas* canvas,
                 const stucanvas::svgx::SvgXImage& imgData,
                 const stucanvas::svgx::SvgXSkiaAttrs& skiaAttrs) {
    if (!imgData.visible) {
        return;
    }
    if (imgData.kind == stucanvas::svgx::SvgXImageKind::Svg && !imgData.subSvg.empty()) {
        renderNode(canvas, imgData.subSvg.front().root, stucanvas::svgx::SvgXTransform{});
        return;
    }
    if (imgData.bytes.empty()) {
        return;
    }
    auto data = SkData::MakeWithCopy(imgData.bytes.data(), imgData.bytes.size());
    auto image = SkImages::DeferredFromEncodedData(std::move(data));
    if (!image) {
        return;
    }
    SkPaint paint;
    applySkiaAttrsToPaint(skiaAttrs, paint);
    const SkRect dst = SkRect::MakeWH(static_cast<SkScalar>(imgData.width),
                                      static_cast<SkScalar>(imgData.height));
    canvas->drawImageRect(image, dst, toSkSamplingOptions(skiaAttrs), &paint);
}

void renderNode(SkCanvas* canvas,
                const stucanvas::svgx::SvgXNode& node,
                const stucanvas::svgx::SvgXTransform& parentAbs) {
    std::visit(
        [&](const auto& payload) {
            using T = std::decay_t<decltype(payload)>;
            if constexpr (std::is_same_v<T, stucanvas::svgx::SvgXGroup>) {
                renderGroup(canvas, payload, node.skia, parentAbs);
            } else if constexpr (std::is_same_v<T, stucanvas::svgx::SvgXPath>) {
                renderPath(canvas, payload, node.skia, parentAbs);
            } else if constexpr (std::is_same_v<T, stucanvas::svgx::SvgXImage>) {
                canvas->save();
                canvas->concat(toSkMatrix(parentAbs));
                renderImage(canvas, payload, node.skia);
                canvas->restore();
            } else if constexpr (std::is_same_v<T, stucanvas::svgx::SvgXText>) {
                renderGroup(canvas, payload.flattened, node.skia, parentAbs);
            }
        },
        node.payload);
}

} // namespace

struct GraphicsHub::Impl : public std::enable_shared_from_this<GraphicsHub::Impl> {
    struct ImageSlot {
        bool alive{false};
        bool inPool{false};
        bool pendingWrite{false};
        std::uint32_t generation{0};
        std::uint32_t width{0};
        std::uint32_t height{0};
        std::uint8_t msaaSamples{1};
        VkImage image{VK_NULL_HANDLE};
        void* allocation{nullptr};
        VkImage depthImage{VK_NULL_HANDLE};
        void* depthAllocation{nullptr};
        VkImageLayout layout{VK_IMAGE_LAYOUT_UNDEFINED};
        std::uint64_t lastSignalVal{0};
        std::uint64_t lastUsedEpoch{0};
        std::vector<float> rawLinearRgba32f{};
        VkDeviceMemory dedicatedMemory{VK_NULL_HANDLE};
        std::uint64_t allocationSize{0};
        int exportedMemoryFd{-1};
        VkSemaphore vortexDoneSem{VK_NULL_HANDLE};
        int vortexDoneSemFd{-1};
    };

    struct BufferSlot {
        bool alive{false};
        bool inPool{false};
        bool hostVisible{true};
        std::uint64_t sizeBytes{0};
        VkBuffer buffer{VK_NULL_HANDLE};
        void* allocation{nullptr};
        std::uint64_t lastSignalVal{0};
        std::uint64_t lastUsedEpoch{0};
    };

    struct PresentWindowSlot {
        bool alive{false};
        SDL_Window* sdlWindow{nullptr};
        SDL_WindowID sdlWindowId{0};
        VkSurfaceKHR surface{VK_NULL_HANDLE};
        VkSwapchainKHR swapchain{VK_NULL_HANDLE};
        VkFormat swapchainFormat{VK_FORMAT_B8G8R8A8_UNORM};
        VkExtent2D swapchainExtent{0, 0};
        std::vector<VkImage> swapchainImages{};
        std::vector<VkSemaphore> imageAvailableSems{};
        std::vector<VkSemaphore> renderFinishedSems{};
        std::vector<std::uint64_t> syncSlotTimelines{};
        std::size_t frameSyncIndex{0};
        WindowPresentMode presentMode{WindowPresentMode::VSync};
        bool needsRecreate{false};
        bool closedByUser{false};
    };

    struct PendingTask {
        enum class Kind : std::uint8_t {
            RenderSvgX,
            RenderVortex3D,
            BlendImages,
            EncodeVideoFrame,
            PresentWindow,
            DrawImGui,
            RetireImage,
            RenderVector3D
        };
        struct VectorBatch {
            enum class Kind : std::uint8_t { Points = 0, Lines = 1, Mesh = 2, CustomMesh = 3, Path = 4 };
            Kind kind{Kind::Points};
            stucanvas::art::VectorArtNode art{};
            stucanvas::art::CustomShaderArtNode customArt{};
            std::vector<float> data{};
            std::vector<std::uint32_t> indices{};
            std::uint32_t count{0};
            std::array<float, 4> pathFill{}, pathOrigin{}, pathU{}, pathV{}, pathBounds{};
            std::uint32_t pathFillRule{0};
            bool hasPathFill{false};
            float strokeProgress{1.0f};
            stucanvas::svgx::SvgXLineCap strokeCap{stucanvas::svgx::SvgXLineCap::Round};
        };
        struct VectorScenePayload {
            std::array<float, 16> vp{};
            std::array<float, 3> camPos{};
            std::array<float, 3> lightDir{};
            std::array<float, 3> ambientColorLinearRgb{0.25f, 0.30f, 0.42f};
            std::array<float, 4> clearColor{};
            std::vector<float> lights{}; // 12 floats per VectorLightGpu
            std::uint32_t lightCount{0};
            std::vector<VectorBatch> batches{};
        };
        Kind kind{Kind::RenderSvgX};
        GpuImageHandle target{};
        GpuImageHandle background{};
        std::shared_ptr<const stucanvas::svgx::SvgXDocument> svgDoc{};
        Mat4dColMajor svgPerspective{Mat4dColMajor::identity()};
        bool hasSvgPerspective{false};
        std::vector<BlendLayer> blendLayers{};
        std::optional<BlendCustomShader> blendCustomShader{};
        VideoEncoderHandle videoEncoder{};
        std::int64_t videoPts{0};
        PresentWindowHandle presentWindow{};
        std::function<void()> imGuiCallback{};
        std::uint64_t assignedTimeline{0};
        std::shared_ptr<vortex::SceneData> vortexScene{};
        vortex::RenderReceipt vortexReceipt{};
        VectorScenePayload vectorPayload{};
    };

    static std::shared_ptr<int> wrapFd(int fd) {
        return std::shared_ptr<int>(new int(fd), [](int* p) noexcept {
            if (p != nullptr) {
                if (*p >= 0) {
                    ::close(*p);
                }
                delete p;
            }
        });
    }

    struct RetiredGpuResources {
        std::uint64_t signalValue{0};
        VkCommandBuffer cmd{VK_NULL_HANDLE};
        VkDescriptorPool descPool{VK_NULL_HANDLE};
        bool ownsDescPool{false};
        VkDescriptorSet descSet{VK_NULL_HANDLE};
        std::vector<VkImageView> views{};
        VkFramebuffer fb{VK_NULL_HANDLE};
        VkBuffer layerBuf{VK_NULL_HANDLE};
        void* layerAlloc{nullptr};
        GpuImageHandle retiredImage{};
        std::vector<GpuImageHandle> pinnedHandles{};
        std::shared_ptr<void> pinnedVideoFrame{};
        std::vector<std::pair<VkBuffer, void*>> extraBuffers{};
    };
    std::mutex poolMutex;

    std::uint32_t vulkanApiVersion{VK_API_VERSION_1_3};
    VkInstance instance{VK_NULL_HANDLE};
    VkDebugUtilsMessengerEXT debugMessenger{VK_NULL_HANDLE};
    VkPhysicalDevice physicalDevice{VK_NULL_HANDLE};
    VkDevice device{VK_NULL_HANDLE};
    VkQueue graphicsQueue{VK_NULL_HANDLE};
    std::uint32_t graphicsQueueFamily{0};
    std::uint32_t videoEncodeQueueFamily{UINT32_MAX};
    std::uint32_t videoEncodeQueueCount{0};
    VkCommandPool commandPool{VK_NULL_HANDLE};
    void* allocator{nullptr};

    skgpu::VulkanExtensions vkExtensions;
    sk_sp<SkiaVmaAllocator> skiaAllocator;
    sk_sp<GrDirectContext> grContext;
    std::unique_ptr<detail::ffmpeg::FfmpegVulkanEncoderContext> ffmpegCtx;
    std::atomic<bool> imguiInitialized{false};
    SDL_Window* imguiWindow{nullptr};
    VkRenderPass imguiRenderPass{VK_NULL_HANDLE};

    bool validationActive{false};
    bool messengerActive{false};
    bool shaderObjectEnabled{false};
    bool sdlInitialized{false};
    bool sdlAudioSubsysInitialized{false};
    bool windowPresentationEnabled{false};
    SDL_AudioStream* sdlAudioStream{nullptr};
    std::uint32_t sdlAudioSampleRate{0};
    std::uint32_t sdlAudioChannels{0};
    std::mutex audioBridgeMutex{};
    GraphicsHub::AudioFrameHook audioFrameHook{};
    std::string deviceNameStr;
    std::string cacheDirStr;
    std::atomic<std::uint64_t> validationErrorCount{0};

    VkSemaphore timelineSemaphore{VK_NULL_HANDLE};
    std::atomic<std::uint64_t> nextTimelineVal{0};

    PFN_vkCreateShadersEXT pfnCreateShaders{nullptr};
    PFN_vkGetShaderBinaryDataEXT pfnGetShaderBinaryData{nullptr};
    PFN_vkDestroyShaderEXT pfnDestroyShader{nullptr};
    PFN_vkCmdBindShadersEXT pfnCmdBindShaders{nullptr};

    VkDescriptorSetLayout blendDescLayout{VK_NULL_HANDLE};
    VkPipelineLayout blendPipeLayout{VK_NULL_HANDLE};
    VkDescriptorPool blendDescPool{VK_NULL_HANDLE};
    VkShaderEXT blendShader{VK_NULL_HANDLE};
    std::unordered_map<std::uint64_t, VkShaderEXT> customBlendShaderCache{};

    VkDescriptorSetLayout nv12DescLayout{VK_NULL_HANDLE};
    VkPipelineLayout nv12PipeLayout{VK_NULL_HANDLE};
    VkDescriptorPool nv12DescPool{VK_NULL_HANDLE};
    VkShaderEXT nv12Shader{VK_NULL_HANDLE};

    std::unique_ptr<vortex::OptixRenderer> vortexRenderer{};

    // Stateless-API automatic content-addressed geometry cache with EpochGC deferred reclamation
    struct CachedVortexMesh {
        vortex::MeshAsset asset{};
        std::uint64_t lastUsedEpoch{0U};
    };
    struct CachedVortexVolume {
        vortex::VolumeAsset asset{};
        std::uint64_t lastUsedEpoch{0U};
    };
    struct CachedBrepTessellation {
        stucanvas::modeling::Mesh3d mesh{};
        std::uint64_t lastUsedEpoch{0U};
    };
    static constexpr std::uint64_t kVortexCacheGcHorizon = 8U;
    std::uint64_t vortexCacheEpoch{0U};
    vortex::Id nextVortexMeshAssetId{1U};
    vortex::Id nextVortexVolumeAssetId{1U};
    std::unordered_map<std::uint64_t, CachedVortexMesh> vortexMeshCache{};
    std::unordered_map<std::uint64_t, CachedVortexVolume> vortexVolumeCache{};
    std::unordered_map<std::uint64_t, CachedBrepTessellation> vortexBrepTessCache{};

    void sweepVortexCacheEpochGC() {
        const std::uint64_t epoch = vortexCacheEpoch;
        auto sweepMap = [epoch](auto& cache) {
            for (auto it = cache.begin(); it != cache.end();) {
                if (epoch > it->second.lastUsedEpoch &&
                    (epoch - it->second.lastUsedEpoch) > kVortexCacheGcHorizon) {
                    it = cache.erase(it);
                } else {
                    ++it;
                }
            }
        };
        sweepMap(vortexMeshCache);
        sweepMap(vortexVolumeCache);
        sweepMap(vortexBrepTessCache);
    }

    bool externalInteropEnabled{false};
    PFN_vkGetMemoryFdKHR pfnGetMemoryFdKHR{nullptr};
    PFN_vkGetSemaphoreFdKHR pfnGetSemaphoreFdKHR{nullptr};
    bool externalMemoryHostEnabled{false};
    std::size_t minImportedHostPointerAlignment{4096U};
    PFN_vkGetMemoryHostPointerPropertiesEXT pfnGetMemoryHostPointerPropertiesEXT{nullptr};

    PFN_vkCmdSetPolygonModeEXT pfnCmdSetPolygonModeEXT{nullptr};
    PFN_vkCmdSetRasterizationSamplesEXT pfnCmdSetRasterizationSamplesEXT{nullptr};
    PFN_vkCmdSetSampleMaskEXT pfnCmdSetSampleMaskEXT{nullptr};
    PFN_vkCmdSetAlphaToCoverageEnableEXT pfnCmdSetAlphaToCoverageEnableEXT{nullptr};
    PFN_vkCmdSetColorBlendEnableEXT pfnCmdSetColorBlendEnableEXT{nullptr};
    PFN_vkCmdSetColorBlendEquationEXT pfnCmdSetColorBlendEquationEXT{nullptr};
    PFN_vkCmdSetColorWriteMaskEXT pfnCmdSetColorWriteMaskEXT{nullptr};
    PFN_vkCmdSetVertexInputEXT pfnCmdSetVertexInputEXT{nullptr};

    VkPipelineLayout vectorPipeLayout{VK_NULL_HANDLE};
    VkShaderEXT vectorPointVert{VK_NULL_HANDLE};
    VkShaderEXT vectorPointFrag{VK_NULL_HANDLE};
    VkShaderEXT vectorLineVert{VK_NULL_HANDLE};
    VkShaderEXT vectorLineFrag{VK_NULL_HANDLE};
    VkShaderEXT vectorMeshVert{VK_NULL_HANDLE};
    VkShaderEXT vectorMeshFrag{VK_NULL_HANDLE};
    VkShaderEXT vectorPathFillVert{VK_NULL_HANDLE}, vectorPathFillFrag{VK_NULL_HANDLE};
    VkShaderEXT vectorPathSample{VK_NULL_HANDLE};
    VkPipelineLayout vectorPathSampleLayout{VK_NULL_HANDLE};

    struct CustomShaderPair {
        VkShaderEXT vert{VK_NULL_HANDLE};
        VkShaderEXT frag{VK_NULL_HANDLE};
    };
    std::unordered_map<std::uint64_t, CustomShaderPair> customShaderCache{};

    struct ShaderBinCacheHeader {
        std::uint32_t magic{0x5343424EU}; // "SCBN"
        std::uint32_t headerVersion{2U};
        std::uint32_t vendorId{0};
        std::uint32_t deviceId{0};
        std::uint32_t driverVersion{0};
        std::uint32_t shaderBinaryVersion{0};
        std::uint8_t pipelineCacheUuid[VK_UUID_SIZE]{};
        std::uint8_t shaderBinaryUuid[VK_UUID_SIZE]{};
        std::uint64_t hash{0};
        std::uint64_t vertBinarySize{0};
        std::uint64_t fragBinarySize{0};
    };

    static void fnv1a64Update(std::uint64_t& h, const void* ptr, std::size_t n) noexcept {
        const auto* p = static_cast<const std::uint8_t*>(ptr);
        for (std::size_t i = 0; i < n; ++i) {
            h ^= static_cast<std::uint64_t>(p[i]);
            h *= 1099511628211ULL;
        }
    }

    std::filesystem::path getShaderCacheDirPath() const {
        return cacheDirStr.empty()
            ? (std::filesystem::temp_directory_path() / "stucanvas_shaders")
            : std::filesystem::path(cacheDirStr);
    }

    std::filesystem::path makeShaderBinCachePath(std::string_view prefix, std::uint64_t hash) const {
        char hexBuf[32];
        std::snprintf(hexBuf, sizeof(hexBuf), "%016llx", static_cast<unsigned long long>(hash));
        return getShaderCacheDirPath() / (std::string(prefix) + "_" + hexBuf + ".bin");
    }

    bool isShaderBinHeaderValid(const ShaderBinCacheHeader& hdr, std::uint64_t expectedHash, bool expectPair) const noexcept {
        if (hdr.magic != 0x5343424EU || hdr.headerVersion != 2U) {
            return false;
        }
        if (hdr.vendorId != gpuVendorId || hdr.deviceId != gpuDeviceId ||
            hdr.driverVersion != gpuDriverVersion || hdr.shaderBinaryVersion != gpuShaderBinaryVersion) {
            return false;
        }
        if (std::memcmp(hdr.pipelineCacheUuid, gpuPipelineCacheUuid.data(), VK_UUID_SIZE) != 0 ||
            std::memcmp(hdr.shaderBinaryUuid, gpuShaderBinaryUuid.data(), VK_UUID_SIZE) != 0) {
            return false;
        }
        if (hdr.hash != expectedHash) {
            return false;
        }
        constexpr std::uint64_t kMaxBinBytes = 64ULL * 1024ULL * 1024ULL;
        if (hdr.vertBinarySize == 0 || hdr.vertBinarySize >= kMaxBinBytes) {
            return false;
        }
        if (expectPair) {
            if (hdr.fragBinarySize == 0 || hdr.fragBinarySize >= kMaxBinBytes) {
                return false;
            }
        } else if (hdr.fragBinarySize != 0) {
            return false;
        }
        return true;
    }

    ShaderBinCacheHeader makeShaderBinHeader(std::uint64_t hash, std::uint64_t vertSize, std::uint64_t fragSize) const noexcept {
        ShaderBinCacheHeader hdr{};
        hdr.vendorId = gpuVendorId;
        hdr.deviceId = gpuDeviceId;
        hdr.driverVersion = gpuDriverVersion;
        hdr.shaderBinaryVersion = gpuShaderBinaryVersion;
        std::memcpy(hdr.pipelineCacheUuid, gpuPipelineCacheUuid.data(), VK_UUID_SIZE);
        std::memcpy(hdr.shaderBinaryUuid, gpuShaderBinaryUuid.data(), VK_UUID_SIZE);
        hdr.hash = hash;
        hdr.vertBinarySize = vertSize;
        hdr.fragBinarySize = fragSize;
        return hdr;
    }

    bool tryLoadLinkedShaderPairFromBin(const std::filesystem::path& binPath,
                                        std::uint64_t expectedHash,
                                        const VkPushConstantRange& pcRange,
                                        CustomShaderPair& outPair) {
        if (!enableShaderCache || !std::filesystem::exists(binPath)) {
            return false;
        }
        std::ifstream in(binPath, std::ios::binary);
        ShaderBinCacheHeader hdr{};
        if (!in.read(reinterpret_cast<char*>(&hdr), sizeof(hdr)) ||
            !isShaderBinHeaderValid(hdr, expectedHash, true)) {
            return false;
        }
        std::vector<std::uint8_t> vBin(static_cast<std::size_t>(hdr.vertBinarySize));
        std::vector<std::uint8_t> fBin(static_cast<std::size_t>(hdr.fragBinarySize));
        if (!in.read(reinterpret_cast<char*>(vBin.data()), static_cast<std::streamsize>(hdr.vertBinarySize)) ||
            !in.read(reinterpret_cast<char*>(fBin.data()), static_cast<std::streamsize>(hdr.fragBinarySize))) {
            return false;
        }
        VkShaderCreateInfoEXT infos[2]{};
        infos[0].sType = VK_STRUCTURE_TYPE_SHADER_CREATE_INFO_EXT;
        infos[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
        infos[0].nextStage = VK_SHADER_STAGE_FRAGMENT_BIT;
        infos[0].codeType = VK_SHADER_CODE_TYPE_BINARY_EXT;
        infos[0].codeSize = vBin.size();
        infos[0].pCode = vBin.data();
        infos[0].pName = "main";
        infos[0].pushConstantRangeCount = 1;
        infos[0].pPushConstantRanges = &pcRange;

        infos[1].sType = VK_STRUCTURE_TYPE_SHADER_CREATE_INFO_EXT;
        infos[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
        infos[1].nextStage = 0;
        infos[1].codeType = VK_SHADER_CODE_TYPE_BINARY_EXT;
        infos[1].codeSize = fBin.size();
        infos[1].pCode = fBin.data();
        infos[1].pName = "main";
        infos[1].pushConstantRangeCount = 1;
        infos[1].pPushConstantRanges = &pcRange;

        VkShaderEXT created[2]{VK_NULL_HANDLE, VK_NULL_HANDLE};
        if (pfnCreateShaders(device, 2, infos, nullptr, created) != VK_SUCCESS) {
            return false;
        }
        outPair.vert = created[0];
        outPair.frag = created[1];
        return true;
    }

    void saveLinkedShaderPairToBin(const std::filesystem::path& binPath,
                                   std::uint64_t sourceHash,
                                   const CustomShaderPair& pair) {
        if (!enableShaderCache || pfnGetShaderBinaryData == nullptr ||
            pair.vert == VK_NULL_HANDLE || pair.frag == VK_NULL_HANDLE) {
            return;
        }
        std::size_t vSize = 0;
        std::size_t fSize = 0;
        if (pfnGetShaderBinaryData(device, pair.vert, &vSize, nullptr) != VK_SUCCESS || vSize == 0 ||
            pfnGetShaderBinaryData(device, pair.frag, &fSize, nullptr) != VK_SUCCESS || fSize == 0) {
            return;
        }
        std::vector<std::uint8_t> vBin(vSize);
        std::vector<std::uint8_t> fBin(fSize);
        if (pfnGetShaderBinaryData(device, pair.vert, &vSize, vBin.data()) != VK_SUCCESS ||
            pfnGetShaderBinaryData(device, pair.frag, &fSize, fBin.data()) != VK_SUCCESS) {
            return;
        }
        std::error_code ec;
        std::filesystem::create_directories(binPath.parent_path(), ec);
        std::ofstream out(binPath, std::ios::binary | std::ios::trunc);
        if (!out) {
            return;
        }
        const ShaderBinCacheHeader hdr = makeShaderBinHeader(sourceHash, vSize, fSize);
        out.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));
        out.write(reinterpret_cast<const char*>(vBin.data()), static_cast<std::streamsize>(vSize));
        out.write(reinterpret_cast<const char*>(fBin.data()), static_cast<std::streamsize>(fSize));
    }

    CustomShaderPair createLinkedShaderPairFromSpirv(const void* vCode, std::size_t vSize,
                                                     const void* fCode, std::size_t fSize,
                                                     const VkPushConstantRange& pcRange,
                                                     const char* errorTag) {
        VkShaderCreateInfoEXT infos[2]{};
        infos[0].sType = VK_STRUCTURE_TYPE_SHADER_CREATE_INFO_EXT;
        infos[0].flags = VK_SHADER_CREATE_LINK_STAGE_BIT_EXT;
        infos[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
        infos[0].nextStage = VK_SHADER_STAGE_FRAGMENT_BIT;
        infos[0].codeType = VK_SHADER_CODE_TYPE_SPIRV_EXT;
        infos[0].codeSize = vSize;
        infos[0].pCode = vCode;
        infos[0].pName = "main";
        infos[0].pushConstantRangeCount = 1;
        infos[0].pPushConstantRanges = &pcRange;

        infos[1].sType = VK_STRUCTURE_TYPE_SHADER_CREATE_INFO_EXT;
        infos[1].flags = VK_SHADER_CREATE_LINK_STAGE_BIT_EXT;
        infos[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
        infos[1].nextStage = 0;
        infos[1].codeType = VK_SHADER_CODE_TYPE_SPIRV_EXT;
        infos[1].codeSize = fSize;
        infos[1].pCode = fCode;
        infos[1].pName = "main";
        infos[1].pushConstantRangeCount = 1;
        infos[1].pPushConstantRanges = &pcRange;

        VkShaderEXT created[2]{VK_NULL_HANDLE, VK_NULL_HANDLE};
        if (pfnCreateShaders(device, 2, infos, nullptr, created) != VK_SUCCESS) {
            throw std::runtime_error(errorTag);
        }
        return CustomShaderPair{created[0], created[1]};
    }

    VkShaderEXT createOrLoadComputeShader(std::string_view cachePrefix,
                                          const void* spirvCode, std::size_t spirvSize,
                                          VkDescriptorSetLayout descLayout,
                                          const VkPushConstantRange& pcRange,
                                          const char* errorTag) {
        std::uint64_t spirvHash = 14695981039346656037ULL;
        fnv1a64Update(spirvHash, spirvCode, spirvSize);
        const std::filesystem::path cachePath = makeShaderBinCachePath(cachePrefix, spirvHash);

        if (enableShaderCache && std::filesystem::exists(cachePath)) {
            std::ifstream in(cachePath, std::ios::binary);
            ShaderBinCacheHeader hdr{};
            if (in.read(reinterpret_cast<char*>(&hdr), sizeof(hdr)) &&
                isShaderBinHeaderValid(hdr, spirvHash, false)) {
                std::vector<std::uint8_t> binData(static_cast<std::size_t>(hdr.vertBinarySize));
                if (in.read(reinterpret_cast<char*>(binData.data()), static_cast<std::streamsize>(hdr.vertBinarySize))) {
                    VkShaderCreateInfoEXT binInfo{};
                    binInfo.sType = VK_STRUCTURE_TYPE_SHADER_CREATE_INFO_EXT;
                    binInfo.stage = VK_SHADER_STAGE_COMPUTE_BIT;
                    binInfo.codeType = VK_SHADER_CODE_TYPE_BINARY_EXT;
                    binInfo.codeSize = binData.size();
                    binInfo.pCode = binData.data();
                    binInfo.pName = "main";
                    binInfo.setLayoutCount = descLayout == VK_NULL_HANDLE ? 0U : 1U;
                    binInfo.pSetLayouts = descLayout == VK_NULL_HANDLE ? nullptr : &descLayout;
                    binInfo.pushConstantRangeCount = 1;
                    binInfo.pPushConstantRanges = &pcRange;
                    VkShaderEXT loaded{VK_NULL_HANDLE};
                    if (pfnCreateShaders(device, 1, &binInfo, nullptr, &loaded) == VK_SUCCESS) {
                        return loaded;
                    }
                }
            }
        }

        VkShaderCreateInfoEXT spvInfo{};
        spvInfo.sType = VK_STRUCTURE_TYPE_SHADER_CREATE_INFO_EXT;
        spvInfo.stage = VK_SHADER_STAGE_COMPUTE_BIT;
        spvInfo.codeType = VK_SHADER_CODE_TYPE_SPIRV_EXT;
        spvInfo.codeSize = spirvSize;
        spvInfo.pCode = spirvCode;
        spvInfo.pName = "main";
        spvInfo.setLayoutCount = descLayout == VK_NULL_HANDLE ? 0U : 1U;
        spvInfo.pSetLayouts = descLayout == VK_NULL_HANDLE ? nullptr : &descLayout;
        spvInfo.pushConstantRangeCount = 1;
        spvInfo.pPushConstantRanges = &pcRange;
        VkShaderEXT created{VK_NULL_HANDLE};
        if (pfnCreateShaders(device, 1, &spvInfo, nullptr, &created) != VK_SUCCESS) {
            throw std::runtime_error(errorTag);
        }

        if (enableShaderCache && pfnGetShaderBinaryData != nullptr) {
            std::size_t binSize = 0;
            if (pfnGetShaderBinaryData(device, created, &binSize, nullptr) == VK_SUCCESS && binSize > 0) {
                std::vector<std::uint8_t> binData(binSize);
                if (pfnGetShaderBinaryData(device, created, &binSize, binData.data()) == VK_SUCCESS) {
                    std::error_code ec;
                    std::filesystem::create_directories(cachePath.parent_path(), ec);
                    std::ofstream out(cachePath, std::ios::binary | std::ios::trunc);
                    if (out) {
                        const ShaderBinCacheHeader hdr = makeShaderBinHeader(spirvHash, binSize, 0);
                        out.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));
                        out.write(reinterpret_cast<const char*>(binData.data()),
                                  static_cast<std::streamsize>(binSize));
                    }
                }
            }
        }
        return created;
    }

    CustomShaderPair getOrCompileCustomSlangShader(const stucanvas::art::CustomShaderArtNode& customArt) {
        if (!shaderObjectEnabled || pfnCreateShaders == nullptr || device == VK_NULL_HANDLE) {
            throw std::runtime_error("GraphicsHub: Vector VK_EXT_shader_object not active for CustomShaderArtNode");
        }
        if (customArt.slangSource.empty()) {
            throw std::invalid_argument("CustomShaderArtNode: slangSource must not be empty");
        }

        std::string expandedSource;
        if (customArt.fullModule) {
            expandedSource = customArt.slangSource;
        } else {
            expandedSource = R"SLANG(
struct MeshVertex {
    float3 pos;
    float  _pad0;
    float3 normal;
    float  _pad1;
    float2 uv;
    float2 _pad2;
    float4 color;
};

struct VectorLightGpu {
    float3 posOrDir;
    float  kind;
    float3 color;
    float  intensity;
    float  range;
    float  _pad0;
    float  _pad1;
    float  _pad2;
};

struct CustomPushConstants {
    float4x4 vp;
    float4   primaryColor;
    float4   secondaryColor;
    float4   params0;
    float4   params1;
    float3   camPos;
    float    timeSec;
    float3   ambientColorLinearRgb;
    uint     lightCount;
    MeshVertex*     vertices;
    uint*           indices;
    VectorLightGpu* lights;
    uint            _pad0;
    uint            _pad1;
};

[[vk::push_constant]]
CustomPushConstants pc;

struct CustomFragIn {
    float4 pos : SV_Position;
    float3 worldPos : TEXCOORD0;
    float3 worldNormal : TEXCOORD1;
    float2 uv : TEXCOORD2;
    float4 vertColor : TEXCOORD3;
};

[shader("vertex")]
CustomFragIn vertexMain(uint vId : SV_VertexID) {
    CustomFragIn outVert;
    uint idx = pc.indices[vId];
    MeshVertex v = pc.vertices[idx];
    outVert.pos = mul(pc.vp, float4(v.pos, 1.0));
    outVert.worldPos = v.pos;
    outVert.worldNormal = v.normal;
    outVert.uv = v.uv;
    outVert.vertColor = v.color;
    return outVert;
}
)SLANG";
            expandedSource += "\n";
            expandedSource += customArt.slangSource;
            expandedSource += R"SLANG(

[shader("fragment")]
float4 fragmentMain(CustomFragIn input) : SV_Target {
    return shadeCustom(input);
}
)SLANG";
        }

        // FNV-1a 64-bit hash for memory + disk SPIR-V / driver binary cache
        std::uint64_t h = 14695981039346656037ULL;
        const std::uint8_t modeTag = customArt.fullModule ? 1U : 0U;
        fnv1a64Update(h, &modeTag, 1U);
        fnv1a64Update(h, expandedSource.data(), expandedSource.size());

        if (auto it = customShaderCache.find(h); it != customShaderCache.end()) {
            return it->second;
        }

        const VkPushConstantRange pcRange{VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, 256};
        const std::filesystem::path cacheBase = getShaderCacheDirPath();
        std::filesystem::create_directories(cacheBase);

        const std::filesystem::path binPath = makeShaderBinCachePath("custom", h);
        CustomShaderPair binPair{};
        if (tryLoadLinkedShaderPairFromBin(binPath, h, pcRange, binPair)) {
            customShaderCache.emplace(h, binPair);
            return binPair;
        }

        char hexBuf[32];
        std::snprintf(hexBuf, sizeof(hexBuf), "%016llx", static_cast<unsigned long long>(h));
        const std::filesystem::path srcPath = cacheBase / (std::string("custom_") + hexBuf + ".slang");
        const std::filesystem::path vertSpvPath = cacheBase / (std::string("custom_") + hexBuf + "_vert.spv");
        const std::filesystem::path fragSpvPath = cacheBase / (std::string("custom_") + hexBuf + "_frag.spv");

        auto readBinary = [](const std::filesystem::path& p) -> std::vector<std::uint8_t> {
            std::ifstream ifs(p, std::ios::binary | std::ios::ate);
            if (!ifs.is_open()) return {};
            const auto sz = ifs.tellg();
            if (sz <= 0) return {};
            std::vector<std::uint8_t> buf(static_cast<std::size_t>(sz));
            ifs.seekg(0);
            ifs.read(reinterpret_cast<char*>(buf.data()), sz);
            return buf;
        };

        std::vector<std::uint8_t> vertSpv = readBinary(vertSpvPath);
        std::vector<std::uint8_t> fragSpv = readBinary(fragSpvPath);

        if (vertSpv.empty() || fragSpv.empty()) {
            {
                std::ofstream ofs(srcPath, std::ios::binary | std::ios::trunc);
                ofs.write(expandedSource.data(), static_cast<std::streamsize>(expandedSource.size()));
            }

            std::filesystem::path slangcPath = std::filesystem::current_path() / "third_party/slang/bin/slangc";
#ifdef STUCANVAS_SOURCE_DIR
            if (!std::filesystem::exists(slangcPath)) {
                slangcPath = std::filesystem::path(STUCANVAS_SOURCE_DIR) / "third_party/slang/bin/slangc";
            }
#endif
            if (!std::filesystem::exists(slangcPath)) {
                char exeBuf[4096]{};
                const ssize_t exeLen = ::readlink("/proc/self/exe", exeBuf, sizeof(exeBuf) - 1U);
                if (exeLen > 0) {
                    const auto exeDir = std::filesystem::path(std::string_view(exeBuf, static_cast<std::size_t>(exeLen))).parent_path();
                    const auto candidate = exeDir / "slangc";
                    if (std::filesystem::exists(candidate)) {
                        slangcPath = candidate;
                    }
                }
            }
            if (!std::filesystem::exists(slangcPath)) {
                slangcPath = "slangc";
            }

            auto compileStage = [&](const char* stage, const char* entry, const std::filesystem::path& outSpv) {
                int pipeFds[2]{-1, -1};
                if (::pipe(pipeFds) != 0) {
                    throw std::runtime_error("CustomShaderArtNode: pipe() failed");
                }
                const pid_t pid = ::fork();
                if (pid == 0) {
                    ::close(pipeFds[0]);
                    ::dup2(pipeFds[1], STDOUT_FILENO);
                    ::dup2(pipeFds[1], STDERR_FILENO);
                    ::close(pipeFds[1]);
                    const std::string slangcStr = slangcPath.string();
                    const std::string srcStr = srcPath.string();
                    const std::string outStr = outSpv.string();
                    char* const argv[] = {
                        const_cast<char*>(slangcStr.c_str()),
                        const_cast<char*>(srcStr.c_str()),
                        const_cast<char*>("-target"),
                        const_cast<char*>("spirv"),
                        const_cast<char*>("-profile"),
                        const_cast<char*>("spirv_1_5"),
                        const_cast<char*>("-entry"),
                        const_cast<char*>(entry),
                        const_cast<char*>("-stage"),
                        const_cast<char*>(stage),
                        const_cast<char*>("-o"),
                        const_cast<char*>(outStr.c_str()),
                        nullptr
                    };
                    ::execvp(slangcStr.c_str(), argv);
                    ::_exit(127);
                }
                ::close(pipeFds[1]);
                std::string diag;
                char buf[512];
                ssize_t nRead = 0;
                while ((nRead = ::read(pipeFds[0], buf, sizeof(buf))) > 0) {
                    diag.append(buf, static_cast<std::size_t>(nRead));
                }
                ::close(pipeFds[0]);
                int status = 0;
                ::waitpid(pid, &status, 0);
                if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
                    throw std::runtime_error("CustomShaderArtNode Slang compile failed (" + std::string(stage) + "): " + diag);
                }
            };

            compileStage("vertex", "vertexMain", vertSpvPath);
            compileStage("fragment", "fragmentMain", fragSpvPath);
            vertSpv = readBinary(vertSpvPath);
            fragSpv = readBinary(fragSpvPath);
            if (vertSpv.empty() || fragSpv.empty()) {
                throw std::runtime_error("CustomShaderArtNode: compiled SPIR-V output missing");
            }
        }

        const CustomShaderPair pair = createLinkedShaderPairFromSpirv(
            vertSpv.data(), vertSpv.size(),
            fragSpv.data(), fragSpv.size(),
            pcRange,
            "CustomShaderArtNode: vkCreateShadersEXT failed");
        saveLinkedShaderPairToBin(binPath, h, pair);
        customShaderCache.emplace(h, pair);
        return pair;
    }

    VkShaderEXT compileOrGetCustomBlendShader(std::string_view slangSource) {
        if (slangSource.empty()) {
            return blendShader;
        }
        std::uint64_t h = 14695981039346656037ULL ^ 0xB1E4D51AULL;
        for (const char ch : slangSource) {
            h ^= static_cast<unsigned char>(ch);
            h *= 1099511628211ULL;
        }
        if (auto it = customBlendShaderCache.find(h); it != customBlendShaderCache.end()) {
            return it->second;
        }
        VkPushConstantRange pcRange{};
        pcRange.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
        pcRange.offset = 0;
        pcRange.size = 48;

        const std::string key = "blend_custom_" + std::to_string(h);
        const std::filesystem::path cacheDir = getShaderCacheDirPath();
        std::filesystem::create_directories(cacheDir);
        const std::filesystem::path srcPath = cacheDir / (key + ".slang");
        const std::filesystem::path spvPath = cacheDir / (key + ".comp.spv");

        auto readBinary = [](const std::filesystem::path& p) -> std::vector<std::uint8_t> {
            std::ifstream ifs(p, std::ios::binary | std::ios::ate);
            if (!ifs.is_open()) return {};
            const auto sz = ifs.tellg();
            if (sz <= 0) return {};
            std::vector<std::uint8_t> buf(static_cast<std::size_t>(sz));
            ifs.seekg(0, std::ios::beg);
            ifs.read(reinterpret_cast<char*>(buf.data()), sz);
            return buf;
        };

        std::vector<std::uint8_t> spv = readBinary(spvPath);
        if (spv.empty()) {
            {
                std::ofstream ofs(srcPath, std::ios::binary | std::ios::trunc);
                ofs.write(slangSource.data(), static_cast<std::streamsize>(slangSource.size()));
            }
            std::filesystem::path slangcPath = std::filesystem::current_path() / "third_party/slang/bin/slangc";
#ifdef STUCANVAS_SOURCE_DIR
            if (!std::filesystem::exists(slangcPath)) {
                slangcPath = std::filesystem::path(STUCANVAS_SOURCE_DIR) / "third_party/slang/bin/slangc";
            }
#endif
            if (!std::filesystem::exists(slangcPath)) {
                slangcPath = "slangc";
            }
            int pipeFds[2]{-1, -1};
            if (::pipe(pipeFds) != 0) {
                throw std::runtime_error("BlendCustomShader: pipe() failed");
            }
            const pid_t pid = ::fork();
            if (pid == 0) {
                ::close(pipeFds[0]);
                ::dup2(pipeFds[1], STDOUT_FILENO);
                ::dup2(pipeFds[1], STDERR_FILENO);
                ::close(pipeFds[1]);
                const std::string slangcStr = slangcPath.string();
                const std::string srcStr = srcPath.string();
                const std::string outStr = spvPath.string();
                char* const argv[] = {
                    const_cast<char*>(slangcStr.c_str()),
                    const_cast<char*>(srcStr.c_str()),
                    const_cast<char*>("-target"),
                    const_cast<char*>("spirv"),
                    const_cast<char*>("-profile"),
                    const_cast<char*>("spirv_1_5"),
                    const_cast<char*>("-entry"),
                    const_cast<char*>("computeMain"),
                    const_cast<char*>("-stage"),
                    const_cast<char*>("compute"),
                    const_cast<char*>("-o"),
                    const_cast<char*>(outStr.c_str()),
                    nullptr};
                ::execvp(slangcStr.c_str(), argv);
                ::_exit(127);
            }
            ::close(pipeFds[1]);
            std::string diag;
            char buf[512];
            ssize_t nRead = 0;
            while ((nRead = ::read(pipeFds[0], buf, sizeof(buf))) > 0) {
                diag.append(buf, static_cast<std::size_t>(nRead));
            }
            ::close(pipeFds[0]);
            int status = 0;
            ::waitpid(pid, &status, 0);
            if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
                throw std::runtime_error("BlendCustomShader Slang compile failed: " + diag);
            }
            spv = readBinary(spvPath);
            if (spv.empty()) {
                throw std::runtime_error("BlendCustomShader: compiled SPIR-V output missing");
            }
        }

        VkShaderEXT shader = createOrLoadComputeShader(
            key, spv.data(), spv.size(), blendDescLayout, pcRange,
            "BlendCustomShader: vkCreateShadersEXT failed");
        customBlendShaderCache.emplace(h, shader);
        return shader;
    }

    std::uint32_t gpuVendorId{0};
    std::uint32_t gpuDeviceId{0};
    std::uint32_t gpuDriverVersion{0};
    std::uint32_t gpuShaderBinaryVersion{0};
    std::array<std::uint8_t, VK_UUID_SIZE> gpuPipelineCacheUuid{};
    std::array<std::uint8_t, VK_UUID_SIZE> gpuShaderBinaryUuid{};
    bool enableShaderCache{true};

    GpuImageHandle dispatchVortexScene3D(
        std::uint32_t width,
        std::uint32_t height,
        const stucanvas::art::ArtStore* art,
        const ArtScene3DConfig& config);

    std::string configuredVortexOptixIrPath{};

    static void computeCreaseSplitCornerNormals(
        const double* pPtr,
        std::uint32_t vCount,
        const std::uint32_t* iPtr,
        std::uint32_t tCount,
        std::vector<float>& outCornerNormals) {
        outCornerNormals.resize(static_cast<std::size_t>(tCount) * 9U, 0.0f);
        if (vCount == 0 || tCount == 0 || pPtr == nullptr || iPtr == nullptr) {
            return;
        }
        std::vector<float> faceNormals(static_cast<std::size_t>(tCount) * 3U, 0.0f);
        std::vector<std::vector<std::uint32_t>> vertFaces(vCount);
        for (std::uint32_t t = 0; t < tCount; ++t) {
            const std::uint32_t i0 = iPtr[t * 3U + 0U];
            const std::uint32_t i1 = iPtr[t * 3U + 1U];
            const std::uint32_t i2 = iPtr[t * 3U + 2U];
            if (i0 >= vCount || i1 >= vCount || i2 >= vCount) continue;
            const float ax = static_cast<float>(pPtr[i1 * 3U + 0U] - pPtr[i0 * 3U + 0U]);
            const float ay = static_cast<float>(pPtr[i1 * 3U + 1U] - pPtr[i0 * 3U + 1U]);
            const float az = static_cast<float>(pPtr[i1 * 3U + 2U] - pPtr[i0 * 3U + 2U]);
            const float bx = static_cast<float>(pPtr[i2 * 3U + 0U] - pPtr[i0 * 3U + 0U]);
            const float by = static_cast<float>(pPtr[i2 * 3U + 1U] - pPtr[i0 * 3U + 1U]);
            const float bz = static_cast<float>(pPtr[i2 * 3U + 2U] - pPtr[i0 * 3U + 2U]);
            float nx = ay * bz - az * by;
            float ny = az * bx - ax * bz;
            float nz = ax * by - ay * bx;
            const float len = std::sqrt(nx * nx + ny * ny + nz * nz);
            if (len > 1e-12f) {
                nx /= len;
                ny /= len;
                nz /= len;
            } else {
                ny = 1.0f;
            }
            faceNormals[t * 3U + 0U] = nx;
            faceNormals[t * 3U + 1U] = ny;
            faceNormals[t * 3U + 2U] = nz;
            vertFaces[i0].push_back(t);
            vertFaces[i1].push_back(t);
            vertFaces[i2].push_back(t);
        }

        constexpr float kCreaseCos = 0.819152f; // cos(35 deg)
        for (std::uint32_t t = 0; t < tCount; ++t) {
            const float fnx = faceNormals[t * 3U + 0U];
            const float fny = faceNormals[t * 3U + 1U];
            const float fnz = faceNormals[t * 3U + 2U];
            for (std::uint32_t c = 0; c < 3U; ++c) {
                const std::uint32_t vi = iPtr[t * 3U + c];
                float snx = 0.0f, sny = 0.0f, snz = 0.0f;
                if (vi < vCount) {
                    for (const std::uint32_t adj : vertFaces[vi]) {
                        const float anx = faceNormals[adj * 3U + 0U];
                        const float any = faceNormals[adj * 3U + 1U];
                        const float anz = faceNormals[adj * 3U + 2U];
                        if (fnx * anx + fny * any + fnz * anz >= kCreaseCos) {
                            snx += anx;
                            sny += any;
                            snz += anz;
                        }
                    }
                }
                const float slen = std::sqrt(snx * snx + sny * sny + snz * snz);
                if (slen > 1e-12f) {
                    snx /= slen;
                    sny /= slen;
                    snz /= slen;
                } else {
                    snx = fnx;
                    sny = fny;
                    snz = fnz;
                }
                const std::size_t outIdx = (static_cast<std::size_t>(t) * 3U + c) * 3U;
                outCornerNormals[outIdx + 0U] = snx;
                outCornerNormals[outIdx + 1U] = sny;
                outCornerNormals[outIdx + 2U] = snz;
            }
        }
    }

    struct SubmittedBatch {
        std::uint64_t batchId{0};
        std::uint64_t epoch{0};
        std::vector<PendingTask> tasks{};
    };

    StuCanvas::utils::PinnedVector<ImageSlot, 1> images;
    std::vector<BufferSlot> buffers;
    std::vector<PresentWindowSlot> presentWindows;
    std::vector<PendingTask> pendingTasks;
    std::vector<RetiredGpuResources> retireQueue;
    std::uint64_t lastSubmittedSignal{0};
    std::atomic<std::uint64_t> currentEpoch{1};

    std::deque<SubmittedBatch> batchQueue;
    std::size_t batchQueueCapacity{1};
    std::uint64_t nextBatchId{0};
    std::uint64_t completedBatchId{0};
    std::mutex batchSyncMutex;
    std::condition_variable batchSyncCv;
    std::exception_ptr workerException{};
    std::atomic<bool> workerStopRequested{false};
    std::jthread gpuWorkerThread;

    explicit Impl(const GraphicsHubConfig& config)
        : enableShaderCache(config.enableShaderBinaryCache) {
        if (config.enableWindowPresentation) {
            if (!SDL_Init(SDL_INIT_VIDEO)) {
                throw std::runtime_error(
                    std::string("GraphicsHub: SDL_Init(SDL_INIT_VIDEO) failed: ") + SDL_GetError());
            }
            sdlInitialized = true;
        }
        std::uint32_t loaderApi = VK_API_VERSION_1_0;
        vkEnumerateInstanceVersion(&loaderApi);
        std::uint32_t apiVersion = config.vulkanApiVersion != 0
            ? config.vulkanApiVersion
            : std::min<std::uint32_t>(loaderApi, VK_API_VERSION_1_4);

        // Enumerate available instance layers
        std::uint32_t layerCount = 0;
        vkEnumerateInstanceLayerProperties(&layerCount, nullptr);
        std::vector<VkLayerProperties> availableLayers(layerCount);
        if (layerCount > 0) {
            vkEnumerateInstanceLayerProperties(&layerCount, availableLayers.data());
        }

        std::vector<const char*> enabledLayers;
        if (config.enableValidation) {
            for (const auto& layer : availableLayers) {
                if (std::strcmp(layer.layerName, kValidationLayerName) == 0) {
                    enabledLayers.push_back(kValidationLayerName);
                    validationActive = true;
                    break;
                }
            }
        }

        // Enumerate available instance extensions
        std::uint32_t extCount = 0;
        vkEnumerateInstanceExtensionProperties(nullptr, &extCount, nullptr);
        std::vector<VkExtensionProperties> availableExts(extCount);
        if (extCount > 0) {
            vkEnumerateInstanceExtensionProperties(nullptr, &extCount, availableExts.data());
        }

        std::vector<const char*> enabledInstanceExts;
        bool hasDebugUtils = false;
        if (config.enableValidation) {
            for (const auto& ext : availableExts) {
                if (std::strcmp(ext.extensionName, VK_EXT_DEBUG_UTILS_EXTENSION_NAME) == 0) {
                    enabledInstanceExts.push_back(VK_EXT_DEBUG_UTILS_EXTENSION_NAME);
                    hasDebugUtils = true;
                    break;
                }
            }
        }
        if (sdlInitialized) {
            Uint32 sdlExtCount = 0;
            const char* const* sdlExts = SDL_Vulkan_GetInstanceExtensions(&sdlExtCount);
            if (sdlExts == nullptr || sdlExtCount == 0) {
                cleanup();
                throw std::runtime_error(
                    std::string("GraphicsHub: SDL_Vulkan_GetInstanceExtensions failed: ") + SDL_GetError());
            }
            for (Uint32 i = 0; i < sdlExtCount; ++i) {
                const char* extName = sdlExts[i];
                bool alreadyAdded = false;
                for (const char* existing : enabledInstanceExts) {
                    if (std::strcmp(existing, extName) == 0) {
                        alreadyAdded = true;
                        break;
                    }
                }
                if (!alreadyAdded) {
                    enabledInstanceExts.push_back(extName);
                }
            }
        }

        VkApplicationInfo appInfo{};
        appInfo.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
        appInfo.pApplicationName = "StuCanvas";
        appInfo.applicationVersion = VK_MAKE_VERSION(1, 0, 0);
        appInfo.pEngineName = "StuCanvasGraphicsHub";
        appInfo.engineVersion = VK_MAKE_VERSION(1, 0, 0);
        appInfo.apiVersion = apiVersion;

        VkInstanceCreateInfo instInfo{};
        instInfo.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
        instInfo.pApplicationInfo = &appInfo;
        instInfo.enabledLayerCount = static_cast<std::uint32_t>(enabledLayers.size());
        instInfo.ppEnabledLayerNames = enabledLayers.empty() ? nullptr : enabledLayers.data();
        instInfo.enabledExtensionCount = static_cast<std::uint32_t>(enabledInstanceExts.size());
        instInfo.ppEnabledExtensionNames = enabledInstanceExts.empty() ? nullptr : enabledInstanceExts.data();

        VkDebugUtilsMessengerCreateInfoEXT debugInfo{};
        if (hasDebugUtils) {
            debugInfo.sType = VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT;
            debugInfo.messageSeverity =
                VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT |
                VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
            debugInfo.messageType =
                VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT |
                VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT |
                VK_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT;
            debugInfo.pfnUserCallback = &debugMessengerCallback;
            debugInfo.pUserData = &validationErrorCount;
            instInfo.pNext = &debugInfo;
        }

        if (vkCreateInstance(&instInfo, nullptr, &instance) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreateInstance failed");
        }

        if (hasDebugUtils) {
            auto createMessenger = reinterpret_cast<PFN_vkCreateDebugUtilsMessengerEXT>(
                vkGetInstanceProcAddr(instance, "vkCreateDebugUtilsMessengerEXT"));
            if (createMessenger != nullptr &&
                createMessenger(instance, &debugInfo, nullptr, &debugMessenger) == VK_SUCCESS) {
                messengerActive = true;
            }
        }

        // Pick best physical device
        std::uint32_t physCount = 0;
        vkEnumeratePhysicalDevices(instance, &physCount, nullptr);
        if (physCount == 0) {
            cleanup();
            throw std::runtime_error("GraphicsHub: no Vulkan physical devices found");
        }
        std::vector<VkPhysicalDevice> physDevices(physCount);
        vkEnumeratePhysicalDevices(instance, &physCount, physDevices.data());

        int bestScore = -1;
        for (VkPhysicalDevice candidate : physDevices) {
            VkPhysicalDeviceProperties props{};
            vkGetPhysicalDeviceProperties(candidate, &props);

            std::uint32_t qfCount = 0;
            vkGetPhysicalDeviceQueueFamilyProperties(candidate, &qfCount, nullptr);
            std::vector<VkQueueFamilyProperties> qfs(qfCount);
            vkGetPhysicalDeviceQueueFamilyProperties(candidate, &qfCount, qfs.data());

            std::uint32_t gfxFamily = UINT32_MAX;
            std::uint32_t vidEncFamily = UINT32_MAX;
            std::uint32_t vidEncCount = 0;
            for (std::uint32_t i = 0; i < qfCount; ++i) {
                if (gfxFamily == UINT32_MAX && (qfs[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) != 0) {
                    gfxFamily = i;
                }
                if (vidEncFamily == UINT32_MAX && (qfs[i].queueFlags & VK_QUEUE_VIDEO_ENCODE_BIT_KHR) != 0) {
                    vidEncFamily = i;
                    vidEncCount = qfs[i].queueCount;
                }
            }
            if (gfxFamily == UINT32_MAX) {
                continue;
            }

            int score = 10;
            if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) {
                score += 1000;
            } else if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU) {
                score += 100;
            }
            if (score > bestScore) {
                bestScore = score;
                physicalDevice = candidate;
                graphicsQueueFamily = gfxFamily;
                videoEncodeQueueFamily = vidEncFamily;
                videoEncodeQueueCount = vidEncCount;
                deviceNameStr = props.deviceName;
                gpuVendorId = props.vendorID;
                gpuDeviceId = props.deviceID;
                gpuDriverVersion = props.driverVersion;
                apiVersion = std::min(apiVersion, props.apiVersion);
                vulkanApiVersion = apiVersion;
            }
        }

        if (physicalDevice == VK_NULL_HANDLE) {
            cleanup();
            throw std::runtime_error("GraphicsHub: no physical device with graphics queue found");
        }

        {
            VkPhysicalDeviceShaderObjectPropertiesEXT shaderObjProps{};
            shaderObjProps.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SHADER_OBJECT_PROPERTIES_EXT;
            VkPhysicalDeviceProperties2 props2{};
            props2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2;
            props2.pNext = &shaderObjProps;
            vkGetPhysicalDeviceProperties2(physicalDevice, &props2);
            std::memcpy(gpuPipelineCacheUuid.data(), props2.properties.pipelineCacheUUID, VK_UUID_SIZE);
            std::memcpy(gpuShaderBinaryUuid.data(), shaderObjProps.shaderBinaryUUID, VK_UUID_SIZE);
            gpuShaderBinaryVersion = shaderObjProps.shaderBinaryVersion;
        }

        std::uint32_t devExtCount = 0;
        vkEnumerateDeviceExtensionProperties(physicalDevice, nullptr, &devExtCount, nullptr);
        std::vector<VkExtensionProperties> availableDevExts(devExtCount);
        if (devExtCount > 0) {
            vkEnumerateDeviceExtensionProperties(physicalDevice, nullptr, &devExtCount, availableDevExts.data());
        }

        std::vector<const char*> enabledDevExts;
        bool hasVideoMaint1 = false;
        bool hasExtMem = false, hasExtMemFd = false, hasExtSem = false, hasExtSemFd = false;
        const std::array<const char*, 6> kDesiredVideoExts = {
            VK_KHR_VIDEO_QUEUE_EXTENSION_NAME,
            VK_KHR_VIDEO_ENCODE_QUEUE_EXTENSION_NAME,
            VK_KHR_VIDEO_ENCODE_H264_EXTENSION_NAME,
            VK_KHR_VIDEO_ENCODE_H265_EXTENSION_NAME,
            VK_KHR_VIDEO_ENCODE_AV1_EXTENSION_NAME,
            VK_KHR_VIDEO_MAINTENANCE_1_EXTENSION_NAME,
        };
        for (const auto& ext : availableDevExts) {
            if (std::strcmp(ext.extensionName, VK_EXT_SHADER_OBJECT_EXTENSION_NAME) == 0) {
                enabledDevExts.push_back(VK_EXT_SHADER_OBJECT_EXTENSION_NAME);
                shaderObjectEnabled = true;
            } else if (std::strcmp(ext.extensionName, VK_EXT_EXTERNAL_MEMORY_HOST_EXTENSION_NAME) == 0) {
                enabledDevExts.push_back(VK_EXT_EXTERNAL_MEMORY_HOST_EXTENSION_NAME);
                externalMemoryHostEnabled = true;
            } else if (std::strcmp(ext.extensionName, VK_KHR_EXTERNAL_MEMORY_EXTENSION_NAME) == 0) {
                enabledDevExts.push_back(VK_KHR_EXTERNAL_MEMORY_EXTENSION_NAME);
                hasExtMem = true;
            } else if (std::strcmp(ext.extensionName, VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME) == 0) {
                enabledDevExts.push_back(VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME);
                hasExtMemFd = true;
            } else if (std::strcmp(ext.extensionName, VK_KHR_EXTERNAL_SEMAPHORE_EXTENSION_NAME) == 0) {
                enabledDevExts.push_back(VK_KHR_EXTERNAL_SEMAPHORE_EXTENSION_NAME);
                hasExtSem = true;
            } else if (std::strcmp(ext.extensionName, VK_KHR_EXTERNAL_SEMAPHORE_FD_EXTENSION_NAME) == 0) {
                enabledDevExts.push_back(VK_KHR_EXTERNAL_SEMAPHORE_FD_EXTENSION_NAME);
                hasExtSemFd = true;
            } else if (sdlInitialized && std::strcmp(ext.extensionName, VK_KHR_SWAPCHAIN_EXTENSION_NAME) == 0) {
                enabledDevExts.push_back(VK_KHR_SWAPCHAIN_EXTENSION_NAME);
                windowPresentationEnabled = true;
            } else {
                for (const char* vext : kDesiredVideoExts) {
                    if (std::strcmp(ext.extensionName, vext) == 0) {
                        enabledDevExts.push_back(vext);
                        if (std::strcmp(vext, VK_KHR_VIDEO_MAINTENANCE_1_EXTENSION_NAME) == 0) {
                            hasVideoMaint1 = true;
                        }
                        break;
                    }
                }
            }
        }
        externalInteropEnabled = hasExtMem && hasExtMemFd && hasExtSem && hasExtSemFd;
        if (sdlInitialized && !windowPresentationEnabled) {
            cleanup();
            throw std::runtime_error("GraphicsHub: VK_KHR_swapchain extension not supported");
        }

        const float queuePriority = 1.0f;
        std::vector<VkDeviceQueueCreateInfo> queueInfos;
        {
            VkDeviceQueueCreateInfo q{};
            q.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
            q.queueFamilyIndex = graphicsQueueFamily;
            q.queueCount = 1;
            q.pQueuePriorities = &queuePriority;
            queueInfos.push_back(q);
        }
        if (videoEncodeQueueFamily != UINT32_MAX && videoEncodeQueueFamily != graphicsQueueFamily) {
            VkDeviceQueueCreateInfo q{};
            q.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
            q.queueFamilyIndex = videoEncodeQueueFamily;
            q.queueCount = 1;
            q.pQueuePriorities = &queuePriority;
            queueInfos.push_back(q);
        }

        VkPhysicalDeviceVideoMaintenance1FeaturesKHR videoMaint1Feat{};
        videoMaint1Feat.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VIDEO_MAINTENANCE_1_FEATURES_KHR;
        videoMaint1Feat.videoMaintenance1 = VK_TRUE;

        VkPhysicalDeviceShaderObjectFeaturesEXT shaderObjFeat{};
        shaderObjFeat.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SHADER_OBJECT_FEATURES_EXT;
        shaderObjFeat.shaderObject = VK_TRUE;
        if (hasVideoMaint1) {
            shaderObjFeat.pNext = &videoMaint1Feat;
        }

        VkPhysicalDeviceVulkan13Features vk13Feat{};
        vk13Feat.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES;
        vk13Feat.synchronization2 = VK_TRUE;
        vk13Feat.dynamicRendering = VK_TRUE;
        if (shaderObjectEnabled) {
            vk13Feat.pNext = &shaderObjFeat;
        } else if (hasVideoMaint1) {
            vk13Feat.pNext = &videoMaint1Feat;
        }

        VkPhysicalDeviceVulkan12Features vk12Feat{};
        vk12Feat.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES;
        vk12Feat.timelineSemaphore = VK_TRUE;
        vk12Feat.bufferDeviceAddress = VK_TRUE;
        vk12Feat.pNext = &vk13Feat;

        VkPhysicalDeviceFeatures2 features2{};
        features2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
        features2.features.shaderStorageImageReadWithoutFormat = VK_TRUE;
        features2.features.shaderStorageImageWriteWithoutFormat = VK_TRUE;
        features2.pNext = &vk12Feat;

        VkDeviceCreateInfo devInfo{};
        devInfo.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
        devInfo.pNext = &features2;
        devInfo.queueCreateInfoCount = static_cast<std::uint32_t>(queueInfos.size());
        devInfo.pQueueCreateInfos = queueInfos.data();
        devInfo.enabledExtensionCount = static_cast<std::uint32_t>(enabledDevExts.size());
        devInfo.ppEnabledExtensionNames = enabledDevExts.empty() ? nullptr : enabledDevExts.data();

        if (vkCreateDevice(physicalDevice, &devInfo, nullptr, &device) != VK_SUCCESS) {
            cleanup();
            throw std::runtime_error("GraphicsHub: vkCreateDevice failed");
        }

        vkGetDeviceQueue(device, graphicsQueueFamily, 0, &graphicsQueue);

        VkSemaphoreTypeCreateInfo semTypeInfo{};
        semTypeInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_TYPE_CREATE_INFO;
        semTypeInfo.semaphoreType = VK_SEMAPHORE_TYPE_TIMELINE;
        semTypeInfo.initialValue = 0;
        VkSemaphoreCreateInfo semInfo{};
        semInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
        semInfo.pNext = &semTypeInfo;
        if (vkCreateSemaphore(device, &semInfo, nullptr, &timelineSemaphore) != VK_SUCCESS) {
            cleanup();
            throw std::runtime_error("GraphicsHub: vkCreateSemaphore (timeline) failed");
        }

        if (shaderObjectEnabled) {
            pfnCreateShaders = reinterpret_cast<PFN_vkCreateShadersEXT>(
                vkGetDeviceProcAddr(device, "vkCreateShadersEXT"));
            pfnGetShaderBinaryData = reinterpret_cast<PFN_vkGetShaderBinaryDataEXT>(
                vkGetDeviceProcAddr(device, "vkGetShaderBinaryDataEXT"));
            pfnDestroyShader = reinterpret_cast<PFN_vkDestroyShaderEXT>(
                vkGetDeviceProcAddr(device, "vkDestroyShaderEXT"));
            pfnCmdBindShaders = reinterpret_cast<PFN_vkCmdBindShadersEXT>(
                vkGetDeviceProcAddr(device, "vkCmdBindShadersEXT"));
            pfnCmdSetPolygonModeEXT = reinterpret_cast<PFN_vkCmdSetPolygonModeEXT>(
                vkGetDeviceProcAddr(device, "vkCmdSetPolygonModeEXT"));
            pfnCmdSetRasterizationSamplesEXT = reinterpret_cast<PFN_vkCmdSetRasterizationSamplesEXT>(
                vkGetDeviceProcAddr(device, "vkCmdSetRasterizationSamplesEXT"));
            pfnCmdSetSampleMaskEXT = reinterpret_cast<PFN_vkCmdSetSampleMaskEXT>(
                vkGetDeviceProcAddr(device, "vkCmdSetSampleMaskEXT"));
            pfnCmdSetAlphaToCoverageEnableEXT = reinterpret_cast<PFN_vkCmdSetAlphaToCoverageEnableEXT>(
                vkGetDeviceProcAddr(device, "vkCmdSetAlphaToCoverageEnableEXT"));
            pfnCmdSetColorBlendEnableEXT = reinterpret_cast<PFN_vkCmdSetColorBlendEnableEXT>(
                vkGetDeviceProcAddr(device, "vkCmdSetColorBlendEnableEXT"));
            pfnCmdSetColorBlendEquationEXT = reinterpret_cast<PFN_vkCmdSetColorBlendEquationEXT>(
                vkGetDeviceProcAddr(device, "vkCmdSetColorBlendEquationEXT"));
            pfnCmdSetColorWriteMaskEXT = reinterpret_cast<PFN_vkCmdSetColorWriteMaskEXT>(
                vkGetDeviceProcAddr(device, "vkCmdSetColorWriteMaskEXT"));
            pfnCmdSetVertexInputEXT = reinterpret_cast<PFN_vkCmdSetVertexInputEXT>(
                vkGetDeviceProcAddr(device, "vkCmdSetVertexInputEXT"));
            if (pfnCreateShaders == nullptr || pfnGetShaderBinaryData == nullptr ||
                pfnDestroyShader == nullptr || pfnCmdBindShaders == nullptr) {
                shaderObjectEnabled = false;
            }
        }
        if (externalMemoryHostEnabled) {
            pfnGetMemoryHostPointerPropertiesEXT = reinterpret_cast<PFN_vkGetMemoryHostPointerPropertiesEXT>(
                vkGetDeviceProcAddr(device, "vkGetMemoryHostPointerPropertiesEXT"));
            VkPhysicalDeviceExternalMemoryHostPropertiesEXT hostProps{};
            hostProps.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_EXTERNAL_MEMORY_HOST_PROPERTIES_EXT;
            VkPhysicalDeviceProperties2 props2{};
            props2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2;
            props2.pNext = &hostProps;
            vkGetPhysicalDeviceProperties2(physicalDevice, &props2);
            if (hostProps.minImportedHostPointerAlignment > 0U) {
                minImportedHostPointerAlignment = static_cast<std::size_t>(hostProps.minImportedHostPointerAlignment);
            }
            if (pfnGetMemoryHostPointerPropertiesEXT == nullptr) {
                externalMemoryHostEnabled = false;
            }
        }

        if (!config.cacheDirectory.empty()) {
            cacheDirStr = config.cacheDirectory;
        } else {
            struct passwd pw{};
            struct passwd* pwPtr = nullptr;
            std::array<char, 4096> pwBuf{};
            if (::getpwuid_r(::getuid(), &pw, pwBuf.data(), pwBuf.size(), &pwPtr) == 0 &&
                pwPtr != nullptr && pwPtr->pw_dir != nullptr && pwPtr->pw_dir[0] != '\0') {
                cacheDirStr = (std::filesystem::path(pwPtr->pw_dir) / ".StuCanvas" / "cache").string();
            } else {
                cacheDirStr = (std::filesystem::current_path() / ".StuCanvas" / "cache").string();
            }
        }
        if (externalInteropEnabled) {
            pfnGetMemoryFdKHR = reinterpret_cast<PFN_vkGetMemoryFdKHR>(
                vkGetDeviceProcAddr(device, "vkGetMemoryFdKHR"));
            pfnGetSemaphoreFdKHR = reinterpret_cast<PFN_vkGetSemaphoreFdKHR>(
                vkGetDeviceProcAddr(device, "vkGetSemaphoreFdKHR"));
            if (!pfnGetMemoryFdKHR || !pfnGetSemaphoreFdKHR) {
                externalInteropEnabled = false;
            }
        }
        configuredVortexOptixIrPath = config.vortexOptixIrPath;

        if (shaderObjectEnabled) {
            initBlendPipeline();
            initNv12Pipeline();
            initVectorPipelines();
        }

        if (videoEncodeQueueFamily != UINT32_MAX && videoEncodeQueueCount > 0) {
            detail::ffmpeg::FfmpegVulkanInitInfo ffInfo{};
            ffInfo.instance = instance;
            ffInfo.physicalDevice = physicalDevice;
            ffInfo.device = device;
            ffInfo.graphicsQueueFamily = graphicsQueueFamily;
            ffInfo.graphicsQueueCount = 1;
            ffInfo.videoEncodeQueueFamily = videoEncodeQueueFamily;
            ffInfo.videoEncodeQueueCount = 1;
            ffInfo.instanceExtensions = enabledInstanceExts;
            ffInfo.deviceExtensions = enabledDevExts;
            ffmpegCtx = std::make_unique<detail::ffmpeg::FfmpegVulkanEncoderContext>(ffInfo);
        }

        VkCommandPoolCreateInfo poolInfo{};
        poolInfo.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
        poolInfo.queueFamilyIndex = graphicsQueueFamily;
        poolInfo.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
        if (vkCreateCommandPool(device, &poolInfo, nullptr, &commandPool) != VK_SUCCESS) {
            cleanup();
            throw std::runtime_error("GraphicsHub: vkCreateCommandPool failed");
        }

        if (detail::vma::createAllocator(apiVersion, physicalDevice, device, instance, &allocator) != VK_SUCCESS) {
            cleanup();
            throw std::runtime_error("GraphicsHub: vmaCreateAllocator failed");
        }

        skiaAllocator = sk_make_sp<SkiaVmaAllocator>(allocator);

        auto getProc = [](const char* procName, VkInstance inst, VkDevice dev) -> PFN_vkVoidFunction {
            if (dev != VK_NULL_HANDLE) {
                return vkGetDeviceProcAddr(dev, procName);
            }
            return vkGetInstanceProcAddr(inst, procName);
        };

        vkExtensions.init(getProc,
                          instance,
                          physicalDevice,
                          static_cast<uint32_t>(enabledInstanceExts.size()),
                          enabledInstanceExts.empty() ? nullptr : enabledInstanceExts.data(),
                          static_cast<uint32_t>(enabledDevExts.size()),
                          enabledDevExts.empty() ? nullptr : enabledDevExts.data());

        skgpu::VulkanBackendContext backendCtx{};
        backendCtx.fInstance = instance;
        backendCtx.fPhysicalDevice = physicalDevice;
        backendCtx.fDevice = device;
        backendCtx.fQueue = graphicsQueue;
        backendCtx.fGraphicsQueueIndex = graphicsQueueFamily;
        backendCtx.fMaxAPIVersion = apiVersion;
        backendCtx.fVkExtensions = &vkExtensions;
        backendCtx.fDeviceFeatures2 = &features2;
        backendCtx.fMemoryAllocator = skiaAllocator;
        backendCtx.fGetProc = getProc;

        grContext = GrDirectContexts::MakeVulkan(backendCtx);
        if (!grContext) {
            cleanup();
            throw std::runtime_error("GraphicsHub: GrDirectContexts::MakeVulkan failed");
        }

        batchQueueCapacity = std::max<std::size_t>(1, config.maxFramesInFlight);
        gpuWorkerThread = std::jthread([this](std::stop_token) {
            runGpuWorker();
        });
    }

    ~Impl() {
        stopGpuWorker();
        cleanup();
        vortexRenderer.reset();
    }

    static constexpr std::uint64_t kMaxIdlePoolBytes = 256ULL * 1024ULL * 1024ULL;

    static std::uint64_t estimateSlotBytes(const ImageSlot& slot) noexcept {
        if (!slot.alive) {
            return 0;
        }
        const std::uint64_t pixels = static_cast<std::uint64_t>(slot.width) * slot.height;
        const std::uint64_t samples = std::max<std::uint64_t>(1, slot.msaaSamples);
        std::uint64_t bytes = pixels * 4ULL * samples;
        if (slot.depthImage != VK_NULL_HANDLE) {
            bytes += pixels * 4ULL * samples;
        }
        return bytes;
    }

    void destroyImageSlot(ImageSlot& slot) noexcept {
        if (slot.vortexDoneSemFd >= 0) {
            ::close(slot.vortexDoneSemFd);
            slot.vortexDoneSemFd = -1;
        }
        if (slot.vortexDoneSem != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroySemaphore(device, slot.vortexDoneSem, nullptr);
            slot.vortexDoneSem = VK_NULL_HANDLE;
        }
        if (slot.exportedMemoryFd >= 0) {
            ::close(slot.exportedMemoryFd);
            slot.exportedMemoryFd = -1;
        }
        if (slot.dedicatedMemory != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            if (slot.image != VK_NULL_HANDLE) {
                vkDestroyImage(device, slot.image, nullptr);
                slot.image = VK_NULL_HANDLE;
            }
            vkFreeMemory(device, slot.dedicatedMemory, nullptr);
            slot.dedicatedMemory = VK_NULL_HANDLE;
        } else if (allocator != nullptr && slot.image != VK_NULL_HANDLE) {
            detail::vma::destroyImage(allocator, slot.image, slot.allocation);
        }
        if (allocator != nullptr && slot.depthImage != VK_NULL_HANDLE) {
            detail::vma::destroyImage(allocator, slot.depthImage, slot.depthAllocation);
        }
        const std::uint32_t nextGen = slot.generation + 1U;
        slot = ImageSlot{};
        slot.generation = nextGen;
    }

    GpuImageHandle makeImageHandle(std::size_t slotIdx, std::uint32_t generation) {
        std::weak_ptr<Impl> weakSelf = weak_from_this();
        std::shared_ptr<const void> owner(
            this,
            [weakSelf, slotIdx, generation](const void*) noexcept {
                if (auto self = weakSelf.lock()) {
                    std::lock_guard<std::mutex> lock(self->poolMutex);
                    if (slotIdx < self->images.size()) {
                        auto& s = self->images[slotIdx];
                        if (s.alive && s.generation == generation) {
                            s.inPool = true;
                            s.pendingWrite = false;
                            s.lastUsedEpoch = self->currentEpoch;
                        }
                    }
                }
            });
        return GpuImageHandle{
            static_cast<std::uint32_t>(slotIdx + 1),
            generation,
            std::move(owner),
        };
    }

    void reclaimCompleted(bool forceAll) noexcept {
        if (device == VK_NULL_HANDLE) {
            return;
        }
        std::uint64_t completed = 0;
        if (!forceAll && timelineSemaphore != VK_NULL_HANDLE) {
            vkGetSemaphoreCounterValue(device, timelineSemaphore, &completed);
        } else if (forceAll) {
            completed = UINT64_MAX;
        }

        std::vector<RetiredGpuResources> remaining;
        std::vector<RetiredGpuResources> finished;
        remaining.reserve(retireQueue.size());
        for (auto& r : retireQueue) {
            if (!forceAll && r.signalValue > completed) {
                remaining.push_back(std::move(r));
                continue;
            }
            if (r.cmd != VK_NULL_HANDLE) {
                vkFreeCommandBuffers(device, commandPool, 1, &r.cmd);
            }
            if (r.ownsDescPool && r.descPool != VK_NULL_HANDLE) {
                vkDestroyDescriptorPool(device, r.descPool, nullptr);
            } else if (r.descSet != VK_NULL_HANDLE) {
                vkFreeDescriptorSets(device, r.descPool != VK_NULL_HANDLE ? r.descPool : blendDescPool, 1, &r.descSet);
            }
            for (VkImageView v : r.views) {
                if (v != VK_NULL_HANDLE) {
                    vkDestroyImageView(device, v, nullptr);
                }
            }
            if (r.fb != VK_NULL_HANDLE) {
                vkDestroyFramebuffer(device, r.fb, nullptr);
            }
            if (r.layerBuf != VK_NULL_HANDLE && allocator != nullptr) {
                detail::vma::destroyBuffer(allocator, r.layerBuf, r.layerAlloc);
            }
            if (allocator != nullptr) {
                for (auto& [ebuf, ealloc] : r.extraBuffers) {
                    if (ebuf != VK_NULL_HANDLE) {
                        detail::vma::destroyBuffer(allocator, ebuf, ealloc);
                    }
                }
            }
            finished.push_back(std::move(r));
        }
        retireQueue = std::move(remaining);
        // Drop pinnedHandles outside poolMutex so refcount-0 deleters return slots to inPool immediately.
        finished.clear();

        std::lock_guard<std::mutex> lock(poolMutex);
        std::uint64_t idlePoolBytes = 0;
        for (auto& slot : images) {
            if (!slot.alive || !slot.inPool || slot.pendingWrite) {
                continue;
            }
            if (slot.lastSignalVal <= completed &&
                (forceAll || (currentEpoch.load(std::memory_order_relaxed) >= slot.lastUsedEpoch + 600U))) {
                destroyImageSlot(slot);
            } else if (slot.lastSignalVal <= completed) {
                idlePoolBytes += estimateSlotBytes(slot);
            }
        }
        if (!forceAll && idlePoolBytes > kMaxIdlePoolBytes) {
            std::vector<std::size_t> idleCandidates;
            for (std::size_t i = 0; i < images.size(); ++i) {
                const auto& slot = images[i];
                if (slot.alive && slot.inPool && !slot.pendingWrite && slot.lastSignalVal <= completed) {
                    idleCandidates.push_back(i);
                }
            }
            std::sort(idleCandidates.begin(), idleCandidates.end(), [&](std::size_t a, std::size_t b) {
                return images[a].lastUsedEpoch < images[b].lastUsedEpoch;
            });
            for (std::size_t idx : idleCandidates) {
                if (idlePoolBytes <= kMaxIdlePoolBytes) {
                    break;
                }
                const std::uint64_t freed = estimateSlotBytes(images[idx]);
                destroyImageSlot(images[idx]);
                idlePoolBytes = (idlePoolBytes > freed) ? (idlePoolBytes - freed) : 0;
            }
        }
        for (auto& bslot : buffers) {
            if (!bslot.alive || !bslot.inPool) {
                continue;
            }
            if (bslot.lastSignalVal <= completed &&
                (forceAll || (currentEpoch.load(std::memory_order_relaxed) >= bslot.lastUsedEpoch + 64U))) {
                if (allocator != nullptr && bslot.buffer != VK_NULL_HANDLE) {
                    detail::vma::destroyBuffer(allocator, bslot.buffer, bslot.allocation);
                }
                bslot = BufferSlot{};
            }
        }
    }

    void stopGpuWorker() noexcept {
        {
            std::lock_guard lock(batchSyncMutex);
            workerStopRequested.store(true, std::memory_order_release);
        }
        batchSyncCv.notify_all();
        if (gpuWorkerThread.joinable()) {
            gpuWorkerThread.join();
        }
        batchQueue.clear();
    }

    void drainGpuWorker() {
        if (std::this_thread::get_id() == gpuWorkerThread.get_id()) {
            throw std::logic_error("GraphicsHub: cannot call blocking wait/readback from inside gpuWorkerThread callback");
        }
        std::unique_lock<std::mutex> lk(batchSyncMutex);
        const std::uint64_t targetBatch = nextBatchId;
        batchSyncCv.wait(lk, [&]() {
            return completedBatchId >= targetBatch || workerStopRequested.load(std::memory_order_acquire);
        });
        if (workerException) {
            std::exception_ptr err = workerException;
            workerException = nullptr;
            std::rethrow_exception(err);
        }
    }

    void waitTimelineCounter(std::uint64_t value) {
        if (value == 0 || timelineSemaphore == VK_NULL_HANDLE) {
            return;
        }
        VkSemaphoreWaitInfo waitInfo{};
        waitInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_WAIT_INFO;
        waitInfo.semaphoreCount = 1;
        waitInfo.pSemaphores = &timelineSemaphore;
        waitInfo.pValues = &value;
        if (vkWaitSemaphores(device, &waitInfo, UINT64_MAX) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub::waitTimeline: vkWaitSemaphores failed");
        }
    }

    void runGpuWorker() noexcept {
        for (;;) {
            SubmittedBatch batch{};
            {
                std::unique_lock lock(batchSyncMutex);
                batchSyncCv.wait(lock, [&] {
                    return workerStopRequested.load(std::memory_order_acquire) || !batchQueue.empty();
                });
                if (workerStopRequested.load(std::memory_order_acquire)) break;
                batch = std::move(batchQueue.front());
                batchQueue.pop_front();
            }
            batchSyncCv.notify_all();
            std::exception_ptr err;
            try {
                executeBatch(batch);
            } catch (...) {
                err = std::current_exception();
            }
            {
                std::lock_guard<std::mutex> lk(batchSyncMutex);
                if (err && !workerException) {
                    workerException = err;
                }
                completedBatchId = std::max(completedBatchId, batch.batchId);
            }
            batchSyncCv.notify_all();
        }
    }

    void executeBatch(SubmittedBatch& batch);

    void cleanup() noexcept {
        stopGpuWorker();
        pendingTasks.clear();
        if (ffmpegCtx) ffmpegCtx->drainAndStopWorkers();
        if (device != VK_NULL_HANDLE) {
            vkDeviceWaitIdle(device);
        }
        for (auto& ws : presentWindows) {
            if (ws.alive) {
                destroySwapchainResources(ws);
                if (ws.surface != VK_NULL_HANDLE && instance != VK_NULL_HANDLE) {
                    vkDestroySurfaceKHR(instance, ws.surface, nullptr);
                    ws.surface = VK_NULL_HANDLE;
                }
                if (ws.sdlWindow != nullptr) {
                    SDL_DestroyWindow(ws.sdlWindow);
                    ws.sdlWindow = nullptr;
                }
                ws = PresentWindowSlot{};
            }
        }
        presentWindows.clear();
        reclaimCompleted(true);
        if (grContext) {
            grContext->flushAndSubmit(GrSyncCpu::kYes);
            grContext->releaseResourcesAndAbandonContext();
            grContext.reset();
        }
        skiaAllocator.reset();

        if (allocator != VK_NULL_HANDLE) {
            for (auto& slot : images) {
                if (slot.alive) {
                    destroyImageSlot(slot);
                }
            }
            for (auto& slot : buffers) {
                if (slot.alive && slot.buffer != VK_NULL_HANDLE) {
                    detail::vma::destroyBuffer(allocator, slot.buffer, slot.allocation);
                    slot.alive = false;
                    slot.buffer = VK_NULL_HANDLE;
                    slot.allocation = VK_NULL_HANDLE;
                }
            }
            detail::vma::destroyAllocator(allocator);
            allocator = VK_NULL_HANDLE;
        }

        if (nv12Shader != VK_NULL_HANDLE && pfnDestroyShader != nullptr && device != VK_NULL_HANDLE) {
            pfnDestroyShader(device, nv12Shader, nullptr);
            nv12Shader = VK_NULL_HANDLE;
        }
        auto destroyScShader = [&](VkShaderEXT& sh) {
            if (sh != VK_NULL_HANDLE && pfnDestroyShader != nullptr && device != VK_NULL_HANDLE) {
                pfnDestroyShader(device, sh, nullptr);
                sh = VK_NULL_HANDLE;
            }
        };
        destroyScShader(vectorPointVert);
        destroyScShader(vectorPointFrag);
        destroyScShader(vectorLineVert);
        destroyScShader(vectorLineFrag);
        destroyScShader(vectorMeshVert);
        destroyScShader(vectorMeshFrag);
        destroyScShader(vectorPathFillVert);
        destroyScShader(vectorPathFillFrag);
        destroyScShader(vectorPathSample);
        if (vectorPathSampleLayout != VK_NULL_HANDLE) {
            vkDestroyPipelineLayout(device, vectorPathSampleLayout, nullptr);
            vectorPathSampleLayout = VK_NULL_HANDLE;
        }
        for (auto& [_, pair] : customShaderCache) {
            destroyScShader(pair.vert);
            destroyScShader(pair.frag);
        }
        customShaderCache.clear();
        if (vectorPipeLayout != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroyPipelineLayout(device, vectorPipeLayout, nullptr);
            vectorPipeLayout = VK_NULL_HANDLE;
        }
        if (nv12DescPool != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroyDescriptorPool(device, nv12DescPool, nullptr);
            nv12DescPool = VK_NULL_HANDLE;
        }
        if (nv12PipeLayout != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroyPipelineLayout(device, nv12PipeLayout, nullptr);
            nv12PipeLayout = VK_NULL_HANDLE;
        }
        if (nv12DescLayout != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroyDescriptorSetLayout(device, nv12DescLayout, nullptr);
            nv12DescLayout = VK_NULL_HANDLE;
        }
        ffmpegCtx.reset();

        if (blendShader != VK_NULL_HANDLE && pfnDestroyShader != nullptr && device != VK_NULL_HANDLE) {
            pfnDestroyShader(device, blendShader, nullptr);
            blendShader = VK_NULL_HANDLE;
        }
        for (auto& [_, cs] : customBlendShaderCache) {
            if (cs != VK_NULL_HANDLE && pfnDestroyShader != nullptr && device != VK_NULL_HANDLE) {
                pfnDestroyShader(device, cs, nullptr);
            }
        }
        customBlendShaderCache.clear();
        if (blendDescPool != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroyDescriptorPool(device, blendDescPool, nullptr);
            blendDescPool = VK_NULL_HANDLE;
        }
        if (blendPipeLayout != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroyPipelineLayout(device, blendPipeLayout, nullptr);
            blendPipeLayout = VK_NULL_HANDLE;
        }
        if (blendDescLayout != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroyDescriptorSetLayout(device, blendDescLayout, nullptr);
            blendDescLayout = VK_NULL_HANDLE;
        }
        if (timelineSemaphore != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroySemaphore(device, timelineSemaphore, nullptr);
            timelineSemaphore = VK_NULL_HANDLE;
        }
        if (imguiInitialized) {
            if (device != VK_NULL_HANDLE) {
                vkDeviceWaitIdle(device);
            }
            ImGui_ImplVulkan_Shutdown();
            ImGui_ImplSDL3_Shutdown();
            ImGui::DestroyContext();
            imguiInitialized = false;
            imguiWindow = nullptr;
        }
        if (imguiRenderPass != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroyRenderPass(device, imguiRenderPass, nullptr);
            imguiRenderPass = VK_NULL_HANDLE;
        }
        if (commandPool != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroyCommandPool(device, commandPool, nullptr);
            commandPool = VK_NULL_HANDLE;
        }
        if (device != VK_NULL_HANDLE) {
            vkDestroyDevice(device, nullptr);
            device = VK_NULL_HANDLE;
        }
        if (debugMessenger != VK_NULL_HANDLE && instance != VK_NULL_HANDLE) {
            auto destroyMessenger = reinterpret_cast<PFN_vkDestroyDebugUtilsMessengerEXT>(
                vkGetInstanceProcAddr(instance, "vkDestroyDebugUtilsMessengerEXT"));
            if (destroyMessenger != nullptr) {
                destroyMessenger(instance, debugMessenger, nullptr);
            }
            debugMessenger = VK_NULL_HANDLE;
        }
        if (instance != VK_NULL_HANDLE) {
            vkDestroyInstance(instance, nullptr);
            instance = VK_NULL_HANDLE;
        }
        if (sdlAudioStream != nullptr) {
            SDL_DestroyAudioStream(sdlAudioStream);
            sdlAudioStream = nullptr;
        }
        if (sdlAudioSubsysInitialized) {
            SDL_QuitSubSystem(SDL_INIT_AUDIO);
            sdlAudioSubsysInitialized = false;
        }
        if (sdlInitialized) {
            SDL_Quit();
            sdlInitialized = false;
        }
    }

    void initBlendPipeline() {
        std::array<VkDescriptorSetLayoutBinding, 3> bindings{};
        // binding 0: outImage (RWTexture2D)
        bindings[0].binding = 0;
        bindings[0].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
        bindings[0].descriptorCount = 1;
        bindings[0].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
        // binding 1: bgImage (Texture2D)
        bindings[1].binding = 1;
        bindings[1].descriptorType = VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE;
        bindings[1].descriptorCount = 1;
        bindings[1].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
        // binding 2: layerTextures[16] (Texture2D[])
        bindings[2].binding = 2;
        bindings[2].descriptorType = VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE;
        bindings[2].descriptorCount = 16;
        bindings[2].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;

        VkDescriptorSetLayoutCreateInfo dslInfo{};
        dslInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        dslInfo.bindingCount = static_cast<std::uint32_t>(bindings.size());
        dslInfo.pBindings = bindings.data();
        if (vkCreateDescriptorSetLayout(device, &dslInfo, nullptr, &blendDescLayout) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreateDescriptorSetLayout failed");
        }

        VkPushConstantRange pcRange{};
        pcRange.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
        pcRange.offset = 0;
        pcRange.size = 48; // 2x uint64_t BDA + 4x uint32_t + uint32_t + 2x float + pad

        VkPipelineLayoutCreateInfo plInfo{};
        plInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        plInfo.setLayoutCount = 1;
        plInfo.pSetLayouts = &blendDescLayout;
        plInfo.pushConstantRangeCount = 1;
        plInfo.pPushConstantRanges = &pcRange;
        if (vkCreatePipelineLayout(device, &plInfo, nullptr, &blendPipeLayout) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreatePipelineLayout failed");
        }

        std::array<VkDescriptorPoolSize, 2> poolSizes{};
        poolSizes[0] = {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 128};
        poolSizes[1] = {VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, 128 * 17};
        VkDescriptorPoolCreateInfo dpInfo{};
        dpInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
        dpInfo.flags = VK_DESCRIPTOR_POOL_CREATE_FREE_DESCRIPTOR_SET_BIT;
        dpInfo.maxSets = 128;
        dpInfo.poolSizeCount = static_cast<std::uint32_t>(poolSizes.size());
        dpInfo.pPoolSizes = poolSizes.data();
        if (vkCreateDescriptorPool(device, &dpInfo, nullptr, &blendDescPool) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreateDescriptorPool failed");
        }

        blendShader = createOrLoadComputeShader(
            "image_blend",
            kImageBlendSpirv, sizeof(kImageBlendSpirv),
            blendDescLayout, pcRange,
            "GraphicsHub: vkCreateShadersEXT (SPIR-V) failed");
    }

    void initNv12Pipeline() {
        std::array<VkDescriptorSetLayoutBinding, 3> bindings{};
        bindings[0].binding = 0;
        bindings[0].descriptorType = VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE;
        bindings[0].descriptorCount = 1;
        bindings[0].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
        bindings[1].binding = 1;
        bindings[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
        bindings[1].descriptorCount = 1;
        bindings[1].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
        bindings[2].binding = 2;
        bindings[2].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
        bindings[2].descriptorCount = 1;
        bindings[2].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;

        VkDescriptorSetLayoutCreateInfo dslInfo{};
        dslInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        dslInfo.bindingCount = static_cast<std::uint32_t>(bindings.size());
        dslInfo.pBindings = bindings.data();
        if (vkCreateDescriptorSetLayout(device, &dslInfo, nullptr, &nv12DescLayout) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreateDescriptorSetLayout(nv12) failed");
        }

        VkPushConstantRange pcRange{};
        pcRange.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
        pcRange.offset = 0;
        pcRange.size = 8; // width, height

        VkPipelineLayoutCreateInfo plInfo{};
        plInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        plInfo.setLayoutCount = 1;
        plInfo.pSetLayouts = &nv12DescLayout;
        plInfo.pushConstantRangeCount = 1;
        plInfo.pPushConstantRanges = &pcRange;
        if (vkCreatePipelineLayout(device, &plInfo, nullptr, &nv12PipeLayout) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreatePipelineLayout(nv12) failed");
        }

        std::array<VkDescriptorPoolSize, 2> poolSizes{};
        poolSizes[0].type = VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE;
        poolSizes[0].descriptorCount = 128;
        poolSizes[1].type = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
        poolSizes[1].descriptorCount = 256;

        VkDescriptorPoolCreateInfo dpInfo{};
        dpInfo.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
        dpInfo.flags = VK_DESCRIPTOR_POOL_CREATE_FREE_DESCRIPTOR_SET_BIT;
        dpInfo.maxSets = 128;
        dpInfo.poolSizeCount = static_cast<std::uint32_t>(poolSizes.size());
        dpInfo.pPoolSizes = poolSizes.data();
        if (vkCreateDescriptorPool(device, &dpInfo, nullptr, &nv12DescPool) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreateDescriptorPool(nv12) failed");
        }

        nv12Shader = createOrLoadComputeShader(
            "rgba_to_nv12",
            kRgbaToNv12Spirv, sizeof(kRgbaToNv12Spirv),
            nv12DescLayout, pcRange,
            "GraphicsHub: vkCreateShadersEXT (nv12 SPIR-V) failed");
    }

    void initVectorPipelines() {
        if (!shaderObjectEnabled || pfnCreateShaders == nullptr || device == VK_NULL_HANDLE) {
            return;
        }
        VkPushConstantRange pcRange{};
        pcRange.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
        pcRange.offset = 0;
        pcRange.size = 256;

        VkPipelineLayoutCreateInfo plInfo{};
        plInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        plInfo.setLayoutCount = 0;
        plInfo.pushConstantRangeCount = 1;
        plInfo.pPushConstantRanges = &pcRange;
        if (vkCreatePipelineLayout(device, &plInfo, nullptr, &vectorPipeLayout) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreatePipelineLayout (Vector) failed");
        }

        auto createLinkedPair = [&](std::string_view cachePrefix,
                                    const void* vCode, std::size_t vSize,
                                    const void* fCode, std::size_t fSize,
                                    VkShaderEXT& outVert, VkShaderEXT& outFrag) {
            std::uint64_t spirvHash = 14695981039346656037ULL;
            fnv1a64Update(spirvHash, &vSize, sizeof(vSize));
            fnv1a64Update(spirvHash, vCode, vSize);
            fnv1a64Update(spirvHash, &fSize, sizeof(fSize));
            fnv1a64Update(spirvHash, fCode, fSize);

            const std::filesystem::path binPath = makeShaderBinCachePath(cachePrefix, spirvHash);
            CustomShaderPair pair{};
            if (!tryLoadLinkedShaderPairFromBin(binPath, spirvHash, pcRange, pair)) {
                pair = createLinkedShaderPairFromSpirv(
                    vCode, vSize, fCode, fSize, pcRange,
                    "GraphicsHub: vkCreateShadersEXT (Vector graphics pair) failed");
                saveLinkedShaderPairToBin(binPath, spirvHash, pair);
            }
            outVert = pair.vert;
            outFrag = pair.frag;
        };

        createLinkedPair("vector_points",
                         kVectorSdfPointsVertSpirv, sizeof(kVectorSdfPointsVertSpirv),
                         kVectorSdfPointsFragSpirv, sizeof(kVectorSdfPointsFragSpirv),
                         vectorPointVert, vectorPointFrag);
        createLinkedPair("vector_lines",
                         kVectorSdfLinesVertSpirv, sizeof(kVectorSdfLinesVertSpirv),
                         kVectorSdfLinesFragSpirv, sizeof(kVectorSdfLinesFragSpirv),
                         vectorLineVert, vectorLineFrag);
        createLinkedPair("vector_mesh",
                         kVectorMeshVertSpirv, sizeof(kVectorMeshVertSpirv),
                         kVectorMeshFragSpirv, sizeof(kVectorMeshFragSpirv),
                         vectorMeshVert, vectorMeshFrag);
        createLinkedPair("vector_path_fill",
                         kVectorPathFillVertSpirv, sizeof(kVectorPathFillVertSpirv),
                         kVectorPathFillFragSpirv, sizeof(kVectorPathFillFragSpirv),
                         vectorPathFillVert, vectorPathFillFrag);
        const VkPushConstantRange sampleRange{VK_SHADER_STAGE_COMPUTE_BIT, 0, 32};
        plInfo.pPushConstantRanges = &sampleRange;
        if (vkCreatePipelineLayout(device, &plInfo, nullptr, &vectorPathSampleLayout) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: failed to create the path compute layout");
        }
        vectorPathSample = createOrLoadComputeShader("vector_path_sample", kVectorPathSampleSpirv,
            sizeof(kVectorPathSampleSpirv), VK_NULL_HANDLE, sampleRange, "GraphicsHub: failed to load the path compute shader");
    }

    ImageSlot& getImageSlot(const GpuImageHandle& handle) {
        std::lock_guard<std::mutex> lock(poolMutex);
        if (handle.slot == 0 || handle.slot > images.size() || !handle.owner) {
            throw std::runtime_error("GraphicsHub: invalid or reclaimed GpuImageHandle");
        }
        auto& slot = images[handle.slot - 1];
        if (!slot.alive || slot.inPool || slot.generation != handle.generation) {
            throw std::runtime_error("GraphicsHub: invalid or reclaimed GpuImageHandle");
        }
        return slot;
    }

    GpuImageHandle acquirePooledImage(std::uint32_t width,
                                        std::uint32_t height,
                                        std::uint8_t msaaSamples) {
        if (width == 0 || height == 0) {
            throw std::runtime_error("GraphicsHub: invalid image dimensions");
        }
        const std::uint8_t normalizedMsaa =
            (msaaSamples >= 8) ? 8 : ((msaaSamples >= 4) ? 4 : ((msaaSamples >= 2) ? 2 : 1));

        std::uint64_t completed = 0;
        if (timelineSemaphore != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkGetSemaphoreCounterValue(device, timelineSemaphore, &completed);
        }

        {
            std::lock_guard<std::mutex> lock(poolMutex);
            for (std::size_t i = 0; i < images.size(); ++i) {
                auto& slot = images[i];
                if (slot.alive && slot.inPool && !slot.pendingWrite &&
                    slot.width == width && slot.height == height &&
                    slot.msaaSamples == normalizedMsaa &&
                    slot.lastSignalVal <= completed) {
                    slot.inPool = false;
                    slot.pendingWrite = true;
                    slot.lastUsedEpoch = currentEpoch;
                    slot.generation = std::max<std::uint32_t>(1U, slot.generation + 1U);
                    slot.rawLinearRgba32f.clear();
                    return makeImageHandle(i, slot.generation);
                }
            }
        }

        VkImageCreateInfo imgInfo{};
        imgInfo.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
        imgInfo.imageType = VK_IMAGE_TYPE_2D;
        imgInfo.format = VK_FORMAT_R8G8B8A8_UNORM;
        imgInfo.extent = {width, height, 1};
        imgInfo.mipLevels = 1;
        imgInfo.arrayLayers = 1;
        imgInfo.samples = VK_SAMPLE_COUNT_1_BIT;
        imgInfo.tiling = VK_IMAGE_TILING_OPTIMAL;
        imgInfo.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                        VK_IMAGE_USAGE_SAMPLED_BIT |
                        VK_IMAGE_USAGE_STORAGE_BIT |
                        VK_IMAGE_USAGE_TRANSFER_SRC_BIT |
                        VK_IMAGE_USAGE_TRANSFER_DST_BIT;
        imgInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        imgInfo.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;

        VkImage image = VK_NULL_HANDLE;
        void* allocation = nullptr;
        if (detail::vma::createImage(allocator, &imgInfo, &image, &allocation) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vmaCreateImage failed");
        }

        std::lock_guard<std::mutex> lock(poolMutex);
        for (std::size_t i = 0; i < images.size(); ++i) {
            if (!images[i].alive) {
                const std::uint32_t nextGen = std::max<std::uint32_t>(1U, images[i].generation + 1U);
                ImageSlot slot{};
                slot.alive = true;
                slot.inPool = false;
                slot.pendingWrite = true;
                slot.generation = nextGen;
                slot.width = width;
                slot.height = height;
                slot.msaaSamples = normalizedMsaa;
                slot.image = image;
                slot.allocation = allocation;
                slot.layout = VK_IMAGE_LAYOUT_UNDEFINED;
                slot.lastUsedEpoch = currentEpoch;
                images[i] = slot;
                return makeImageHandle(i, nextGen);
            }
        }
        ImageSlot slot{};
        slot.alive = true;
        slot.inPool = false;
        slot.pendingWrite = true;
        slot.generation = 1U;
        slot.width = width;
        slot.height = height;
        slot.msaaSamples = normalizedMsaa;
        slot.image = image;
        slot.allocation = allocation;
        slot.layout = VK_IMAGE_LAYOUT_UNDEFINED;
        slot.lastUsedEpoch = currentEpoch;
        images.push_back(slot);
        return makeImageHandle(images.size() - 1, slot.generation);
    }

    GpuImageHandle acquireExternalVortexImage(std::uint32_t width, std::uint32_t height) {
        if (!externalInteropEnabled) {
            return acquirePooledImage(width, height, 1);
        }
        std::uint64_t completed = 0;
        if (timelineSemaphore != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkGetSemaphoreCounterValue(device, timelineSemaphore, &completed);
        }
        {
            std::lock_guard<std::mutex> lock(poolMutex);
            for (std::size_t i = 0; i < images.size(); ++i) {
                auto& slot = images[i];
                if (slot.alive && slot.inPool && !slot.pendingWrite &&
                    slot.dedicatedMemory != VK_NULL_HANDLE && slot.exportedMemoryFd >= 0 &&
                    slot.width == width && slot.height == height &&
                    slot.lastSignalVal <= completed) {
                    slot.inPool = false;
                    slot.pendingWrite = true;
                    slot.lastUsedEpoch = currentEpoch;
                    slot.generation = std::max<std::uint32_t>(1U, slot.generation + 1U);
                    slot.rawLinearRgba32f.clear();
                    return makeImageHandle(i, slot.generation);
                }
            }
        }

        VkExternalMemoryImageCreateInfo extImgInfo{};
        extImgInfo.sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_IMAGE_CREATE_INFO;
        extImgInfo.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;

        VkImageCreateInfo imgInfo{};
        imgInfo.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
        imgInfo.pNext = &extImgInfo;
        imgInfo.imageType = VK_IMAGE_TYPE_2D;
        imgInfo.format = VK_FORMAT_R8G8B8A8_UNORM;
        imgInfo.extent = {width, height, 1};
        imgInfo.mipLevels = 1;
        imgInfo.arrayLayers = 1;
        imgInfo.samples = VK_SAMPLE_COUNT_1_BIT;
        imgInfo.tiling = VK_IMAGE_TILING_OPTIMAL;
        imgInfo.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                        VK_IMAGE_USAGE_SAMPLED_BIT |
                        VK_IMAGE_USAGE_STORAGE_BIT |
                        VK_IMAGE_USAGE_TRANSFER_SRC_BIT |
                        VK_IMAGE_USAGE_TRANSFER_DST_BIT;
        imgInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        imgInfo.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;

        VkImage image = VK_NULL_HANDLE;
        if (vkCreateImage(device, &imgInfo, nullptr, &image) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreateImage(external) failed");
        }

        VkMemoryRequirements memReq{};
        vkGetImageMemoryRequirements(device, image, &memReq);

        VkPhysicalDeviceMemoryProperties memProps{};
        vkGetPhysicalDeviceMemoryProperties(physicalDevice, &memProps);
        std::uint32_t memTypeIdx = UINT32_MAX;
        for (std::uint32_t i = 0; i < memProps.memoryTypeCount; ++i) {
            if ((memReq.memoryTypeBits & (1U << i)) != 0U &&
                (memProps.memoryTypes[i].propertyFlags & VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT) != 0U) {
                memTypeIdx = i;
                break;
            }
        }
        if (memTypeIdx == UINT32_MAX) {
            vkDestroyImage(device, image, nullptr);
            throw std::runtime_error("GraphicsHub: no device-local memory type for external VkImage");
        }

        VkExportMemoryAllocateInfo exportAllocInfo{};
        exportAllocInfo.sType = VK_STRUCTURE_TYPE_EXPORT_MEMORY_ALLOCATE_INFO;
        exportAllocInfo.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;

        VkMemoryDedicatedAllocateInfo dedicatedAllocInfo{};
        dedicatedAllocInfo.sType = VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO;
        dedicatedAllocInfo.pNext = &exportAllocInfo;
        dedicatedAllocInfo.image = image;

        VkMemoryAllocateInfo allocInfo{};
        allocInfo.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        allocInfo.pNext = &dedicatedAllocInfo;
        allocInfo.allocationSize = memReq.size;
        allocInfo.memoryTypeIndex = memTypeIdx;

        VkDeviceMemory mem = VK_NULL_HANDLE;
        if (vkAllocateMemory(device, &allocInfo, nullptr, &mem) != VK_SUCCESS ||
            vkBindImageMemory(device, image, mem, 0) != VK_SUCCESS) {
            if (mem != VK_NULL_HANDLE) vkFreeMemory(device, mem, nullptr);
            vkDestroyImage(device, image, nullptr);
            throw std::runtime_error("GraphicsHub: vkAllocateMemory/Bind(external) failed");
        }

        int memFd = -1;
        VkMemoryGetFdInfoKHR fdInfo{};
        fdInfo.sType = VK_STRUCTURE_TYPE_MEMORY_GET_FD_INFO_KHR;
        fdInfo.memory = mem;
        fdInfo.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;
        if (pfnGetMemoryFdKHR(device, &fdInfo, &memFd) != VK_SUCCESS || memFd < 0) {
            vkDestroyImage(device, image, nullptr);
            vkFreeMemory(device, mem, nullptr);
            throw std::runtime_error("GraphicsHub: vkGetMemoryFdKHR failed");
        }

        VkExportSemaphoreCreateInfo exportSemInfo{};
        exportSemInfo.sType = VK_STRUCTURE_TYPE_EXPORT_SEMAPHORE_CREATE_INFO;
        exportSemInfo.handleTypes = VK_EXTERNAL_SEMAPHORE_HANDLE_TYPE_OPAQUE_FD_BIT;
        VkSemaphoreCreateInfo semInfo{};
        semInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
        semInfo.pNext = &exportSemInfo;
        VkSemaphore doneSem = VK_NULL_HANDLE;
        int doneSemFd = -1;
        VkSemaphoreGetFdInfoKHR semFdInfo{};
        semFdInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_GET_FD_INFO_KHR;
        semFdInfo.handleType = VK_EXTERNAL_SEMAPHORE_HANDLE_TYPE_OPAQUE_FD_BIT;
        if (vkCreateSemaphore(device, &semInfo, nullptr, &doneSem) != VK_SUCCESS ||
            (semFdInfo.semaphore = doneSem, pfnGetSemaphoreFdKHR(device, &semFdInfo, &doneSemFd) != VK_SUCCESS) ||
            doneSemFd < 0) {
            if (doneSem != VK_NULL_HANDLE) vkDestroySemaphore(device, doneSem, nullptr);
            ::close(memFd);
            vkDestroyImage(device, image, nullptr);
            vkFreeMemory(device, mem, nullptr);
            throw std::runtime_error("GraphicsHub: exportable VkSemaphore creation failed");
        }

        std::lock_guard<std::mutex> lock(poolMutex);
        for (std::size_t i = 0; i < images.size(); ++i) {
            if (!images[i].alive) {
                const std::uint32_t nextGen = std::max<std::uint32_t>(1U, images[i].generation + 1U);
                ImageSlot slot{};
                slot.alive = true;
                slot.inPool = false;
                slot.pendingWrite = true;
                slot.generation = nextGen;
                slot.width = width;
                slot.height = height;
                slot.msaaSamples = 1;
                slot.image = image;
                slot.dedicatedMemory = mem;
                slot.allocationSize = memReq.size;
                slot.exportedMemoryFd = memFd;
                slot.vortexDoneSem = doneSem;
                slot.vortexDoneSemFd = doneSemFd;
                slot.layout = VK_IMAGE_LAYOUT_UNDEFINED;
                slot.lastUsedEpoch = currentEpoch;
                images[i] = slot;
                return makeImageHandle(i, nextGen);
            }
        }
        ImageSlot slot{};
        slot.alive = true;
        slot.inPool = false;
        slot.pendingWrite = true;
        slot.generation = 1U;
        slot.width = width;
        slot.height = height;
        slot.msaaSamples = 1;
        slot.image = image;
        slot.dedicatedMemory = mem;
        slot.allocationSize = memReq.size;
        slot.exportedMemoryFd = memFd;
        slot.vortexDoneSem = doneSem;
        slot.vortexDoneSemFd = doneSemFd;
        slot.layout = VK_IMAGE_LAYOUT_UNDEFINED;
        slot.lastUsedEpoch = currentEpoch;
        images.push_back(slot);
        return makeImageHandle(images.size() - 1, slot.generation);
    }

    PresentWindowSlot& getPresentWindowSlot(PresentWindowHandle handle) {
        if (handle.windowId == 0 || handle.windowId > presentWindows.size() ||
            !presentWindows[handle.windowId - 1].alive) {
            throw std::runtime_error("GraphicsHub: invalid PresentWindowHandle");
        }
        return presentWindows[handle.windowId - 1];
    }

    void destroySwapchainResources(PresentWindowSlot& ws) noexcept {
        for (VkSemaphore sem : ws.imageAvailableSems) {
            if (sem != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
                vkDestroySemaphore(device, sem, nullptr);
            }
        }
        ws.imageAvailableSems.clear();
        for (VkSemaphore sem : ws.renderFinishedSems) {
            if (sem != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
                vkDestroySemaphore(device, sem, nullptr);
            }
        }
        ws.renderFinishedSems.clear();
        ws.syncSlotTimelines.clear();
        ws.swapchainImages.clear();
        if (ws.swapchain != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroySwapchainKHR(device, ws.swapchain, nullptr);
            ws.swapchain = VK_NULL_HANDLE;
        }
        ws.swapchainExtent = {0, 0};
    }

    void createSwapchainResources(PresentWindowSlot& ws) {
        destroySwapchainResources(ws);
        if (ws.surface == VK_NULL_HANDLE || ws.sdlWindow == nullptr) {
            return;
        }

        VkSurfaceCapabilitiesKHR caps{};
        if (vkGetPhysicalDeviceSurfaceCapabilitiesKHR(physicalDevice, ws.surface, &caps) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkGetPhysicalDeviceSurfaceCapabilitiesKHR failed");
        }

        VkExtent2D extent = caps.currentExtent;
        if (extent.width == UINT32_MAX || extent.height == UINT32_MAX) {
            int pixW = 0;
            int pixH = 0;
            SDL_GetWindowSizeInPixels(ws.sdlWindow, &pixW, &pixH);
            extent.width = std::clamp(
                static_cast<std::uint32_t>(std::max(0, pixW)),
                caps.minImageExtent.width,
                caps.maxImageExtent.width);
            extent.height = std::clamp(
                static_cast<std::uint32_t>(std::max(0, pixH)),
                caps.minImageExtent.height,
                caps.maxImageExtent.height);
        }
        if (extent.width == 0 || extent.height == 0) {
            // Minimized window; defer swapchain creation until non-zero extent.
            return;
        }

        std::uint32_t fmtCount = 0;
        vkGetPhysicalDeviceSurfaceFormatsKHR(physicalDevice, ws.surface, &fmtCount, nullptr);
        std::vector<VkSurfaceFormatKHR> formats(fmtCount);
        if (fmtCount > 0) {
            vkGetPhysicalDeviceSurfaceFormatsKHR(physicalDevice, ws.surface, &fmtCount, formats.data());
        }
        if (formats.empty()) {
            throw std::runtime_error("GraphicsHub: no Vulkan surface formats available");
        }
        VkSurfaceFormatKHR chosenFmt = formats[0];
        for (const auto& f : formats) {
            if ((f.format == VK_FORMAT_B8G8R8A8_UNORM || f.format == VK_FORMAT_R8G8B8A8_UNORM) &&
                f.colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR) {
                chosenFmt = f;
                break;
            }
        }

        std::uint32_t pmCount = 0;
        vkGetPhysicalDeviceSurfacePresentModesKHR(physicalDevice, ws.surface, &pmCount, nullptr);
        std::vector<VkPresentModeKHR> modes(pmCount);
        if (pmCount > 0) {
            vkGetPhysicalDeviceSurfacePresentModesKHR(physicalDevice, ws.surface, &pmCount, modes.data());
        }
        VkPresentModeKHR chosenMode = VK_PRESENT_MODE_FIFO_KHR;
        VkPresentModeKHR desiredMode = VK_PRESENT_MODE_FIFO_KHR;
        if (ws.presentMode == WindowPresentMode::Mailbox) {
            desiredMode = VK_PRESENT_MODE_MAILBOX_KHR;
        } else if (ws.presentMode == WindowPresentMode::Immediate) {
            desiredMode = VK_PRESENT_MODE_IMMEDIATE_KHR;
        }
        for (VkPresentModeKHR m : modes) {
            if (m == desiredMode) {
                chosenMode = m;
                break;
            }
        }

        std::uint32_t imgCount = caps.minImageCount + 1U;
        if (caps.maxImageCount > 0 && imgCount > caps.maxImageCount) {
            imgCount = caps.maxImageCount;
        }

        VkCompositeAlphaFlagBitsKHR compositeAlpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
        const std::array<VkCompositeAlphaFlagBitsKHR, 4> alphaCandidates = {
            VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR,
            VK_COMPOSITE_ALPHA_PRE_MULTIPLIED_BIT_KHR,
            VK_COMPOSITE_ALPHA_POST_MULTIPLIED_BIT_KHR,
            VK_COMPOSITE_ALPHA_INHERIT_BIT_KHR};
        for (auto cand : alphaCandidates) {
            if ((caps.supportedCompositeAlpha & cand) != 0) {
                compositeAlpha = cand;
                break;
            }
        }

        VkSwapchainCreateInfoKHR scInfo{};
        scInfo.sType = VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR;
        scInfo.surface = ws.surface;
        scInfo.minImageCount = imgCount;
        scInfo.imageFormat = chosenFmt.format;
        scInfo.imageColorSpace = chosenFmt.colorSpace;
        scInfo.imageExtent = extent;
        scInfo.imageArrayLayers = 1;
        scInfo.imageUsage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
        scInfo.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
        scInfo.preTransform = caps.currentTransform;
        scInfo.compositeAlpha = compositeAlpha;
        scInfo.presentMode = chosenMode;
        scInfo.clipped = VK_TRUE;
        scInfo.oldSwapchain = VK_NULL_HANDLE;

        if (vkCreateSwapchainKHR(device, &scInfo, nullptr, &ws.swapchain) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreateSwapchainKHR failed");
        }
        ws.swapchainFormat = chosenFmt.format;
        ws.swapchainExtent = extent;

        std::uint32_t actualImgCount = 0;
        vkGetSwapchainImagesKHR(device, ws.swapchain, &actualImgCount, nullptr);
        ws.swapchainImages.resize(actualImgCount);
        if (actualImgCount > 0) {
            vkGetSwapchainImagesKHR(device, ws.swapchain, &actualImgCount, ws.swapchainImages.data());
        }

        const std::size_t availSemCount = std::max<std::size_t>(2U, ws.swapchainImages.size());
        ws.imageAvailableSems.resize(availSemCount, VK_NULL_HANDLE);
        ws.syncSlotTimelines.assign(availSemCount, 0);
        ws.renderFinishedSems.resize(ws.swapchainImages.size(), VK_NULL_HANDLE);

        VkSemaphoreCreateInfo semInfo{};
        semInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
        for (VkSemaphore& sem : ws.imageAvailableSems) {
            if (vkCreateSemaphore(device, &semInfo, nullptr, &sem) != VK_SUCCESS) {
                destroySwapchainResources(ws);
                throw std::runtime_error("GraphicsHub: vkCreateSemaphore(imageAvailable) failed");
            }
        }
        for (VkSemaphore& sem : ws.renderFinishedSems) {
            if (vkCreateSemaphore(device, &semInfo, nullptr, &sem) != VK_SUCCESS) {
                destroySwapchainResources(ws);
                throw std::runtime_error("GraphicsHub: vkCreateSemaphore(renderFinished) failed");
            }
        }
        ws.frameSyncIndex = 0;
    }

    sk_sp<SkSurface> wrapImageSurface(ImageSlot& slot) {
        GrVkImageInfo info{};
        info.fImage = slot.image;
        info.fImageTiling = VK_IMAGE_TILING_OPTIMAL;
        info.fImageLayout = slot.layout;
        info.fFormat = VK_FORMAT_R8G8B8A8_UNORM;
        info.fImageUsageFlags = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                                VK_IMAGE_USAGE_SAMPLED_BIT |
                                VK_IMAGE_USAGE_STORAGE_BIT |
                                VK_IMAGE_USAGE_TRANSFER_SRC_BIT |
                                VK_IMAGE_USAGE_TRANSFER_DST_BIT;
        info.fSampleCount = 1;
        info.fLevelCount = 1;
        info.fCurrentQueueFamily = graphicsQueueFamily;

        GrBackendTexture backendTex = GrBackendTextures::MakeVk(
            static_cast<int>(slot.width),
            static_cast<int>(slot.height),
            info);
        return SkSurfaces::WrapBackendTexture(
            grContext.get(),
            backendTex,
            kTopLeft_GrSurfaceOrigin,
            slot.msaaSamples > 1 ? static_cast<int>(slot.msaaSamples) : 0,
            kRGBA_8888_SkColorType,
            SkColorSpace::MakeSRGB(),
            nullptr);
    }

    void syncImageLayoutFromSurface(ImageSlot& slot, SkSurface* surface) {
        GrBackendTexture backendTex = SkSurfaces::GetBackendTexture(
            surface, SkSurface::BackendHandleAccess::kFlushRead);
        GrVkImageInfo updated{};
        if (GrBackendTextures::GetVkImageInfo(backendTex, &updated)) {
            slot.layout = updated.fImageLayout;
        }
    }
};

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
                                      std::function<void()> uiCallback) {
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
    task.target = target;
    task.presentWindow = window;
    task.imGuiCallback = std::move(uiCallback);
    task.assignedTimeline = signalVal;
    impl_->pendingTasks.push_back(std::move(task));
    return target;
}

VramStats GraphicsHub::vramStats() const {
    if (impl_ == nullptr) {
        return {};
    }
    VramStats stats{};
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

namespace {

} // namespace

GpuImageHandle GraphicsHub::drawVector(
    std::uint32_t width,
    std::uint32_t height,
    const stucanvas::art::ArtStore* artPtr,
    const VectorSceneConfig& config) {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::drawVector: null hub");
    }
    if (!impl_->shaderObjectEnabled || impl_->vectorPointVert == VK_NULL_HANDLE) {
        throw std::runtime_error("GraphicsHub::drawVector: Vector VK_EXT_shader_object pipelines not active");
    }
    static const stucanvas::art::ArtStore kEmptyArt{};
    const auto& art = artPtr ? *artPtr : kEmptyArt;

    auto xformPt = [](const Mat4dColMajor& m, double x, double y, double z) -> std::array<double, 3> {
        return {
            m.cols[0] * x + m.cols[4] * y + m.cols[8] * z + m.cols[12],
            m.cols[1] * x + m.cols[5] * y + m.cols[9] * z + m.cols[13],
            m.cols[2] * x + m.cols[6] * y + m.cols[10] * z + m.cols[14],
        };
    };

    // Pass 1: Resolve FBIP geometry variants & f64 global centroid
    double sumX = 0.0, sumY = 0.0, sumZ = 0.0;
    std::size_t sampleCount = 0;

    enum class VecKind : std::uint8_t { Vector, PointCloud3d, Polyline3d, Mesh3d };
    struct ResolvedItem {
        VecKind kind{VecKind::Mesh3d};
        const stucanvas::modeling::Vector* vector{nullptr};
        const stucanvas::modeling::PointCloud3d* cloud3{nullptr};
        const stucanvas::modeling::Polyline3d* poly3{nullptr};
        stucanvas::modeling::Mesh3d mesh3{};
        Mat4dColMajor model;
        stucanvas::art::VectorArtNode art;
        bool hasArtOverride{false};
        bool isCustom{false};
        stucanvas::art::CustomShaderArtNode customArt{};
    };
    std::vector<ResolvedItem> resolved;
    resolved.reserve(config.items.size());

    auto accum = [&](const std::array<double, 3>& p) {
        sumX += p[0]; sumY += p[1]; sumZ += p[2];
        ++sampleCount;
    };

    for (const auto& item : config.items) {
        std::visit([&](const auto& g) {
            using T = std::decay_t<decltype(g)>;
            if constexpr (std::is_same_v<T, std::monostate>) {
                throw std::invalid_argument("GraphicsHub::drawVector: empty DrawGeometryVariant");
            } else if constexpr (std::is_same_v<T, stucanvas::modeling::Vector>) {
                const stucanvas::art::VectorArtNode* vArt = nullptr;
                stucanvas::art::VectorArtNode resolvedArt{};
                bool hasArt = false;
                if (item.overrideVectorArtId != 0U) {
                    vArt = art.findVectorArt(item.overrideVectorArtId);
                    if (vArt) { resolvedArt = *vArt; hasArt = true; }
                } else if (g.art().inlineVectorArt.has_value()) {
                    resolvedArt = *g.art().inlineVectorArt;
                    hasArt = true;
                } else if (g.art().vectorArtId != 0U) {
                    vArt = art.findVectorArt(g.art().vectorArtId);
                    if (vArt) { resolvedArt = *vArt; hasArt = true; }
                }
                resolved.push_back(ResolvedItem{
                    VecKind::Vector, &g, nullptr, nullptr, {}, item.modelMatrixColMajor,
                    resolvedArt, hasArt, false, {}});
                const auto& canvas = g.asset();
                const auto addPoint = [&](const auto& p) { accum(xformPt(item.modelMatrixColMajor, p.x, p.y, p.z)); };
                for (const auto& cloud : canvas.pointClouds) for (const auto& p : cloud.points) addPoint(p);
                for (const auto& mesh : canvas.meshes) for (const auto& p : mesh.positions) addPoint(p);
                for (const auto& draw : canvas.draws) {
                    for (const auto& cmd : draw.segments) accum(xformPt(item.modelMatrixColMajor, cmd.p0.x, cmd.p0.y, cmd.p0.z));
                }
            } else if constexpr (std::is_same_v<T, stucanvas::modeling::SvgX2d>) {
                throw std::invalid_argument("GraphicsHub::drawVector: SvgX2d is rendered via Skia; convert with .toVector() for Vector 3D");
            } else if constexpr (std::is_same_v<T, stucanvas::modeling::Mesh3d> ||
                                 std::is_same_v<T, stucanvas::modeling::Brep3d> ||
                                 std::is_same_v<T, stucanvas::modeling::Volume3d>) {
                std::uint32_t vArtId = item.overrideVectorArtId;
                const bool useInline = (vArtId == 0U) && g.art().inlineVectorArt.has_value();
                if (!useInline && vArtId == 0) {
                    vArtId = (g.art().customShaderArtId != 0) ? g.art().customShaderArtId : g.art().vectorArtId;
                }
                stucanvas::modeling::Mesh3d m = [&]() {
                    if constexpr (std::is_same_v<T, stucanvas::modeling::Brep3d>) return g.tessellate();
                    else if constexpr (std::is_same_v<T, stucanvas::modeling::Volume3d>) return g.toMesh();
                    else return g;
                }();
                const auto* cArt = useInline ? nullptr : art.findCustomShaderArt(vArtId);
                const auto* vArt = useInline ? &*g.art().inlineVectorArt : (cArt ? nullptr : art.findVectorArt(vArtId));
                if (!cArt && !vArt) {
                    throw std::invalid_argument("GraphicsHub::drawVector: missing or invalid VectorArtNode / CustomShaderArtNode");
                }
                const auto& pos = m.rawPositions();
                if (!pos.empty()) {
                    const auto tp = m.pendingTransform().transformPoint({pos[0], pos[1], pos[2]});
                    accum(xformPt(item.modelMatrixColMajor, tp.x, tp.y, tp.z));
                }
                resolved.push_back(ResolvedItem{
                    VecKind::Mesh3d, nullptr, nullptr, nullptr, std::move(m),
                    item.modelMatrixColMajor, vArt ? *vArt : stucanvas::art::VectorArtNode{},
                    vArt != nullptr, cArt != nullptr, cArt ? *cArt : stucanvas::art::CustomShaderArtNode{}
                });
            } else if constexpr (std::is_same_v<T, stucanvas::modeling::PointCloud3d>) {
                const auto* vArt = (item.overrideVectorArtId == 0U && g.art().inlineVectorArt.has_value())
                    ? &*g.art().inlineVectorArt
                    : art.findVectorArt(item.overrideVectorArtId != 0 ? item.overrideVectorArtId : g.art().vectorArtId);
                if (!vArt) throw std::invalid_argument("GraphicsHub::drawVector: missing VectorArtNode for PointCloud3d");
                if (!g.points().empty()) accum(xformPt(item.modelMatrixColMajor, g.points()[0].x, g.points()[0].y, g.points()[0].z));
                resolved.push_back(ResolvedItem{VecKind::PointCloud3d, nullptr, &g, nullptr, {}, item.modelMatrixColMajor, *vArt, true, false, {}});
            } else if constexpr (std::is_same_v<T, stucanvas::modeling::Polyline3d>) {
                const auto* vArt = (item.overrideVectorArtId == 0U && g.art().inlineVectorArt.has_value())
                    ? &*g.art().inlineVectorArt
                    : art.findVectorArt(item.overrideVectorArtId != 0 ? item.overrideVectorArtId : g.art().vectorArtId);
                if (!vArt) throw std::invalid_argument("GraphicsHub::drawVector: missing VectorArtNode for Polyline3d");
                if (!g.points().empty()) accum(xformPt(item.modelMatrixColMajor, g.points()[0].x, g.points()[0].y, g.points()[0].z));
                resolved.push_back(ResolvedItem{VecKind::Polyline3d, nullptr, nullptr, &g, {}, item.modelMatrixColMajor, *vArt, true, false, {}});
            }
        }, item.geometry);
    }

    const double cx = sampleCount > 0 ? (sumX / static_cast<double>(sampleCount)) : 0.0;
    const double cy = sampleCount > 0 ? (sumY / static_cast<double>(sampleCount)) : 0.0;
    const double cz = sampleCount > 0 ? (sumZ / static_cast<double>(sampleCount)) : 0.0;

    // Normalize VP matrix by T(+C) in f64 before casting to f32: vpNorm = vp * T(cx, cy, cz)
    const Mat4dColMajor& vp = config.viewProjectionMatrixColMajor;
    Mat4dColMajor vpNorm = vp;
    for (std::size_t row = 0; row < 4U; ++row) {
        vpNorm.cols[12U + row] = vp.cols[0U + row] * cx + vp.cols[4U + row] * cy +
                                 vp.cols[8U + row] * cz + vp.cols[12U + row];
    }

    const GpuImageHandle target = impl_->acquirePooledImage(width, height, 1);
    Impl::PendingTask task{};
    task.kind = Impl::PendingTask::Kind::RenderVector3D;
    task.target = target;
    task.assignedTimeline = ++impl_->nextTimelineVal;

    auto& vpOut = task.vectorPayload;
    for (int i = 0; i < 16; ++i) {
        vpOut.vp[static_cast<std::size_t>(i)] = static_cast<float>(vpNorm.cols[static_cast<std::size_t>(i)]);
    }
    vpOut.camPos = {
        static_cast<float>(config.cameraPosition.x - cx),
        static_cast<float>(config.cameraPosition.y - cy),
        static_cast<float>(config.cameraPosition.z - cz),
    };
    vpOut.lightDir = {
        static_cast<float>(config.lightDirection.x),
        static_cast<float>(config.lightDirection.y),
        static_cast<float>(config.lightDirection.z),
    };
    vpOut.ambientColorLinearRgb = {
        config.ambientColorLinearRgb[0] * config.ambientIntensityScale,
        config.ambientColorLinearRgb[1] * config.ambientIntensityScale,
        config.ambientColorLinearRgb[2] * config.ambientIntensityScale,
    };
    vpOut.clearColor = config.clearColor;
    auto pushGpuLight = [&](float kind, float px, float py, float pz,
                            float r, float g, float b, float intensity, float range) {
        vpOut.lights.push_back(px);
        vpOut.lights.push_back(py);
        vpOut.lights.push_back(pz);
        vpOut.lights.push_back(kind);
        vpOut.lights.push_back(r);
        vpOut.lights.push_back(g);
        vpOut.lights.push_back(b);
        vpOut.lights.push_back(intensity);
        vpOut.lights.push_back(range);
        vpOut.lights.push_back(0.0f);
        vpOut.lights.push_back(0.0f);
        vpOut.lights.push_back(0.0f);
        ++vpOut.lightCount;
    };
    if (config.lights.empty()) {
        pushGpuLight(0.0f, vpOut.lightDir[0], vpOut.lightDir[1], vpOut.lightDir[2],
                     1.0f, 1.0f, 1.0f, 1.0f, 100.0f);
    } else {
        for (const auto& lt : config.lights) {
            if (lt.kind == VectorLightKind::Directional) {
                pushGpuLight(0.0f,
                             static_cast<float>(lt.direction.x),
                             static_cast<float>(lt.direction.y),
                             static_cast<float>(lt.direction.z),
                             lt.color[0], lt.color[1], lt.color[2], lt.intensity, lt.range);
            } else {
                pushGpuLight(1.0f,
                             static_cast<float>(lt.position.x - cx),
                             static_cast<float>(lt.position.y - cy),
                             static_cast<float>(lt.position.z - cz),
                             lt.color[0], lt.color[1], lt.color[2], lt.intensity, lt.range);
            }
        }
    }

    // Pass 2: Build normalized f32 GPU batches (Points, Lines, Mesh)
    for (const auto& r : resolved) {
        using BK = Impl::PendingTask::VectorBatch::Kind;
        Impl::PendingTask::VectorBatch batch{};
        batch.art = r.art;

        auto pushPoint = [&](double x, double y, double z, float u) {
            const auto wp = xformPt(r.model, x, y, z);
            batch.data.push_back(static_cast<float>(wp[0] - cx));
            batch.data.push_back(static_cast<float>(wp[1] - cy));
            batch.data.push_back(static_cast<float>(wp[2] - cz));
            batch.data.push_back(u);
            ++batch.count;
        };
        auto pushSeg = [&](double px, double py, double pz, bool hasPrev,
                           double x0, double y0, double z0, float u0,
                           double x1, double y1, double z1, float u1,
                           double nx, double ny, double nz, bool hasNext) {
            const auto prev = xformPt(r.model, px, py, pz);
            const auto a = xformPt(r.model, x0, y0, z0);
            const auto b = xformPt(r.model, x1, y1, z1);
            const auto next = xformPt(r.model, nx, ny, nz);
            batch.data.push_back(static_cast<float>(prev[0] - cx));
            batch.data.push_back(static_cast<float>(prev[1] - cy));
            batch.data.push_back(static_cast<float>(prev[2] - cz));
            batch.data.push_back(u0);
            batch.data.push_back(static_cast<float>(a[0] - cx));
            batch.data.push_back(static_cast<float>(a[1] - cy));
            batch.data.push_back(static_cast<float>(a[2] - cz));
            batch.data.push_back(u1);
            batch.data.push_back(static_cast<float>(b[0] - cx));
            batch.data.push_back(static_cast<float>(b[1] - cy));
            batch.data.push_back(static_cast<float>(b[2] - cz));
            batch.data.push_back(hasPrev ? 1.0f : 0.0f);
            batch.data.push_back(static_cast<float>(next[0] - cx));
            batch.data.push_back(static_cast<float>(next[1] - cy));
            batch.data.push_back(static_cast<float>(next[2] - cz));
            batch.data.push_back(hasNext ? 1.0f : 0.0f);
            ++batch.count;
        };

        auto emitMeshTri = [&](const std::array<double, 3>& p0,
                               const std::array<double, 3>& p1,
                               const std::array<double, 3>& p2,
                               float u0, float v0, float u1, float v1, float u2, float v2,
                               const std::array<float, 4>& c0 = {1.0f, 1.0f, 1.0f, 1.0f},
                               const std::array<float, 4>& c1 = {1.0f, 1.0f, 1.0f, 1.0f},
                               const std::array<float, 4>& c2 = {1.0f, 1.0f, 1.0f, 1.0f}) {
            const double e1x = p1[0] - p0[0], e1y = p1[1] - p0[1], e1z = p1[2] - p0[2];
            const double e2x = p2[0] - p0[0], e2y = p2[1] - p0[1], e2z = p2[2] - p0[2];
            double nx = e1y * e2z - e1z * e2y;
            double ny = e1z * e2x - e1x * e2z;
            double nz = e1x * e2y - e1y * e2x;
            const double nlen = std::sqrt(nx * nx + ny * ny + nz * nz);
            if (nlen > 1e-12) { nx /= nlen; ny /= nlen; nz /= nlen; } else { nx = 0; ny = 1; nz = 0; }
            const std::uint32_t base = static_cast<std::uint32_t>(batch.data.size() / 16U);
            auto pushV = [&](const std::array<double, 3>& p, float u, float v, const std::array<float, 4>& col) {
                batch.data.push_back(static_cast<float>(p[0] - cx));
                batch.data.push_back(static_cast<float>(p[1] - cy));
                batch.data.push_back(static_cast<float>(p[2] - cz));
                batch.data.push_back(0.0f);
                batch.data.push_back(static_cast<float>(nx));
                batch.data.push_back(static_cast<float>(ny));
                batch.data.push_back(static_cast<float>(nz));
                batch.data.push_back(0.0f);
                batch.data.push_back(u);
                batch.data.push_back(v);
                batch.data.push_back(0.0f);
                batch.data.push_back(0.0f);
                batch.data.push_back(col[0]);
                batch.data.push_back(col[1]);
                batch.data.push_back(col[2]);
                batch.data.push_back(col[3]);
            };
            pushV(p0, u0, v0, c0);
            pushV(p1, u1, v1, c1);
            pushV(p2, u2, v2, c2);
            batch.indices.push_back(base + 0);
            batch.indices.push_back(base + 1);
            batch.indices.push_back(base + 2);
            batch.count += 3U;
        };
        if (r.kind == VecKind::Vector) {
            using stucanvas::modeling::Point3d;
            using stucanvas::modeling::VectorPathVerb;
            const auto color = [](stucanvas::svgx::SvgXColor value) {
                return std::array{value.r / 255.f, value.g / 255.f, value.b / 255.f, value.a / 255.f};
            };
            const auto world = [&](const Point3d& p) { return xformPt(r.model, p.x, p.y, p.z); };
            const auto direction = [&](const Point3d& p) {
                auto q = world(p);
                for (std::size_t k = 0; k < 3; ++k) q[k] -= r.model.cols[12 + k];
                return q;
            };
            const auto& canvas = r.vector->asset();
            for (const auto& mesh : canvas.meshes) {
                batch = {};
                batch.kind = BK::Mesh;
                batch.art = r.hasArtOverride ? r.art : mesh.style;
                const bool hasVCol = (mesh.vertexColors.size() >= mesh.positions.size() * 4U);
                double mnX = 1e30, mxX = -1e30, mnZ = 1e30, mxZ = -1e30;
                for (const auto& p : mesh.positions) {
                    mnX = std::min(mnX, p.x); mxX = std::max(mxX, p.x);
                    mnZ = std::min(mnZ, p.z); mxZ = std::max(mxZ, p.z);
                }
                const double spX = std::max(1e-6, mxX - mnX);
                const double spZ = std::max(1e-6, mxZ - mnZ);
                auto vertCol = [&](std::uint32_t vi) -> std::array<float, 4> {
                    if (!hasVCol) return {1.0f, 1.0f, 1.0f, 1.0f};
                    const std::size_t k = static_cast<std::size_t>(vi) * 4U;
                    return {mesh.vertexColors[k], mesh.vertexColors[k + 1U], mesh.vertexColors[k + 2U], mesh.vertexColors[k + 3U]};
                };
                for (std::size_t i = 0; i + 2U < mesh.indices.size(); i += 3U) {
                    const std::uint32_t i0 = mesh.indices[i];
                    const std::uint32_t i1 = mesh.indices[i + 1U];
                    const std::uint32_t i2 = mesh.indices[i + 2U];
                    const auto& q0 = mesh.positions[i0];
                    const auto& q1 = mesh.positions[i1];
                    const auto& q2 = mesh.positions[i2];
                    emitMeshTri(world(q0), world(q1), world(q2),
                                static_cast<float>((q0.x - mnX) / spX), static_cast<float>((q0.z - mnZ) / spZ),
                                static_cast<float>((q1.x - mnX) / spX), static_cast<float>((q1.z - mnZ) / spZ),
                                static_cast<float>((q2.x - mnX) / spX), static_cast<float>((q2.z - mnZ) / spZ),
                                vertCol(i0), vertCol(i1), vertCol(i2));
                }
                if (batch.count) vpOut.batches.push_back(std::move(batch));
            }
            for (const auto& cloud : canvas.pointClouds) {
                batch = {};
                batch.kind = BK::Points;
                batch.art = r.hasArtOverride ? r.art : cloud.style;
                for (std::size_t pi = 0; pi < cloud.points.size(); ++pi) {
                    const float u = cloud.points.size() > 1U
                        ? static_cast<float>(pi) / static_cast<float>(cloud.points.size() - 1U)
                        : 0.5f;
                    pushPoint(cloud.points[pi].x, cloud.points[pi].y, cloud.points[pi].z, u);
                }
                if (batch.count) vpOut.batches.push_back(std::move(batch));
            }
            for (const auto& draw : canvas.draws) {
                batch = {};
                batch.kind = BK::Path;
                if (r.hasArtOverride) {
                    batch.art = r.art;
                    batch.art.enableLighting = false;
                    batch.art.aaFeatherPx = std::max(0.5f, r.art.aaFeatherPx);
                    if (batch.art.strokeWidthPx <= 0.0f) {
                        batch.art.strokeWidthPx = static_cast<float>(draw.style.strokeWidth);
                    }
                } else {
                    batch.art.enableLighting = false;
                    batch.art.aaFeatherPx = 0.5f;
                    batch.art.strokeWidthPx = static_cast<float>(draw.style.strokeWidth);
                    batch.art.primaryColor = draw.style.stroke ? color(*draw.style.stroke) : std::array<float, 4>{};
                }
                batch.hasPathFill = draw.style.fill && draw.style.fill->a != 0;
                batch.strokeProgress = static_cast<float>(std::clamp(draw.strokeProgress, 0.0, 1.0));
                batch.strokeCap = draw.style.strokeCap;
                const bool hasVisibleStroke = batch.strokeProgress > 0.0f &&
                    batch.art.primaryColor[3] > 0.0f && batch.art.strokeWidthPx > 0.0f;
                if (!batch.hasPathFill && !hasVisibleStroke) continue;
                if (batch.hasPathFill) {
                    const auto on = world(draw.planeOrigin);
                    const auto u = direction(draw.planeU), v = direction(draw.planeV);
                    batch.pathOrigin = {static_cast<float>(on[0] - cx), static_cast<float>(on[1] - cy), static_cast<float>(on[2] - cz), 0};
                    for (std::size_t k = 0; k < 3; ++k) {
                        batch.pathU[k] = static_cast<float>(u[k]);
                        batch.pathV[k] = static_cast<float>(v[k]);
                    }
                    for (std::size_t k = 0; k < 4; ++k) batch.pathBounds[k] = static_cast<float>(draw.planeBounds[k]);
                    batch.pathFill = color(*draw.style.fill);
                    batch.pathFillRule = draw.style.fillRule == stucanvas::svgx::SvgXFillRule::EvenOdd ? 1U : 0U;
                }
                const auto append = [&](const Point3d& p, float scalar) {
                    const auto q = world(p);
                    batch.data.insert(batch.data.end(), {static_cast<float>(q[0] - cx), static_cast<float>(q[1] - cy),
                                                        static_cast<float>(q[2] - cz), scalar});
                };
                Point3d current{}, first{};
                std::size_t contourStart = 0;
                for (std::size_t i = 0; i < draw.segments.size(); ++i) {
                    const auto& seg = draw.segments[i];
                    if (seg.verb == VectorPathVerb::MoveTo) {
                        current = first = seg.p0;
                        contourStart = batch.data.size();
                        continue;
                    }
                    auto end = seg.p0;
                    if (seg.verb == VectorPathVerb::QuadTo || seg.verb == VectorPathVerb::ConicTo) end = seg.p1;
                    if (seg.verb == VectorPathVerb::CubicTo) end = seg.p2;
                    if (seg.verb == VectorPathVerb::Close) end = first;
                    const bool joinsPrevious = batch.data.size() != contourStart;
                    const bool closes = seg.verb == VectorPathVerb::Close;
                    const bool joinsNext = !closes && i + 1 < draw.segments.size() &&
                        draw.segments[i + 1].verb != VectorPathVerb::MoveTo;
                    // The two unused .w values carry contour adjacency, not sampled geometry.
                    append(current, joinsPrevious ? 1.f : (closes ? 2.f : 0.f));
                    if (closes) batch.data[contourStart + 3U] = 2.f;
                    append(current, seg.verb == VectorPathVerb::Close ? 1.f : static_cast<float>(seg.verb));
                    append(seg.p0, static_cast<float>(seg.weight));
                    append(seg.p1, 0);
                    append(end, closes ? 2.f : (joinsNext ? 1.f : 0.f));
                    current = end;
                    ++batch.count;
                }
                if (batch.count != 0) vpOut.batches.push_back(std::move(batch));
            }
            continue;
        }

        if (r.kind == VecKind::PointCloud3d) {
            batch.kind = BK::Points;
            const auto& pts = r.cloud3->points();
            batch.data.reserve(pts.size() * 4U);
            for (std::size_t i = 0; i < pts.size(); ++i) {
                const float u = pts.size() > 1 ? static_cast<float>(i) / static_cast<float>(pts.size() - 1U) : 0.0f;
                pushPoint(pts[i].x, pts[i].y, pts[i].z, u);
            }
        } else if (r.kind == VecKind::Polyline3d) {
            batch.kind = BK::Lines;
            const auto& pts = r.poly3->points();
            if (pts.size() >= 2U) {
                const bool closed = (pts.size() >= 3U) &&
                    (std::abs(pts.front().x - pts.back().x) +
                     std::abs(pts.front().y - pts.back().y) +
                     std::abs(pts.front().z - pts.back().z) < 1e-6);
                batch.data.reserve((pts.size() - 1U) * 16U);
                for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
                    const float u0 = static_cast<float>(i) / static_cast<float>(pts.size() - 1U);
                    const float u1 = static_cast<float>(i + 1U) / static_cast<float>(pts.size() - 1U);
                    const bool hasPrev = (i > 0U) || closed;
                    const bool hasNext = (i + 2U < pts.size()) || closed;
                    const auto& pPrev = (i > 0U) ? pts[i - 1U] : (closed ? pts[pts.size() - 2U] : pts[0]);
                    const auto& pNext = (i + 2U < pts.size()) ? pts[i + 2U] : (closed ? pts[1] : pts[pts.size() - 1U]);
                    pushSeg(pPrev.x, pPrev.y, pPrev.z, hasPrev,
                            pts[i].x, pts[i].y, pts[i].z, u0,
                            pts[i + 1U].x, pts[i + 1U].y, pts[i + 1U].z, u1,
                            pNext.x, pNext.y, pNext.z, hasNext);
                }
            }
        } else if (r.kind == VecKind::Mesh3d) {
            batch.kind = r.isCustom ? BK::CustomMesh : BK::Mesh;
            batch.customArt = r.customArt;
            const auto posVec = r.mesh3.positions();
            const auto& idxVec = r.mesh3.indices();
            const std::uint32_t vCount = static_cast<std::uint32_t>(posVec.size() / 3U);
            const std::uint32_t tCount = static_cast<std::uint32_t>(idxVec.size() / 3U);
            const double* pPtr = posVec.data();
            const std::uint32_t* iPtr = idxVec.data();
            if (tCount > 0 && pPtr != nullptr && iPtr != nullptr) {
                batch.data.reserve(tCount * 48U);
                batch.indices.reserve(tCount * 3U);
                const auto& vColors = r.mesh3.vertexColors();
                const bool hasVColors = (vColors.size() >= static_cast<std::size_t>(vCount) * 4U);
                std::vector<float> cornerNormals;
                Impl::computeCreaseSplitCornerNormals(
                    pPtr, vCount, iPtr, tCount, cornerNormals);

                // Transform normal by cofactor (inverse-transpose) of model upper-3x3 to preserve non-uniform scale normals
                const double* mCols = r.model.cols.data();
                const double c00 = mCols[5] * mCols[10] - mCols[6] * mCols[9];
                const double c01 = mCols[6] * mCols[8]  - mCols[4] * mCols[10];
                const double c02 = mCols[4] * mCols[9]  - mCols[5] * mCols[8];
                const double c10 = mCols[2] * mCols[9]  - mCols[1] * mCols[10];
                const double c11 = mCols[0] * mCols[10] - mCols[2] * mCols[8];
                const double c12 = mCols[1] * mCols[8]  - mCols[0] * mCols[9];
                const double c20 = mCols[1] * mCols[6]  - mCols[2] * mCols[5];
                const double c21 = mCols[2] * mCols[4]  - mCols[0] * mCols[6];
                const double c22 = mCols[0] * mCols[5]  - mCols[1] * mCols[4];
                auto xformNormal = [&](float nx, float ny, float nz) -> std::array<float, 3> {
                    const double tx = c00 * nx + c10 * ny + c20 * nz;
                    const double ty = c01 * nx + c11 * ny + c21 * nz;
                    const double tz = c02 * nx + c12 * ny + c22 * nz;
                    const double len = std::sqrt(tx * tx + ty * ty + tz * tz);
                    if (len > 1e-12) {
                        return {static_cast<float>(tx / len), static_cast<float>(ty / len), static_cast<float>(tz / len)};
                    }
                    return {nx, ny, nz};
                };

                // Simple normalized UV from bounding box XZ
                double minX = 1e30, maxX = -1e30, minZ = 1e30, maxZ = -1e30;
                for (std::uint32_t vi = 0; vi < vCount; ++vi) {
                    const double px = pPtr[vi * 3 + 0];
                    const double pz = pPtr[vi * 3 + 2];
                    minX = std::min(minX, px); maxX = std::max(maxX, px);
                    minZ = std::min(minZ, pz); maxZ = std::max(maxZ, pz);
                }
                const double spanX = std::max(1e-6, maxX - minX);
                const double spanZ = std::max(1e-6, maxZ - minZ);
                for (std::uint32_t ti = 0; ti < tCount; ++ti) {
                    const std::uint32_t base = static_cast<std::uint32_t>(batch.data.size() / 16U);
                    for (std::uint32_t c = 0; c < 3U; ++c) {
                        const std::uint32_t vi = iPtr[ti * 3U + c];
                        const auto pos = xformPt(r.model, pPtr[vi * 3 + 0], pPtr[vi * 3 + 1], pPtr[vi * 3 + 2]);
                        const std::size_t nIdx = (static_cast<std::size_t>(ti) * 3U + c) * 3U;
                        const auto nrm = xformNormal(cornerNormals[nIdx + 0U], cornerNormals[nIdx + 1U], cornerNormals[nIdx + 2U]);
                        const float u = static_cast<float>((pPtr[vi * 3 + 0] - minX) / spanX);
                        const float v = static_cast<float>((pPtr[vi * 3 + 2] - minZ) / spanZ);
                        batch.data.push_back(static_cast<float>(pos[0] - cx));
                        batch.data.push_back(static_cast<float>(pos[1] - cy));
                        batch.data.push_back(static_cast<float>(pos[2] - cz));
                        batch.data.push_back(0.0f);
                        batch.data.push_back(nrm[0]);
                        batch.data.push_back(nrm[1]);
                        batch.data.push_back(nrm[2]);
                        batch.data.push_back(0.0f);
                        batch.data.push_back(u);
                        batch.data.push_back(v);
                        batch.data.push_back(0.0f);
                        batch.data.push_back(0.0f);
                        if (hasVColors) {
                            batch.data.push_back(vColors[static_cast<std::size_t>(vi) * 4U + 0U]);
                            batch.data.push_back(vColors[static_cast<std::size_t>(vi) * 4U + 1U]);
                            batch.data.push_back(vColors[static_cast<std::size_t>(vi) * 4U + 2U]);
                            batch.data.push_back(vColors[static_cast<std::size_t>(vi) * 4U + 3U]);
                        } else {
                            batch.data.push_back(1.0f);
                            batch.data.push_back(1.0f);
                            batch.data.push_back(1.0f);
                            batch.data.push_back(1.0f);
                        }
                    }
                    batch.indices.push_back(base + 0);
                    batch.indices.push_back(base + 1);
                    batch.indices.push_back(base + 2);
                    batch.count += 3U;
                }
            }
        }
        if (batch.count > 0) {
            bool merged = false;
            if (batch.kind == BK::Mesh) {
                for (auto& prev : vpOut.batches) {
                    if (prev.kind == BK::Mesh && prev.art == batch.art) {
                        const std::uint32_t vOffset = static_cast<std::uint32_t>(prev.data.size() / 16U);
                        prev.data.insert(prev.data.end(), batch.data.begin(), batch.data.end());
                        prev.indices.reserve(prev.indices.size() + batch.indices.size());
                        for (const auto idx : batch.indices) {
                            prev.indices.push_back(idx + vOffset);
                        }
                        prev.count += batch.count;
                        merged = true;
                        break;
                    }
                }
            }
            if (!merged) {
                vpOut.batches.push_back(std::move(batch));
            }
        }
    }

    impl_->pendingTasks.push_back(std::move(task));
    return target;
}

GpuImageHandle GraphicsHub::cmdDraw(const DrawRequest& request) {
    if (request.items.empty() && request.objects.empty() && request.imguiCallback) {
        return drawImGui(request.imguiWindow, request.width, request.height, request.imguiCallback);
    }
    const GpuImageHandle sceneImg = draw(request);
    if (request.imguiCallback) {
        const GpuImageHandle uiOverlay = drawImGui(request.imguiWindow, request.width, request.height, request.imguiCallback);
        return blendImages(sceneImg, {{.image = uiOverlay}});
    }
    return sceneImg;
}

GpuImageHandle GraphicsHub::cmdBlendImages(GpuImageHandle background,
                                           const std::vector<BlendLayer>& layers,
                                           std::uint32_t width,
                                           std::uint32_t height,
                                           std::uint8_t msaaSamples,
                                           const BlendCustomShader* customShader) {
    return blendImages(background, layers, width, height, msaaSamples, customShader);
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
    auto rowMajorToColMajor = [](const stucanvas::modeling::Mat4d& rm) -> Mat4dColMajor {
        Mat4dColMajor cm = Mat4dColMajor::identity();
        for (std::size_t row = 0; row < 4U; ++row) {
            for (std::size_t col = 0; col < 4U; ++col) {
                cm.cols[col * 4U + row] = rm.m[row * 4U + col];
            }
        }
        return cm;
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
            const GpuImageHandle target = impl_->acquirePooledImage(request.width, request.height, item.msaaSamples);
            Impl::PendingTask task{};
            task.kind = Impl::PendingTask::Kind::RenderSvgX;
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
    const GpuImageHandle target = impl_->acquirePooledImage(width, height, msaaSamples);

    Impl::PendingTask task{};
    task.kind = Impl::PendingTask::Kind::RenderSvgX;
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

GpuImageHandle GraphicsHub::Impl::dispatchVortexScene3D(
    std::uint32_t width,
    std::uint32_t height,
    const stucanvas::art::ArtStore* artPtr,
    const ArtScene3DConfig& config) {
    static const stucanvas::art::ArtStore kEmptyArt{};
    const auto& art = artPtr ? *artPtr : kEmptyArt;
    if (width == 0 || height == 0 || width > INT_MAX || height > INT_MAX) {
        throw std::runtime_error("GraphicsHub::drawScene3D(Vortex): invalid dimensions");
    }

    const SceneSettings3D& sceneSettings = config.sceneSettings;
    // Resolve convenience overrides onto the global scene settings.
    SceneIntegrator3D srcIntegrator = sceneSettings.integrator;
    if (config.rayTraceSamplesPerPixelOverride > 0U) {
        srcIntegrator.samplesPerPixel = config.rayTraceSamplesPerPixelOverride;
    }
    if (config.rayTraceMaxTotalBouncesOverride > 0U) {
        srcIntegrator.bounces.maxTotalBounces = config.rayTraceMaxTotalBouncesOverride;
    }
    SceneDenoiser3D srcDenoiser = sceneSettings.denoiser;
    if (config.rayTraceDenoiseEnabledOverride.has_value()) {
        srcDenoiser.enabled = *config.rayTraceDenoiseEnabledOverride;
    }
    if (srcDenoiser.enabled && srcDenoiser.backend == DenoiserBackend::None) {
        srcDenoiser.backend = DenoiserBackend::OptiX;
    }
    if (!srcDenoiser.enabled) {
        srcDenoiser.backend = DenoiserBackend::None;
    }

    auto scene = std::make_shared<vortex::SceneData>();
    scene->render_settings.width_pixels = width;
    scene->render_settings.height_pixels = height;
    scene->render_settings.samples_per_pixel = std::max(1U, srcIntegrator.samplesPerPixel);
    scene->render_settings.max_total_bounces = std::max(1U, srcIntegrator.bounces.maxTotalBounces);

    // Camera (aligned with Vortex SceneCamera)
    auto& cam = scene->scene_settings.camera;
    switch (config.camera.projection) {
        case CameraProjection::Orthographic: cam.projection = vortex::CameraProjection::Orthographic; break;
        case CameraProjection::Equirectangular: cam.projection = vortex::CameraProjection::Equirectangular; break;
        case CameraProjection::Fisheye: cam.projection = vortex::CameraProjection::Fisheye; break;
        case CameraProjection::Perspective:
        default: cam.projection = vortex::CameraProjection::Perspective; break;
    }
    cam.position_meters = {static_cast<float>(config.camera.eyePositionMeters.x), static_cast<float>(config.camera.eyePositionMeters.y), static_cast<float>(config.camera.eyePositionMeters.z)};
    cam.target_meters = {static_cast<float>(config.camera.targetPositionMeters.x), static_cast<float>(config.camera.targetPositionMeters.y), static_cast<float>(config.camera.targetPositionMeters.z)};
    cam.up_direction = {static_cast<float>(config.camera.upDirection.x), static_cast<float>(config.camera.upDirection.y), static_cast<float>(config.camera.upDirection.z)};
    cam.vertical_fov_degrees = static_cast<float>(config.camera.verticalFovDegrees);
    cam.orthographic_view_height_meters = std::max(1.0e-4f, static_cast<float>(config.camera.orthographicViewHeightMeters));
    cam.near_clip_meters = std::max(1e-4f, static_cast<float>(config.camera.nearClipPlaneMeters));
    cam.far_clip_meters = std::max(cam.near_clip_meters + 1.0f, static_cast<float>(config.camera.farClipPlaneMeters));
    cam.exposure_offset_ev = static_cast<float>(config.camera.exposureOffsetEv);
    cam.depth_of_field.enabled = config.camera.depthOfField.enabled;
    cam.depth_of_field.focus_distance_meters = std::max(0.0f, static_cast<float>(config.camera.depthOfField.focusDistanceMeters));
    cam.depth_of_field.aperture_f_stop = std::max(0.0f, static_cast<float>(config.camera.depthOfField.apertureFStop));
    cam.depth_of_field.aperture_blade_count = config.camera.depthOfField.apertureBladeCount;
    cam.depth_of_field.blade_rotation_radians = static_cast<float>(config.camera.depthOfField.bladeRotationRad);
    cam.lens.focal_length_mm = std::max(1.0e-3f, static_cast<float>(config.camera.lens.focalLengthMm));
    cam.lens.sensor_width_mm = std::max(1.0e-3f, static_cast<float>(config.camera.lens.sensorWidthMm));
    cam.lens.physical_fov_enabled = config.camera.lens.physicalFovEnabled;
    cam.lens.radial_distortion_k1 = static_cast<float>(config.camera.lens.radialDistortionK1);
    cam.lens.radial_distortion_k2 = static_cast<float>(config.camera.lens.radialDistortionK2);
    cam.lens.anamorphic_squeeze_ratio = static_cast<float>(config.camera.lens.anamorphicSqueezeRatio);
    cam.lens.vignetting_strength = static_cast<float>(config.camera.lens.vignettingStrength);
    cam.motion.enabled = config.camera.motion.enabled;
    cam.motion.end_position_meters = {static_cast<float>(config.camera.motion.endEyePositionMeters.x), static_cast<float>(config.camera.motion.endEyePositionMeters.y), static_cast<float>(config.camera.motion.endEyePositionMeters.z)};
    cam.motion.end_target_meters = {static_cast<float>(config.camera.motion.endTargetMeters.x), static_cast<float>(config.camera.motion.endTargetMeters.y), static_cast<float>(config.camera.motion.endTargetMeters.z)};
    cam.motion.end_up_direction = {static_cast<float>(config.camera.motion.endUpDirection.x), static_cast<float>(config.camera.motion.endUpDirection.y), static_cast<float>(config.camera.motion.endUpDirection.z)};
    cam.motion.rolling_shutter_fraction = static_cast<float>(config.camera.motion.rollingShutterFraction);

    // Integrator (aligned with Vortex SceneIntegrator)
    auto& dstInt = scene->scene_settings.integrator;
    dstInt.kind = static_cast<vortex::IntegratorKind>(srcIntegrator.kind);
    dstInt.samples_per_pixel = std::max(1U, srcIntegrator.samplesPerPixel);
    dstInt.sampling_random_seed = srcIntegrator.samplingRandomSeed;
    dstInt.animated_seed_per_frame = srcIntegrator.animatedSeedPerFrame;
    dstInt.bounces.max_total_bounces = std::max(1U, srcIntegrator.bounces.maxTotalBounces);
    dstInt.bounces.max_diffuse_bounces = srcIntegrator.bounces.maxDiffuseBounces;
    dstInt.bounces.max_glossy_bounces = srcIntegrator.bounces.maxGlossyBounces;
    dstInt.bounces.max_transmission_bounces = srcIntegrator.bounces.maxTransmissionBounces;
    dstInt.bounces.max_volume_scatter_bounces = srcIntegrator.bounces.maxVolumeScatterBounces;
    dstInt.bounces.max_transparent_bounces = srcIntegrator.bounces.maxTransparentBounces;
    dstInt.sampling.sampler = static_cast<vortex::SamplerKind>(srcIntegrator.sampling.sampler);
    dstInt.sampling.adaptive_sampling_enabled = srcIntegrator.sampling.adaptiveSamplingEnabled;
    dstInt.sampling.adaptive_relative_error_threshold = srcIntegrator.sampling.adaptiveRelativeErrorThreshold;
    dstInt.sampling.adaptive_min_samples_per_pixel = srcIntegrator.sampling.adaptiveMinSamplesPerPixel;
    dstInt.sampling.russian_roulette_start_bounce = srcIntegrator.sampling.russianRouletteStartBounce;
    dstInt.sampling.russian_roulette_min_survival_probability = srcIntegrator.sampling.russianRouletteMinSurvivalProbability;
    dstInt.clamping.direct_radiance_clamp_max = srcIntegrator.clamping.directRadianceClampMax;
    dstInt.clamping.indirect_radiance_clamp_max = srcIntegrator.clamping.indirectRadianceClampMax;
    dstInt.clamping.reflective_caustics_enabled = srcIntegrator.clamping.reflectiveCausticsEnabled;
    dstInt.clamping.refractive_caustics_enabled = srcIntegrator.clamping.refractiveCausticsEnabled;
    dstInt.clamping.subpixel_jitter_scale = srcIntegrator.clamping.subpixelJitterScale;
    dstInt.volume.step_rate_scale = srcIntegrator.volume.stepRateScale;
    dstInt.volume.max_integration_steps = std::max(32U, srcIntegrator.volume.maxIntegrationSteps);
    dstInt.volume.homogeneous_analytic_shortcut_enabled = srcIntegrator.volume.homogeneousAnalyticShortcutEnabled;
    dstInt.volume.null_scattering_biasing_factor = srcIntegrator.volume.nullScatteringBiasingFactor;
    dstInt.acceleration.enable_shader_execution_reordering = srcIntegrator.acceleration.shaderExecutionReorderingEnabled;
    dstInt.acceleration.light_tree_enabled = srcIntegrator.acceleration.lightTreeEnabled;
    dstInt.acceleration.restir_di_enabled = srcIntegrator.acceleration.restirDiEnabled;
    dstInt.acceleration.restir_gi_enabled = srcIntegrator.acceleration.restirGiEnabled;
    dstInt.acceleration.path_guiding_enabled = srcIntegrator.acceleration.pathGuidingEnabled;
    dstInt.acceleration.enable_neural_radiance_cache = srcIntegrator.acceleration.neuralRadianceCacheEnabled;
    dstInt.acceleration.mega_geometry_enabled = srcIntegrator.acceleration.megaGeometryEnabled;

    // Denoiser (aligned with Vortex SceneDenoiser)
    auto& dstDen = scene->scene_settings.denoiser;
    dstDen.enabled = srcDenoiser.enabled;
    dstDen.backend = static_cast<vortex::DenoiserBackend>(srcDenoiser.backend);
    dstDen.denoised_output_weight = srcDenoiser.denoisedOutputWeight;
    dstDen.start_denoising_after_sample = srcDenoiser.startDenoisingAfterSample;
    dstDen.keep_noisy_pass_enabled = srcDenoiser.keepNoisyPassEnabled;
    dstDen.guides.albedo_guide_enabled = srcDenoiser.guides.albedoGuideEnabled;
    dstDen.guides.normal_guide_enabled = srcDenoiser.guides.normalGuideEnabled;
    dstDen.guides.specular_albedo_guide_enabled = srcDenoiser.guides.specularAlbedoGuideEnabled;
    dstDen.guides.guide_prefilter_enabled = srcDenoiser.guides.guidePrefilterEnabled;
    dstDen.temporal.enabled = srcDenoiser.temporal.enabled;
    dstDen.temporal.motion_vectors_enabled = srcDenoiser.temporal.motionVectorsEnabled;
    dstDen.temporal.flow_trustworthiness_enabled = srcDenoiser.temporal.flowTrustworthinessEnabled;
    dstDen.temporal.previous_output_enabled = srcDenoiser.temporal.previousOutputEnabled;
    dstDen.temporal.history_blend_weight = srcDenoiser.temporal.historyBlendWeight;
    dstDen.optix.model_kind = static_cast<vortex::OptixModelKind>(srcDenoiser.optix.modelKind);
    dstDen.optix.alpha_mode = static_cast<vortex::OptixAlphaMode>(srcDenoiser.optix.alphaMode);
    dstDen.optix.denoise_aov_layers_enabled = srcDenoiser.optix.denoiseAovLayersEnabled;
    dstDen.optix.upscale_2x_enabled = srcDenoiser.optix.upscale2xEnabled;
    dstDen.oidn.quality = static_cast<vortex::OidnQuality>(srcDenoiser.oidn.quality);
    dstDen.oidn.hdr_input_enabled = srcDenoiser.oidn.hdrInputEnabled;
    dstDen.oidn.clean_auxiliary_images = srcDenoiser.oidn.cleanAuxiliaryImages;
    dstDen.oidn.input_radiance_scale = srcDenoiser.oidn.inputRadianceScale;

    // DLSS (aligned with Vortex SceneDlss)
    const SceneDlss3D& srcDlss = sceneSettings.dlss;
    auto& dstDlss = scene->scene_settings.dlss;
    dstDlss.enabled = srcDlss.enabled;
    dstDlss.mode = static_cast<vortex::DlssMode>(srcDlss.mode);
    dstDlss.quality = static_cast<vortex::DlssQuality>(srcDlss.quality);
    dstDlss.temporal.custom_render_scale_factor = srcDlss.temporal.customRenderScaleFactor;
    dstDlss.temporal.subpixel_jitter_enabled = srcDlss.temporal.subpixelJitterEnabled;
    dstDlss.temporal.motion_vector_scale_xy = {srcDlss.temporal.motionVectorScaleXy[0], srcDlss.temporal.motionVectorScaleXy[1]};
    dstDlss.temporal.depth_inverted_enabled = srcDlss.temporal.depthInvertedEnabled;
    dstDlss.temporal.jittered_motion_vectors_enabled = srcDlss.temporal.jitteredMotionVectorsEnabled;
    dstDlss.ray_recon_guides.output_diffuse_albedo_enabled = srcDlss.rayReconGuides.outputDiffuseAlbedoEnabled;
    dstDlss.ray_recon_guides.output_specular_albedo_enabled = srcDlss.rayReconGuides.outputSpecularAlbedoEnabled;
    dstDlss.ray_recon_guides.output_normals_roughness_enabled = srcDlss.rayReconGuides.outputNormalsRoughnessEnabled;
    dstDlss.ray_recon_guides.output_specular_hit_dist_enabled = srcDlss.rayReconGuides.outputSpecularHitDistEnabled;
    dstDlss.ray_recon_guides.output_motion_vectors_enabled = srcDlss.rayReconGuides.outputMotionVectorsEnabled;
    dstDlss.controls.model_preset = static_cast<vortex::DlssPreset>(srcDlss.controls.modelPreset);
    dstDlss.controls.auto_exposure_enabled = srcDlss.controls.autoExposureEnabled;
    dstDlss.controls.pre_exposure_scale = srcDlss.controls.preExposureScale;
    dstDlss.controls.require_vulkan_interop_enabled = srcDlss.controls.requireVulkanInteropEnabled;
    dstDlss.controls.show_debug_watermark_enabled = srcDlss.controls.showDebugWatermarkEnabled;
    dstDlss.neural_rendering.neural_rendering_strength = srcDlss.neuralRendering.neuralRenderingStrength;
    dstDlss.neural_rendering.lock_geometry_edges_enabled = srcDlss.neuralRendering.lockGeometryEdgesEnabled;
    dstDlss.neural_rendering.feed_material_buffers_enabled = srcDlss.neuralRendering.feedMaterialBuffersEnabled;
    dstDlss.neural_rendering.temporal_consistency_enabled = srcDlss.neuralRendering.temporalConsistencyEnabled;
    dstDlss.neural_rendering.precision = static_cast<vortex::NeuralPrecision>(srcDlss.neuralRendering.precision);
    dstDlss.frame_gen.mode = static_cast<vortex::MultiFrameGenMode>(srcDlss.frameGen.mode);
    dstDlss.frame_gen.target_frames_per_second = srcDlss.frameGen.targetFramesPerSecond;
    dstDlss.frame_gen.frame_sub_index = srcDlss.frameGen.frameSubIndex;
    dstDlss.frame_gen.optical_flow_enabled = srcDlss.frameGen.opticalFlowEnabled;
    dstDlss.frame_gen.reflex_mode = static_cast<vortex::ReflexMode>(srcDlss.frameGen.reflexMode);
    dstDlss.guided_neural_3d.style = static_cast<vortex::Dlss5StylePreset>(srcDlss.guidedNeural3d.style);
    dstDlss.guided_neural_3d.structure_intensity = srcDlss.guidedNeural3d.structureIntensity;
    dstDlss.guided_neural_3d.tone_intensity = srcDlss.guidedNeural3d.toneIntensity;
    dstDlss.guided_neural_3d.skin_intensity = srcDlss.guidedNeural3d.skinIntensity;
    dstDlss.guided_neural_3d.automask_weight = srcDlss.guidedNeural3d.automaskWeight;
    dstDlss.guided_neural_3d.noise_injection_strength = srcDlss.guidedNeural3d.noiseInjectionStrength;
    dstDlss.guided_neural_3d.artistic_intent_lock = srcDlss.guidedNeural3d.artisticIntentLock;
    dstDlss.guided_neural_3d.contact_shadow_boost = srcDlss.guidedNeural3d.contactShadowBoost;
    dstDlss.guided_neural_3d.micro_detail_synthesis = srcDlss.guidedNeural3d.microDetailSynthesis;
    dstDlss.guided_neural_3d.enable_semantic_ai_mask = srcDlss.guidedNeural3d.enableSemanticAiMask;
    dstDlss.guided_neural_3d.use_object_id_semantics = srcDlss.guidedNeural3d.useObjectIdSemantics;
    dstDlss.guided_neural_3d.semantic_preservation = srcDlss.guidedNeural3d.semanticPreservation;
    dstDlss.guided_neural_3d.bypass_object_ids = srcDlss.guidedNeural3d.bypassObjectIds;

    // AI generation (aligned with Vortex SceneAiGen)
    const SceneAiGen3D& srcAiGen = sceneSettings.aiGen;
    auto& dstAiGen = scene->scene_settings.ai_gen;
    dstAiGen.enabled = srcAiGen.enabled;
    dstAiGen.mode = static_cast<vortex::AiGenMode>(srcAiGen.mode);
    dstAiGen.denoise_strength_01 = srcAiGen.denoiseStrength01;
    dstAiGen.classifier_free_guidance_scale = srcAiGen.classifierFreeGuidanceScale;
    dstAiGen.depth_control_weight = srcAiGen.depthControlWeight;
    dstAiGen.normal_control_weight = srcAiGen.normalControlWeight;
    dstAiGen.albedo_control_weight = srcAiGen.albedoControlWeight;
    dstAiGen.style_tint_linear_rgb = {srcAiGen.styleTintLinearRgb[0], srcAiGen.styleTintLinearRgb[1], srcAiGen.styleTintLinearRgb[2]};
    dstAiGen.style_contrast = srcAiGen.styleContrast;
    dstAiGen.random_seed = srcAiGen.randomSeed;
    dstAiGen.temporal_coherence_enabled = srcAiGen.temporalCoherenceEnabled;

    // Anti-aliasing
    const auto& srcAa = sceneSettings.antiAliasing;
    auto& dstAa = scene->anti_aliasing;
    dstAa.mode = static_cast<vortex::AntiAliasingMode>(srcAa.mode);
    dstAa.pixel_filter_kind = static_cast<vortex::PixelFilterKind>(srcAa.pixelFilterKind);
    dstAa.filter_width_pixels = std::max(0.25f, srcAa.filterWidthPixels);
    dstAa.blue_noise_enabled = srcAa.blueNoiseEnabled;
    dstAa.ray_cones_enabled = srcAa.rayConesEnabled;
    dstAa.mip_bias = srcAa.mipBias;
    dstAa.roughness_antialiasing_enabled = srcAa.roughnessAntialiasingEnabled;

    // Photographic post-processing (Vortex native CUDA HDR pipeline)
    const auto& srcPp = sceneSettings.postProcess;
    auto& dstPp = scene->scene_settings.post_process;
    dstPp.enabled = srcPp.enabled;
    dstPp.exposure_ev = srcPp.exposureEv;
    dstPp.tonemap_operator = static_cast<std::uint8_t>(srcPp.tonemap);
    dstPp.bloom_intensity = std::max(0.0f, srcPp.bloomIntensity);
    dstPp.bloom_threshold = std::max(0.0f, srcPp.bloomThreshold);
    dstPp.bloom_radius_px = std::clamp(srcPp.bloomRadiusPx, 1.0f, 128.0f);
    dstPp.glare_intensity = std::max(0.0f, srcPp.glareIntensity);
    dstPp.glare_threshold = std::max(0.0f, srcPp.glareThreshold);
    dstPp.vignette_strength = std::max(0.0f, srcPp.vignetteStrength);
    dstPp.chromatic_aberration = std::max(0.0f, srcPp.chromaticAberration);
    dstPp.film_grain_strength = std::max(0.0f, srcPp.filmGrainStrength);
    dstPp.film_grain_seed = srcPp.filmGrainSeed;
    dstPp.contrast = std::max(0.0f, srcPp.contrast);
    dstPp.saturation = std::max(0.0f, srcPp.saturation);
    dstPp.temperature = std::clamp(srcPp.temperature, -1.0f, 1.0f);
    dstPp.tint = std::clamp(srcPp.tint, -1.0f, 1.0f);

    // Environment
    const auto& srcEnv = sceneSettings.environment;
    auto& dstEnv = scene->scene_settings.environment;
    dstEnv.kind = static_cast<vortex::EnvironmentKind>(srcEnv.kind);
    dstEnv.background_zenith_color_linear_rgb = {srcEnv.zenithColorLinearRgb[0], srcEnv.zenithColorLinearRgb[1], srcEnv.zenithColorLinearRgb[2]};
    dstEnv.horizon_color_linear_rgb = {srcEnv.horizonColorLinearRgb[0], srcEnv.horizonColorLinearRgb[1], srcEnv.horizonColorLinearRgb[2]};
    dstEnv.ground_color_linear_rgb = {srcEnv.groundColorLinearRgb[0], srcEnv.groundColorLinearRgb[1], srcEnv.groundColorLinearRgb[2]};
    dstEnv.tint_linear_rgb = {srcEnv.tintLinearRgb[0], srcEnv.tintLinearRgb[1], srcEnv.tintLinearRgb[2]};
    dstEnv.intensity_scale = std::max(0.0f, srcEnv.environmentIntensityScale);
    // StuCanvas stores radians; Vortex lowering expects degrees for rotation_yaw.
    dstEnv.rotation_yaw_degrees = srcEnv.environmentRotationYawRad * (180.0f / 3.14159265358979323846f);
    dstEnv.hdri.uv_offset = {srcEnv.hdriUvOffsetU, srcEnv.hdriUvOffsetV};
    dstEnv.hdri.mis_enabled = srcEnv.hdriMisEnabled;
    dstEnv.hdri.max_luminance_clamp = std::max(0.0f, srcEnv.hdriMaxLuminanceClamp);
    dstEnv.physical_sky.sun_elevation_degrees = srcEnv.sunElevationDeg;
    dstEnv.physical_sky.sun_azimuth_degrees = srcEnv.sunAzimuthDeg;
    dstEnv.physical_sky.sun_angular_radius_degrees = std::clamp(srcEnv.sunAngularRadiusDeg, 0.0f, 45.0f);
    dstEnv.physical_sky.sun_radiance_scale = srcEnv.physicalSunRadianceScale;
    dstEnv.physical_sky.turbidity_factor = srcEnv.skyTurbidityFactor;
    dstEnv.physical_sky.ozone_absorption_factor = srcEnv.skyOzoneAbsorptionFactor;
    dstEnv.physical_sky.ground_albedo_linear_rgb = {srcEnv.skyGroundAlbedoLinearRgb[0], srcEnv.skyGroundAlbedoLinearRgb[1], srcEnv.skyGroundAlbedoLinearRgb[2]};
    dstEnv.atmosphere.enabled = srcEnv.analyticAtmosphereEnabled;
    dstEnv.atmosphere.scatter_color_linear_rgb = {srcEnv.analyticAtmosphereScatterColorLinearRgb[0], srcEnv.analyticAtmosphereScatterColorLinearRgb[1], srcEnv.analyticAtmosphereScatterColorLinearRgb[2]};
    dstEnv.atmosphere.absorption_color_linear_rgb = {srcEnv.analyticAtmosphereAbsorptionColorLinearRgb[0], srcEnv.analyticAtmosphereAbsorptionColorLinearRgb[1], srcEnv.analyticAtmosphereAbsorptionColorLinearRgb[2]};
    dstEnv.atmosphere.density_per_meter = std::max(0.0f, srcEnv.analyticAtmosphereDensityPerMeter);
    dstEnv.atmosphere.henyey_greenstein_g = std::clamp(srcEnv.analyticAtmosphereHenyeyGreensteinG, -0.99f, 0.99f);
    dstEnv.atmosphere.height_falloff_per_meter = std::max(0.0f, srcEnv.analyticAtmosphereHeightFalloffPerMeter);
    dstEnv.atmosphere.base_height_meters = srcEnv.analyticAtmosphereBaseHeightMeters;
    dstEnv.visibility.visible_to_camera = srcEnv.visibleToCamera;
    dstEnv.visibility.visible_to_glossy = srcEnv.visibleToGlossy;
    dstEnv.visibility.visible_to_diffuse = srcEnv.visibleToDiffuse;
    dstEnv.visibility.override_camera_background_enabled = srcEnv.overrideCameraBackgroundEnabled;
    dstEnv.visibility.camera_background_color_linear_rgb = {srcEnv.cameraBackgroundColorLinearRgb[0], srcEnv.cameraBackgroundColorLinearRgb[1], srcEnv.cameraBackgroundColorLinearRgb[2]};

    // Texture resolver
    std::unordered_map<std::uint32_t, vortex::Id> texIdMap;
    auto resolveTex = [&](std::uint32_t srcTexId) -> vortex::Id {
        if (srcTexId == 0U) return 0U;
        if (auto it = texIdMap.find(srcTexId); it != texIdMap.end()) return it->second;
        const auto* t = art.findTexture(srcTexId);
        if (!t) return 0U;
        vortex::TextureAsset vt{};
        vt.id = static_cast<vortex::Id>(scene->resource_pool.textures.size() + 1U);
        vt.width = t->width;
        vt.height = t->height;
        vt.format = (t->format == stucanvas::art::TextureFormat::Float32Rgba)
            ? vortex::PixelFormat::RGBA32F
            : vortex::PixelFormat::RGBA8_UNorm;
        vt.color_space = (t->format == stucanvas::art::TextureFormat::Rgba8Srgb)
            ? vortex::ColorSpace::SRGB
            : vortex::ColorSpace::Linear;
        auto toWrap = [](stucanvas::art::TextureWrap w) {
            switch (w) {
                case stucanvas::art::TextureWrap::ClampToEdge: return vortex::WrapMode::Clamp;
                case stucanvas::art::TextureWrap::MirroredRepeat: return vortex::WrapMode::Mirror;
                case stucanvas::art::TextureWrap::Repeat:
                default: return vortex::WrapMode::Repeat;
            }
        };
        vt.wrap_u = toWrap(t->wrapU);
        vt.wrap_v = toWrap(t->wrapV);
        // Vortex exposes a single filter; nearest wins if either StuCanvas filter requests it.
        vt.filter = (t->minFilter == stucanvas::art::TextureFilter::Nearest ||
                     t->magFilter == stucanvas::art::TextureFilter::Nearest)
            ? vortex::FilterMode::Nearest
            : vortex::FilterMode::Linear;
        if (t->format == stucanvas::art::TextureFormat::Float32Rgba) {
            const auto* b = reinterpret_cast<const std::byte*>(t->floatPixels.data());
            vt.pixels.assign(b, b + t->floatPixels.size() * sizeof(float));
        } else {
            const auto* b = reinterpret_cast<const std::byte*>(t->rgbaBytes.data());
            vt.pixels.assign(b, b + t->rgbaBytes.size());
        }
        scene->resource_pool.textures.push_back(std::move(vt));
        texIdMap[srcTexId] = scene->resource_pool.textures.back().id;
        return scene->resource_pool.textures.back().id;
    };

    if (srcEnv.hdriTextureId != 0U) {
        dstEnv.hdri.texture_id = resolveTex(srcEnv.hdriTextureId);
    }
    if (sceneSettings.dlss.guidedNeural3d.engineMaskTextureId != 0U) {
        scene->scene_settings.dlss.guided_neural_3d.engine_mask_texture_id =
            resolveTex(sceneSettings.dlss.guidedNeural3d.engineMaskTextureId);
    }

    auto hasTexture = [&](const std::uint32_t texId) {
        return texId != 0U && art.findTexture(texId) != nullptr;
    };
    auto makeTexBinding = [&](const std::uint32_t texId,
                              const std::uint8_t channel,
                              const std::uint8_t uvSet,
                              const std::array<float, 4>& factor,
                              const float uvScaleX,
                              const float uvScaleY,
                              const float uvOffsetX,
                              const float uvOffsetY,
                              const float uvRotationRad) {
        vortex::TextureBinding tb{};
        tb.texture_id = resolveTex(texId);
        tb.channel = channel;
        tb.uv_set = uvSet;
        tb.uv_scale = {uvScaleX, uvScaleY};
        tb.uv_offset = {uvOffsetX, uvOffsetY};
        tb.uv_rotation = uvRotationRad;
        tb.factor = {factor[0], factor[1], factor[2], factor[3]};
        return tb;
    };
    const auto bindOpenPbrTex = [&](const std::uint32_t texId,
                                    const std::uint8_t channel,
                                    const std::array<float, 4>& factor,
                                    const stucanvas::art::OpenPbrMaterialNode& om) {
        return makeTexBinding(texId, channel, om.uvSet, factor,
                              om.uvScaleX, om.uvScaleY, om.uvOffsetX, om.uvOffsetY, om.uvRotationRad);
    };
    const auto scalarFactor = [](const float v) {
        return std::array<float, 4>{v, v, v, 1.0f};
    };
    const auto colorFactor = [](const std::array<float, 3>& c) {
        return std::array<float, 4>{c[0], c[1], c[2], 1.0f};
    };
    // ArtProfile resolver. Surface materials share one profile per art id;
    // volume profiles are keyed by (art id, density resource, temperature resource)
    // so the same VolumeMaterial can be reused by multiple Volume3d resources.
    std::unordered_map<std::uint32_t, vortex::Id> artProfileMap;
    std::map<std::array<std::uint32_t, 4>, vortex::Id> volumeProfileMap;
    auto resolveArtProfile = [&](std::uint32_t artId,
                                 vortex::Id volumeResId = 0,
                                 vortex::Id tempResId = 0,
                                 vortex::Id emissionResId = 0,
                                 const stucanvas::art::OpenPbrMaterialNode* inlineOm = nullptr,
                                 const stucanvas::art::AnimeMaterialNode* inlineAm = nullptr,
                                 const stucanvas::art::VolumeMaterialNode* inlineVm = nullptr) -> vortex::Id {
        if (const auto* vm = (inlineVm != nullptr) ? inlineVm : art.findVolumeMaterial(artId)) {
            const std::array<std::uint32_t, 4> key{
                artId, static_cast<std::uint32_t>(volumeResId), static_cast<std::uint32_t>(tempResId),
                static_cast<std::uint32_t>(emissionResId)};
            if (inlineVm == nullptr) {
                if (auto it = volumeProfileMap.find(key); it != volumeProfileMap.end()) return it->second;
            }
            const vortex::Id profileId = static_cast<vortex::Id>(scene->art_pool.profiles.size() + 1U);
            vortex::ArtProfile prof{};
            prof.id = profileId;
            vortex::VolumeArtAsset va{};
            va.id = static_cast<vortex::Id>(scene->art_pool.volumes.size() + 1U);
            va.kind = (vm->kind == stucanvas::art::VolumeKind::Homogeneous)
                ? vortex::VolumeKind::Homogeneous
                : vortex::VolumeKind::Heterogeneous;
            va.volume_resource_id = volumeResId;
            va.temperature_field_resource_id = tempResId;
            va.emission_field_resource_id = emissionResId;
            va.scatter_color_linear_rgb = {vm->scatteringColorLinearRgb[0], vm->scatteringColorLinearRgb[1], vm->scatteringColorLinearRgb[2]};
            va.absorption_color_linear_rgb = {vm->absorptionColorLinearRgb[0], vm->absorptionColorLinearRgb[1], vm->absorptionColorLinearRgb[2]};
            va.density_per_meter = vm->densityPerMeter;
            va.henyey_greenstein_g = vm->henyeyGreensteinG;
            va.rayleigh_phase_mix_weight = vm->rayleighPhaseMixWeight;
            va.emission_intensity_scale = vm->emissionIntensityScale;
            va.blackbody_emission_scale = vm->blackbodyEmissionScale;
            va.emission_color_linear_rgb = {vm->emissionColorLinearRgb[0], vm->emissionColorLinearRgb[1], vm->emissionColorLinearRgb[2]};
            va.blackbody_temperature_enabled = vm->blackbodyTemperatureEnabled;
            va.temperature_scale_kelvin = vm->temperatureScaleKelvin;
            va.temperature_offset_kelvin = vm->temperatureOffsetKelvin;
            va.noise_strength_01 = vm->noiseStrength01;
            va.noise_frequency_per_meter = vm->noiseFrequencyPerMeter;
            va.noise_octaves = vm->noiseOctaves;
            va.height_falloff_per_meter = vm->heightFalloffPerMeter;
            va.base_height_meters = vm->baseHeightMeters;
            va.multi_scatter_boost_factor = vm->multiScatterBoostFactor;
            scene->art_pool.volumes.push_back(std::move(va));
            prof.volume_id = scene->art_pool.volumes.back().id;
            scene->art_pool.profiles.push_back(std::move(prof));
            if (inlineVm == nullptr) {
                volumeProfileMap[key] = profileId;
            }
            return profileId;
        }
        const bool hasInlineSurface = (inlineOm != nullptr || inlineAm != nullptr);
        if (!hasInlineSurface) {
            if (auto it = artProfileMap.find(artId); it != artProfileMap.end()) return it->second;
        }
        const vortex::Id profileId = static_cast<vortex::Id>(scene->art_pool.profiles.size() + 1U);
        vortex::ArtProfile prof{};
        prof.id = profileId;

        if (const auto* om = (inlineOm != nullptr) ? inlineOm : art.findOpenPbrMaterial(artId)) {
            vortex::OpenPbrShader s{};
            const auto bindFloat = [&](const std::uint32_t texId, const float scalar, const std::uint8_t channel,
                                       const std::array<float, 4>& factor) -> vortex::FloatParam {
                return hasTexture(texId)
                    ? vortex::FloatParam{bindOpenPbrTex(texId, channel, factor, *om)}
                    : vortex::FloatParam{scalar};
            };
            const auto bindVec3 = [&](const std::uint32_t texId, const std::array<float, 3>& color,
                                      const std::uint8_t channel) -> vortex::Vec3Param {
                return hasTexture(texId)
                    ? vortex::Vec3Param{bindOpenPbrTex(texId, channel, colorFactor(color), *om)}
                    : vortex::Vec3Param{vortex::Vec3{color[0], color[1], color[2]}};
            };
            s.base_weight = bindFloat(om->baseWeightMapId, om->baseWeight, 0, scalarFactor(om->baseWeight));
            if (hasTexture(om->baseColorMapId)) {
                s.base_color = bindOpenPbrTex(om->baseColorMapId, 0,
                    {om->baseColor[0], om->baseColor[1], om->baseColor[2], om->baseColor[3]}, *om);
            } else {
                s.base_color = vortex::Vec3{om->baseColor[0], om->baseColor[1], om->baseColor[2]};
            }
            s.base_diffuse_roughness = om->diffuseRoughness;
            s.base_metalness = bindFloat(om->metallicMapId, om->metallic, om->metallicMapChannel,
                                         scalarFactor(om->metallic));
            s.specular_weight = bindFloat(om->specularWeightMapId, om->specularWeight, 0,
                                          scalarFactor(om->specularWeight));
            s.specular_color = bindVec3(om->specularColorMapId, om->specularColor, 0);
            s.specular_roughness = bindFloat(om->roughnessMapId, om->roughness, om->roughnessMapChannel,
                                             scalarFactor(om->roughness));
            s.specular_roughness_anisotropy = om->anisotropy;
            s.specular_anisotropy_rotation = om->anisotropyRotation;
            s.specular_ior = om->ior;
            if (hasTexture(om->specularAnisotropyMapId)) {
                s.specular_anisotropy_map = bindOpenPbrTex(
                    om->specularAnisotropyMapId, 0, {1.0f, 1.0f, 1.0f, 1.0f}, *om);
            }
            s.coat_weight = bindFloat(om->coatWeightMapId, om->coatWeight, 0, scalarFactor(om->coatWeight));
            s.coat_color = vortex::Vec3{om->coatColor[0], om->coatColor[1], om->coatColor[2]};
            s.coat_roughness = bindFloat(om->coatRoughnessMapId, om->coatRoughness, 0,
                                         scalarFactor(om->coatRoughness));
            s.coat_roughness_anisotropy = om->coatRoughnessAnisotropy;
            s.coat_ior = om->coatIor;
            s.coat_darkening = om->coatDarkening;
            s.coat_anisotropy_rotation = om->coatAnisotropyRotation;
            s.fuzz_weight = bindFloat(om->fuzzWeightMapId, om->fuzzWeight, 0, scalarFactor(om->fuzzWeight));
            s.fuzz_color = bindVec3(om->fuzzColorMapId, om->fuzzColor, 0);
            s.fuzz_roughness = bindFloat(om->fuzzRoughnessMapId, om->fuzzRoughness, 0,
                                         scalarFactor(om->fuzzRoughness));
            s.subsurface_weight = om->subsurfaceWeight;
            s.subsurface_color = vortex::Vec3{om->subsurfaceColor[0], om->subsurfaceColor[1], om->subsurfaceColor[2]};
            s.subsurface_radius = om->subsurfaceRadius;
            s.subsurface_radius_scale = vortex::Vec3{om->subsurfaceRadiusScale[0], om->subsurfaceRadiusScale[1], om->subsurfaceRadiusScale[2]};
            s.subsurface_scatter_anisotropy = om->subsurfaceAnisotropy;
            s.transmission_weight = bindFloat(om->transmissionMapId, om->transmissionWeight, 0,
                                              scalarFactor(om->transmissionWeight));
            s.transmission_color = bindVec3(om->transmissionColorMapId, om->transmissionColor, 0);
            s.transmission_depth = om->transmissionDepth;
            s.transmission_scatter = vortex::Vec3{om->transmissionScatter[0], om->transmissionScatter[1], om->transmissionScatter[2]};
            s.transmission_scatter_anisotropy = om->transmissionAnisotropy;
            s.transmission_dispersion_scale = om->dispersionScale;
            s.transmission_dispersion_abbe_number = om->dispersionAbbeNumber;
            s.thin_film_weight = bindFloat(om->thinFilmWeightMapId, om->thinFilmWeight, 0,
                                           scalarFactor(om->thinFilmWeight));
            s.thin_film_thickness = om->thinFilmThicknessNm * 0.001f;
            s.thin_film_thickness_min = std::max(0.0f, om->thinFilmThicknessMinNm * 0.001f);
            s.thin_film_ior = om->thinFilmIor;
            if (hasTexture(om->thinFilmThicknessMapId)) {
                s.thin_film_thickness = bindOpenPbrTex(
                    om->thinFilmThicknessMapId, 0, {0.001f, 0.001f, 0.001f, 1.0f}, *om);
            }
            s.emission_luminance = om->emissionLuminance;
            s.emission_color = bindVec3(om->emissiveMapId, om->emissionColor, 0);
            s.geometry_opacity = om->opacity;
            s.geometry_thin_walled = om->thinWalled;
            s.normal_scale = om->normalScale;
            s.coat_normal_scale = om->coatNormalScale;
            s.occlusion_strength = std::clamp(om->occlusionStrength, 0.0f, 1.0f);
            s.alpha_mode = om->alphaBlend ? vortex::AlphaMode::Blend
                : (om->alphaMask ? vortex::AlphaMode::Mask : vortex::AlphaMode::Opaque);
            s.alpha_cutoff = std::clamp(om->alphaCutoff, 0.0f, 1.0f);
            s.double_sided = om->doubleSided;
            s.unlit = om->unlit;
            s.diffuse_transmission_weight = bindFloat(
                om->diffuseTransmissionWeightMapId, om->diffuseTransmissionWeight, 0,
                scalarFactor(om->diffuseTransmissionWeight));
            s.diffuse_transmission_color = bindVec3(
                om->diffuseTransmissionColorMapId, om->diffuseTransmissionColor, 0);
            if (hasTexture(om->normalMapId)) {
                s.normal_map = bindOpenPbrTex(om->normalMapId, 0, {1.0f, 1.0f, 1.0f, 1.0f}, *om);
            }
            if (hasTexture(om->coatNormalMapId)) {
                s.coat_normal_map = bindOpenPbrTex(om->coatNormalMapId, 0, {1.0f, 1.0f, 1.0f, 1.0f}, *om);
            }
            if (hasTexture(om->occlusionMapId)) {
                s.occlusion_map = bindOpenPbrTex(om->occlusionMapId, 0, {1.0f, 1.0f, 1.0f, 1.0f}, *om);
            }

            const vortex::Id surfId = static_cast<vortex::Id>(scene->art_pool.surfaces.size() + 1U);
            scene->art_pool.surfaces.push_back(vortex::SurfaceShaderAsset{.id = surfId, .surface = std::move(s)});
            prof.surface_id = surfId;
        } else if (const auto* am = (inlineAm != nullptr) ? inlineAm : art.findAnimeMaterial(artId)) {
            vortex::AnimeShader s{};
            const auto bindAnimeTex = [&](const std::uint32_t texId, const std::uint8_t channel,
                                          const std::array<float, 4>& factor) {
                return makeTexBinding(texId, channel, am->uvSet, factor,
                                      am->uvScaleX, am->uvScaleY, am->uvOffsetX, am->uvOffsetY, am->uvRotationRad);
            };
            const auto bindAnimeFloat = [&](const std::uint32_t texId, const float scalar,
                                            const std::array<float, 4>& factor) -> vortex::FloatParam {
                return hasTexture(texId) ? vortex::FloatParam{bindAnimeTex(texId, 0, factor)}
                                         : vortex::FloatParam{scalar};
            };
            const auto bindAnimeVec3 = [&](const std::uint32_t texId, const std::array<float, 3>& color) -> vortex::Vec3Param {
                return hasTexture(texId) ? vortex::Vec3Param{bindAnimeTex(texId, 0, colorFactor(color))}
                                         : vortex::Vec3Param{vortex::Vec3{color[0], color[1], color[2]}};
            };
            s.base_color = bindAnimeVec3(am->baseColorMapId, am->baseColor);
            s.shadow_color = bindAnimeVec3(am->shadowColorMapId, am->shadowColor);
            s.deep_shadow_color = bindAnimeVec3(am->deepShadowColorMapId, am->deepShadowColor);
            s.threshold = bindAnimeFloat(am->thresholdMapId, am->threshold, scalarFactor(am->threshold));
            s.opacity = bindAnimeFloat(am->opacityMapId, am->opacity, scalarFactor(am->opacity));
            s.shadow_softness = am->shadowSoftness;
            s.deep_shadow_threshold = am->deepShadowThreshold;
            if (hasTexture(am->rampTextureId)) s.ramp_texture = bindAnimeTex(am->rampTextureId, 0, {1, 1, 1, 1});
            if (hasTexture(am->sdfFaceShadowMapId)) s.sdf_face_shadow_map = bindAnimeTex(am->sdfFaceShadowMapId, 0, {1, 1, 1, 1});
            s.sss_color = {am->sssColor[0], am->sssColor[1], am->sssColor[2]};
            s.sss_width = am->sssWidth;
            s.sss_intensity = am->sssIntensity;
            s.metalness = bindAnimeFloat(am->metalnessMapId, am->metalness, scalarFactor(am->metalness));
            s.roughness = bindAnimeFloat(am->roughnessMapId, am->roughness, scalarFactor(am->roughness));
            s.specular_color = {am->specularColor[0], am->specularColor[1], am->specularColor[2]};
            s.specular_intensity = am->specularIntensity;
            s.specular_size = am->specularSize;
            s.specular_softness = am->specularSoftness;
            s.enable_hair_angel_ring = am->enableHairAngelRing;
            s.hair_ring_shift = am->hairRingShift;
            s.hair_ring_width = am->hairRingWidth;
            s.rim_color = {am->rimColor[0], am->rimColor[1], am->rimColor[2]};
            s.rim_intensity = am->rimIntensity;
            s.rim_power = am->rimPower;
            s.rim_threshold = am->rimThreshold;
            s.rim_softness = am->rimSoftness;
            s.rim_light_mask = am->rimLightMask;
            s.outline_color = {am->outlineColor[0], am->outlineColor[1], am->outlineColor[2]};
            s.outline_width = am->outlineWidth;
            s.emission_color = bindAnimeVec3(am->emissionColorMapId, am->emissionColor);
            s.emission_intensity = am->emissionIntensity;
            if (hasTexture(am->matcapTextureId)) s.matcap_texture = bindAnimeTex(am->matcapTextureId, 0, {1, 1, 1, 1});
            s.matcap_intensity = am->matcapIntensity;
            s.gi_receive_strength = am->giReceiveStrength;
            s.alpha_mode = am->alphaMask ? vortex::AlphaMode::Mask : vortex::AlphaMode::Opaque;
            s.alpha_cutoff = std::clamp(am->alphaCutoff, 0.0f, 1.0f);
            s.double_sided = am->doubleSided;
            if (hasTexture(am->normalMapId)) s.normal_map = bindAnimeTex(am->normalMapId, 0, {1, 1, 1, 1});

            const vortex::Id surfId = static_cast<vortex::Id>(scene->art_pool.surfaces.size() + 1U);
            scene->art_pool.surfaces.push_back(vortex::SurfaceShaderAsset{.id = surfId, .surface = std::move(s)});
            prof.surface_id = surfId;
        } else {
            const vortex::Id surfId = static_cast<vortex::Id>(scene->art_pool.surfaces.size() + 1U);
            scene->art_pool.surfaces.push_back(vortex::SurfaceShaderAsset{.id = surfId, .surface = vortex::OpenPbrShader{}});
            prof.surface_id = surfId;
        }

        scene->art_pool.profiles.push_back(std::move(prof));
        if (!hasInlineSurface) {
            artProfileMap[artId] = profileId;
        }
        return profileId;
    };

    // Begin automatic content-addressed cache epoch (stateless user API, zero redundant CPU/GPU work)
    ++vortexCacheEpoch;
    std::unordered_set<vortex::Id> frameMeshIds;
    std::unordered_set<vortex::Id> frameVolumeIds;

    auto hashMeshContent = [](const stucanvas::modeling::Mesh3d& mesh,
                              const std::vector<float>& customUvs,
                              const std::vector<float>& customNormals,
                              const std::vector<float>& vcols) -> std::uint64_t {
        XXH3_state_t* st = XXH3_createState();
        XXH3_64bits_reset(st);
        const auto& rawPos = mesh.rawPositions();
        const auto& idx = mesh.indices();
        const auto& xform = mesh.pendingTransform();
        const std::size_t counts[5] = {rawPos.size(), idx.size(), customUvs.size(), customNormals.size(), vcols.size()};
        XXH3_64bits_update(st, counts, sizeof(counts));
        XXH3_64bits_update(st, xform.m.data(), xform.m.size() * sizeof(double));
        if (!rawPos.empty()) XXH3_64bits_update(st, rawPos.data(), rawPos.size() * sizeof(double));
        if (!idx.empty()) XXH3_64bits_update(st, idx.data(), idx.size() * sizeof(std::uint32_t));
        if (!customUvs.empty()) XXH3_64bits_update(st, customUvs.data(), customUvs.size() * sizeof(float));
        if (!customNormals.empty()) XXH3_64bits_update(st, customNormals.data(), customNormals.size() * sizeof(float));
        if (!vcols.empty()) XXH3_64bits_update(st, vcols.data(), vcols.size() * sizeof(float));
        const std::uint64_t digest = XXH3_64bits_digest(st);
        XXH3_freeState(st);
        return digest;
    };

    // Build crease-angle (42 deg) smoothed vertex normals so curved pipes/cylinders shade smoothly
    // while mechanical 90-deg edges stay crisp. Runs once per unique mesh content hash.
    auto buildAutoCreaseNormals = [](vortex::MeshAsset& vm) {
        const std::size_t triCount = vm.indices.size() / 3U;
        if (triCount == 0U || vm.positions.empty()) return;
        std::vector<vortex::Vec3> faceNormals(triCount);
        std::vector<float> faceAreas(triCount);
        std::vector<std::vector<std::uint32_t>> vertFaces(vm.positions.size());
        for (std::size_t t = 0; t < triCount; ++t) {
            const std::uint32_t i0 = vm.indices[t * 3U + 0U];
            const std::uint32_t i1 = vm.indices[t * 3U + 1U];
            const std::uint32_t i2 = vm.indices[t * 3U + 2U];
            const auto& p0 = vm.positions[i0];
            const auto& p1 = vm.positions[i1];
            const auto& p2 = vm.positions[i2];
            const float ex = p1.x - p0.x, ey = p1.y - p0.y, ez = p1.z - p0.z;
            const float fx = p2.x - p0.x, fy = p2.y - p0.y, fz = p2.z - p0.z;
            const float nx = ey * fz - ez * fy;
            const float ny = ez * fx - ex * fz;
            const float nz = ex * fy - ey * fx;
            const float len = std::sqrt(nx * nx + ny * ny + nz * nz);
            if (len > 1.0e-12f) {
                faceNormals[t] = {nx / len, ny / len, nz / len};
                faceAreas[t] = 0.5f * len;
            } else {
                faceNormals[t] = {0.0f, 1.0f, 0.0f};
                faceAreas[t] = 0.0f;
            }
            vertFaces[i0].push_back(static_cast<std::uint32_t>(t));
            vertFaces[i1].push_back(static_cast<std::uint32_t>(t));
            vertFaces[i2].push_back(static_cast<std::uint32_t>(t));
        }

        constexpr float kCosCrease = 0.7431448f; // cos(42 deg)
        const bool hasUvs = !vm.uv_sets.empty() && vm.uv_sets[0].size() == vm.positions.size();
        const bool hasColors = vm.colors.size() == vm.positions.size();

        std::vector<vortex::Vec3> outPos;
        std::vector<vortex::Vec3> outNorm;
        std::vector<vortex::Vec2> outUv;
        std::vector<vortex::Vec4> outCol;
        std::vector<std::uint32_t> outIdx;
        outPos.reserve(triCount * 3U);
        outNorm.reserve(triCount * 3U);
        if (hasUvs) outUv.reserve(triCount * 3U);
        if (hasColors) outCol.reserve(triCount * 3U);
        outIdx.reserve(triCount * 3U);

        // Deduplicate (origVert, quantizedNormal) to keep vertex buffers compact
        std::unordered_map<std::uint64_t, std::uint32_t> splitMap;
        splitMap.reserve(vm.positions.size() * 2U);

        for (std::size_t t = 0; t < triCount; ++t) {
            const auto& fn = faceNormals[t];
            for (int c = 0; c < 3; ++c) {
                const std::uint32_t vi = vm.indices[t * 3U + static_cast<std::size_t>(c)];
                float sx = 0.0f, sy = 0.0f, sz = 0.0f;
                for (const std::uint32_t adjT : vertFaces[vi]) {
                    const auto& an = faceNormals[adjT];
                    const float d = fn.x * an.x + fn.y * an.y + fn.z * an.z;
                    if (d >= kCosCrease) {
                        const float w = faceAreas[adjT];
                        sx += an.x * w;
                        sy += an.y * w;
                        sz += an.z * w;
                    }
                }
                const float sl = std::sqrt(sx * sx + sy * sy + sz * sz);
                const vortex::Vec3 nrm = (sl > 1.0e-12f) ? vortex::Vec3{sx / sl, sy / sl, sz / sl} : fn;
                const auto qx = static_cast<std::uint64_t>(std::lround(nrm.x * 512.0f) + 1024) & 0x7FFULL;
                const auto qy = static_cast<std::uint64_t>(std::lround(nrm.y * 512.0f) + 1024) & 0x7FFULL;
                const auto qz = static_cast<std::uint64_t>(std::lround(nrm.z * 512.0f) + 1024) & 0x7FFULL;
                const std::uint64_t key = (static_cast<std::uint64_t>(vi) << 33U) | (qx << 22U) | (qy << 11U) | qz;
                auto [it, inserted] = splitMap.emplace(key, static_cast<std::uint32_t>(outPos.size()));
                if (inserted) {
                    outPos.push_back(vm.positions[vi]);
                    outNorm.push_back(nrm);
                    if (hasUvs) outUv.push_back(vm.uv_sets[0][vi]);
                    if (hasColors) outCol.push_back(vm.colors[vi]);
                }
                outIdx.push_back(it->second);
            }
        }
        vm.positions = std::move(outPos);
        vm.normals = std::move(outNorm);
        if (hasUvs) vm.uv_sets[0] = std::move(outUv);
        if (hasColors) vm.colors = std::move(outCol);
        vm.indices = std::move(outIdx);
    };

    // Meshes, Volumes & Instances
    for (const auto& item : config.items) {
        if (std::holds_alternative<stucanvas::modeling::Volume3d>(item.geometry)) {
            const auto& vol = std::get<stucanvas::modeling::Volume3d>(item.geometry);
            if (vol.empty()) continue;
            const std::uint32_t vw = vol.width();
            const std::uint32_t vh = vol.height();
            const std::uint32_t vd = vol.depth();
            const auto bmin = vol.boundsMin();
            const auto bmax = vol.boundsMax();
            const double vx = (bmax.x - bmin.x) / static_cast<double>(vw);
            const double vy = (bmax.y - bmin.y) / static_cast<double>(vh);
            const double vz = (bmax.z - bmin.z) / static_cast<double>(vd);

            const auto& dens = vol.density();
            const std::uint32_t matId = (item.overrideMaterialId != 0U) ? item.overrideMaterialId : vol.art().materialId;
            const auto* inlineVm = (item.overrideMaterialId == 0U && vol.art().inlineVolume.has_value())
                ? &*vol.art().inlineVolume : nullptr;
            const auto* volumeMat = (inlineVm != nullptr) ? inlineVm : art.findVolumeMaterial(matId);
            const bool homogeneous_volume =
                volumeMat != nullptr && volumeMat->kind == stucanvas::art::VolumeKind::Homogeneous;

            auto acquireCachedVolume = [&](std::uint32_t dimX, std::uint32_t dimY, std::uint32_t dimZ,
                                           double voxX, double voxY, double voxZ,
                                           const float* srcFloats, std::size_t floatCount,
                                           std::uint64_t channelSalt) -> vortex::Id {
                XXH3_state_t* st = XXH3_createState();
                XXH3_64bits_reset(st);
                const std::uint64_t hdr[5] = {channelSalt, dimX, dimY, dimZ, floatCount};
                const double bnds[6] = {bmin.x, bmin.y, bmin.z, bmax.x, bmax.y, bmax.z};
                XXH3_64bits_update(st, hdr, sizeof(hdr));
                XXH3_64bits_update(st, bnds, sizeof(bnds));
                if (floatCount > 0U) XXH3_64bits_update(st, srcFloats, floatCount * sizeof(float));
                const std::uint64_t h = XXH3_64bits_digest(st);
                XXH3_freeState(st);

                auto it = vortexVolumeCache.find(h);
                if (it == vortexVolumeCache.end()) {
                    vortex::VolumeAsset va{};
                    va.id = nextVortexVolumeAssetId++;
                    va.format = vortex::VolumeFormat::DenseGrid;
                    va.bounds_min = {static_cast<float>(bmin.x), static_cast<float>(bmin.y), static_cast<float>(bmin.z)};
                    va.bounds_max = {static_cast<float>(bmax.x), static_cast<float>(bmax.y), static_cast<float>(bmax.z)};
                    va.voxel_size = {static_cast<float>(voxX), static_cast<float>(voxY), static_cast<float>(voxZ)};
                    va.dim_x = dimX;
                    va.dim_y = dimY;
                    va.dim_z = dimZ;
                    va.data.resize(floatCount * sizeof(float));
                    if (floatCount > 0U) std::memcpy(va.data.data(), srcFloats, va.data.size());
                    it = vortexVolumeCache.emplace(h, CachedVortexVolume{std::move(va), vortexCacheEpoch}).first;
                } else {
                    it->second.lastUsedEpoch = vortexCacheEpoch;
                }
                const vortex::Id id = it->second.asset.id;
                if (frameVolumeIds.insert(id).second) {
                    scene->resource_pool.volumes.push_back(it->second.asset);
                }
                return id;
            };

            const float one = 1.0f;
            const vortex::Id volResId = homogeneous_volume
                ? acquireCachedVolume(1U, 1U, 1U, bmax.x - bmin.x, bmax.y - bmin.y, bmax.z - bmin.z, &one, 1U, 1ULL)
                : acquireCachedVolume(vw, vh, vd, vx, vy, vz, dens.data(), dens.size(), 1ULL);

            vortex::Id tempResId = 0U;
            const auto& temp = vol.temperature();
            if (temp.size() == dens.size() && !temp.empty()) {
                tempResId = acquireCachedVolume(vw, vh, vd, vx, vy, vz, temp.data(), temp.size(), 2ULL);
            }

            vortex::Id flameResId = 0U;
            const auto& flame = vol.flame();
            if (flame.size() == dens.size() && !flame.empty()) {
                flameResId = acquireCachedVolume(vw, vh, vd, vx, vy, vz, flame.data(), flame.size(), 3ULL);
            }

            const vortex::Id profId = resolveArtProfile(matId, volResId, tempResId, flameResId, nullptr, nullptr, inlineVm);

            vortex::RenderInstance inst{};
            inst.id = static_cast<vortex::Id>(scene->binding.instances.size() + 1U);
            inst.target = vortex::VolumeInstance{.volume_id = volResId, .art_profile_id = profId};
            const auto& mc = item.modelMatrixColMajor.cols;
            inst.transform_row_major = vortex::Mat4{{
                static_cast<float>(mc[0]), static_cast<float>(mc[4]), static_cast<float>(mc[8]),  static_cast<float>(mc[12]),
                static_cast<float>(mc[1]), static_cast<float>(mc[5]), static_cast<float>(mc[9]),  static_cast<float>(mc[13]),
                static_cast<float>(mc[2]), static_cast<float>(mc[6]), static_cast<float>(mc[10]), static_cast<float>(mc[14]),
                static_cast<float>(mc[3]), static_cast<float>(mc[7]), static_cast<float>(mc[11]), static_cast<float>(mc[15]),
            }};
            inst.visibility.cast_shadow = item.castShadows;
            inst.visibility.visible_to_camera = item.visibleToCamera;
            inst.visibility.visible_to_diffuse = item.visibleToDiffuse;
            inst.visibility.visible_to_glossy = item.visibleToGlossy;
            inst.visibility.visible_to_transmission = item.visibleToTransmission;
            inst.visibility.visible_to_volume = item.visibleToVolume;
            inst.visibility.is_shadow_catcher = item.isShadowCatcher;
            scene->binding.instances.push_back(std::move(inst));
            continue;
        }
        if (!std::holds_alternative<stucanvas::modeling::Mesh3d>(item.geometry) &&
            !std::holds_alternative<stucanvas::modeling::Brep3d>(item.geometry)) {
            continue;
        }
        const stucanvas::modeling::Mesh3d* meshPtr = nullptr;
        if (std::holds_alternative<stucanvas::modeling::Brep3d>(item.geometry)) {
            const auto& brep = std::get<stucanvas::modeling::Brep3d>(item.geometry);
            const std::uint64_t bKey = (static_cast<std::uint64_t>(brep.backendShapeId()) << 32U) ^
                                       static_cast<std::uint64_t>(brep.art().materialId);
            auto bit = vortexBrepTessCache.find(bKey);
            if (bit == vortexBrepTessCache.end()) {
                bit = vortexBrepTessCache.emplace(
                    bKey, CachedBrepTessellation{brep.tessellate(), vortexCacheEpoch}).first;
            } else {
                bit->second.lastUsedEpoch = vortexCacheEpoch;
            }
            meshPtr = &bit->second.mesh;
        } else {
            meshPtr = &std::get<stucanvas::modeling::Mesh3d>(item.geometry);
        }
        const stucanvas::modeling::Mesh3d& mesh = *meshPtr;
        if (mesh.rawPositions().empty() || mesh.indices().empty()) continue;

        const auto& vcols = !item.customVertexColors.empty() ? item.customVertexColors : mesh.vertexColors();
        const auto& effectiveUvs = !item.customUvs.empty() ? item.customUvs : mesh.uvs();
        const std::uint64_t meshHash = hashMeshContent(mesh, effectiveUvs, item.customNormals, vcols);
        auto mit = vortexMeshCache.find(meshHash);
        if (mit == vortexMeshCache.end()) {
            const auto posVec = mesh.positions();
            const auto& idxVec = mesh.indices();
            vortex::MeshAsset vm{};
            vm.id = nextVortexMeshAssetId++;
            const std::size_t vCount = posVec.size() / 3U;
            vm.positions.reserve(vCount);
            for (std::size_t vi = 0; vi < vCount; ++vi) {
                vm.positions.push_back({
                    static_cast<float>(posVec[vi * 3U + 0U]),
                    static_cast<float>(posVec[vi * 3U + 1U]),
                    static_cast<float>(posVec[vi * 3U + 2U]),
                });
            }
            if (!effectiveUvs.empty() && effectiveUvs.size() == vCount * 2U) {
                std::vector<vortex::Vec2> uvs(vCount);
                for (std::size_t vi = 0; vi < vCount; ++vi) {
                    uvs[vi] = {effectiveUvs[vi * 2U], effectiveUvs[vi * 2U + 1U]};
                }
                vm.uv_sets.push_back(std::move(uvs));
            }
            if (!vcols.empty() && vcols.size() == vCount * 4U) {
                vm.colors.reserve(vCount);
                for (std::size_t vi = 0; vi < vCount; ++vi) {
                    vm.colors.push_back({vcols[vi * 4U], vcols[vi * 4U + 1U], vcols[vi * 4U + 2U], vcols[vi * 4U + 3U]});
                }
            }
            vm.indices = idxVec;
            if (!item.customNormals.empty() && item.customNormals.size() == vCount * 3U) {
                vm.normals.reserve(vCount);
                for (std::size_t vi = 0; vi < vCount; ++vi) {
                    vm.normals.push_back({
                        item.customNormals[vi * 3U + 0U],
                        item.customNormals[vi * 3U + 1U],
                        item.customNormals[vi * 3U + 2U],
                    });
                }
            } else {
                buildAutoCreaseNormals(vm);
            }
            mit = vortexMeshCache.emplace(meshHash, CachedVortexMesh{std::move(vm), vortexCacheEpoch}).first;
        } else {
            mit->second.lastUsedEpoch = vortexCacheEpoch;
        }

        const vortex::MeshAsset& cachedMesh = mit->second.asset;
        const vortex::Id meshId = cachedMesh.id;
        const std::uint32_t triCount = static_cast<std::uint32_t>(cachedMesh.indices.size() / 3U);
        if (frameMeshIds.insert(meshId).second) {
            scene->resource_pool.meshes.push_back(cachedMesh);
        }

        const std::uint32_t matId = (item.overrideMaterialId != 0U) ? item.overrideMaterialId : mesh.art().materialId;
        const stucanvas::art::OpenPbrMaterialNode* inlineOm = nullptr;
        const stucanvas::art::AnimeMaterialNode* inlineAm = nullptr;
        if (item.overrideMaterialId == 0U) {
            if (mesh.art().inlineOpenPbr.has_value()) inlineOm = &*mesh.art().inlineOpenPbr;
            else if (mesh.art().inlineAnime.has_value()) inlineAm = &*mesh.art().inlineAnime;
            else if (std::holds_alternative<stucanvas::modeling::Brep3d>(item.geometry)) {
                const auto& bArt = std::get<stucanvas::modeling::Brep3d>(item.geometry).art();
                if (bArt.inlineOpenPbr.has_value()) inlineOm = &*bArt.inlineOpenPbr;
                else if (bArt.inlineAnime.has_value()) inlineAm = &*bArt.inlineAnime;
            }
        }
        const vortex::Id profId = resolveArtProfile(matId, 0U, 0U, 0U, inlineOm, inlineAm, nullptr);

        vortex::RenderInstance inst{};
        inst.id = static_cast<vortex::Id>(scene->binding.instances.size() + 1U);
        inst.target = vortex::MeshBinding{
            .mesh_id = meshId,
            .slices = {vortex::MeshSlice{.first_triangle = 0U, .triangle_count = triCount, .art_profile_id = profId}},
        };
        const auto& mc = item.modelMatrixColMajor.cols;
        inst.transform_row_major = vortex::Mat4{{
            static_cast<float>(mc[0]), static_cast<float>(mc[4]), static_cast<float>(mc[8]),  static_cast<float>(mc[12]),
            static_cast<float>(mc[1]), static_cast<float>(mc[5]), static_cast<float>(mc[9]),  static_cast<float>(mc[13]),
            static_cast<float>(mc[2]), static_cast<float>(mc[6]), static_cast<float>(mc[10]), static_cast<float>(mc[14]),
            static_cast<float>(mc[3]), static_cast<float>(mc[7]), static_cast<float>(mc[11]), static_cast<float>(mc[15]),
        }};
        inst.visibility.cast_shadow = item.castShadows;
        inst.visibility.visible_to_camera = item.visibleToCamera;
        inst.visibility.visible_to_diffuse = item.visibleToDiffuse;
        inst.visibility.visible_to_glossy = item.visibleToGlossy;
        inst.visibility.visible_to_transmission = item.visibleToTransmission;
        inst.visibility.visible_to_volume = item.visibleToVolume;
        inst.visibility.is_shadow_catcher = item.isShadowCatcher;
        inst.object_id_aov = item.objectPassId;
        scene->binding.instances.push_back(std::move(inst));
    }

    // EpochGC deferred reclamation of stale cached meshes/volumes/breps
    sweepVortexCacheEpochGC();

    // Lights
    const auto makeLightMatrix = [](const std::array<double, 3>& direction,
                                    const std::array<double, 3>& position) {
        vortex::Mat4 mat{};
        const double dx = direction[0];
        const double dy = direction[1];
        const double dz = direction[2];
        const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
        const double fx = (len > 1.0e-8) ? (dx / len) : 0.0;
        const double fy = (len > 1.0e-8) ? (dy / len) : 0.0;
        const double fz = (len > 1.0e-8) ? (dz / len) : -1.0;
        const double zx = -fx, zy = -fy, zz = -fz;
        const double ux = (std::abs(zy) < 0.99) ? 0.0 : 1.0;
        const double uy = (std::abs(zy) < 0.99) ? 1.0 : 0.0;
        const double uz = 0.0;
        double xx = uy * zz - uz * zy;
        double xy = uz * zx - ux * zz;
        double xz = ux * zy - uy * zx;
        const double xLen = std::sqrt(xx * xx + xy * xy + xz * xz);
        if (xLen > 1.0e-8) { xx /= xLen; xy /= xLen; xz /= xLen; }
        const double yx = zy * xz - zz * xy;
        const double yy = zz * xx - zx * xz;
        const double yz = zx * xy - zy * xx;
        auto& m = mat.row_major_values;
        m[0] = static_cast<float>(xx); m[1] = static_cast<float>(yx); m[2]  = static_cast<float>(zx);
        m[4] = static_cast<float>(xy); m[5] = static_cast<float>(yy); m[6]  = static_cast<float>(zy);
        m[8] = static_cast<float>(xz); m[9] = static_cast<float>(yz); m[10] = static_cast<float>(zz);
        m[3]  = static_cast<float>(position[0]);
        m[7]  = static_cast<float>(position[1]);
        m[11] = static_cast<float>(position[2]);
        return mat;
    };
    for (const auto& l : sceneSettings.lights) {
        vortex::Light vl{};
        vl.id = static_cast<vortex::Id>(scene->light_pool.lights.size() + 1U);
        vl.color_linear_rgb = {l.colorLinearRgb[0], l.colorLinearRgb[1], l.colorLinearRgb[2]};
        vl.intensity_in_unit = static_cast<float>(l.intensityInSelectedUnit);
        vl.intensity_unit = static_cast<vortex::LightUnit>(l.unit);
        vl.use_color_temperature = l.useColorTemperature;
        vl.temperature_kelvin = l.temperatureKelvin;
        vl.normalize_by_area_enabled = l.normalizeByAreaEnabled;
        vl.mis_enabled = l.misEnabled;
        vl.texture_id = hasTexture(l.textureId) ? resolveTex(l.textureId) : 0U;
        vl.ies_profile_id = static_cast<vortex::Id>(l.iesId);
        vl.light_group_aov = l.lightGroupAov;
        vl.visibility.cast_shadow = l.castShadows;
        vl.visibility.visible_to_camera = l.visibleToCamera;
        vl.visibility.visible_to_diffuse = l.visibleToDiffuse;
        vl.visibility.visible_to_glossy = l.visibleToGlossy;
        vl.visibility.visible_to_transmission = l.visibleToTransmission;
        vl.visibility.visible_to_volume = l.visibleToVolume;
        vl.transform_row_major = makeLightMatrix(l.travelDirection, l.positionMeters);
        if (l.useMotion) {
            vl.end_transform_row_major = makeLightMatrix(l.endTravelDirection, l.endPositionMeters);
        }
        if (l.kind == LightKind::Point) {
            vl.shape = vortex::PointLight{.radius_meters = l.radiusMeters};
        } else if (l.kind == LightKind::Spot) {
            const float outer_rad = std::max(l.spotOuterConeRad, 1.0e-4f);
            const float inner_rad = std::clamp(l.spotInnerConeRad, 0.0f, outer_rad);
            const float inner_cone_falloff_fraction = std::clamp((outer_rad - inner_rad) / outer_rad, 0.0f, 1.0f);
            vl.shape = vortex::SpotLight{
                .radius_meters = l.radiusMeters,
                .outer_cone_angle_degrees = outer_rad * (180.0f / 3.14159265f),
                .inner_cone_falloff_fraction = inner_cone_falloff_fraction,
            };
        } else if (l.kind == LightKind::Area) {
            vl.shape = vortex::AreaLight{
                .shape = static_cast<vortex::AreaShape>(l.areaShape),
                .size_xy_meters = {l.areaSizeXyMeters[0], l.areaSizeXyMeters[1]},
                .spread_angle_degrees = std::clamp(l.areaSpreadAngleDeg, 1.0f, 180.0f),
            };
        } else if (l.kind == LightKind::Laser) {
            vl.shape = vortex::LaserLight{
                .beam_radius_meters = l.laserBeamRadiusMeters,
                .divergence_angle_degrees = l.laserDivergenceDeg,
            };
        } else {
            vl.shape = vortex::DirectionalLight{
                .angular_diameter_degrees = l.directionalAngularDiameterDeg,
            };
        }
        scene->light_pool.lights.push_back(std::move(vl));
    }

    const auto target = acquireExternalVortexImage(width, height);
    Impl::PendingTask task{};
    task.kind = Impl::PendingTask::Kind::RenderVortex3D;
    task.target = target;
    task.vortexScene = std::move(scene);
    task.assignedTimeline = ++nextTimelineVal;
    if (pendingTasks.size() == pendingTasks.capacity()) {
        pendingTasks.reserve(pendingTasks.size() + std::max<std::size_t>(1U, pendingTasks.size() / 2U));
    }
    pendingTasks.push_back(std::move(task));
    return target;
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

void GraphicsHub::Impl::executeBatch(SubmittedBatch& batch) {
    reclaimCompleted(false);
    auto& tasks = batch.tasks;

    for (auto& task : tasks) {
        {
            std::lock_guard<std::mutex> lock(poolMutex);
            if (task.target.slot != 0 && task.target.slot <= images.size()) {
                auto& ts = images[task.target.slot - 1];
                if (ts.alive) {
                    ts.pendingWrite = false;
                    ts.lastUsedEpoch = batch.epoch;
                }
            }
            if (task.background.slot != 0 && task.background.slot <= images.size()) {
                auto& bs = images[task.background.slot - 1];
                if (bs.alive) {
                    bs.lastUsedEpoch = batch.epoch;
                }
            }
            for (const auto& bl : task.blendLayers) {
                if (bl.image.slot != 0 && bl.image.slot <= images.size()) {
                    auto& ls = images[bl.image.slot - 1];
                    if (ls.alive) {
                        ls.lastUsedEpoch = batch.epoch;
                    }
                }
            }
        }
        switch (task.kind) {
            case Impl::PendingTask::Kind::RenderSvgX: {
                auto& slot = getImageSlot(task.target);
                auto surface = wrapImageSurface(slot);
                if (!surface) {
                    throw std::runtime_error("GraphicsHub::submit(RenderSvgX): failed to wrap VkImage");
                }
                SkCanvas* canvas = surface->getCanvas();
                canvas->clear(SK_ColorTRANSPARENT);
                canvas->save();
                if (task.hasSvgPerspective) {
                    float colMajor[16]{};
                    for (int i = 0; i < 16; ++i) {
                        colMajor[i] = static_cast<float>(task.svgPerspective.cols[static_cast<std::size_t>(i)]);
                    }
                    canvas->concat(SkM44::ColMajor(colMajor));
                }
                const auto& svgDoc = *task.svgDoc;
                stucanvas::svgx::SvgXTransform rootTransform{};
                if (svgDoc.width > 0.0 && svgDoc.height > 0.0) {
                    rootTransform.sx = static_cast<double>(slot.width) / svgDoc.width;
                    rootTransform.sy = static_cast<double>(slot.height) / svgDoc.height;
                }
                renderNode(canvas, svgDoc.root, rootTransform);
                canvas->restore();
                syncImageLayoutFromSurface(slot, surface.get());
                grContext->flushAndSubmit(GrSyncCpu::kNo);
                if (timelineSemaphore != VK_NULL_HANDLE && graphicsQueue != VK_NULL_HANDLE) {
                    const std::uint64_t signalVal = task.assignedTimeline;
                    VkSemaphoreSubmitInfo sigInfo{
                        VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO, nullptr,
                        timelineSemaphore, signalVal, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0};
                    VkSubmitInfo2 syncSubmit{};
                    syncSubmit.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
                    syncSubmit.signalSemaphoreInfoCount = 1;
                    syncSubmit.pSignalSemaphoreInfos = &sigInfo;
                    if (vkQueueSubmit2(graphicsQueue, 1, &syncSubmit, VK_NULL_HANDLE) == VK_SUCCESS) {
                        slot.lastSignalVal = signalVal;
                        lastSubmittedSignal = std::max(lastSubmittedSignal, signalVal);
                    }
                }
                break;
            }
            case Impl::PendingTask::Kind::RenderVortex3D: {
                auto& slot = getImageSlot(task.target);
                if (!vortexRenderer) {
                    vortexRenderer = std::make_unique<vortex::OptixRenderer>(configuredVortexOptixIrPath);
                }
                auto& scene = *task.vortexScene;
                vortex::RenderSync sync{};
                const bool useExt = externalInteropEnabled &&
                    slot.dedicatedMemory != VK_NULL_HANDLE &&
                    slot.exportedMemoryFd >= 0 &&
                    slot.vortexDoneSem != VK_NULL_HANDLE &&
                    slot.vortexDoneSemFd >= 0;
                if (useExt) {
                    scene.render_settings.external_target = vortex::ExternalImageTarget{
                        .memory_fd = ::dup(slot.exportedMemoryFd),
                        .allocation_size = slot.allocationSize,
                        .offset = 0U,
                        .width = slot.width,
                        .height = slot.height,
                        .format = vortex::PixelFormat::RGBA8_UNorm,
                    };
                    sync.signal_semaphores.push_back(vortex::VulkanExternalSemaphore{
                        .fd = ::dup(slot.vortexDoneSemFd),
                        .is_timeline = false,
                        .timeline_value = 0U,
                    });
                }

                auto res = vortexRenderer->render_async(scene, sync);
                if (!res.has_value()) {
                    throw std::runtime_error(std::string("GraphicsHub::submit(RenderVortex3D): ") + std::string(res.error().message));
                }

                if (useExt) {
                    Impl::RetiredGpuResources ret{};
                    ret.pinnedHandles.push_back(task.target);
                    VkCommandBufferAllocateInfo cmdAlloc{};
                    cmdAlloc.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
                    cmdAlloc.commandPool = commandPool;
                    cmdAlloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
                    cmdAlloc.commandBufferCount = 1U;
                    if (vkAllocateCommandBuffers(device, &cmdAlloc, &ret.cmd) != VK_SUCCESS) {
                        throw std::runtime_error("GraphicsHub::submit(RenderVortex3D): vkAllocateCommandBuffers failed");
                    }
                    VkCommandBufferBeginInfo beg{};
                    beg.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
                    beg.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
                    if (vkBeginCommandBuffer(ret.cmd, &beg) != VK_SUCCESS) {
                        vkFreeCommandBuffers(device, commandPool, 1U, &ret.cmd);
                        throw std::runtime_error("GraphicsHub::submit(RenderVortex3D): vkBeginCommandBuffer failed");
                    }
                    VkImageMemoryBarrier2 barrier{};
                    barrier.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                    barrier.srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
                    barrier.srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT;
                    barrier.dstStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
                    barrier.dstAccessMask = VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_MEMORY_READ_BIT;
                    barrier.oldLayout = slot.layout;
                    barrier.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                    barrier.image = slot.image;
                    barrier.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                    VkDependencyInfo dep{};
                    dep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
                    dep.imageMemoryBarrierCount = 1U;
                    dep.pImageMemoryBarriers = &barrier;
                    vkCmdPipelineBarrier2(ret.cmd, &dep);
                    if (vkEndCommandBuffer(ret.cmd) != VK_SUCCESS) {
                        vkFreeCommandBuffers(device, commandPool, 1U, &ret.cmd);
                        throw std::runtime_error("GraphicsHub::submit(RenderVortex3D): vkEndCommandBuffer failed");
                    }
                    const std::uint64_t signalVal = task.assignedTimeline;
                    VkSemaphoreSubmitInfo waitSem{VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO, nullptr, slot.vortexDoneSem, 0U, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0U};
                    VkCommandBufferSubmitInfo cmdInfo{VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO, nullptr, ret.cmd, 0U};
                    VkSemaphoreSubmitInfo sigInfo{VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO, nullptr, timelineSemaphore, signalVal, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0U};
                    VkSubmitInfo2 submitInfo{};
                    submitInfo.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
                    submitInfo.waitSemaphoreInfoCount = 1U;
                    submitInfo.pWaitSemaphoreInfos = &waitSem;
                    submitInfo.commandBufferInfoCount = 1U;
                    submitInfo.pCommandBufferInfos = &cmdInfo;
                    submitInfo.signalSemaphoreInfoCount = 1U;
                    submitInfo.pSignalSemaphoreInfos = &sigInfo;
                    if (vkQueueSubmit2(graphicsQueue, 1U, &submitInfo, VK_NULL_HANDLE) != VK_SUCCESS) {
                        vkFreeCommandBuffers(device, commandPool, 1U, &ret.cmd);
                        throw std::runtime_error("GraphicsHub::submit(RenderVortex3D): vkQueueSubmit2 failed");
                    }
                    slot.layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                    slot.lastSignalVal = signalVal;
                    lastSubmittedSignal = std::max(lastSubmittedSignal, signalVal);
                    ret.signalValue = signalVal;
                    retireQueue.push_back(std::move(ret));
                } else {
                    res->wait();
                    const std::size_t imgBytes = static_cast<std::size_t>(slot.width) * slot.height * 4U;
                    std::vector<std::uint8_t> rgba(imgBytes);
                    auto copyRes = res->copy_to_host(rgba.data(), rgba.size());
                    if (!copyRes.has_value()) {
                        throw std::runtime_error("GraphicsHub::submit(RenderVortex3D): copy_to_host failed");
                    }
                    VkBuffer stagingBuf = VK_NULL_HANDLE;
                    void* stagingAlloc = nullptr;
                    void* stagingMapped = nullptr;
                    VkBufferCreateInfo bInfo{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO, nullptr, 0, imgBytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, VK_SHARING_MODE_EXCLUSIVE, 0, nullptr};
                    if (detail::vma::createBuffer(allocator, &bInfo, true, &stagingBuf, &stagingAlloc) != VK_SUCCESS) {
                        throw std::runtime_error("GraphicsHub::submit(RenderVortex3D): createBuffer failed");
                    }
                    if (detail::vma::mapMemory(allocator, stagingAlloc, &stagingMapped) != VK_SUCCESS) {
                        detail::vma::destroyBuffer(allocator, stagingBuf, stagingAlloc);
                        throw std::runtime_error("GraphicsHub::submit(RenderVortex3D): mapMemory failed");
                    }
                    std::memcpy(stagingMapped, rgba.data(), imgBytes);
                    detail::vma::flushAllocation(allocator, stagingAlloc, 0, imgBytes);
                    detail::vma::unmapMemory(allocator, stagingAlloc);
                    Impl::RetiredGpuResources ret{};
                    ret.pinnedHandles.push_back(task.target);
                    ret.extraBuffers.push_back({stagingBuf, stagingAlloc});
                    VkCommandBufferAllocateInfo cmdAlloc{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO, nullptr, commandPool, VK_COMMAND_BUFFER_LEVEL_PRIMARY, 1U};
                    if (vkAllocateCommandBuffers(device, &cmdAlloc, &ret.cmd) != VK_SUCCESS) {
                        detail::vma::destroyBuffer(allocator, stagingBuf, stagingAlloc);
                        throw std::runtime_error("GraphicsHub::submit(RenderVortex3D): vkAllocateCommandBuffers failed");
                    }
                    VkCommandBufferBeginInfo beg{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO, nullptr, VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT, nullptr};
                    vkBeginCommandBuffer(ret.cmd, &beg);
                    VkImageMemoryBarrier2 pre{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2, nullptr, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0, VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, slot.layout, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 0, 0, slot.image, {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1}};
                    VkDependencyInfo preDep{VK_STRUCTURE_TYPE_DEPENDENCY_INFO, nullptr, 0, 0, nullptr, 0, nullptr, 1, &pre};
                    vkCmdPipelineBarrier2(ret.cmd, &preDep);
                    VkBufferImageCopy region{0, 0, 0, {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1}, {0, 0, 0}, {slot.width, slot.height, 1}};
                    vkCmdCopyBufferToImage(ret.cmd, stagingBuf, slot.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1U, &region);
                    VkImageMemoryBarrier2 post{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2, nullptr, VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_MEMORY_READ_BIT, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, 0, 0, slot.image, {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1}};
                    VkDependencyInfo postDep{VK_STRUCTURE_TYPE_DEPENDENCY_INFO, nullptr, 0, 0, nullptr, 0, nullptr, 1, &post};
                    vkCmdPipelineBarrier2(ret.cmd, &postDep);
                    vkEndCommandBuffer(ret.cmd);
                    const std::uint64_t signalVal = task.assignedTimeline;
                    VkCommandBufferSubmitInfo cmdInfo{VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO, nullptr, ret.cmd, 0U};
                    VkSemaphoreSubmitInfo sigInfo{VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO, nullptr, timelineSemaphore, signalVal, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0U};
                    VkSubmitInfo2 submitInfo{VK_STRUCTURE_TYPE_SUBMIT_INFO_2, nullptr, 0, 0, nullptr, 1, &cmdInfo, 1, &sigInfo};
                    vkQueueSubmit2(graphicsQueue, 1U, &submitInfo, VK_NULL_HANDLE);
                    slot.layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                    slot.lastSignalVal = signalVal;
                    lastSubmittedSignal = std::max(lastSubmittedSignal, signalVal);
                    ret.signalValue = signalVal;
                    retireQueue.push_back(std::move(ret));
                }
                break;
            }
            case Impl::PendingTask::Kind::BlendImages: {
                while (retireQueue.size() >= 8U) {
                    const std::uint64_t oldestSig = retireQueue.front().signalValue;
                    if (oldestSig > 0) {
                        waitTimelineCounter(oldestSig);
                    }
                    reclaimCompleted(false);
                    if (oldestSig == 0) {
                        break;
                    }
                }
                auto& targetSlot = getImageSlot(task.target);
                const bool hasBg = (task.background.slot != 0);
                Impl::ImageSlot* bgSlot = hasBg ? &getImageSlot(task.background) : nullptr;
                if (grContext) {
                    grContext->flushAndSubmit(GrSyncCpu::kNo);
                }

                struct alignas(16) BlendLayerGpu {
                    float invHRow0[4];
                    float invHRow1[4];
                    float invHRow2[4];
                    float uvRect[4];
                    float size[2];
                    float dispSize[2];
                    float opacity;
                    std::uint32_t blendMode;
                    float borderRadius;
                    float borderWidth;
                    std::uint32_t texIndex;
                    std::uint32_t maskTexIndex;
                    std::uint32_t maskMode;
                    float shadowBlur;
                    float borderColor[4];
                    float shadowColor[4];
                    float colorGrade0[4];
                    float colorGrade1[4];
                    float fxParams[4];
                    float chromaKey0[4];
                    float chromaKey1[4];
                };
                static_assert(sizeof(BlendLayerGpu) == 224);

                auto computeInvH = [](const BlendLayer& l, float dispW, float dispH) -> std::array<float, 9> {
                    if (l.useCustomHomography) {
                        return l.customInvHomography;
                    }
                    if (dispW <= 1e-6f || dispH <= 1e-6f) {
                        return {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};
                    }
                    const double ax = static_cast<double>(l.localPivotRatioX);
                    const double ay = static_cast<double>(l.localPivotRatioY);
                    const double pivotX = static_cast<double>(l.destTopLeftX) + ax * static_cast<double>(dispW);
                    const double pivotY = static_cast<double>(l.destTopLeftY) + ay * static_cast<double>(dispH);

                    const double cosR = std::cos(static_cast<double>(l.rotationRad));
                    const double sinR = std::sin(static_cast<double>(l.rotationRad));
                    const double cosP = std::cos(static_cast<double>(l.pitchRad));
                    const double sinP = std::sin(static_cast<double>(l.pitchRad));
                    const double cosY = std::cos(static_cast<double>(l.yawRad));
                    const double sinY = std::sin(static_cast<double>(l.yawRad));
                    const double invF = 1.0 / std::max(50.0, static_cast<double>(l.perspectiveDistance));

                    auto evalPt = [&](double u, double v) -> std::array<double, 3> {
                        const double lx = (u - ax) * static_cast<double>(dispW);
                        const double ly = (v - ay) * static_cast<double>(dispH);
                        const double sx_ = lx + static_cast<double>(l.skewX) * ly;
                        const double sy_ = static_cast<double>(l.skewY) * lx + ly;
                        const double rx = sx_ * cosR - sy_ * sinR;
                        const double ry = sx_ * sinR + sy_ * cosR;
                        const double x1 = rx * cosY;
                        const double z1 = -rx * sinY;
                        const double y2 = ry * cosP - z1 * sinP;
                        const double z2 = ry * sinP + z1 * cosP;
                        const double w = 1.0 + z2 * invF;
                        return {pivotX * w + x1, pivotY * w + y2, w};
                    };
                    const auto c0 = evalPt(0.0, 0.0);
                    const auto c1 = evalPt(1.0, 0.0);
                    const auto c2 = evalPt(0.0, 1.0);
                    // H columns: col0 = c1 - c0, col1 = c2 - c0, col2 = c0
                    const double h00 = c1[0] - c0[0], h01 = c2[0] - c0[0], h02 = c0[0];
                    const double h10 = c1[1] - c0[1], h11 = c2[1] - c0[1], h12 = c0[1];
                    const double h20 = c1[2] - c0[2], h21 = c2[2] - c0[2], h22 = c0[2];

                    const double det =
                        h00 * (h11 * h22 - h12 * h21) -
                        h01 * (h10 * h22 - h12 * h20) +
                        h02 * (h10 * h21 - h11 * h20);
                    if (std::abs(det) <= 1e-12) {
                        return {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f};
                    }
                    const double invDet = 1.0 / det;
                    return {
                        static_cast<float>((h11 * h22 - h12 * h21) * invDet),
                        static_cast<float>((h02 * h21 - h01 * h22) * invDet),
                        static_cast<float>((h01 * h12 - h02 * h11) * invDet),
                        static_cast<float>((h12 * h20 - h10 * h22) * invDet),
                        static_cast<float>((h00 * h22 - h02 * h20) * invDet),
                        static_cast<float>((h02 * h10 - h00 * h12) * invDet),
                        static_cast<float>((h10 * h21 - h11 * h20) * invDet),
                        static_cast<float>((h01 * h20 - h00 * h21) * invDet),
                        static_cast<float>((h00 * h11 - h01 * h10) * invDet),
                    };
                };

                std::uint64_t maxWaitTimeline = 0;
                std::vector<BlendLayerGpu> gpuLayers;
                std::vector<Impl::ImageSlot*> sampledSlots;
                gpuLayers.reserve(task.blendLayers.size());
                sampledSlots.reserve(16U);

                for (std::size_t i = 0; i < task.blendLayers.size(); ++i) {
                    const auto& l = task.blendLayers[i];
                    maxWaitTimeline = std::max(maxWaitTimeline, l.waitTimelineValue);
                    auto& lSlot = getImageSlot(l.image);
                    const std::uint32_t texIdx = static_cast<std::uint32_t>(sampledSlots.size());
                    sampledSlots.push_back(&lSlot);

                    std::uint32_t maskTexIdx = 0U;
                    std::uint32_t effectiveMaskMode = 0U;
                    if (l.maskMode != BlendMaskMode::None && l.maskImage.slot != 0) {
                        auto& mSlot = getImageSlot(l.maskImage);
                        maskTexIdx = static_cast<std::uint32_t>(sampledSlots.size());
                        sampledSlots.push_back(&mSlot);
                        effectiveMaskMode = static_cast<std::uint32_t>(l.maskMode);
                    }

                    const float dispW = static_cast<float>(lSlot.width) * l.scaleX;
                    const float dispH = static_cast<float>(lSlot.height) * l.scaleY;
                    const auto invH = computeInvH(l, dispW, dispH);

                    BlendLayerGpu gl{};
                    gl.invHRow0[0] = invH[0]; gl.invHRow0[1] = invH[1]; gl.invHRow0[2] = invH[2]; gl.invHRow0[3] = 0.0f;
                    gl.invHRow1[0] = invH[3]; gl.invHRow1[1] = invH[4]; gl.invHRow1[2] = invH[5]; gl.invHRow1[3] = 0.0f;
                    gl.invHRow2[0] = invH[6]; gl.invHRow2[1] = invH[7]; gl.invHRow2[2] = invH[8]; gl.invHRow2[3] = 0.0f;
                    for (std::size_t c = 0; c < 4U; ++c) {
                        gl.uvRect[c] = l.uvRect[c];
                        gl.borderColor[c] = l.borderColor[c];
                        gl.shadowColor[c] = l.shadowColor[c];
                    }
                    gl.size[0] = static_cast<float>(lSlot.width);
                    gl.size[1] = static_cast<float>(lSlot.height);
                    gl.dispSize[0] = dispW;
                    gl.dispSize[1] = dispH;
                    gl.opacity = l.opacity;
                    gl.blendMode = static_cast<std::uint32_t>(l.blendMode);
                    gl.borderRadius = l.borderRadius;
                    gl.borderWidth = l.borderWidth;
                    gl.texIndex = texIdx;
                    gl.maskTexIndex = maskTexIdx;
                    gl.maskMode = effectiveMaskMode;
                    gl.shadowBlur = l.shadowBlur;
                    gl.colorGrade0[0] = l.filter.exposure;
                    gl.colorGrade0[1] = l.filter.contrast;
                    gl.colorGrade0[2] = l.filter.saturation;
                    gl.colorGrade0[3] = l.filter.gamma;
                    gl.colorGrade1[0] = l.filter.temperature;
                    gl.colorGrade1[1] = l.filter.tint;
                    gl.colorGrade1[2] = l.filter.hueShiftRad;
                    gl.colorGrade1[3] = l.filter.invert;
                    gl.fxParams[0] = l.filter.grayscale;
                    gl.fxParams[1] = l.filter.vignette;
                    gl.fxParams[2] = l.filter.blurRadius;
                    gl.fxParams[3] = l.filter.chromaticAberration;
                    gl.chromaKey0[0] = l.filter.chromaKeyColor[0];
                    gl.chromaKey0[1] = l.filter.chromaKeyColor[1];
                    gl.chromaKey0[2] = l.filter.chromaKeyColor[2];
                    gl.chromaKey0[3] = l.filter.chromaKeyEnabled ? 1.0f : 0.0f;
                    gl.chromaKey1[0] = l.filter.chromaKeySimilarity;
                    gl.chromaKey1[1] = l.filter.chromaKeySmoothness;
                    gpuLayers.push_back(gl);
                }

                const VkDeviceSize layerBufSize = std::max<VkDeviceSize>(
                    sizeof(BlendLayerGpu), gpuLayers.size() * sizeof(BlendLayerGpu));
                VkBufferCreateInfo bufInfo{};
                bufInfo.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
                bufInfo.size = layerBufSize;
                bufInfo.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT;
                bufInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;

                VkBuffer layerBuf = VK_NULL_HANDLE;
                void* layerAlloc = nullptr;
                if (detail::vma::createBuffer(allocator, &bufInfo, true, &layerBuf, &layerAlloc) != VK_SUCCESS) {
                    throw std::runtime_error("GraphicsHub::submit(BlendImages): BDA buffer alloc failed");
                }
                if (!gpuLayers.empty()) {
                    void* mapped = nullptr;
                    if (detail::vma::mapMemory(allocator, layerAlloc, &mapped) == VK_SUCCESS &&
                        mapped != nullptr) {
                        std::memcpy(mapped, gpuLayers.data(), gpuLayers.size() * sizeof(BlendLayerGpu));
                        detail::vma::flushAllocation(allocator, layerAlloc, 0, layerBufSize);
                        detail::vma::unmapMemory(allocator, layerAlloc);
                    }
                }

                VkBufferDeviceAddressInfo bdaInfo{};
                bdaInfo.sType = VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO;
                bdaInfo.buffer = layerBuf;
                const VkDeviceAddress layersBda = vkGetBufferDeviceAddress(device, &bdaInfo);

                VkBuffer userParamsBuf = VK_NULL_HANDLE;
                void* userParamsAlloc = nullptr;
                VkDeviceAddress userParamsBda = 0;
                std::uint32_t userParamsBytes = 0;
                if (task.blendCustomShader.has_value() && !task.blendCustomShader->userParams.empty()) {
                    userParamsBytes = static_cast<std::uint32_t>(task.blendCustomShader->userParams.size());
                    VkBufferCreateInfo uBufInfo{};
                    uBufInfo.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
                    uBufInfo.size = userParamsBytes;
                    uBufInfo.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT;
                    uBufInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
                    if (detail::vma::createBuffer(allocator, &uBufInfo, true, &userParamsBuf, &userParamsAlloc) != VK_SUCCESS) {
                        detail::vma::destroyBuffer(allocator, layerBuf, layerAlloc);
                        throw std::runtime_error("GraphicsHub::submit(BlendImages): custom userParams BDA alloc failed");
                    }
                    void* mapped = nullptr;
                    if (detail::vma::mapMemory(allocator, userParamsAlloc, &mapped) == VK_SUCCESS &&
                        mapped != nullptr) {
                        std::memcpy(mapped, task.blendCustomShader->userParams.data(), userParamsBytes);
                        detail::vma::flushAllocation(allocator, userParamsAlloc, 0, userParamsBytes);
                        detail::vma::unmapMemory(allocator, userParamsAlloc);
                    }
                    VkBufferDeviceAddressInfo uBdaInfo{};
                    uBdaInfo.sType = VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO;
                    uBdaInfo.buffer = userParamsBuf;
                    userParamsBda = vkGetBufferDeviceAddress(device, &uBdaInfo);
                }

                auto makeView = [&](VkImage img) -> VkImageView {
                    VkImageViewCreateInfo vi{};
                    vi.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
                    vi.image = img;
                    vi.viewType = VK_IMAGE_VIEW_TYPE_2D;
                    vi.format = VK_FORMAT_R8G8B8A8_UNORM;
                    vi.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                    VkImageView view = VK_NULL_HANDLE;
                    if (vkCreateImageView(device, &vi, nullptr, &view) != VK_SUCCESS) {
                        throw std::runtime_error("GraphicsHub::submit(BlendImages): vkCreateImageView failed");
                    }
                    return view;
                };

                VkImageView outView = makeView(targetSlot.image);
                VkImageView bgView = hasBg ? makeView(bgSlot->image) : makeView(targetSlot.image);
                std::vector<VkImageView> allViews;
                allViews.reserve(sampledSlots.size() + 2U);
                allViews.push_back(outView);
                allViews.push_back(bgView);
                for (auto* ls : sampledSlots) {
                    allViews.push_back(makeView(ls->image));
                }

                VkDescriptorSetAllocateInfo dsAlloc{};
                dsAlloc.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
                dsAlloc.descriptorPool = blendDescPool;
                dsAlloc.descriptorSetCount = 1;
                dsAlloc.pSetLayouts = &blendDescLayout;
                VkDescriptorSet descSet = VK_NULL_HANDLE;
                if (vkAllocateDescriptorSets(device, &dsAlloc, &descSet) != VK_SUCCESS) {
                    for (auto v : allViews) vkDestroyImageView(device, v, nullptr);
                    detail::vma::destroyBuffer(allocator, layerBuf, layerAlloc);
                    if (userParamsBuf != VK_NULL_HANDLE) detail::vma::destroyBuffer(allocator, userParamsBuf, userParamsAlloc);
                    throw std::runtime_error("GraphicsHub::submit(BlendImages): vkAllocateDescriptorSets failed");
                }

                VkDescriptorImageInfo outInfo{VK_NULL_HANDLE, outView, VK_IMAGE_LAYOUT_GENERAL};
                VkDescriptorImageInfo bgInfo{VK_NULL_HANDLE, bgView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
                std::array<VkDescriptorImageInfo, 16> layerInfos{};
                for (std::size_t i = 0; i < 16; ++i) {
                    layerInfos[i] = {
                        VK_NULL_HANDLE,
                        (i + 2U) < allViews.size() ? allViews[i + 2U] : bgView,
                        VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
                }

                std::array<VkWriteDescriptorSet, 3> writes{};
                writes[0].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
                writes[0].dstSet = descSet;
                writes[0].dstBinding = 0;
                writes[0].descriptorCount = 1;
                writes[0].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
                writes[0].pImageInfo = &outInfo;
                writes[1].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
                writes[1].dstSet = descSet;
                writes[1].dstBinding = 1;
                writes[1].descriptorCount = 1;
                writes[1].descriptorType = VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE;
                writes[1].pImageInfo = &bgInfo;
                writes[2].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
                writes[2].dstSet = descSet;
                writes[2].dstBinding = 2;
                writes[2].descriptorCount = 16;
                writes[2].descriptorType = VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE;
                writes[2].pImageInfo = layerInfos.data();
                vkUpdateDescriptorSets(
                    device, static_cast<std::uint32_t>(writes.size()), writes.data(), 0, nullptr);

                VkShaderEXT activeShader = blendShader;
                if (task.blendCustomShader.has_value() && !task.blendCustomShader->slangSource.empty()) {
                    activeShader = compileOrGetCustomBlendShader(task.blendCustomShader->slangSource);
                }

                VkCommandBufferAllocateInfo cmdAlloc{};
                cmdAlloc.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
                cmdAlloc.commandPool = commandPool;
                cmdAlloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
                cmdAlloc.commandBufferCount = 1;
                VkCommandBuffer cmd = VK_NULL_HANDLE;
                vkAllocateCommandBuffers(device, &cmdAlloc, &cmd);

                VkCommandBufferBeginInfo beginInfo{};
                beginInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
                beginInfo.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
                vkBeginCommandBuffer(cmd, &beginInfo);

                std::vector<VkImageMemoryBarrier2> barriers;
                auto pushBarrier = [&](VkImage img, VkImageLayout oldLayout, VkImageLayout newLayout,
                                       VkPipelineStageFlags2 srcStage, VkAccessFlags2 srcAccess,
                                       VkPipelineStageFlags2 dstStage, VkAccessFlags2 dstAccess) {
                    VkImageMemoryBarrier2 b{};
                    b.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                    b.srcStageMask = srcStage;
                    b.srcAccessMask = srcAccess;
                    b.dstStageMask = dstStage;
                    b.dstAccessMask = dstAccess;
                    b.oldLayout = oldLayout;
                    b.newLayout = newLayout;
                    b.image = img;
                    b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                    barriers.push_back(b);
                };

                pushBarrier(targetSlot.image, targetSlot.layout, VK_IMAGE_LAYOUT_GENERAL,
                            VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_WRITE_BIT,
                            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
                if (hasBg && bgSlot->layout != VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL) {
                    pushBarrier(bgSlot->image, bgSlot->layout, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                                VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_WRITE_BIT,
                                VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
                    bgSlot->layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                }
                for (auto* ls : sampledSlots) {
                    if (ls->layout != VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL) {
                        pushBarrier(ls->image, ls->layout, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                                    VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_WRITE_BIT,
                                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
                        ls->layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                    }
                }

                VkDependencyInfo dep{};
                dep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
                dep.imageMemoryBarrierCount = static_cast<std::uint32_t>(barriers.size());
                dep.pImageMemoryBarriers = barriers.data();
                vkCmdPipelineBarrier2(cmd, &dep);

                const VkShaderStageFlagBits stage = VK_SHADER_STAGE_COMPUTE_BIT;
                pfnCmdBindShaders(cmd, 1, &stage, &activeShader);
                vkCmdBindDescriptorSets(
                    cmd, VK_PIPELINE_BIND_POINT_COMPUTE, blendPipeLayout, 0, 1, &descSet, 0, nullptr);

                struct BlendPush {
                    std::uint64_t layersAddress;
                    std::uint64_t userParamsAddress;
                    std::uint32_t bgWidth;
                    std::uint32_t bgHeight;
                    std::uint32_t layerCount;
                    std::uint32_t hasBackground;
                    std::uint32_t userParamsBytes;
                    float timeSeconds;
                    float progress;
                    std::uint32_t pad0;
                } push{
                    layersBda,
                    userParamsBda,
                    targetSlot.width,
                    targetSlot.height,
                    static_cast<std::uint32_t>(gpuLayers.size()),
                    hasBg ? 1U : 0U,
                    userParamsBytes,
                    task.blendCustomShader.has_value() ? task.blendCustomShader->timeSeconds : 0.0f,
                    task.blendCustomShader.has_value() ? task.blendCustomShader->progress : 0.0f,
                    0U};
                static_assert(sizeof(BlendPush) == 48);
                vkCmdPushConstants(
                    cmd, blendPipeLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), &push);
                vkCmdDispatch(cmd, (targetSlot.width + 15U) / 16U, (targetSlot.height + 15U) / 16U, 1U);

                barriers.clear();
                pushBarrier(targetSlot.image, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                            VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_READ_BIT);
                dep.imageMemoryBarrierCount = static_cast<std::uint32_t>(barriers.size());
                dep.pImageMemoryBarriers = barriers.data();
                vkCmdPipelineBarrier2(cmd, &dep);
                targetSlot.layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

                vkEndCommandBuffer(cmd);

                const std::uint64_t signalVal = task.assignedTimeline;
                VkSemaphoreSubmitInfo waitSemInfo{};
                waitSemInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
                waitSemInfo.semaphore = timelineSemaphore;
                waitSemInfo.value = maxWaitTimeline;
                waitSemInfo.stageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;

                VkCommandBufferSubmitInfo cmdSub{};
                cmdSub.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO;
                cmdSub.commandBuffer = cmd;

                VkSemaphoreSubmitInfo sigSemInfo{};
                sigSemInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
                sigSemInfo.semaphore = timelineSemaphore;
                sigSemInfo.value = signalVal;
                sigSemInfo.stageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;

                VkSubmitInfo2 submit2{};
                submit2.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
                submit2.waitSemaphoreInfoCount = (maxWaitTimeline > 0) ? 1U : 0U;
                submit2.pWaitSemaphoreInfos = (maxWaitTimeline > 0) ? &waitSemInfo : nullptr;
                submit2.commandBufferInfoCount = 1;
                submit2.pCommandBufferInfos = &cmdSub;
                submit2.signalSemaphoreInfoCount = 1;
                submit2.pSignalSemaphoreInfos = &sigSemInfo;

                if (vkQueueSubmit2(graphicsQueue, 1, &submit2, VK_NULL_HANDLE) != VK_SUCCESS) {
                    vkFreeCommandBuffers(device, commandPool, 1, &cmd);
                    vkFreeDescriptorSets(device, blendDescPool, 1, &descSet);
                    for (auto v : allViews) vkDestroyImageView(device, v, nullptr);
                    detail::vma::destroyBuffer(allocator, layerBuf, layerAlloc);
                    if (userParamsBuf != VK_NULL_HANDLE) detail::vma::destroyBuffer(allocator, userParamsBuf, userParamsAlloc);
                    throw std::runtime_error("GraphicsHub::submit(BlendImages): vkQueueSubmit2 failed");
                }

                targetSlot.lastSignalVal = signalVal;
                lastSubmittedSignal = std::max(lastSubmittedSignal, signalVal);

                Impl::RetiredGpuResources ret{};
                ret.signalValue = signalVal;
                ret.cmd = cmd;
                ret.descSet = descSet;
                ret.views = std::move(allViews);
                ret.layerBuf = layerBuf;
                ret.layerAlloc = layerAlloc;
                if (userParamsBuf != VK_NULL_HANDLE) {
                    ret.extraBuffers.emplace_back(userParamsBuf, userParamsAlloc);
                }
                retireQueue.push_back(std::move(ret));
                break;
            }
            case Impl::PendingTask::Kind::EncodeVideoFrame: {
                while (retireQueue.size() >= 8U) {
                    const std::uint64_t oldestSig = retireQueue.front().signalValue;
                    if (oldestSig > 0) {
                        waitTimelineCounter(oldestSig);
                    }
                    reclaimCompleted(false);
                    if (oldestSig == 0) {
                        break;
                    }
                }
                if (!ffmpegCtx || !ffmpegCtx->isHardwareEncodeSupported() ||
                    !shaderObjectEnabled || nv12Shader == VK_NULL_HANDLE) {
                    throw std::runtime_error("GraphicsHub::submit(EncodeVideoFrame): Vulkan Video hardware encode not active");
                }
                auto& srcSlot = getImageSlot(task.target);
                Impl::RetiredGpuResources ret{};
                ret.pinnedHandles.push_back(task.target);
                retireQueue.reserve(retireQueue.size() + 1U);
                auto& allViews = ret.views;
                allViews.reserve(3U);
                std::vector<VkImageMemoryBarrier2> barriers;
                barriers.reserve(3U);
                std::vector<VkSemaphoreSubmitInfo> waitSems;
                waitSems.reserve(3U);
                std::vector<VkSemaphoreSubmitInfo> sigSems;
                sigSems.reserve(3U);
                auto acquired = ffmpegCtx->acquireNv12Frame(task.videoEncoder.sessionId, task.videoPts);

                VkImageView srcView = VK_NULL_HANDLE;
                VkImageView yView = VK_NULL_HANDLE;
                VkImageView uvView = VK_NULL_HANDLE;

                auto makeView = [&](VkImage img, VkFormat fmt, VkImageAspectFlags aspect) -> VkImageView {
                    VkImageViewCreateInfo ivInfo{};
                    ivInfo.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
                    ivInfo.image = img;
                    ivInfo.viewType = VK_IMAGE_VIEW_TYPE_2D;
                    ivInfo.format = fmt;
                    ivInfo.subresourceRange.aspectMask = aspect;
                    ivInfo.subresourceRange.baseMipLevel = 0;
                    ivInfo.subresourceRange.levelCount = 1;
                    ivInfo.subresourceRange.baseArrayLayer = 0;
                    ivInfo.subresourceRange.layerCount = 1;
                    VkImageView view = VK_NULL_HANDLE;
                    if (vkCreateImageView(device, &ivInfo, nullptr, &view) != VK_SUCCESS) {
                        throw std::runtime_error("GraphicsHub::submit(EncodeVideoFrame): vkCreateImageView failed");
                    }
                    allViews.push_back(view);
                    return view;
                };

                try {
                    ret.pinnedVideoFrame = ffmpegCtx->retainNv12Frame(acquired);
                    srcView = makeView(srcSlot.image, VK_FORMAT_R8G8B8A8_UNORM, VK_IMAGE_ASPECT_COLOR_BIT);
                    const VkImage nv12Img0 = reinterpret_cast<VkImage>(acquired.img0);
                    const VkImage nv12Img1 = acquired.multiplaneSingleImage
                        ? nv12Img0
                        : reinterpret_cast<VkImage>(acquired.img1);
                    yView = makeView(
                        nv12Img0, VK_FORMAT_R8_UNORM,
                        acquired.multiplaneSingleImage ? VK_IMAGE_ASPECT_PLANE_0_BIT : VK_IMAGE_ASPECT_COLOR_BIT);
                    uvView = makeView(
                        nv12Img1, VK_FORMAT_R8G8_UNORM,
                        acquired.multiplaneSingleImage ? VK_IMAGE_ASPECT_PLANE_1_BIT : VK_IMAGE_ASPECT_COLOR_BIT);
                } catch (...) {
                    for (auto v : allViews) vkDestroyImageView(device, v, nullptr);
                    ffmpegCtx->releaseUnusedFrame(acquired);
                    throw;
                }

                VkDescriptorSet descSet = VK_NULL_HANDLE;
                VkDescriptorSetAllocateInfo dsAlloc{};
                dsAlloc.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
                dsAlloc.descriptorPool = nv12DescPool;
                dsAlloc.descriptorSetCount = 1;
                dsAlloc.pSetLayouts = &nv12DescLayout;
                if (vkAllocateDescriptorSets(device, &dsAlloc, &descSet) != VK_SUCCESS) {
                    for (auto v : allViews) vkDestroyImageView(device, v, nullptr);
                    ffmpegCtx->releaseUnusedFrame(acquired);
                    throw std::runtime_error("GraphicsHub::submit(EncodeVideoFrame): vkAllocateDescriptorSets failed");
                }

                VkDescriptorImageInfo srcInfo{VK_NULL_HANDLE, srcView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
                VkDescriptorImageInfo yInfo{VK_NULL_HANDLE, yView, VK_IMAGE_LAYOUT_GENERAL};
                VkDescriptorImageInfo uvInfo{VK_NULL_HANDLE, uvView, VK_IMAGE_LAYOUT_GENERAL};
                std::array<VkWriteDescriptorSet, 3> writes{};
                writes[0] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, descSet, 0, 0, 1, VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, &srcInfo, nullptr, nullptr};
                writes[1] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, descSet, 1, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, &yInfo, nullptr, nullptr};
                writes[2] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, descSet, 2, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, &uvInfo, nullptr, nullptr};
                vkUpdateDescriptorSets(device, static_cast<std::uint32_t>(writes.size()), writes.data(), 0, nullptr);

                VkCommandBuffer cmd = VK_NULL_HANDLE;
                VkCommandBufferAllocateInfo cmdAlloc{};
                cmdAlloc.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
                cmdAlloc.commandPool = commandPool;
                cmdAlloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
                cmdAlloc.commandBufferCount = 1;
                if (vkAllocateCommandBuffers(device, &cmdAlloc, &cmd) != VK_SUCCESS) {
                    vkFreeDescriptorSets(device, nv12DescPool, 1, &descSet);
                    for (auto v : allViews) vkDestroyImageView(device, v, nullptr);
                    ffmpegCtx->releaseUnusedFrame(acquired);
                    throw std::runtime_error("GraphicsHub::submit(EncodeVideoFrame): vkAllocateCommandBuffers failed");
                }

                VkCommandBufferBeginInfo beginInfo{};
                beginInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
                beginInfo.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
                const auto discardFrame = [&] {
                    vkFreeCommandBuffers(device, commandPool, 1, &cmd);
                    vkFreeDescriptorSets(device, nv12DescPool, 1, &descSet);
                    for (auto v : allViews) vkDestroyImageView(device, v, nullptr);
                    ffmpegCtx->releaseUnusedFrame(acquired);
                };
                if (vkBeginCommandBuffer(cmd, &beginInfo) != VK_SUCCESS) {
                    discardFrame();
                    throw std::runtime_error("GraphicsHub::submit(EncodeVideoFrame): vkBeginCommandBuffer failed");
                }

                auto pushBarrier = [&](VkImage img, VkImageLayout oldL, VkImageLayout newL,
                                       VkPipelineStageFlags2 srcStage, VkAccessFlags2 srcAccess,
                                       VkPipelineStageFlags2 dstStage, VkAccessFlags2 dstAccess) {
                    if (oldL == newL) {
                        return;
                    }
                    VkImageMemoryBarrier2 b{};
                    b.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                    b.srcStageMask = srcStage;
                    b.srcAccessMask = srcAccess;
                    b.dstStageMask = dstStage;
                    b.dstAccessMask = dstAccess;
                    b.oldLayout = oldL;
                    b.newLayout = newL;
                    b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                    b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                    b.image = img;
                    b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                    barriers.push_back(b);
                };

                const VkImage nv12Img0 = reinterpret_cast<VkImage>(acquired.img0);
                const VkImage nv12Img1 = reinterpret_cast<VkImage>(acquired.img1);
                pushBarrier(srcSlot.image, srcSlot.layout, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                            VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_WRITE_BIT,
                            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
                pushBarrier(nv12Img0, static_cast<VkImageLayout>(acquired.layout0), VK_IMAGE_LAYOUT_GENERAL,
                            VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0,
                            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
                if (!acquired.multiplaneSingleImage && nv12Img1 != VK_NULL_HANDLE) {
                    pushBarrier(nv12Img1, static_cast<VkImageLayout>(acquired.layout1), VK_IMAGE_LAYOUT_GENERAL,
                                VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0,
                                VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
                }
                if (!barriers.empty()) {
                    VkDependencyInfo dep{};
                    dep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
                    dep.imageMemoryBarrierCount = static_cast<std::uint32_t>(barriers.size());
                    dep.pImageMemoryBarriers = barriers.data();
                    vkCmdPipelineBarrier2(cmd, &dep);
                }

                const VkShaderStageFlagBits computeStage = VK_SHADER_STAGE_COMPUTE_BIT;
                pfnCmdBindShaders(cmd, 1, &computeStage, &nv12Shader);
                vkCmdBindDescriptorSets(
                    cmd, VK_PIPELINE_BIND_POINT_COMPUTE, nv12PipeLayout, 0, 1, &descSet, 0, nullptr);

                struct Nv12Push {
                    std::uint32_t width;
                    std::uint32_t height;
                } push{srcSlot.width, srcSlot.height};
                vkCmdPushConstants(
                    cmd, nv12PipeLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), &push);
                vkCmdDispatch(cmd, ((srcSlot.width + 1U) / 2U + 7U) / 8U, ((srcSlot.height + 1U) / 2U + 7U) / 8U, 1U);

                // FFmpeg transitions the input to the encode layout on its own queue.
                if (vkEndCommandBuffer(cmd) != VK_SUCCESS) {
                    discardFrame();
                    throw std::runtime_error("GraphicsHub::submit(EncodeVideoFrame): vkEndCommandBuffer failed");
                }

                const auto addSemaphore = [](auto& semaphores, VkSemaphore semaphore, std::uint64_t value) {
                    if (semaphore == VK_NULL_HANDLE || value == 0U) return;
                    semaphores.push_back(VkSemaphoreSubmitInfo{
                        .sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO,
                        .pNext = nullptr,
                        .semaphore = semaphore,
                        .value = value,
                        .stageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
                        .deviceIndex = 0U,
                    });
                };
                const VkSemaphore sem0 = reinterpret_cast<VkSemaphore>(acquired.sem0);
                const VkSemaphore sem1 = reinterpret_cast<VkSemaphore>(acquired.sem1);
                const bool sharedPlaneSemaphore = !acquired.multiplaneSingleImage && sem0 == sem1;
                const auto waitValue0 = sharedPlaneSemaphore ? std::max(acquired.semValue0, acquired.semValue1)
                                                             : acquired.semValue0;
                const std::uint64_t signalVal = task.assignedTimeline;
                const std::uint64_t newSemVal0 = waitValue0 + 1U;
                const std::uint64_t newSemVal1 = sharedPlaneSemaphore ? newSemVal0 : acquired.semValue1 + 1U;
                addSemaphore(waitSems, timelineSemaphore, srcSlot.lastSignalVal);
                addSemaphore(waitSems, sem0, waitValue0);
                addSemaphore(sigSems, timelineSemaphore, signalVal);
                addSemaphore(sigSems, sem0, newSemVal0);
                if (!acquired.multiplaneSingleImage && !sharedPlaneSemaphore) {
                    addSemaphore(waitSems, sem1, acquired.semValue1);
                    addSemaphore(sigSems, sem1, newSemVal1);
                }

                VkCommandBufferSubmitInfo cmdSub{};
                cmdSub.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO;
                cmdSub.commandBuffer = cmd;

                VkSubmitInfo2 submit2{};
                submit2.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
                submit2.waitSemaphoreInfoCount = static_cast<std::uint32_t>(waitSems.size());
                submit2.pWaitSemaphoreInfos = waitSems.empty() ? nullptr : waitSems.data();
                submit2.commandBufferInfoCount = 1;
                submit2.pCommandBufferInfos = &cmdSub;
                submit2.signalSemaphoreInfoCount = static_cast<std::uint32_t>(sigSems.size());
                submit2.pSignalSemaphoreInfos = sigSems.data();

                if (vkQueueSubmit2(graphicsQueue, 1, &submit2, VK_NULL_HANDLE) != VK_SUCCESS) {
                    discardFrame();
                    throw std::runtime_error("GraphicsHub::submit(EncodeVideoFrame): vkQueueSubmit2 failed");
                }

                // Retire the submitted work even if publishing the frame to FFmpeg fails.
                srcSlot.layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                srcSlot.lastSignalVal = signalVal;
                lastSubmittedSignal = std::max(lastSubmittedSignal, signalVal);
                ret.signalValue = signalVal;
                ret.cmd = cmd;
                ret.descPool = nv12DescPool;
                ret.descSet = descSet;
                retireQueue.push_back(std::move(ret));
                task.target = {};

                ffmpegCtx->commitNv12Frame(
                    task.videoEncoder.sessionId,
                    acquired,
                    VK_IMAGE_LAYOUT_GENERAL,
                    VK_IMAGE_LAYOUT_GENERAL,
                    newSemVal0,
                    newSemVal1);
                break;
            }
            case Impl::PendingTask::Kind::PresentWindow: {
                while (retireQueue.size() >= 8U) {
                    const std::uint64_t oldestSig = retireQueue.front().signalValue;
                    if (oldestSig > 0) {
                        waitTimelineCounter(oldestSig);
                    }
                    reclaimCompleted(false);
                    if (oldestSig == 0) {
                        break;
                    }
                }
                auto& ws = getPresentWindowSlot(task.presentWindow);
                if (ws.closedByUser) {
                    break;
                }
                auto& srcSlot = getImageSlot(task.target);
                if (grContext) {
                    grContext->flushAndSubmit(GrSyncCpu::kNo);
                }

                if (ws.needsRecreate || ws.swapchain == VK_NULL_HANDLE) {
                    vkDeviceWaitIdle(device);
                    createSwapchainResources(ws);
                    ws.needsRecreate = false;
                }
                if (ws.swapchain == VK_NULL_HANDLE || ws.swapchainImages.empty() ||
                    ws.imageAvailableSems.empty()) {
                    break;
                }

                const std::size_t syncIdx = ws.frameSyncIndex % ws.imageAvailableSems.size();
                if (syncIdx < ws.syncSlotTimelines.size() && ws.syncSlotTimelines[syncIdx] > 0) {
                    waitTimelineCounter(ws.syncSlotTimelines[syncIdx]);
                }
                VkSemaphore imgAvailSem = ws.imageAvailableSems[syncIdx];
                std::uint32_t imgIdx = 0;
                VkResult acqRes = vkAcquireNextImageKHR(
                    device, ws.swapchain, UINT64_MAX, imgAvailSem, VK_NULL_HANDLE, &imgIdx);
                if (acqRes == VK_ERROR_OUT_OF_DATE_KHR) {
                    vkDeviceWaitIdle(device);
                    createSwapchainResources(ws);
                    ws.needsRecreate = false;
                    if (ws.swapchain == VK_NULL_HANDLE || ws.swapchainImages.empty()) {
                        break;
                    }
                    const std::size_t retryIdx = ws.frameSyncIndex % ws.imageAvailableSems.size();
                    imgAvailSem = ws.imageAvailableSems[retryIdx];
                    acqRes = vkAcquireNextImageKHR(
                        device, ws.swapchain, UINT64_MAX, imgAvailSem, VK_NULL_HANDLE, &imgIdx);
                }
                if (acqRes == VK_SUBOPTIMAL_KHR) {
                    ws.needsRecreate = true;
                } else if (acqRes != VK_SUCCESS) {
                    ws.needsRecreate = true;
                    break;
                }

                VkCommandBufferAllocateInfo cmdAlloc{};
                cmdAlloc.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
                cmdAlloc.commandPool = commandPool;
                cmdAlloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
                cmdAlloc.commandBufferCount = 1;
                VkCommandBuffer cmd = VK_NULL_HANDLE;
                vkAllocateCommandBuffers(device, &cmdAlloc, &cmd);

                VkCommandBufferBeginInfo beginInfo{};
                beginInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
                beginInfo.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
                vkBeginCommandBuffer(cmd, &beginInfo);

                std::array<VkImageMemoryBarrier2, 2> preBarriers{};
                preBarriers[0].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                preBarriers[0].srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
                preBarriers[0].srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT;
                preBarriers[0].dstStageMask = VK_PIPELINE_STAGE_2_BLIT_BIT;
                preBarriers[0].dstAccessMask = VK_ACCESS_2_TRANSFER_READ_BIT;
                preBarriers[0].oldLayout = srcSlot.layout;
                preBarriers[0].newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
                preBarriers[0].image = srcSlot.image;
                preBarriers[0].subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};

                preBarriers[1].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                preBarriers[1].srcStageMask = VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT;
                preBarriers[1].srcAccessMask = 0;
                preBarriers[1].dstStageMask = VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT;
                preBarriers[1].dstAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
                preBarriers[1].oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
                preBarriers[1].newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
                preBarriers[1].image = ws.swapchainImages[imgIdx];
                preBarriers[1].subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};

                VkDependencyInfo preDep{};
                preDep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
                preDep.imageMemoryBarrierCount = static_cast<std::uint32_t>(preBarriers.size());
                preDep.pImageMemoryBarriers = preBarriers.data();
                vkCmdPipelineBarrier2(cmd, &preDep);

                // Aspect-preserving contain rect (letterbox/pillarbox) to prevent non-uniform stretch on resize
                const std::int32_t dstW = static_cast<std::int32_t>(ws.swapchainExtent.width);
                const std::int32_t dstH = static_cast<std::int32_t>(ws.swapchainExtent.height);
                const double srcAspect = static_cast<double>(srcSlot.width) /
                                         static_cast<double>(std::max(1U, srcSlot.height));
                const double dstAspect = static_cast<double>(ws.swapchainExtent.width) /
                                         static_cast<double>(std::max(1U, ws.swapchainExtent.height));
                std::int32_t dstX0 = 0;
                std::int32_t dstY0 = 0;
                std::int32_t dstX1 = dstW;
                std::int32_t dstY1 = dstH;
                if (dstAspect > srcAspect) {
                    const std::int32_t scaledW = std::clamp<std::int32_t>(
                        static_cast<std::int32_t>(std::llround(static_cast<double>(dstH) * srcAspect)),
                        1, dstW);
                    dstX0 = (dstW - scaledW) / 2;
                    dstX1 = dstX0 + scaledW;
                } else if (dstAspect < srcAspect) {
                    const std::int32_t scaledH = std::clamp<std::int32_t>(
                        static_cast<std::int32_t>(std::llround(static_cast<double>(dstW) / srcAspect)),
                        1, dstH);
                    dstY0 = (dstH - scaledH) / 2;
                    dstY1 = dstY0 + scaledH;
                }
                if (dstX0 > 0 || dstY0 > 0 || dstX1 < dstW || dstY1 < dstH) {
                    const VkClearColorValue borderColor{{0.04f, 0.04f, 0.05f, 1.0f}};
                    const VkImageSubresourceRange clearRange{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                    vkCmdClearColorImage(
                        cmd,
                        ws.swapchainImages[imgIdx],
                        VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                        &borderColor,
                        1,
                        &clearRange);
                }

                VkImageBlit2 blitRegion{};
                blitRegion.sType = VK_STRUCTURE_TYPE_IMAGE_BLIT_2;
                blitRegion.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
                blitRegion.srcOffsets[0] = {0, 0, 0};
                blitRegion.srcOffsets[1] = {
                    static_cast<std::int32_t>(srcSlot.width),
                    static_cast<std::int32_t>(srcSlot.height),
                    1};
                blitRegion.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
                blitRegion.dstOffsets[0] = {dstX0, dstY0, 0};
                blitRegion.dstOffsets[1] = {dstX1, dstY1, 1};

                VkBlitImageInfo2 blitInfo{};
                blitInfo.sType = VK_STRUCTURE_TYPE_BLIT_IMAGE_INFO_2;
                blitInfo.srcImage = srcSlot.image;
                blitInfo.srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
                blitInfo.dstImage = ws.swapchainImages[imgIdx];
                blitInfo.dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
                blitInfo.regionCount = 1;
                blitInfo.pRegions = &blitRegion;
                blitInfo.filter = VK_FILTER_LINEAR;
                vkCmdBlitImage2(cmd, &blitInfo);

                srcSlot.layout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;

                VkImageMemoryBarrier2 postBarrier{};
                postBarrier.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                postBarrier.srcStageMask = VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT;
                postBarrier.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
                postBarrier.dstStageMask = VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT;
                postBarrier.dstAccessMask = 0;
                postBarrier.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
                postBarrier.newLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
                postBarrier.image = ws.swapchainImages[imgIdx];
                postBarrier.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};

                VkDependencyInfo postDep{};
                postDep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
                postDep.imageMemoryBarrierCount = 1;
                postDep.pImageMemoryBarriers = &postBarrier;
                vkCmdPipelineBarrier2(cmd, &postDep);

                vkEndCommandBuffer(cmd);

                std::vector<VkSemaphoreSubmitInfo> waitSems;
                if (srcSlot.lastSignalVal > 0) {
                    VkSemaphoreSubmitInfo wsTimeline{};
                    wsTimeline.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
                    wsTimeline.semaphore = timelineSemaphore;
                    wsTimeline.value = srcSlot.lastSignalVal;
                    wsTimeline.stageMask = VK_PIPELINE_STAGE_2_BLIT_BIT;
                    waitSems.push_back(wsTimeline);
                }
                {
                    VkSemaphoreSubmitInfo wsImg{};
                    wsImg.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
                    wsImg.semaphore = imgAvailSem;
                    wsImg.stageMask = VK_PIPELINE_STAGE_2_BLIT_BIT;
                    waitSems.push_back(wsImg);
                }

                const std::uint64_t signalVal = task.assignedTimeline;
                VkSemaphore renderFinishedSem = ws.renderFinishedSems[imgIdx];
                std::array<VkSemaphoreSubmitInfo, 2> sigSems{};
                sigSems[0].sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
                sigSems[0].semaphore = timelineSemaphore;
                sigSems[0].value = signalVal;
                sigSems[0].stageMask = VK_PIPELINE_STAGE_2_BLIT_BIT;

                sigSems[1].sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
                sigSems[1].semaphore = renderFinishedSem;
                sigSems[1].stageMask = VK_PIPELINE_STAGE_2_BLIT_BIT;

                VkCommandBufferSubmitInfo cmdSub{};
                cmdSub.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO;
                cmdSub.commandBuffer = cmd;

                VkSubmitInfo2 submit2{};
                submit2.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
                submit2.waitSemaphoreInfoCount = static_cast<std::uint32_t>(waitSems.size());
                submit2.pWaitSemaphoreInfos = waitSems.data();
                submit2.commandBufferInfoCount = 1;
                submit2.pCommandBufferInfos = &cmdSub;
                submit2.signalSemaphoreInfoCount = static_cast<std::uint32_t>(sigSems.size());
                submit2.pSignalSemaphoreInfos = sigSems.data();

                if (vkQueueSubmit2(graphicsQueue, 1, &submit2, VK_NULL_HANDLE) != VK_SUCCESS) {
                    vkFreeCommandBuffers(device, commandPool, 1, &cmd);
                    throw std::runtime_error("GraphicsHub::submit(PresentWindow): vkQueueSubmit2 failed");
                }

                lastSubmittedSignal = std::max(lastSubmittedSignal, signalVal);
                const std::size_t usedSyncIdx = ws.frameSyncIndex % ws.imageAvailableSems.size();
                if (usedSyncIdx < ws.syncSlotTimelines.size()) {
                    ws.syncSlotTimelines[usedSyncIdx] = signalVal;
                }
                ws.frameSyncIndex = (ws.frameSyncIndex + 1U) % ws.imageAvailableSems.size();

                VkPresentInfoKHR presInfo{};
                presInfo.sType = VK_STRUCTURE_TYPE_PRESENT_INFO_KHR;
                presInfo.waitSemaphoreCount = 1;
                presInfo.pWaitSemaphores = &renderFinishedSem;
                presInfo.swapchainCount = 1;
                presInfo.pSwapchains = &ws.swapchain;
                presInfo.pImageIndices = &imgIdx;

                const VkResult presRes = vkQueuePresentKHR(graphicsQueue, &presInfo);
                if (presRes == VK_ERROR_OUT_OF_DATE_KHR || presRes == VK_SUBOPTIMAL_KHR) {
                    ws.needsRecreate = true;
                }

                Impl::RetiredGpuResources ret{};
                ret.signalValue = signalVal;
                ret.cmd = cmd;
                retireQueue.push_back(std::move(ret));
                break;
            }
            case Impl::PendingTask::Kind::DrawImGui: {
                auto& ws = getPresentWindowSlot(task.presentWindow);
                auto& dstSlot = getImageSlot(task.target);

                if (imguiRenderPass == VK_NULL_HANDLE) {
                    VkAttachmentDescription att{};
                    att.format = VK_FORMAT_R8G8B8A8_UNORM;
                    att.samples = VK_SAMPLE_COUNT_1_BIT;
                    att.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
                    att.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
                    att.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
                    att.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
                    att.initialLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                    att.finalLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;

                    VkAttachmentReference colorRef{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
                    VkSubpassDescription subpass{};
                    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
                    subpass.colorAttachmentCount = 1;
                    subpass.pColorAttachments = &colorRef;

                    VkRenderPassCreateInfo rpInfo{};
                    rpInfo.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
                    rpInfo.attachmentCount = 1;
                    rpInfo.pAttachments = &att;
                    rpInfo.subpassCount = 1;
                    rpInfo.pSubpasses = &subpass;
                    if (vkCreateRenderPass(device, &rpInfo, nullptr, &imguiRenderPass) != VK_SUCCESS) {
                        throw std::runtime_error("GraphicsHub::submit(DrawImGui): vkCreateRenderPass failed");
                    }
                }

                if (!imguiInitialized) {
                    IMGUI_CHECKVERSION();
                    ImGui::CreateContext();
                    ImGui::StyleColorsDark();
                    ImGui_ImplSDL3_InitForVulkan(ws.sdlWindow);

                    ImGui_ImplVulkan_InitInfo initInfo{};
                    initInfo.ApiVersion = vulkanApiVersion;
                    initInfo.Instance = instance;
                    initInfo.PhysicalDevice = physicalDevice;
                    initInfo.Device = device;
                    initInfo.QueueFamily = graphicsQueueFamily;
                    initInfo.Queue = graphicsQueue;
                    initInfo.DescriptorPoolSize = 64;
                    initInfo.MinImageCount = 2;
                    initInfo.ImageCount = 2;
                    initInfo.PipelineInfoMain.RenderPass = imguiRenderPass;
                    initInfo.PipelineInfoMain.MSAASamples = VK_SAMPLE_COUNT_1_BIT;
                    if (!ImGui_ImplVulkan_Init(&initInfo)) {
                        throw std::runtime_error("GraphicsHub::submit(DrawImGui): ImGui_ImplVulkan_Init failed");
                    }
                    imguiInitialized = true;
                    imguiWindow = ws.sdlWindow;
                } else if (imguiWindow != ws.sdlWindow) {
                    throw std::runtime_error("GraphicsHub::submit(DrawImGui): ImGui context is bound to a different PresentWindow");
                }

                ImGui_ImplVulkan_NewFrame();
                ImGui_ImplSDL3_NewFrame();
                ImGui::GetIO().DisplaySize = ImVec2(static_cast<float>(dstSlot.width),
                                                    static_cast<float>(dstSlot.height));
                ImGui::NewFrame();
                if (task.imGuiCallback) {
                    task.imGuiCallback();
                }
                ImGui::Render();

                VkImageViewCreateInfo ivInfo{};
                ivInfo.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
                ivInfo.image = dstSlot.image;
                ivInfo.viewType = VK_IMAGE_VIEW_TYPE_2D;
                ivInfo.format = VK_FORMAT_R8G8B8A8_UNORM;
                ivInfo.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                VkImageView dstView = VK_NULL_HANDLE;
                if (vkCreateImageView(device, &ivInfo, nullptr, &dstView) != VK_SUCCESS) {
                    throw std::runtime_error("GraphicsHub::submit(DrawImGui): vkCreateImageView failed");
                }

                VkFramebufferCreateInfo fbInfo{};
                fbInfo.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
                fbInfo.renderPass = imguiRenderPass;
                fbInfo.attachmentCount = 1;
                fbInfo.pAttachments = &dstView;
                fbInfo.width = dstSlot.width;
                fbInfo.height = dstSlot.height;
                fbInfo.layers = 1;
                VkFramebuffer fb = VK_NULL_HANDLE;
                if (vkCreateFramebuffer(device, &fbInfo, nullptr, &fb) != VK_SUCCESS) {
                    vkDestroyImageView(device, dstView, nullptr);
                    throw std::runtime_error("GraphicsHub::submit(DrawImGui): vkCreateFramebuffer failed");
                }

                VkCommandBufferAllocateInfo cmdAlloc{};
                cmdAlloc.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
                cmdAlloc.commandPool = commandPool;
                cmdAlloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
                cmdAlloc.commandBufferCount = 1;
                VkCommandBuffer cmd = VK_NULL_HANDLE;
                vkAllocateCommandBuffers(device, &cmdAlloc, &cmd);

                VkCommandBufferBeginInfo beginInfo{};
                beginInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
                beginInfo.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
                vkBeginCommandBuffer(cmd, &beginInfo);

                if (dstSlot.layout != VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL) {
                    VkImageMemoryBarrier2 pre{};
                    pre.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                    pre.srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
                    pre.srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT | VK_ACCESS_2_MEMORY_READ_BIT;
                    pre.dstStageMask = VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
                    pre.dstAccessMask = VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT;
                    pre.oldLayout = dstSlot.layout;
                    pre.newLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                    pre.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                    pre.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                    pre.image = dstSlot.image;
                    pre.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                    VkDependencyInfo dep{};
                    dep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
                    dep.imageMemoryBarrierCount = 1;
                    dep.pImageMemoryBarriers = &pre;
                    vkCmdPipelineBarrier2(cmd, &dep);
                }

                VkClearValue clearVal{};
                clearVal.color = {{0.0f, 0.0f, 0.0f, 0.0f}};
                VkRenderPassBeginInfo rpBegin{};
                rpBegin.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
                rpBegin.renderPass = imguiRenderPass;
                rpBegin.framebuffer = fb;
                rpBegin.renderArea = {{0, 0}, {dstSlot.width, dstSlot.height}};
                rpBegin.clearValueCount = 1;
                rpBegin.pClearValues = &clearVal;
                vkCmdBeginRenderPass(cmd, &rpBegin, VK_SUBPASS_CONTENTS_INLINE);
                ImGui_ImplVulkan_RenderDrawData(ImGui::GetDrawData(), cmd);
                vkCmdEndRenderPass(cmd);

                VkImageMemoryBarrier2 post{};
                post.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                post.srcStageMask = VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
                post.srcAccessMask = VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT;
                post.dstStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
                post.dstAccessMask = VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_TRANSFER_READ_BIT;
                post.oldLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                post.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                post.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                post.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                post.image = dstSlot.image;
                post.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                VkDependencyInfo postDep{};
                postDep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
                postDep.imageMemoryBarrierCount = 1;
                postDep.pImageMemoryBarriers = &post;
                vkCmdPipelineBarrier2(cmd, &postDep);
                vkEndCommandBuffer(cmd);

                const std::uint64_t signalVal = task.assignedTimeline;
                VkCommandBufferSubmitInfo cmdInfo{VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO, nullptr, cmd, 0};
                VkSemaphoreSubmitInfo sigInfo{VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO, nullptr, timelineSemaphore, signalVal, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0};
                VkSubmitInfo2 submitInfo{};
                submitInfo.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
                submitInfo.commandBufferInfoCount = 1;
                submitInfo.pCommandBufferInfos = &cmdInfo;
                submitInfo.signalSemaphoreInfoCount = 1;
                submitInfo.pSignalSemaphoreInfos = &sigInfo;
                if (vkQueueSubmit2(graphicsQueue, 1, &submitInfo, VK_NULL_HANDLE) != VK_SUCCESS) {
                    vkFreeCommandBuffers(device, commandPool, 1, &cmd);
                    vkDestroyFramebuffer(device, fb, nullptr);
                    vkDestroyImageView(device, dstView, nullptr);
                    throw std::runtime_error("GraphicsHub::submit(DrawImGui): vkQueueSubmit2 failed");
                }

                dstSlot.layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                dstSlot.lastSignalVal = signalVal;
                lastSubmittedSignal = signalVal;

                Impl::RetiredGpuResources ret{};
                ret.signalValue = signalVal;
                ret.cmd = cmd;
                ret.views.push_back(dstView);
                ret.fb = fb;
                retireQueue.push_back(std::move(ret));
                break;
            }
            case Impl::PendingTask::Kind::RenderVector3D: {
                auto& dstSlot = getImageSlot(task.target);
                const auto& vpPayload = task.vectorPayload;
                Impl::RetiredGpuResources ret{};
                ret.views.reserve(2U);
                ret.pinnedHandles.push_back(task.target);
                retireQueue.reserve(retireQueue.size() + 1U);
                const auto discard = [this](Impl::RetiredGpuResources* resources) noexcept {
                    if (resources->cmd != VK_NULL_HANDLE) {
                        vkFreeCommandBuffers(device, commandPool, 1, &resources->cmd);
                    }
                    for (VkImageView view : resources->views) vkDestroyImageView(device, view, nullptr);
                    for (const auto& [buffer, allocation] : resources->extraBuffers) {
                        if (buffer != VK_NULL_HANDLE) detail::vma::destroyBuffer(allocator, buffer, allocation);
                    }
                };
                std::unique_ptr<Impl::RetiredGpuResources, decltype(discard)> unsubmitted(&ret, discard);

                if (dstSlot.depthImage == VK_NULL_HANDLE) {
                    VkImageCreateInfo depthInfo{};
                    depthInfo.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
                    depthInfo.imageType = VK_IMAGE_TYPE_2D;
                    depthInfo.format = VK_FORMAT_D32_SFLOAT;
                    depthInfo.extent = {dstSlot.width, dstSlot.height, 1};
                    depthInfo.mipLevels = 1;
                    depthInfo.arrayLayers = 1;
                    depthInfo.samples = VK_SAMPLE_COUNT_1_BIT;
                    depthInfo.tiling = VK_IMAGE_TILING_OPTIMAL;
                    depthInfo.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
                    depthInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
                    depthInfo.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
                    if (detail::vma::createImage(allocator, &depthInfo, &dstSlot.depthImage, &dstSlot.depthAllocation) != VK_SUCCESS) {
                        throw std::runtime_error("GraphicsHub::submit(RenderVector3D): failed to create depth image");
                    }
                }

                VkImageViewCreateInfo colorViewInfo{};
                colorViewInfo.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
                colorViewInfo.image = dstSlot.image;
                colorViewInfo.viewType = VK_IMAGE_VIEW_TYPE_2D;
                colorViewInfo.format = VK_FORMAT_R8G8B8A8_UNORM;
                colorViewInfo.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                VkImageView colorView = VK_NULL_HANDLE;
                if (vkCreateImageView(device, &colorViewInfo, nullptr, &colorView) != VK_SUCCESS) {
                    throw std::runtime_error("GraphicsHub::submit(RenderVector3D): vkCreateImageView(color) failed");
                }

                ret.views.push_back(colorView);
                VkImageViewCreateInfo depthViewInfo{};
                depthViewInfo.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
                depthViewInfo.image = dstSlot.depthImage;
                depthViewInfo.viewType = VK_IMAGE_VIEW_TYPE_2D;
                depthViewInfo.format = VK_FORMAT_D32_SFLOAT;
                depthViewInfo.subresourceRange = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 1, 0, 1};
                VkImageView depthView = VK_NULL_HANDLE;
                if (vkCreateImageView(device, &depthViewInfo, nullptr, &depthView) != VK_SUCCESS) {
                    throw std::runtime_error("GraphicsHub::submit(RenderVector3D): vkCreateImageView(depth) failed");
                }
                ret.views.push_back(depthView);

                const std::uint64_t signalVal = task.assignedTimeline;
                ret.signalValue = signalVal;

                auto uploadBdaBuffer = [&](const void* src, std::size_t bytes) -> VkDeviceAddress {
                    VkBufferCreateInfo bInfo{};
                    bInfo.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
                    bInfo.size = std::max<std::size_t>(16U, bytes);
                    bInfo.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT;
                    bInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
                    auto& [buf, alloc] = ret.extraBuffers.emplace_back(VK_NULL_HANDLE, nullptr);
                    if (detail::vma::createBuffer(allocator, &bInfo, true, &buf, &alloc) != VK_SUCCESS) {
                        throw std::runtime_error("GraphicsHub::submit(RenderVector3D): createBuffer(BDA) failed");
                    }
                    void* mapped = nullptr;
                    if (detail::vma::mapMemory(allocator, alloc, &mapped) != VK_SUCCESS) {
                        throw std::runtime_error("GraphicsHub::submit(RenderVector3D): mapMemory failed");
                    }
                    if (bytes > 0 && src != nullptr) {
                        std::memcpy(mapped, src, bytes);
                    }
                    detail::vma::flushAllocation(allocator, alloc, 0, bytes);
                    detail::vma::unmapMemory(allocator, alloc);
                    VkBufferDeviceAddressInfo addrInfo{VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO, nullptr, buf};
                    return vkGetBufferDeviceAddress(device, &addrInfo);
                };

                const VkDeviceAddress lightsAddr = vpPayload.lights.empty()
                    ? 0ULL
                    : uploadBdaBuffer(vpPayload.lights.data(), vpPayload.lights.size() * sizeof(float));

                struct GpuBatchDraw {
                    Impl::PendingTask::VectorBatch::Kind kind;
                    stucanvas::art::VectorArtNode art;
                    stucanvas::art::CustomShaderArtNode customArt;
                    VkDeviceAddress dataAddr{0};
                    VkDeviceAddress idxAddr{0};
                    VkDeviceAddress pathInput{0};
                    VkDeviceAddress strokeAddr{0};
                    const Impl::PendingTask::VectorBatch* path{nullptr};
                    std::uint32_t count{0};
                };
                std::vector<GpuBatchDraw> draws;
                draws.reserve(vpPayload.batches.size());
                for (const auto& b : vpPayload.batches) {
                    GpuBatchDraw d{};
                    d.kind = b.kind;
                    d.art = b.art;
                    d.customArt = b.customArt;
                    d.count = b.count;
                    if (b.kind == Impl::PendingTask::VectorBatch::Kind::Path) {
                        constexpr auto kind = Impl::PendingTask::VectorBatch::Kind::Lines;
                        if (b.count > 262140U) throw std::length_error("Vector path exceeds compute dispatch limit");
                        d.path = &b;
                        d.pathInput = uploadBdaBuffer(b.data.data(), b.data.size() * sizeof(float));
                        d.count = 16U * b.count;
                        const auto edgeBytes = static_cast<std::size_t>(d.count) * 16U * sizeof(float);
                        d.dataAddr = uploadBdaBuffer(nullptr, edgeBytes);
                        if (b.strokeProgress > 0.0f && b.strokeProgress < 1.0f && b.art.primaryColor[3] > 0.0f && b.art.strokeWidthPx > 0.0f) {
                            d.strokeAddr = uploadBdaBuffer(nullptr, edgeBytes);
                        }
                        d.kind = kind;
                    } else if (b.kind == Impl::PendingTask::VectorBatch::Kind::Points && b.count > 1U && b.data.size() >= b.count * 4U) {
                        struct PtDepth {
                            std::uint32_t idx;
                            float ndcZ;
                        };
                        std::vector<PtDepth> order(b.count);
                        const auto& m = vpPayload.vp;
                        for (std::uint32_t i = 0; i < b.count; ++i) {
                            const float x = b.data[i * 4U + 0U];
                            const float y = b.data[i * 4U + 1U];
                            const float z = b.data[i * 4U + 2U];
                            const float cz = m[2] * x + m[6] * y + m[10] * z + m[14];
                            const float cw = m[3] * x + m[7] * y + m[11] * z + m[15];
                            order[i] = {i, cz / std::max(1e-5f, cw)};
                        }
                        std::sort(order.begin(), order.end(), [](const PtDepth& a, const PtDepth& c) {
                            return a.ndcZ > c.ndcZ;
                        });
                        std::vector<float> sorted(b.count * 4U);
                        for (std::uint32_t i = 0; i < b.count; ++i) {
                            const std::uint32_t src = order[i].idx;
                            std::memcpy(&sorted[i * 4U], &b.data[src * 4U], 4U * sizeof(float));
                        }
                        d.dataAddr = uploadBdaBuffer(sorted.data(), sorted.size() * sizeof(float));
                    } else {
                        d.dataAddr = uploadBdaBuffer(b.data.data(), b.data.size() * sizeof(float));
                    }
                    if (!b.indices.empty()) {
                        d.idxAddr = uploadBdaBuffer(b.indices.data(), b.indices.size() * sizeof(std::uint32_t));
                    }
                    draws.push_back(d);
                }

                VkCommandBufferAllocateInfo cmdAlloc{};
                cmdAlloc.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
                cmdAlloc.commandPool = commandPool;
                cmdAlloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
                cmdAlloc.commandBufferCount = 1;
                VkCommandBuffer cmd = VK_NULL_HANDLE;
                if (vkAllocateCommandBuffers(device, &cmdAlloc, &cmd) != VK_SUCCESS) {
                    throw std::runtime_error("GraphicsHub::submit(RenderVector3D): vkAllocateCommandBuffers failed");
                }
                ret.cmd = cmd;

                VkCommandBufferBeginInfo beginInfo{};
                beginInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
                beginInfo.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
                if (vkBeginCommandBuffer(cmd, &beginInfo) != VK_SUCCESS) {
                    throw std::runtime_error("GraphicsHub::submit(RenderVector3D): vkBeginCommandBuffer failed");
                }

                bool sampledPaths = false;
                for (const auto& d : draws) {
                    if (!d.path) continue;
                    const auto stage = VK_SHADER_STAGE_COMPUTE_BIT;
                    if (!sampledPaths) pfnCmdBindShaders(cmd, 1, &stage, &vectorPathSample);
                    sampledPaths = true;
                    struct SamplePush { VkDeviceAddress src, dst, strokeDst; std::uint32_t count; float progress; };
                    static_assert(sizeof(SamplePush) == 32);
                    const SamplePush pc{d.pathInput, d.dataAddr, d.strokeAddr, d.path->count,
                                        d.strokeAddr ? d.path->strokeProgress : 1.0f};
                    vkCmdPushConstants(cmd, vectorPathSampleLayout, stage, 0, sizeof(pc), &pc);
                    vkCmdDispatch(cmd, d.strokeAddr ? 1U : (d.count + 63U) / 64U, 1, 1);
                }
                if (sampledPaths) {
                    VkMemoryBarrier2 barrier{};
                    barrier.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2;
                    barrier.srcStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
                    barrier.srcAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
                    barrier.dstStageMask = VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT;
                    barrier.dstAccessMask = VK_ACCESS_2_SHADER_STORAGE_READ_BIT;
                    VkDependencyInfo dependency{};
                    dependency.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
                    dependency.memoryBarrierCount = 1;
                    dependency.pMemoryBarriers = &barrier;
                    vkCmdPipelineBarrier2(cmd, &dependency);
                }

                VkImageMemoryBarrier2 preBarriers[2]{};
                preBarriers[0].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                preBarriers[0].srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
                preBarriers[0].srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT | VK_ACCESS_2_MEMORY_READ_BIT;
                preBarriers[0].dstStageMask = VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
                preBarriers[0].dstAccessMask = VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT;
                preBarriers[0].oldLayout = dstSlot.layout;
                preBarriers[0].newLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                preBarriers[0].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                preBarriers[0].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                preBarriers[0].image = dstSlot.image;
                preBarriers[0].subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};

                preBarriers[1].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                preBarriers[1].srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
                preBarriers[1].srcAccessMask = 0;
                preBarriers[1].dstStageMask = VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT;
                preBarriers[1].dstAccessMask = VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT;
                preBarriers[1].oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
                preBarriers[1].newLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
                preBarriers[1].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                preBarriers[1].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                preBarriers[1].image = dstSlot.depthImage;
                preBarriers[1].subresourceRange = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 1, 0, 1};

                VkDependencyInfo preDep{};
                preDep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
                preDep.imageMemoryBarrierCount = 2;
                preDep.pImageMemoryBarriers = preBarriers;
                vkCmdPipelineBarrier2(cmd, &preDep);

                VkRenderingAttachmentInfo colorAtt{};
                colorAtt.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
                colorAtt.imageView = colorView;
                colorAtt.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                colorAtt.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
                colorAtt.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
                colorAtt.clearValue.color.float32[0] = vpPayload.clearColor[0];
                colorAtt.clearValue.color.float32[1] = vpPayload.clearColor[1];
                colorAtt.clearValue.color.float32[2] = vpPayload.clearColor[2];
                colorAtt.clearValue.color.float32[3] = vpPayload.clearColor[3];

                VkRenderingAttachmentInfo depthAtt{};
                depthAtt.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
                depthAtt.imageView = depthView;
                depthAtt.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
                depthAtt.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
                depthAtt.storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
                depthAtt.clearValue.depthStencil.depth = 1.0f;

                VkRenderingInfo renderInfo{};
                renderInfo.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
                renderInfo.renderArea = {{0, 0}, {dstSlot.width, dstSlot.height}};
                renderInfo.layerCount = 1;
                renderInfo.colorAttachmentCount = 1;
                renderInfo.pColorAttachments = &colorAtt;
                renderInfo.pDepthAttachment = &depthAtt;
                vkCmdBeginRendering(cmd, &renderInfo);

                VkViewport viewport{0.0f, 0.0f, static_cast<float>(dstSlot.width), static_cast<float>(dstSlot.height), 0.0f, 1.0f};
                VkRect2D scissor{{0, 0}, {dstSlot.width, dstSlot.height}};
                vkCmdSetViewportWithCount(cmd, 1, &viewport);
                vkCmdSetScissorWithCount(cmd, 1, &scissor);
                vkCmdSetRasterizerDiscardEnable(cmd, VK_FALSE);
                vkCmdSetPrimitiveTopology(cmd, VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST);
                vkCmdSetPrimitiveRestartEnable(cmd, VK_FALSE);
                vkCmdSetCullMode(cmd, VK_CULL_MODE_NONE);
                vkCmdSetFrontFace(cmd, VK_FRONT_FACE_COUNTER_CLOCKWISE);
                vkCmdSetDepthBiasEnable(cmd, VK_FALSE);
                vkCmdSetStencilTestEnable(cmd, VK_FALSE);
                if (pfnCmdSetPolygonModeEXT) pfnCmdSetPolygonModeEXT(cmd, VK_POLYGON_MODE_FILL);
                if (pfnCmdSetRasterizationSamplesEXT) pfnCmdSetRasterizationSamplesEXT(cmd, VK_SAMPLE_COUNT_1_BIT);
                const VkSampleMask sampleMask = 0x1U;
                if (pfnCmdSetSampleMaskEXT) pfnCmdSetSampleMaskEXT(cmd, VK_SAMPLE_COUNT_1_BIT, &sampleMask);
                if (pfnCmdSetAlphaToCoverageEnableEXT) pfnCmdSetAlphaToCoverageEnableEXT(cmd, VK_FALSE);
                if (pfnCmdSetVertexInputEXT) pfnCmdSetVertexInputEXT(cmd, 0, nullptr, 0, nullptr);

                const VkBool32 blendOn = VK_TRUE;
                if (pfnCmdSetColorBlendEnableEXT) pfnCmdSetColorBlendEnableEXT(cmd, 0, 1, &blendOn);
                VkColorBlendEquationEXT blendEq{};
                blendEq.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
                blendEq.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
                blendEq.colorBlendOp = VK_BLEND_OP_ADD;
                blendEq.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
                blendEq.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
                blendEq.alphaBlendOp = VK_BLEND_OP_ADD;
                if (pfnCmdSetColorBlendEquationEXT) pfnCmdSetColorBlendEquationEXT(cmd, 0, 1, &blendEq);
                const VkColorComponentFlags rgbaMask =
                    VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
                if (pfnCmdSetColorWriteMaskEXT) pfnCmdSetColorWriteMaskEXT(cmd, 0, 1, &rgbaMask);

                const VkShaderStageFlagBits allStages[5]{
                    VK_SHADER_STAGE_VERTEX_BIT,
                    VK_SHADER_STAGE_TESSELLATION_CONTROL_BIT,
                    VK_SHADER_STAGE_TESSELLATION_EVALUATION_BIT,
                    VK_SHADER_STAGE_GEOMETRY_BIT,
                    VK_SHADER_STAGE_FRAGMENT_BIT,
                };

                for (const auto& d : draws) {
                    if (d.path && d.path->hasPathFill) {
                        const auto& p = *d.path;
                        struct FillPush {
                            std::array<float, 16> vp;
                            std::array<float, 4> color, origin, u, v, bounds;
                            VkDeviceAddress edges;
                            std::uint32_t count, fillRule;
                        };
                        static_assert(sizeof(FillPush) == 160);
                        const FillPush pc{vpPayload.vp, p.pathFill, p.pathOrigin, p.pathU, p.pathV, p.pathBounds,
                                          d.dataAddr, d.count, p.pathFillRule};
                        const VkShaderEXT shaders[5]{vectorPathFillVert, VK_NULL_HANDLE, VK_NULL_HANDLE,
                                                      VK_NULL_HANDLE, vectorPathFillFrag};
                        pfnCmdBindShaders(cmd, 5, allStages, shaders);
                        vkCmdSetDepthTestEnable(cmd, VK_TRUE);
                        vkCmdSetDepthWriteEnable(cmd, VK_FALSE);
                        vkCmdSetDepthCompareOp(cmd, VK_COMPARE_OP_LESS_OR_EQUAL);
                        vkCmdPushConstants(cmd, vectorPipeLayout, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                           0, sizeof(pc), &pc);
                        vkCmdDraw(cmd, 6, 1, 0, 0);
                    }
                    if (d.path && (d.path->strokeProgress <= 0 || d.art.primaryColor[3] == 0 || d.art.strokeWidthPx <= 0)) continue;
                    const bool isSdf = (d.kind == Impl::PendingTask::VectorBatch::Kind::Points ||
                                        d.kind == Impl::PendingTask::VectorBatch::Kind::Lines);
                    const bool isCustom = (d.kind == Impl::PendingTask::VectorBatch::Kind::CustomMesh);
                    const bool depthTestOn = isCustom ? d.customArt.depthTest : d.art.depthTest;
                    const bool depthWriteOn = isCustom ? d.customArt.depthWrite : (!isSdf && d.art.depthWrite);
                    vkCmdSetDepthTestEnable(cmd, depthTestOn ? VK_TRUE : VK_FALSE);
                    vkCmdSetDepthWriteEnable(cmd, depthWriteOn ? VK_TRUE : VK_FALSE);
                    vkCmdSetDepthCompareOp(cmd, VK_COMPARE_OP_LESS_OR_EQUAL);

                    if (d.kind == Impl::PendingTask::VectorBatch::Kind::Points ||
                        d.kind == Impl::PendingTask::VectorBatch::Kind::Lines) {
                        const bool isPts = (d.kind == Impl::PendingTask::VectorBatch::Kind::Points);
                        const VkShaderEXT shaders[5]{
                            isPts ? vectorPointVert : vectorLineVert,
                            VK_NULL_HANDLE, VK_NULL_HANDLE, VK_NULL_HANDLE,
                            isPts ? vectorPointFrag : vectorLineFrag,
                        };
                        pfnCmdBindShaders(cmd, 5, allStages, shaders);

                        struct alignas(16) SdfPc {
                            std::array<float, 16> vp;
                            std::array<float, 4> primary;
                            std::array<float, 4> secondary;
                            std::array<float, 4> accent;
                            float vw;
                            float vh;
                            float radiusOrHalfW;
                            float aaFeather;
                            float glow;
                            std::uint32_t colorMode;
                            std::uint32_t styleMode;
                            float outlineWidthPx;
                            float dashPeriodPx;
                            float dashDuty;
                            float dashPhase;
                            float ringThickness;
                            float pulsePhase;
                            float pulseWidth;
                            float pulseIntensity;
                            float pad0;
                            VkDeviceAddress ptr;
                            VkDeviceAddress lights;
                            std::array<float, 3> ambientColorLinearRgb;
                            std::uint32_t lightCount;
                            std::uint32_t shadingMode;
                            float emissiveIntensity;
                            float ambientStrength;
                            float diffuseStrength;
                        } pc{};
                        static_assert(sizeof(SdfPc) == 224);
                        pc.vp = vpPayload.vp;
                        pc.primary = d.art.primaryColor;
                        pc.secondary = d.art.secondaryColor;
                        pc.accent = d.art.accentColor;
                        pc.vw = static_cast<float>(dstSlot.width);
                        pc.vh = static_cast<float>(dstSlot.height);
                        pc.radiusOrHalfW = isPts ? std::max(0.5f, d.art.strokeWidthPx)
                            : (d.path ? d.art.strokeWidthPx * 0.5f : std::max(0.5f, d.art.strokeWidthPx * 0.5f));
                        pc.pad0 = d.path ? 1.0f + static_cast<float>(d.path->strokeCap) : 0.0f;
                        pc.aaFeather = std::max(0.5f, d.art.aaFeatherPx);
                        pc.glow = d.art.glowIntensity;
                        pc.colorMode = static_cast<std::uint32_t>(d.art.colorMode);
                        pc.styleMode = isPts
                            ? (static_cast<std::uint32_t>(d.art.pointShape) | (d.art.enableLighting ? 0x100U : 0U))
                            : static_cast<std::uint32_t>(d.art.linePattern);
                        pc.outlineWidthPx = std::max(0.0f, d.art.outlineWidthPx);
                        pc.dashPeriodPx = d.art.dashPeriodPx;
                        pc.dashDuty = d.art.dashDuty;
                        pc.dashPhase = d.art.dashPhase;
                        pc.ringThickness = d.art.ringThicknessRatio;
                        pc.pulsePhase = d.art.pulsePhase;
                        pc.pulseWidth = d.art.pulseWidth;
                        pc.pulseIntensity = d.art.pulseIntensity;
                        pc.ptr = d.strokeAddr ? d.strokeAddr : d.dataAddr;
                        pc.lights = lightsAddr;
                        pc.ambientColorLinearRgb = vpPayload.ambientColorLinearRgb;
                        pc.lightCount = vpPayload.lightCount;
                        pc.shadingMode = d.art.enableLighting ? static_cast<std::uint32_t>(d.art.shadingMode) : 2U;
                        pc.emissiveIntensity = d.art.emissiveIntensity;
                        pc.ambientStrength = d.art.ambientStrength;
                        pc.diffuseStrength = d.art.diffuseStrength;
                        vkCmdPushConstants(cmd, vectorPipeLayout,
                                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                           0, sizeof(pc), &pc);
                        vkCmdDraw(cmd, isPts ? 3U : 6U, d.count, 0, 0);
                    } else if (d.kind == Impl::PendingTask::VectorBatch::Kind::Mesh) {
                        const VkShaderEXT shaders[5]{
                            vectorMeshVert,
                            VK_NULL_HANDLE, VK_NULL_HANDLE, VK_NULL_HANDLE,
                            vectorMeshFrag,
                        };
                        pfnCmdBindShaders(cmd, 5, allStages, shaders);

                        struct alignas(16) MeshPc {
                            std::array<float, 16> vp;
                            std::array<float, 4> primary;
                            std::array<float, 4> secondary;
                            std::array<float, 4> accent;
                            std::array<float, 3> camPos;
                            float ambient;
                            std::array<float, 3> ambientColorLinearRgb;
                            float diffuse;
                            float specular;
                            float shininess;
                            std::uint32_t colorMode;
                            std::uint32_t shadingMode;
                            std::uint32_t flags;
                            float fresnelStrength;
                            float fresnelPower;
                            float gridScale;
                            float emissiveIntensity;
                            float backlightWrap;
                            float contourSpacing;
                            float contourWidthPx;
                            std::uint32_t lightCount;
                            std::uint32_t pad0;
                            VkDeviceAddress vertices;
                            VkDeviceAddress indices;
                            VkDeviceAddress lights;
                        } pc{};
                        static_assert(sizeof(MeshPc) == 224);
                        pc.vp = vpPayload.vp;
                        pc.primary = d.art.primaryColor;
                        pc.secondary = d.art.secondaryColor;
                        pc.accent = d.art.accentColor;
                        pc.camPos = vpPayload.camPos;
                        pc.ambient = d.art.ambientStrength;
                        pc.ambientColorLinearRgb = vpPayload.ambientColorLinearRgb;
                        pc.diffuse = d.art.diffuseStrength;
                        pc.specular = d.art.specularStrength;
                        pc.shininess = d.art.shininess;
                        pc.colorMode = static_cast<std::uint32_t>(d.art.colorMode);
                        pc.shadingMode = d.art.enableLighting ? static_cast<std::uint32_t>(d.art.shadingMode) : 2U;
                        pc.flags = (d.art.wireframeOverlay ? 1U : 0U)
                                 | (d.art.contourLines ? 2U : 0U)
                                 | (d.art.flatShading ? 4U : 0U);
                        pc.fresnelStrength = d.art.fresnelStrength;
                        pc.fresnelPower = d.art.fresnelPower;
                        pc.gridScale = d.art.gridScale;
                        pc.emissiveIntensity = d.art.emissiveIntensity;
                        pc.backlightWrap = d.art.backlightWrap;
                        pc.contourSpacing = d.art.contourSpacingMeters;
                        pc.contourWidthPx = d.art.contourLineWidthPx;
                        pc.lightCount = vpPayload.lightCount;
                        pc.vertices = d.dataAddr;
                        pc.indices = d.idxAddr;
                        pc.lights = lightsAddr;
                        vkCmdPushConstants(cmd, vectorPipeLayout,
                                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                           0, sizeof(pc), &pc);
                        vkCmdDraw(cmd, d.count, 1, 0, 0);
                    } else {
                        const auto pair = getOrCompileCustomSlangShader(d.customArt);
                        const VkShaderEXT shaders[5]{
                            pair.vert,
                            VK_NULL_HANDLE, VK_NULL_HANDLE, VK_NULL_HANDLE,
                            pair.frag,
                        };
                        pfnCmdBindShaders(cmd, 5, allStages, shaders);

                        struct alignas(16) CustomMeshPc {
                            std::array<float, 16> vp;
                            std::array<float, 4> primary;
                            std::array<float, 4> secondary;
                            std::array<float, 4> params0;
                            std::array<float, 4> params1;
                            std::array<float, 3> camPos;
                            float timeSec;
                            std::array<float, 3> ambientColorLinearRgb;
                            std::uint32_t lightCount;
                            VkDeviceAddress vertices;
                            VkDeviceAddress indices;
                            VkDeviceAddress lights;
                            std::uint32_t pad0;
                            std::uint32_t pad1;
                        } pc{};
                        static_assert(sizeof(CustomMeshPc) == 192);
                        pc.vp = vpPayload.vp;
                        pc.primary = d.customArt.primaryColor;
                        pc.secondary = d.customArt.secondaryColor;
                        pc.params0 = {d.customArt.params[0], d.customArt.params[1], d.customArt.params[2], d.customArt.params[3]};
                        pc.params1 = {d.customArt.params[4], d.customArt.params[5], d.customArt.params[6], d.customArt.params[7]};
                        pc.camPos = vpPayload.camPos;
                        pc.timeSec = d.customArt.timeSec;
                        pc.ambientColorLinearRgb = vpPayload.ambientColorLinearRgb;
                        pc.lightCount = vpPayload.lightCount;
                        pc.vertices = d.dataAddr;
                        pc.indices = d.idxAddr;
                        pc.lights = lightsAddr;
                        vkCmdPushConstants(cmd, vectorPipeLayout,
                                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                           0, sizeof(pc), &pc);
                        vkCmdDraw(cmd, d.count, 1, 0, 0);
                    }
                }

                vkCmdEndRendering(cmd);

                VkImageMemoryBarrier2 post{};
                post.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
                post.srcStageMask = VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
                post.srcAccessMask = VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT;
                post.dstStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
                post.dstAccessMask = VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_TRANSFER_READ_BIT;
                post.oldLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                post.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                post.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                post.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                post.image = dstSlot.image;
                post.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                VkDependencyInfo postDep{};
                postDep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
                postDep.imageMemoryBarrierCount = 1;
                postDep.pImageMemoryBarriers = &post;
                vkCmdPipelineBarrier2(cmd, &postDep);
                if (vkEndCommandBuffer(cmd) != VK_SUCCESS) {
                    throw std::runtime_error("GraphicsHub::submit(RenderVector3D): vkEndCommandBuffer failed");
                }

                VkCommandBufferSubmitInfo cmdInfo{VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO, nullptr, cmd, 0};
                VkSemaphoreSubmitInfo sigInfo{
                    VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO, nullptr,
                    timelineSemaphore, signalVal, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0};
                VkSubmitInfo2 submitInfo{};
                submitInfo.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
                submitInfo.commandBufferInfoCount = 1;
                submitInfo.pCommandBufferInfos = &cmdInfo;
                submitInfo.signalSemaphoreInfoCount = 1;
                submitInfo.pSignalSemaphoreInfos = &sigInfo;
                if (vkQueueSubmit2(graphicsQueue, 1, &submitInfo, VK_NULL_HANDLE) != VK_SUCCESS) {
                    throw std::runtime_error("GraphicsHub::submit(RenderVector3D): vkQueueSubmit2 failed");
                }

                dstSlot.layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                dstSlot.lastSignalVal = signalVal;
                lastSubmittedSignal = std::max(lastSubmittedSignal, signalVal);
                static_cast<void>(unsubmitted.release());
                retireQueue.push_back(std::move(ret));
                task.target = {};
                break;
            }
            case Impl::PendingTask::Kind::RetireImage: {
                break;
            }
        }
        if (task.target || task.background || !task.blendLayers.empty()) {
            Impl::RetiredGpuResources pin{};
            pin.signalValue = lastSubmittedSignal;
            if (task.target) {
                pin.pinnedHandles.push_back(std::move(task.target));
            }
            if (task.background) {
                pin.pinnedHandles.push_back(std::move(task.background));
            }
            for (auto& bl : task.blendLayers) {
                if (bl.image) {
                    pin.pinnedHandles.push_back(std::move(bl.image));
                }
            }
            if (!pin.pinnedHandles.empty()) {
                retireQueue.push_back(std::move(pin));
            }
        }
    }

    reclaimCompleted(false);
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

} // namespace stucanvas::graphics
