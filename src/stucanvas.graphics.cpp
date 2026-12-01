module;

#include "stucanvas.vma_impl.h"
#include "stucanvas.stb_impl.h"
#include "stucanvas.filament_impl.h"
#include "stucanvas.ffmpeg_impl.h"
#include "cycles_ipc_protocol.h"
#include "luisa_bridge.h"
#include "image_blend_spv.h"
#include "rgba_to_nv12_spv.h"
#include "scanvas_sdf_points_vert_spv.h"
#include "scanvas_sdf_points_frag_spv.h"
#include "scanvas_sdf_lines_vert_spv.h"
#include "scanvas_sdf_lines_frag_spv.h"
#include "scanvas_mesh_vert_spv.h"
#include "scanvas_mesh_frag_spv.h"

#include <dlfcn.h>
#include <fcntl.h>
#include <mutex>
#include <pwd.h>
#include <variant>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <SDL3/SDL.h>
#include <SDL3/SDL_vulkan.h>

#include <imgui.h>
#include <imgui_impl_sdl3.h>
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
        const VkResult res = vma_bridge::allocateMemoryForImage(allocator_, image, dedicated, lazy, &allocation);
        if (res == VK_SUCCESS) {
            *memory = reinterpret_cast<skgpu::VulkanBackendMemory>(allocation);
        }
        return res;
    }

    VkResult allocateBufferMemory(VkBuffer buffer,
                                  BufferUsage usage,
                                  uint32_t allocationPropertyFlags,
                                  skgpu::VulkanBackendMemory* memory) override {
        vma_bridge::BufferAllocKind kind = vma_bridge::BufferAllocKind::GpuOnly;
        switch (usage) {
            case BufferUsage::kGpuOnly:
                kind = vma_bridge::BufferAllocKind::GpuOnly;
                break;
            case BufferUsage::kCpuWritesGpuReads:
                kind = vma_bridge::BufferAllocKind::CpuWritesGpuReads;
                break;
            case BufferUsage::kTransfersFromCpuToGpu:
                kind = vma_bridge::BufferAllocKind::TransfersFromCpuToGpu;
                break;
            case BufferUsage::kTransfersFromGpuToCpu:
                kind = vma_bridge::BufferAllocKind::TransfersFromGpuToCpu;
                break;
        }
        const bool dedicated = (allocationPropertyFlags & kDedicatedAllocation_AllocationPropertyFlag) != 0;
        const bool mapped = (allocationPropertyFlags & kPersistentlyMapped_AllocationPropertyFlag) != 0;
        void* allocation = nullptr;
        const VkResult res = vma_bridge::allocateMemoryForBuffer(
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
        vma_bridge::getAllocationInfo(allocator_, allocation, &devMem, &offset, &size, &memFlags);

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
        return vma_bridge::mapMemory(allocator_, reinterpret_cast<void*>(memory), data);
    }

    void unmapMemory(const skgpu::VulkanBackendMemory& memory) override {
        vma_bridge::unmapMemory(allocator_, reinterpret_cast<void*>(memory));
    }

    VkResult flushMemory(const skgpu::VulkanBackendMemory& memory,
                         VkDeviceSize offset,
                         VkDeviceSize size) override {
        return vma_bridge::flushAllocation(allocator_, reinterpret_cast<void*>(memory), offset, size);
    }

    VkResult invalidateMemory(const skgpu::VulkanBackendMemory& memory,
                              VkDeviceSize offset,
                              VkDeviceSize size) override {
        return vma_bridge::invalidateAllocation(allocator_, reinterpret_cast<void*>(memory), offset, size);
    }

    void freeMemory(const skgpu::VulkanBackendMemory& memory) override {
        vma_bridge::freeMemory(allocator_, reinterpret_cast<void*>(memory));
    }

    std::pair<uint64_t, uint64_t> totalAllocatedAndUsedMemory() const override {
        std::uint64_t blockBytes = 0;
        std::uint64_t allocBytes = 0;
        std::uint64_t allocCount = 0;
        vma_bridge::calculateStatistics(allocator_, &blockBytes, &allocBytes, &allocCount);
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

SkPath buildSkPath(const std::vector<stucanvas::svgx::SvgXPathSegment>& segments,
                   stucanvas::svgx::SvgXFillRule rule) {
    SkPathBuilder builder(rule == stucanvas::svgx::SvgXFillRule::EvenOdd
                              ? SkPathFillType::kEvenOdd
                              : SkPathFillType::kWinding);
    for (const auto& seg : segments) {
        switch (seg.verb) {
            case stucanvas::svgx::SvgXPathVerb::MoveTo:
                builder.moveTo(static_cast<SkScalar>(seg.x0), static_cast<SkScalar>(seg.y0));
                break;
            case stucanvas::svgx::SvgXPathVerb::LineTo:
                builder.lineTo(static_cast<SkScalar>(seg.x0), static_cast<SkScalar>(seg.y0));
                break;
            case stucanvas::svgx::SvgXPathVerb::QuadTo:
                builder.quadTo(static_cast<SkScalar>(seg.x0),
                               static_cast<SkScalar>(seg.y0),
                               static_cast<SkScalar>(seg.x1),
                               static_cast<SkScalar>(seg.y1));
                break;
            case stucanvas::svgx::SvgXPathVerb::CubicTo:
                builder.cubicTo(static_cast<SkScalar>(seg.x0),
                                static_cast<SkScalar>(seg.y0),
                                static_cast<SkScalar>(seg.x1),
                                static_cast<SkScalar>(seg.y1),
                                static_cast<SkScalar>(seg.x2),
                                static_cast<SkScalar>(seg.y2));
                break;
            case stucanvas::svgx::SvgXPathVerb::ConicTo:
                builder.conicTo(static_cast<SkScalar>(seg.x0),
                                static_cast<SkScalar>(seg.y0),
                                static_cast<SkScalar>(seg.x1),
                                static_cast<SkScalar>(seg.y1),
                                static_cast<SkScalar>(seg.weight));
                break;
            case stucanvas::svgx::SvgXPathVerb::Close:
                builder.close();
                break;
        }
    }
    return builder.detach();
}

void collectClipPaths(const stucanvas::svgx::SvgXGroup& group, SkPathBuilder& combined) {
    for (const auto& child : group.children) {
        if (const auto* pNode = child.tryPath()) {
            SkPath p = buildSkPath(pNode->segments, pNode->fill.rule);
            const SkMatrix m = toSkMatrix(group.transform);
            p = p.makeTransform(m);
            combined.addPath(p);
        } else if (const auto* gNode = child.tryGroup()) {
            collectClipPaths(*gNode, combined);
        } else if (const auto* tNode = child.tryText()) {
            collectClipPaths(tNode->flattened, combined);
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
                                    const SkGradient::Interpolation& interp) {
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
    const SkMatrix localMatrix = toSkMatrix(paint.transform);

    if (paint.kind == stucanvas::svgx::SvgXPaintKind::LinearGradient) {
        const SkPoint pts[2] = {
            SkPoint::Make(static_cast<SkScalar>(paint.x1), static_cast<SkScalar>(paint.y1)),
            SkPoint::Make(static_cast<SkScalar>(paint.x2), static_cast<SkScalar>(paint.y2)),
        };
        return SkShaders::LinearGradient(pts, grad, &localMatrix);
    }
    if (paint.kind == stucanvas::svgx::SvgXPaintKind::RadialGradient) {
        const SkPoint center = SkPoint::Make(static_cast<SkScalar>(paint.cx), static_cast<SkScalar>(paint.cy));
        const SkPoint focal = SkPoint::Make(static_cast<SkScalar>(paint.fx), static_cast<SkScalar>(paint.fy));
        const float r = std::max(0.0001f, static_cast<float>(paint.r));
        const float fr = static_cast<float>(paint.fr);
        if (paint.fx == paint.cx && paint.fy == paint.cy && fr <= 0.0f) {
            return SkShaders::RadialGradient(center, r, grad, &localMatrix);
        }
        return SkShaders::TwoPointConicalGradient(focal, fr, center, r, grad, &localMatrix);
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

void applyPaintSource(const stucanvas::svgx::SvgXPaint& src,
                      double extraOpacity,
                      const stucanvas::svgx::SvgXSkiaAttrs& skiaAttrs,
                      SkPaint& paint) {
    const double combinedOpacity = std::clamp(src.opacity * extraOpacity, 0.0, 1.0);
    switch (src.kind) {
        case stucanvas::svgx::SvgXPaintKind::Color:
            paint.setColor4f(toSkColor4f(src.color, combinedOpacity));
            break;
        case stucanvas::svgx::SvgXPaintKind::LinearGradient:
        case stucanvas::svgx::SvgXPaintKind::RadialGradient: {
            if (auto shader = buildGradientShader(src, combinedOpacity, toSkGradientInterpolation(skiaAttrs))) {
                paint.setShader(shader);
            } else {
                paint.setColor4f(SkColor4f{0.0f, 0.0f, 0.0f, 0.0f});
            }
            break;
        }
        case stucanvas::svgx::SvgXPaintKind::Pattern:
        case stucanvas::svgx::SvgXPaintKind::None:
            paint.setColor4f(SkColor4f{0.0f, 0.0f, 0.0f, 0.0f});
            break;
    }
}

void renderNode(SkCanvas* canvas, const stucanvas::svgx::SvgXNode& node);

void renderGroup(SkCanvas* canvas,
                 const stucanvas::svgx::SvgXGroup& group,
                 const stucanvas::svgx::SvgXSkiaAttrs& skiaAttrs) {
    canvas->save();
    canvas->concat(toSkMatrix(group.transform));

    if (group.clipPath.present && !group.clipPath.root.empty()) {
        SkPathBuilder clipBuilder;
        for (const auto& clipGroup : group.clipPath.root) {
            collectClipPaths(clipGroup, clipBuilder);
        }
        SkPath clipPath = clipBuilder.detach();
        clipPath = clipPath.makeTransform(toSkMatrix(group.clipPath.transform));
        canvas->clipPath(clipPath, SkClipOp::kIntersect, true);
    }

    if (skiaAttrs.clipRRect.enabled) {
        const SkRect r = SkRect::MakeLTRB(static_cast<SkScalar>(skiaAttrs.clipRRect.rect.minX),
                                          static_cast<SkScalar>(skiaAttrs.clipRRect.rect.minY),
                                          static_cast<SkScalar>(skiaAttrs.clipRRect.rect.maxX),
                                          static_cast<SkScalar>(skiaAttrs.clipRRect.rect.maxY));
        canvas->clipRRect(SkRRect::MakeRectXY(r,
                                              static_cast<SkScalar>(skiaAttrs.clipRRect.rx),
                                              static_cast<SkScalar>(skiaAttrs.clipRRect.ry)),
                          SkClipOp::kIntersect,
                          skiaAttrs.clipRRect.antiAlias);
    }

    const bool hasBackdropBlur = skiaAttrs.backdropBlurSigmaX > 0.0 || skiaAttrs.backdropBlurSigmaY > 0.0;
    const bool needsLayer = group.shouldIsolate ||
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
            renderNode(canvas, child);
        }
    } else {
        std::vector<std::size_t> order(group.children.size());
        std::iota(order.begin(), order.end(), 0);
        std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
            return group.children[a].skia.zIndex < group.children[b].skia.zIndex;
        });
        for (std::size_t idx : order) {
            renderNode(canvas, group.children[idx]);
        }
    }

    if (layerCount > 0) {
        canvas->restore();
    }
    canvas->restore();
}

void renderPath(SkCanvas* canvas,
                const stucanvas::svgx::SvgXPath& pathData,
                const stucanvas::svgx::SvgXSkiaAttrs& skiaAttrs) {
    if (!pathData.visible || pathData.segments.empty()) {
        return;
    }

    const SkPath skPath = buildSkPath(pathData.segments, pathData.fill.rule);

    auto drawFill = [&]() {
        if (!pathData.fill.present || pathData.fill.paint.kind == stucanvas::svgx::SvgXPaintKind::None) {
            return;
        }
        SkPaint paint;
        paint.setStyle(SkPaint::kFill_Style);
        applyPaintSource(pathData.fill.paint, pathData.fill.opacity, skiaAttrs, paint);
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
        paint.setStrokeWidth(static_cast<SkScalar>(pathData.stroke.width));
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
                intervals.push_back(static_cast<SkScalar>(v));
            }
            if ((intervals.size() & 1U) != 0U) {
                const auto firstSize = intervals.size();
                for (std::size_t i = 0; i < firstSize; ++i) {
                    intervals.push_back(intervals[i]);
                }
            }
            paint.setPathEffect(SkDashPathEffect::Make(
                SkSpan<const SkScalar>(intervals.data(), intervals.size()),
                static_cast<SkScalar>(pathData.stroke.dashOffset)));
        }
        applyPaintSource(pathData.stroke.paint, pathData.stroke.opacity, skiaAttrs, paint);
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
        renderNode(canvas, imgData.subSvg.front().root);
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

void renderNode(SkCanvas* canvas, const stucanvas::svgx::SvgXNode& node) {
    std::visit(
        [&](const auto& payload) {
            using T = std::decay_t<decltype(payload)>;
            if constexpr (std::is_same_v<T, stucanvas::svgx::SvgXGroup>) {
                renderGroup(canvas, payload, node.skia);
            } else if constexpr (std::is_same_v<T, stucanvas::svgx::SvgXPath>) {
                renderPath(canvas, payload, node.skia);
            } else if constexpr (std::is_same_v<T, stucanvas::svgx::SvgXImage>) {
                renderImage(canvas, payload, node.skia);
            } else if constexpr (std::is_same_v<T, stucanvas::svgx::SvgXText>) {
                renderGroup(canvas, payload.flattened, node.skia);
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
            RenderScene3D,
            RenderCycles3D,
            RenderLuisa3D,
            BlendImages,
            EncodeVideoFrame,
            PresentWindow,
            DrawImGui,
            RetireImage,
            RenderVector3D
        };
        struct LuisaTextureStorage {
            std::uint32_t width{0};
            std::uint32_t height{0};
            std::uint8_t format{0};
            std::uint8_t srgb{1};
            std::uint8_t wrapU{0};
            std::uint8_t wrapV{0};
            std::uint8_t filter{1};
            std::uint64_t contentHash{0};
            std::vector<std::uint8_t> bytes;
        };
        struct LuisaMeshStorage {
            std::vector<float> positions;
            std::vector<float> normals;
            std::vector<float> uvs;
            std::vector<std::uint32_t> indices;
        };
        struct LuisaVolumeStorage {
            StucanvasLuisaVolumeDesc desc{};
            std::vector<float> voxelsRgba;
        };
        struct LuisaScenePayload {
            std::uint32_t width{0};
            std::uint32_t height{0};
            std::uint32_t samples{32};
            std::uint32_t maxBounces{6};
            bool denoise{true};
            std::array<float, 3> cameraEye{0.0f, 0.0f, 3.0f};
            std::array<float, 3> cameraTarget{0.0f, 0.0f, 0.0f};
            std::array<float, 3> cameraUp{0.0f, 1.0f, 0.0f};
            float fovDeg{45.0f};
            std::array<float, 4> clearColor{0.03f, 0.05f, 0.10f, 1.0f};
            std::vector<LuisaTextureStorage> textures;
            std::vector<LuisaMeshStorage> meshes;
            std::vector<StucanvasLuisaMaterialDesc> materials;
            std::vector<StucanvasLuisaInstanceDesc> instances;
            std::vector<LuisaVolumeStorage> volumes;
        };
        struct VectorBatch {
            enum class Kind : std::uint8_t { Points = 0, Lines = 1, Mesh = 2, CustomMesh = 3 };
            Kind kind{Kind::Points};
            stucanvas::art::VectorArtNode art{};
            stucanvas::art::CustomShaderArtNode customArt{};
            std::vector<float> data{};
            std::vector<std::uint32_t> indices{};
            std::uint32_t count{0}; // point count, segment count, or index count
        };
        struct VectorScenePayload {
            std::array<float, 16> vp{};
            std::array<float, 3> camPos{};
            std::array<float, 3> lightDir{};
            std::array<float, 3> ambientColor{0.25f, 0.30f, 0.42f};
            std::array<float, 4> clearColor{};
            std::vector<float> lights{}; // 12 floats per VectorLightGpu
            std::uint32_t lightCount{0};
            std::vector<VectorBatch> batches{};
        };
        Kind kind{Kind::RenderSvgX};
        GpuImageHandle target{};
        GpuImageHandle background{};
        stucanvas::svgx::SvgXDocument svgDoc{};
        Mat4d svgPerspective{Mat4d::identity()};
        bool hasSvgPerspective{false};
        Scene3DConfig scene3d{};
        std::vector<filament_bridge::FilamentTextureInput> artTextures{};
        std::vector<filament_bridge::FilamentLightInput> artLights{};
        filament_bridge::FilamentEnvironmentInput artEnvironment{};
        std::vector<filament_bridge::FilamentMaterialInput> artMeshMaterials{};
        bool hasArtData{false};
        std::vector<BlendLayer> blendLayers{};
        VideoEncoderHandle videoEncoder{};
        std::int64_t videoPts{0};
        PresentWindowHandle presentWindow{};
        std::function<void()> imGuiCallback{};
        std::uint64_t assignedTimeline{0};
        cycles_ipc::RenderRequestHeader cyclesHeader{};
        std::shared_ptr<int> cyclesSceneFd{};
        std::string cyclesWorkerPath{};
        VectorScenePayload vectorPayload{};
        LuisaScenePayload luisaPayload{};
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
        VkDescriptorSet descSet{VK_NULL_HANDLE};
        std::vector<VkImageView> views{};
        VkFramebuffer fb{VK_NULL_HANDLE};
        VkBuffer layerBuf{VK_NULL_HANDLE};
        void* layerAlloc{nullptr};
        GpuImageHandle retiredImage{};
        std::vector<GpuImageHandle> pinnedHandles{};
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
    std::unique_ptr<filament_bridge::FilamentContext> filamentCtx;
    std::unique_ptr<ffmpeg_bridge::FfmpegVulkanEncoderContext> ffmpegCtx;
    bool imguiInitialized{false};
    SDL_Window* imguiWindow{nullptr};
    VkRenderPass imguiRenderPass{VK_NULL_HANDLE};

    bool validationActive{false};
    bool messengerActive{false};
    bool shaderObjectEnabled{false};
    bool sdlInitialized{false};
    bool windowPresentationEnabled{false};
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

    VkDescriptorSetLayout nv12DescLayout{VK_NULL_HANDLE};
    VkPipelineLayout nv12PipeLayout{VK_NULL_HANDLE};
    VkDescriptorPool nv12DescPool{VK_NULL_HANDLE};
    VkShaderEXT nv12Shader{VK_NULL_HANDLE};

    PFN_vkCmdSetPolygonModeEXT pfnCmdSetPolygonModeEXT{nullptr};
    PFN_vkCmdSetRasterizationSamplesEXT pfnCmdSetRasterizationSamplesEXT{nullptr};
    PFN_vkCmdSetSampleMaskEXT pfnCmdSetSampleMaskEXT{nullptr};
    PFN_vkCmdSetAlphaToCoverageEnableEXT pfnCmdSetAlphaToCoverageEnableEXT{nullptr};
    PFN_vkCmdSetColorBlendEnableEXT pfnCmdSetColorBlendEnableEXT{nullptr};
    PFN_vkCmdSetColorBlendEquationEXT pfnCmdSetColorBlendEquationEXT{nullptr};
    PFN_vkCmdSetColorWriteMaskEXT pfnCmdSetColorWriteMaskEXT{nullptr};
    PFN_vkCmdSetVertexInputEXT pfnCmdSetVertexInputEXT{nullptr};

    VkPipelineLayout scanvasPipeLayout{VK_NULL_HANDLE};
    VkShaderEXT scanvasPointVert{VK_NULL_HANDLE};
    VkShaderEXT scanvasPointFrag{VK_NULL_HANDLE};
    VkShaderEXT scanvasLineVert{VK_NULL_HANDLE};
    VkShaderEXT scanvasLineFrag{VK_NULL_HANDLE};
    VkShaderEXT scanvasMeshVert{VK_NULL_HANDLE};
    VkShaderEXT scanvasMeshFrag{VK_NULL_HANDLE};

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
                    binInfo.setLayoutCount = 1;
                    binInfo.pSetLayouts = &descLayout;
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
        spvInfo.setLayoutCount = 1;
        spvInfo.pSetLayouts = &descLayout;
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
            throw std::runtime_error("GraphicsHub: SCanvas VK_EXT_shader_object not active for CustomShaderArtNode");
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
    float3   ambientColor;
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
            if (!std::filesystem::exists(slangcPath)) {
                slangcPath = "/home/friendships666/StuCanvas-Reborn/third_party/slang/bin/slangc";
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

    std::uint32_t gpuVendorId{0};
    std::uint32_t gpuDeviceId{0};
    std::uint32_t gpuDriverVersion{0};
    std::uint32_t gpuShaderBinaryVersion{0};
    std::array<std::uint8_t, VK_UUID_SIZE> gpuPipelineCacheUuid{};
    std::array<std::uint8_t, VK_UUID_SIZE> gpuShaderBinaryUuid{};
    bool enableShaderCache{true};

    // Cross-process zero-copy Cycles worker state
    pid_t cyclesWorkerPid{-1};
    int cyclesSockFd{-1};
    int cyclesOutFd{-1};
    void* cyclesOutMap{nullptr};
    std::size_t cyclesOutCap{0};
    std::unordered_set<std::uint64_t> cyclesSentTextureHashes;
    std::unordered_set<std::uint64_t> cyclesSentMeshHashes;

    void shutdownCyclesWorker() noexcept {
        cyclesSentTextureHashes.clear();
        cyclesSentMeshHashes.clear();
        if (cyclesOutMap != nullptr && cyclesOutMap != MAP_FAILED) {
            ::munmap(cyclesOutMap, cyclesOutCap);
            cyclesOutMap = nullptr;
        }
        cyclesOutCap = 0;
        if (cyclesOutFd >= 0) {
            ::close(cyclesOutFd);
            cyclesOutFd = -1;
        }
        if (cyclesSockFd >= 0) {
            cycles_ipc::RenderRequestHeader bye{};
            bye.magic = cycles_ipc::kIpcMagic;
            bye.shutdown = 1;
            static_cast<void>(::send(cyclesSockFd, &bye, sizeof(bye), MSG_NOSIGNAL));
            ::close(cyclesSockFd);
            cyclesSockFd = -1;
        }
        if (cyclesWorkerPid > 0) {
            int st = 0;
            ::waitpid(cyclesWorkerPid, &st, 0);
            cyclesWorkerPid = -1;
        }
    }

    void ensureCyclesWorker(const std::string& explicitPath) {
        if (cyclesWorkerPid > 0 && cyclesSockFd >= 0) {
            int st = 0;
            if (::waitpid(cyclesWorkerPid, &st, WNOHANG) == 0) {
                return;
            }
            shutdownCyclesWorker();
        }

        std::string workerBin = !explicitPath.empty() ? explicitPath : configuredCyclesWorkerPath;
        if (workerBin.empty()) {
            std::vector<std::string> candidates;
            char exeBuf[4096]{};
            const ssize_t exeLen = ::readlink("/proc/self/exe", exeBuf, sizeof(exeBuf) - 1);
            if (exeLen > 0) {
                exeBuf[exeLen] = '\0';
                const std::filesystem::path exeDir = std::filesystem::path(exeBuf).parent_path();
                candidates.push_back((exeDir / "stucanvas_cycles_worker").string());
                candidates.push_back((exeDir / "../libexec/stucanvas/cycles/stucanvas_cycles_worker").string());
            }
#ifdef STUCANVAS_SOURCE_DIR
            candidates.push_back(std::string(STUCANVAS_SOURCE_DIR) + "/third_party/cycles/build/bin/stucanvas_cycles_worker");
#endif
            candidates.push_back("third_party/cycles/build/bin/stucanvas_cycles_worker");
            candidates.push_back("../third_party/cycles/build/bin/stucanvas_cycles_worker");
            candidates.push_back("../../third_party/cycles/build/bin/stucanvas_cycles_worker");
            candidates.push_back("./stucanvas_cycles_worker");
            candidates.push_back("/opt/stucanvas/libexec/stucanvas/cycles/stucanvas_cycles_worker");
            for (const auto& cand : candidates) {
                if (::access(cand.c_str(), X_OK) == 0) {
                    workerBin = cand;
                    break;
                }
            }
        }
        if (workerBin.empty() || ::access(workerBin.c_str(), X_OK) != 0) {
            throw std::runtime_error("GraphicsHub: stucanvas_cycles_worker executable not found");
        }

        int sv[2]{-1, -1};
        if (::socketpair(AF_UNIX, SOCK_STREAM, 0, sv) != 0) {
            throw std::runtime_error("GraphicsHub: socketpair failed for Cycles worker");
        }

        const pid_t pid = ::fork();
        if (pid < 0) {
            ::close(sv[0]);
            ::close(sv[1]);
            throw std::runtime_error("GraphicsHub: fork failed for Cycles worker");
        }
        if (pid == 0) {
            ::close(sv[0]);
            if (sv[1] != 3) {
                ::dup2(sv[1], 3);
                ::close(sv[1]);
            }
            char* const args[] = {const_cast<char*>(workerBin.c_str()), nullptr};
            ::execv(workerBin.c_str(), args);
            ::_exit(127);
        }

        ::close(sv[1]);
        cyclesWorkerPid = pid;
        cyclesSockFd = sv[0];
    }

    void ensureCyclesOutMemfd(std::size_t bytes) {
        if (cyclesOutFd >= 0 && cyclesOutCap >= bytes) {
            return;
        }
        if (cyclesOutMap != nullptr && cyclesOutMap != MAP_FAILED) {
            ::munmap(cyclesOutMap, cyclesOutCap);
            cyclesOutMap = nullptr;
        }
        if (cyclesOutFd >= 0) {
            ::close(cyclesOutFd);
            cyclesOutFd = -1;
        }
        cyclesOutFd = ::memfd_create("sc_cycles_out", MFD_CLOEXEC);
        if (cyclesOutFd < 0 || ::ftruncate(cyclesOutFd, static_cast<off_t>(bytes)) != 0) {
            throw std::runtime_error("GraphicsHub: failed to allocate cycles output memfd");
        }
        cyclesOutMap = ::mmap(nullptr, bytes, PROT_READ | PROT_WRITE, MAP_SHARED, cyclesOutFd, 0);
        if (cyclesOutMap == MAP_FAILED) {
            cyclesOutMap = nullptr;
            throw std::runtime_error("GraphicsHub: failed to mmap cycles output memfd");
        }
        cyclesOutCap = bytes;
    }

    GpuImageHandle dispatchCyclesScene3D(
        std::uint32_t width,
        std::uint32_t height,
        const stucanvas::geometry::GeometryGraph& geometry,
        const stucanvas::art::ArtStore& art,
        const ArtScene3DConfig& config);

    // In-process isolated LuisaRender bridge state (loaded via RTLD_LOCAL)
    std::string configuredCyclesWorkerPath{};
    std::string configuredLuisaBridgePath{};
    void* luisaBridgeHandle{nullptr};
    void* luisaBridgeCtx{nullptr};
    PFN_stucanvas_luisa_create luisaFnCreate{nullptr};
    PFN_stucanvas_luisa_destroy luisaFnDestroy{nullptr};
    PFN_stucanvas_luisa_render luisaFnRender{nullptr};
    std::vector<std::uint8_t> luisaScratchRgba{};
    std::unordered_set<std::uint64_t> luisaSentTextureHashes{};

    void shutdownLuisaBridge() noexcept {
        luisaSentTextureHashes.clear();
        if (luisaBridgeCtx != nullptr && luisaFnDestroy != nullptr) {
            luisaFnDestroy(luisaBridgeCtx);
            luisaBridgeCtx = nullptr;
        }
        luisaFnCreate = nullptr;
        luisaFnDestroy = nullptr;
        luisaFnRender = nullptr;
        // Keep luisaBridgeHandle mapped until process exit so LuisaCompute/marl/DXC
        // atexit/thread_local handlers remain valid during __cxa_finalize.
    }

    void ensureLuisaBridge() {
        if (luisaBridgeCtx != nullptr && luisaFnRender != nullptr) {
            return;
        }
        std::string bridgePath = configuredLuisaBridgePath;
        if (bridgePath.empty()) {
            std::vector<std::string> candidates;
            char exeBuf[4096]{};
            const ssize_t exeLen = ::readlink("/proc/self/exe", exeBuf, sizeof(exeBuf) - 1);
            if (exeLen > 0) {
                exeBuf[exeLen] = '\0';
                const std::filesystem::path exeDir = std::filesystem::path(exeBuf).parent_path();
                candidates.push_back((exeDir / "libstucanvas_luisa_bridge.so").string());
                candidates.push_back((exeDir / "../libexec/stucanvas/luisa/libstucanvas_luisa_bridge.so").string());
            }
#ifdef STUCANVAS_SOURCE_DIR
            candidates.push_back(std::string(STUCANVAS_SOURCE_DIR) + "/third_party/LuisaRender/build/bin/libstucanvas_luisa_bridge.so");
#endif
            candidates.push_back("third_party/LuisaRender/build/bin/libstucanvas_luisa_bridge.so");
            candidates.push_back("../third_party/LuisaRender/build/bin/libstucanvas_luisa_bridge.so");
            candidates.push_back("../../third_party/LuisaRender/build/bin/libstucanvas_luisa_bridge.so");
            candidates.push_back("./libstucanvas_luisa_bridge.so");
            candidates.push_back("/opt/stucanvas/libexec/stucanvas/luisa/libstucanvas_luisa_bridge.so");
            for (const auto& cand : candidates) {
                if (::access(cand.c_str(), R_OK) == 0) {
                    bridgePath = cand;
                    break;
                }
            }
        }
        if (bridgePath.empty()) {
            throw std::runtime_error("GraphicsHub: libstucanvas_luisa_bridge.so not found");
        }
        luisaBridgeHandle = ::dlopen(bridgePath.c_str(), RTLD_NOW | RTLD_LOCAL);
        if (luisaBridgeHandle == nullptr) {
            const char* err = ::dlerror();
            throw std::runtime_error(
                std::string("GraphicsHub: dlopen(libstucanvas_luisa_bridge.so) failed: ") +
                (err ? err : "unknown error"));
        }
        luisaFnCreate = reinterpret_cast<PFN_stucanvas_luisa_create>(
            ::dlsym(luisaBridgeHandle, "stucanvas_luisa_create"));
        luisaFnDestroy = reinterpret_cast<PFN_stucanvas_luisa_destroy>(
            ::dlsym(luisaBridgeHandle, "stucanvas_luisa_destroy"));
        luisaFnRender = reinterpret_cast<PFN_stucanvas_luisa_render>(
            ::dlsym(luisaBridgeHandle, "stucanvas_luisa_render"));
        if (luisaFnCreate == nullptr || luisaFnDestroy == nullptr || luisaFnRender == nullptr) {
            shutdownLuisaBridge();
            throw std::runtime_error("GraphicsHub: missing symbols in libstucanvas_luisa_bridge.so");
        }
        const std::size_t slashPos = bridgePath.find_last_of('/');
        const std::string runtimeDir = (slashPos != std::string::npos) ? bridgePath.substr(0, slashPos) : ".";
        luisaBridgeCtx = luisaFnCreate(runtimeDir.c_str());
        if (luisaBridgeCtx == nullptr) {
            shutdownLuisaBridge();
            throw std::runtime_error("GraphicsHub: stucanvas_luisa_create failed");
        }
    }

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

    GpuImageHandle dispatchLuisaScene3D(
        std::uint32_t width,
        std::uint32_t height,
        const stucanvas::geometry::GeometryGraph& geometry,
        const stucanvas::art::ArtStore& art,
        const ArtScene3DConfig& config);

    std::vector<ImageSlot> images;
    std::vector<BufferSlot> buffers;
    std::vector<PresentWindowSlot> presentWindows;
    std::vector<PendingTask> pendingTasks;
    std::vector<RetiredGpuResources> retireQueue;
    std::uint64_t lastSubmittedSignal{0};
    std::uint64_t currentEpoch{1};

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
        configuredCyclesWorkerPath = config.cyclesWorkerPath;
        configuredLuisaBridgePath = config.luisaBridgePath;

        if (shaderObjectEnabled) {
            initBlendPipeline();
            initNv12Pipeline();
            initScanvasPipelines();
        }

        if (videoEncodeQueueFamily != UINT32_MAX && videoEncodeQueueCount > 0) {
            ffmpeg_bridge::FfmpegVulkanInitInfo ffInfo{};
            ffInfo.instance = instance;
            ffInfo.physicalDevice = physicalDevice;
            ffInfo.device = device;
            ffInfo.graphicsQueueFamily = graphicsQueueFamily;
            ffInfo.graphicsQueueCount = 1;
            ffInfo.videoEncodeQueueFamily = videoEncodeQueueFamily;
            ffInfo.videoEncodeQueueCount = 1;
            ffInfo.instanceExtensions = enabledInstanceExts;
            ffInfo.deviceExtensions = enabledDevExts;
            ffmpegCtx = std::make_unique<ffmpeg_bridge::FfmpegVulkanEncoderContext>(ffInfo);
        }

        VkCommandPoolCreateInfo poolInfo{};
        poolInfo.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
        poolInfo.queueFamilyIndex = graphicsQueueFamily;
        poolInfo.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
        if (vkCreateCommandPool(device, &poolInfo, nullptr, &commandPool) != VK_SUCCESS) {
            cleanup();
            throw std::runtime_error("GraphicsHub: vkCreateCommandPool failed");
        }

        if (vma_bridge::createAllocator(apiVersion, physicalDevice, device, instance, &allocator) != VK_SUCCESS) {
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
    }

    ~Impl() {
        shutdownLuisaBridge();
        shutdownCyclesWorker();
        cleanup();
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
        if (allocator != nullptr) {
            if (slot.image != VK_NULL_HANDLE) {
                vma_bridge::destroyImage(allocator, slot.image, slot.allocation);
            }
            if (slot.depthImage != VK_NULL_HANDLE) {
                vma_bridge::destroyImage(allocator, slot.depthImage, slot.depthAllocation);
            }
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
            if (r.descSet != VK_NULL_HANDLE) {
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
                vma_bridge::destroyBuffer(allocator, r.layerBuf, r.layerAlloc);
            }
            if (allocator != nullptr) {
                for (auto& [ebuf, ealloc] : r.extraBuffers) {
                    if (ebuf != VK_NULL_HANDLE) {
                        vma_bridge::destroyBuffer(allocator, ebuf, ealloc);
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
                (forceAll || (currentEpoch >= slot.lastUsedEpoch + 600U))) {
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
                (forceAll || (currentEpoch >= bslot.lastUsedEpoch + 64U))) {
                if (allocator != nullptr && bslot.buffer != VK_NULL_HANDLE) {
                    vma_bridge::destroyBuffer(allocator, bslot.buffer, bslot.allocation);
                }
                bslot = BufferSlot{};
            }
        }
    }

    void cleanup() noexcept {
        pendingTasks.clear();
        filamentCtx.reset();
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
                    if (slot.image != VK_NULL_HANDLE) {
                        vma_bridge::destroyImage(allocator, slot.image, slot.allocation);
                    }
                    if (slot.depthImage != VK_NULL_HANDLE) {
                        vma_bridge::destroyImage(allocator, slot.depthImage, slot.depthAllocation);
                    }
                    slot = ImageSlot{};
                }
            }
            for (auto& slot : buffers) {
                if (slot.alive && slot.buffer != VK_NULL_HANDLE) {
                    vma_bridge::destroyBuffer(allocator, slot.buffer, slot.allocation);
                    slot.alive = false;
                    slot.buffer = VK_NULL_HANDLE;
                    slot.allocation = VK_NULL_HANDLE;
                }
            }
            vma_bridge::destroyAllocator(allocator);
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
        destroyScShader(scanvasPointVert);
        destroyScShader(scanvasPointFrag);
        destroyScShader(scanvasLineVert);
        destroyScShader(scanvasLineFrag);
        destroyScShader(scanvasMeshVert);
        destroyScShader(scanvasMeshFrag);
        for (auto& [_, pair] : customShaderCache) {
            destroyScShader(pair.vert);
            destroyScShader(pair.frag);
        }
        customShaderCache.clear();
        if (scanvasPipeLayout != VK_NULL_HANDLE && device != VK_NULL_HANDLE) {
            vkDestroyPipelineLayout(device, scanvasPipeLayout, nullptr);
            scanvasPipeLayout = VK_NULL_HANDLE;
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
        pcRange.size = 24; // uint64_t layersAddr + 4x uint32_t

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

    void initScanvasPipelines() {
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
        if (vkCreatePipelineLayout(device, &plInfo, nullptr, &scanvasPipeLayout) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreatePipelineLayout (SCanvas) failed");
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
                    "GraphicsHub: vkCreateShadersEXT (SCanvas graphics pair) failed");
                saveLinkedShaderPairToBin(binPath, spirvHash, pair);
            }
            outVert = pair.vert;
            outFrag = pair.frag;
        };

        createLinkedPair("scanvas_points",
                         kScanvasSdfPointsVertSpirv, sizeof(kScanvasSdfPointsVertSpirv),
                         kScanvasSdfPointsFragSpirv, sizeof(kScanvasSdfPointsFragSpirv),
                         scanvasPointVert, scanvasPointFrag);
        createLinkedPair("scanvas_lines",
                         kScanvasSdfLinesVertSpirv, sizeof(kScanvasSdfLinesVertSpirv),
                         kScanvasSdfLinesFragSpirv, sizeof(kScanvasSdfLinesFragSpirv),
                         scanvasLineVert, scanvasLineFrag);
        createLinkedPair("scanvas_mesh",
                         kScanvasMeshVertSpirv, sizeof(kScanvasMeshVertSpirv),
                         kScanvasMeshFragSpirv, sizeof(kScanvasMeshFragSpirv),
                         scanvasMeshVert, scanvasMeshFrag);
    }

    ImageSlot& getImageSlot(const GpuImageHandle& handle) {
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

        reclaimCompleted(false);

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
        if (vma_bridge::createImage(allocator, &imgInfo, &image, &allocation) != VK_SUCCESS) {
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

VideoEncoderHandle GraphicsHub::createVideoEncoder(const VideoEncodeConfig& config) {
    if (!hardwareVideoEncodeActive()) {
        throw std::runtime_error("GraphicsHub::createVideoEncoder: Vulkan Video hardware encode not active");
    }
    ffmpeg_bridge::VideoSessionConfig vc{};
    vc.outputPath = config.outputPath;
    vc.width = config.width;
    vc.height = config.height;
    vc.fps = config.fps;
    vc.bitrate = config.bitrate;
    vc.gopSize = config.gopSize;
    vc.codec = static_cast<ffmpeg_bridge::VideoCodecKind>(config.codec);
    const std::uint32_t sid = impl_->ffmpegCtx->createSession(vc);
    return VideoEncoderHandle{sid};
}

void GraphicsHub::encodeVideoFrame(VideoEncoderHandle encoder, GpuImageHandle frameImage, std::int64_t pts) {
    if (!hardwareVideoEncodeActive() || encoder.sessionId == 0) {
        throw std::runtime_error("GraphicsHub::encodeVideoFrame: invalid encoder or hardware encode inactive");
    }
    static_cast<void>(impl_->getImageSlot(frameImage));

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
        static_cast<void>(submitAndReclaim());
    }
    waitIdle();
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
        static_cast<void>(submitAndReclaim());
    }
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

    SDL_Event ev{};
    while (SDL_PollEvent(&ev)) {
        if (impl_->imguiInitialized) {
            ImGui_ImplSDL3_ProcessEvent(&ev);
        }
        if (ev.type == SDL_EVENT_QUIT) {
            for (std::size_t i = 0; i < impl_->presentWindows.size(); ++i) {
                auto& ws = impl_->presentWindows[i];
                if (ws.alive && !ws.closedByUser) {
                    ws.closedByUser = true;
                    WindowEvent we{};
                    we.window = PresentWindowHandle{static_cast<std::uint32_t>(i + 1U)};
                    we.closed = true;
                    out.push_back(we);
                }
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
    vma_bridge::calculateStatistics(impl_->allocator, &blockBytes, &allocBytes, &allocCount);
    stats.allocationCount = allocCount;
    stats.allocationBytes = allocBytes;
    stats.validationErrors = impl_->validationErrorCount.load(std::memory_order_relaxed);
    return stats;
}

// Automatic epoch GC handles all image lifetimes internally without user intervention.

namespace {

} // namespace

GpuImageHandle GraphicsHub::drawVector3D(
    std::uint32_t width,
    std::uint32_t height,
    const stucanvas::geometry::GeometryGraph& geometry,
    const stucanvas::art::ArtStore& art,
    const VectorScene3DConfig& config) {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::drawVector3D: null hub");
    }
    if (!impl_->shaderObjectEnabled || impl_->scanvasPointVert == VK_NULL_HANDLE) {
        throw std::runtime_error("GraphicsHub::drawVector3D: SCanvas VK_EXT_shader_object pipelines not active");
    }

    {
        std::vector<std::uint32_t> evalTargets;
        evalTargets.reserve(config.items.size());
        for (const auto& item : config.items) {
            evalTargets.push_back(item.geometryNodeId);
        }
        geometry.evaluate(evalTargets);
    }

    const auto& assets = geometry.assets();
    auto xformPt = [](const Mat4d& m, double x, double y, double z) -> std::array<double, 3> {
        return {
            m.cols[0] * x + m.cols[4] * y + m.cols[8] * z + m.cols[12],
            m.cols[1] * x + m.cols[5] * y + m.cols[9] * z + m.cols[13],
            m.cols[2] * x + m.cols[6] * y + m.cols[10] * z + m.cols[14],
        };
    };

    // Pass 1: Strict type validation (VectorArt only, discrete geometry only) & f64 global centroid
    double sumX = 0.0, sumY = 0.0, sumZ = 0.0;
    std::size_t sampleCount = 0;

    struct ResolvedItem {
        stucanvas::geometry::AssetKind kind;
        stucanvas::geometry::AssetId assetId;
        Mat4d model;
        stucanvas::art::VectorArtNode art;
        bool isCustom{false};
        stucanvas::art::CustomShaderArtNode customArt{};
    };
    std::vector<ResolvedItem> resolved;
    resolved.reserve(config.items.size());

    for (const auto& item : config.items) {
        const auto& gnode = geometry.node(item.geometryNodeId);
        std::uint32_t vArtId = item.overrideVectorArtId;
        if (vArtId == 0) {
            vArtId = (gnode.customShaderArtId != 0) ? gnode.customShaderArtId : gnode.vectorArtId;
        }
        const auto kind = gnode.outputTag;
        using AK = stucanvas::geometry::AssetKind;
        if ((vArtId & stucanvas::art::kCustomShaderArtIdTag) != 0U) {
            const auto* cArt = art.findCustomShaderArt(vArtId);
            if (cArt == nullptr) {
                throw std::invalid_argument("GraphicsHub::drawVector3D: invalid CustomShaderArtNode id");
            }
            if (kind != AK::Triangle2d && kind != AK::Triangle3d && kind != AK::Mesh3d) {
                throw std::invalid_argument(
                    "GraphicsHub::drawVector3D: CustomShaderArtNode requires Triangle2d/Triangle3d/Mesh3d (discretize surface/B-Rep first)");
            }
            resolved.push_back(ResolvedItem{kind, gnode.output, item.modelMatrix, {}, true, *cArt});
        } else {
            const auto* vArt = art.findVectorArt(vArtId);
            if (vArt == nullptr) {
                throw std::invalid_argument(
                    "GraphicsHub::drawVector3D: missing or invalid VectorArtNode (PBR MaterialNode is rejected)");
            }
            if (kind != AK::Point2d && kind != AK::Point3d &&
                kind != AK::PointCloud2d && kind != AK::PointCloud3d &&
                kind != AK::Segment2d && kind != AK::Segment3d &&
                kind != AK::LineSegments2d && kind != AK::Polyline3d &&
                kind != AK::Triangle2d && kind != AK::Triangle3d &&
                kind != AK::Mesh2d && kind != AK::Mesh3d) {
                throw std::invalid_argument(
                    "GraphicsHub::drawVector3D: non-discrete geometry node rejected; use createDiscretizeCurve3 or createDiscretizeSurface3");
            }
            resolved.push_back(ResolvedItem{kind, gnode.output, item.modelMatrix, *vArt, false, {}});
        }

        auto accum = [&](const std::array<double, 3>& p) {
            sumX += p[0]; sumY += p[1]; sumZ += p[2];
            ++sampleCount;
        };
        if (kind == AK::Point2d) {
            const auto p = assets.point2(gnode.output);
            accum(xformPt(item.modelMatrix, p.x, p.y, 0.0));
        } else if (kind == AK::Point3d) {
            const auto p = assets.point3(gnode.output);
            accum(xformPt(item.modelMatrix, p.x, p.y, p.z));
        } else if (kind == AK::Segment2d) {
            const auto s = assets.segment2(gnode.output);
            accum(xformPt(item.modelMatrix, s.a.x, s.a.y, 0.0));
            accum(xformPt(item.modelMatrix, s.b.x, s.b.y, 0.0));
        } else if (kind == AK::Segment3d) {
            const auto s = assets.segment3(gnode.output);
            accum(xformPt(item.modelMatrix, s.a.x, s.a.y, s.a.z));
            accum(xformPt(item.modelMatrix, s.b.x, s.b.y, s.b.z));
        } else if (kind == AK::LineSegments2d) {
            const auto& ls = assets.lineSegments2(gnode.output);
            const auto* segs = assets.lineSegments2Data(ls);
            if (ls.count > 0 && segs != nullptr) {
                accum(xformPt(item.modelMatrix, segs[0].a.x, segs[0].a.y, 0.0));
            }
        } else if (kind == AK::Polyline3d) {
            const auto& pl = assets.polyline3(gnode.output);
            const auto* pts = assets.polyline3Points(pl);
            if (pl.count > 0 && pts != nullptr) {
                accum(xformPt(item.modelMatrix, pts[0].x, pts[0].y, pts[0].z));
            }
        } else if (kind == AK::PointCloud2d) {
            const auto& cl = assets.pointCloud2(gnode.output);
            const auto* pts = assets.pointCloud2Points(cl);
            if (cl.count > 0 && pts != nullptr) {
                accum(xformPt(item.modelMatrix, pts[0].x, pts[0].y, 0.0));
            }
        } else if (kind == AK::PointCloud3d) {
            const auto& cl = assets.pointCloud3(gnode.output);
            const auto* pts = assets.pointCloud3Points(cl);
            if (cl.count > 0 && pts != nullptr) {
                accum(xformPt(item.modelMatrix, pts[0].x, pts[0].y, pts[0].z));
            }
        } else if (kind == AK::Mesh3d) {
            const auto& m = assets.mesh3(gnode.output);
            const double* pPtr = assets.mesh3Positions(m);
            if (m.positionCount > 0 && pPtr != nullptr) {
                accum(xformPt(item.modelMatrix, pPtr[0], pPtr[1], pPtr[2]));
            }
        }
    }

    const double cx = sampleCount > 0 ? (sumX / static_cast<double>(sampleCount)) : 0.0;
    const double cy = sampleCount > 0 ? (sumY / static_cast<double>(sampleCount)) : 0.0;
    const double cz = sampleCount > 0 ? (sumZ / static_cast<double>(sampleCount)) : 0.0;

    // Normalize VP matrix by T(+C) in f64 before casting to f32: vpNorm = vp * T(cx, cy, cz)
    const Mat4d& vp = config.viewProjectionMatrix;
    Mat4d vpNorm = vp;
    for (int row = 0; row < 4; ++row) {
        vpNorm.cols[12 + row] = vp.cols[0 + row] * cx + vp.cols[4 + row] * cy +
                                vp.cols[8 + row] * cz + vp.cols[12 + row];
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
    vpOut.ambientColor = {
        config.ambientColor[0] * config.ambientIntensity,
        config.ambientColor[1] * config.ambientIntensity,
        config.ambientColor[2] * config.ambientIntensity,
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
        using AK = stucanvas::geometry::AssetKind;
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

        if (r.kind == AK::Point2d) {
            batch.kind = BK::Points;
            const auto p = assets.point2(r.assetId);
            pushPoint(p.x, p.y, 0.0, 0.5f);
        } else if (r.kind == AK::Point3d) {
            batch.kind = BK::Points;
            const auto p = assets.point3(r.assetId);
            pushPoint(p.x, p.y, p.z, 0.5f);
        } else if (r.kind == AK::PointCloud2d) {
            batch.kind = BK::Points;
            const auto& cl = assets.pointCloud2(r.assetId);
            const auto* pts = assets.pointCloud2Points(cl);
            batch.data.reserve(cl.count * 4U);
            for (std::uint32_t i = 0; i < cl.count; ++i) {
                const float u = cl.count > 1 ? static_cast<float>(i) / static_cast<float>(cl.count - 1U) : 0.0f;
                pushPoint(pts[i].x, pts[i].y, 0.0, u);
            }
        } else if (r.kind == AK::PointCloud3d) {
            batch.kind = BK::Points;
            const auto& cl = assets.pointCloud3(r.assetId);
            const auto* pts = assets.pointCloud3Points(cl);
            batch.data.reserve(cl.count * 4U);
            for (std::uint32_t i = 0; i < cl.count; ++i) {
                const float u = cl.count > 1 ? static_cast<float>(i) / static_cast<float>(cl.count - 1U) : 0.0f;
                pushPoint(pts[i].x, pts[i].y, pts[i].z, u);
            }
        } else if (r.kind == AK::Segment2d) {
            batch.kind = BK::Lines;
            const auto s = assets.segment2(r.assetId);
            pushSeg(s.a.x, s.a.y, 0.0, false,
                    s.a.x, s.a.y, 0.0, 0.0f,
                    s.b.x, s.b.y, 0.0, 1.0f,
                    s.b.x, s.b.y, 0.0, false);
        } else if (r.kind == AK::Segment3d) {
            batch.kind = BK::Lines;
            const auto s = assets.segment3(r.assetId);
            pushSeg(s.a.x, s.a.y, s.a.z, false,
                    s.a.x, s.a.y, s.a.z, 0.0f,
                    s.b.x, s.b.y, s.b.z, 1.0f,
                    s.b.x, s.b.y, s.b.z, false);
        } else if (r.kind == AK::LineSegments2d) {
            batch.kind = BK::Lines;
            const auto& ls = assets.lineSegments2(r.assetId);
            const auto* segs = assets.lineSegments2Data(ls);
            if (ls.count > 0 && segs != nullptr) {
                batch.data.reserve(ls.count * 16U);
                for (std::uint32_t i = 0; i < ls.count; ++i) {
                    const float u0 = static_cast<float>(i) / static_cast<float>(ls.count);
                    const float u1 = static_cast<float>(i + 1U) / static_cast<float>(ls.count);
                    pushSeg(segs[i].a.x, segs[i].a.y, 0.0, false,
                            segs[i].a.x, segs[i].a.y, 0.0, u0,
                            segs[i].b.x, segs[i].b.y, 0.0, u1,
                            segs[i].b.x, segs[i].b.y, 0.0, false);
                }
            }
        } else if (r.kind == AK::Polyline3d) {
            batch.kind = BK::Lines;
            const auto& pl = assets.polyline3(r.assetId);
            const auto* pts = assets.polyline3Points(pl);
            if (pl.count >= 2 && pts != nullptr) {
                const bool closed = (pl.count >= 3U) &&
                    (std::abs(pts[0].x - pts[pl.count - 1U].x) +
                     std::abs(pts[0].y - pts[pl.count - 1U].y) +
                     std::abs(pts[0].z - pts[pl.count - 1U].z) < 1e-6);
                batch.data.reserve((pl.count - 1U) * 16U);
                for (std::uint32_t i = 0; i + 1 < pl.count; ++i) {
                    const float u0 = static_cast<float>(i) / static_cast<float>(pl.count - 1U);
                    const float u1 = static_cast<float>(i + 1U) / static_cast<float>(pl.count - 1U);
                    const bool hasPrev = (i > 0U) || closed;
                    const bool hasNext = (i + 2U < pl.count) || closed;
                    const auto& pPrev = (i > 0U) ? pts[i - 1U] : (closed ? pts[pl.count - 2U] : pts[0]);
                    const auto& pNext = (i + 2U < pl.count) ? pts[i + 2U] : (closed ? pts[1] : pts[pl.count - 1U]);
                    pushSeg(pPrev.x, pPrev.y, pPrev.z, hasPrev,
                            pts[i].x, pts[i].y, pts[i].z, u0,
                            pts[i + 1U].x, pts[i + 1U].y, pts[i + 1U].z, u1,
                            pNext.x, pNext.y, pNext.z, hasNext);
                }
            }
        } else if (r.kind == AK::Triangle2d || r.kind == AK::Triangle3d || r.kind == AK::Mesh3d) {
            batch.kind = r.isCustom ? BK::CustomMesh : BK::Mesh;
            batch.customArt = r.customArt;
            auto emitMeshTri = [&](const std::array<double, 3>& p0,
                                   const std::array<double, 3>& p1,
                                   const std::array<double, 3>& p2,
                                   float u0, float v0, float u1, float v1, float u2, float v2) {
                const double e1x = p1[0] - p0[0], e1y = p1[1] - p0[1], e1z = p1[2] - p0[2];
                const double e2x = p2[0] - p0[0], e2y = p2[1] - p0[1], e2z = p2[2] - p0[2];
                double nx = e1y * e2z - e1z * e2y;
                double ny = e1z * e2x - e1x * e2z;
                double nz = e1x * e2y - e1y * e2x;
                const double nlen = std::sqrt(nx * nx + ny * ny + nz * nz);
                if (nlen > 1e-12) { nx /= nlen; ny /= nlen; nz /= nlen; } else { nx = 0; ny = 1; nz = 0; }
                const std::uint32_t base = static_cast<std::uint32_t>(batch.data.size() / 12U);
                auto pushV = [&](const std::array<double, 3>& p, float u, float v) {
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
                };
                pushV(p0, u0, v0);
                pushV(p1, u1, v1);
                pushV(p2, u2, v2);
                batch.indices.push_back(base + 0);
                batch.indices.push_back(base + 1);
                batch.indices.push_back(base + 2);
                batch.count += 3U;
            };
            if (r.kind == AK::Triangle2d) {
                const auto tr = assets.triangle2(r.assetId);
                emitMeshTri(xformPt(r.model, tr.a.x, tr.a.y, 0.0),
                            xformPt(r.model, tr.b.x, tr.b.y, 0.0),
                            xformPt(r.model, tr.c.x, tr.c.y, 0.0),
                            0.0f, 0.0f, 1.0f, 0.0f, 0.5f, 1.0f);
            } else if (r.kind == AK::Triangle3d) {
                const auto tr = assets.triangle3(r.assetId);
                emitMeshTri(xformPt(r.model, tr.a.x, tr.a.y, tr.a.z),
                            xformPt(r.model, tr.b.x, tr.b.y, tr.b.z),
                            xformPt(r.model, tr.c.x, tr.c.y, tr.c.z),
                            0.0f, 0.0f, 1.0f, 0.0f, 0.5f, 1.0f);
            } else {
                const auto& m = assets.mesh3(r.assetId);
                const double* pPtr = assets.mesh3Positions(m);
                const std::uint32_t* iPtr = assets.mesh3Indices(m);
                if (m.triangleCount > 0 && pPtr != nullptr && iPtr != nullptr) {
                    batch.data.reserve(m.triangleCount * 36U);
                    batch.indices.reserve(m.triangleCount * 3U);
                    std::vector<float> cornerNormals;
                    Impl::computeCreaseSplitCornerNormals(
                        pPtr, m.positionCount, iPtr, m.triangleCount, cornerNormals);

                    // Transform normal by model upper-3x3 (handles uniform/rigid rotation cleanly)
                    auto xformNormal = [&](float nx, float ny, float nz) -> std::array<float, 3> {
                        const double tx = r.model.cols[0] * nx + r.model.cols[4] * ny + r.model.cols[8] * nz;
                        const double ty = r.model.cols[1] * nx + r.model.cols[5] * ny + r.model.cols[9] * nz;
                        const double tz = r.model.cols[2] * nx + r.model.cols[6] * ny + r.model.cols[10] * nz;
                        const double len = std::sqrt(tx * tx + ty * ty + tz * tz);
                        if (len > 1e-12) {
                            return {static_cast<float>(tx / len), static_cast<float>(ty / len), static_cast<float>(tz / len)};
                        }
                        return {nx, ny, nz};
                    };

                    // Simple normalized UV from bounding box XZ
                    double minX = 1e30, maxX = -1e30, minZ = 1e30, maxZ = -1e30;
                    for (std::uint32_t vi = 0; vi < m.positionCount; ++vi) {
                        const double px = pPtr[vi * 3 + 0];
                        const double pz = pPtr[vi * 3 + 2];
                        minX = std::min(minX, px); maxX = std::max(maxX, px);
                        minZ = std::min(minZ, pz); maxZ = std::max(maxZ, pz);
                    }
                    const double spanX = std::max(1e-6, maxX - minX);
                    const double spanZ = std::max(1e-6, maxZ - minZ);
                    for (std::uint32_t ti = 0; ti < m.triangleCount; ++ti) {
                        const std::uint32_t base = static_cast<std::uint32_t>(batch.data.size() / 12U);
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
                        }
                        batch.indices.push_back(base + 0);
                        batch.indices.push_back(base + 1);
                        batch.indices.push_back(base + 2);
                        batch.count += 3U;
                    }
                }
            }
        }
        if (batch.count > 0) {
            bool merged = false;
            if (batch.kind == BK::Mesh) {
                for (auto& prev : vpOut.batches) {
                    if (prev.kind == BK::Mesh &&
                        std::memcmp(&prev.art, &batch.art, sizeof(stucanvas::art::VectorArtNode)) == 0) {
                        const std::uint32_t vOffset = static_cast<std::uint32_t>(prev.data.size() / 12U);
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

GpuImageHandle GraphicsHub::drawVector3D(
    std::uint32_t width,
    std::uint32_t height,
    const stucanvas::geometry::GeometryGraph& geometry,
    const stucanvas::art::ArtStore& art,
    std::uint32_t geometryNodeId,
    const Mat4d& viewProjectionMatrix,
    const Mat4d& modelMatrix,
    std::uint32_t overrideVectorArtId,
    std::array<float, 4> clearColor) {
    VectorScene3DConfig cfg{};
    cfg.viewProjectionMatrix = viewProjectionMatrix;
    cfg.clearColor = clearColor;
    cfg.items.push_back(VectorScene3DItem{
        .geometryNodeId = geometryNodeId,
        .modelMatrix = modelMatrix,
        .overrideVectorArtId = overrideVectorArtId,
    });
    return drawVector3D(width, height, geometry, art, cfg);
}

GpuImageHandle GraphicsHub::draw(const DrawRequest& request) {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::draw: null hub");
    }

    auto buildVpFromCamera = [&](const Camera3DConfig& cam) -> Mat4d {
        double fx = cam.target.x - cam.eye.x;
        double fy = cam.target.y - cam.eye.y;
        double fz = cam.target.z - cam.eye.z;
        const double fLen = std::sqrt(fx * fx + fy * fy + fz * fz);
        if (fLen < 1e-12) {
            fx = 0.0; fy = 0.0; fz = -1.0;
        } else {
            fx /= fLen; fy /= fLen; fz /= fLen;
        }
        double rx = fy * cam.up.z - fz * cam.up.y;
        double ry = fz * cam.up.x - fx * cam.up.z;
        double rz = fx * cam.up.y - fy * cam.up.x;
        const double rLen = std::sqrt(rx * rx + ry * ry + rz * rz);
        if (rLen < 1e-12) {
            rx = 1.0; ry = 0.0; rz = 0.0;
        } else {
            rx /= rLen; ry /= rLen; rz /= rLen;
        }
        const double ux = ry * fz - rz * fy;
        const double uy = rz * fx - rx * fz;
        const double uz = rx * fy - ry * fx;

        Mat4d view = Mat4d::identity();
        view.cols[0] = rx;  view.cols[4] = ry;  view.cols[8]  = rz;  view.cols[12] = -(rx * cam.eye.x + ry * cam.eye.y + rz * cam.eye.z);
        view.cols[1] = ux;  view.cols[5] = uy;  view.cols[9]  = uz;  view.cols[13] = -(ux * cam.eye.x + uy * cam.eye.y + uz * cam.eye.z);
        view.cols[2] = -fx; view.cols[6] = -fy; view.cols[10] = -fz; view.cols[14] = (fx * cam.eye.x + fy * cam.eye.y + fz * cam.eye.z);

        const double aspect = static_cast<double>(std::max(1U, request.width)) /
                              static_cast<double>(std::max(1U, request.height));
        const double f = 1.0 / std::tan((cam.fovDegrees * 0.5) * (3.14159265358979323846 / 180.0));
        const double n = std::max(1e-4, static_cast<double>(cam.nearPlane));
        const double farP = std::max(n + 1.0, static_cast<double>(cam.farPlane));
        Mat4d proj{};
        proj.cols[0] = f / aspect;
        proj.cols[5] = -f;
        proj.cols[10] = farP / (n - farP);
        proj.cols[11] = -1.0;
        proj.cols[14] = (n * farP) / (n - farP);

        Mat4d vp{};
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

    // First-level dispatch: Inline SvgX vs Out-of-line Geometry3D
    return std::visit(
        [&](const auto& d) -> GpuImageHandle {
            using T = std::decay_t<decltype(d)>;
            if constexpr (std::is_same_v<T, DrawSvgXDesc>) {
                return renderSvgX(request.width, request.height, d.doc, d.msaaSamples, d.perspectiveMatrix);
            } else {
                if (d.geometry == nullptr || d.art == nullptr) {
                    throw std::invalid_argument("GraphicsHub::draw(DrawGeometryDesc): geometry and art must be non-null");
                }

                std::vector<GeometryRenderItem> filamentItems;
                std::vector<GeometryRenderItem> cyclesItems;
                std::vector<GeometryRenderItem> luisaItems;
                std::vector<GeometryRenderItem> volumeItems;
                std::vector<VectorScene3DItem> vectorItems;

                for (const auto& item : d.items) {
                    const auto& gnode = d.geometry->node(item.geometryNodeId);
                    RenderPayloadFormat fmt = item.formatHint;
                    if (fmt == RenderPayloadFormat::Auto) {
                        switch (gnode.outputTag) {
                            case stucanvas::geometry::AssetKind::Volume3d: fmt = RenderPayloadFormat::Volume3d; break;
                            case stucanvas::geometry::AssetKind::Brep3d: fmt = RenderPayloadFormat::Brep3d; break;
                            case stucanvas::geometry::AssetKind::PointCloud3d: fmt = RenderPayloadFormat::PointCloud3d; break;
                            case stucanvas::geometry::AssetKind::Polyline3d: fmt = RenderPayloadFormat::Polyline3d; break;
                            default: fmt = RenderPayloadFormat::Mesh3d; break;
                        }
                    }

                    std::uint32_t artId = item.overrideArtId;
                    if (artId == 0) {
                        artId = (gnode.customShaderArtId != 0)
                            ? gnode.customShaderArtId
                            : ((gnode.vectorArtId != 0)
                                ? gnode.vectorArtId
                                : (gnode.artMaterialId != 0 ? gnode.artMaterialId : d.art->boundMaterialForGeometry(item.geometryNodeId)));
                    }

                    const auto artOpt = d.art->findArt(artId);
                    if (fmt == RenderPayloadFormat::Volume3d) {
                        volumeItems.push_back(GeometryRenderItem{
                            .geometryNodeId = item.geometryNodeId,
                            .modelMatrix = item.modelMatrix,
                            .overrideMaterialId = artId,
                            .formatHint = fmt,
                            .castShadows = item.castShadows,
                            .receiveShadows = item.receiveShadows,
                            .customUvs = item.customUvs,
                        });
                        continue;
                    }
                    if (!artOpt.has_value()) {
                        // Default fallback when artId == 0: follow d.pbrBackend
                        auto& targetBucket = (d.pbrBackend == Scene3DBackend::Cycles)
                            ? cyclesItems
                            : ((d.pbrBackend == Scene3DBackend::LuisaRender) ? luisaItems : filamentItems);
                        targetBucket.push_back(GeometryRenderItem{
                            .geometryNodeId = item.geometryNodeId,
                            .modelMatrix = item.modelMatrix,
                            .overrideMaterialId = artId,
                            .formatHint = fmt,
                            .castShadows = item.castShadows,
                            .receiveShadows = item.receiveShadows,
                            .customUvs = item.customUvs,
                        });
                        continue;
                    }

                    // Format + ArtPayload dispatch:
                    //   Volume3d / VolumeMaterialNode -> Cycles or LuisaRender (deferred below)
                    //   FilamentMaterialNode          -> Filament PBR
                    //   CyclesMaterialNode            -> Cycles Path Tracing
                    //   LuisaMaterialNode             -> LuisaRender Vulkan Path Tracing
                    //   VectorArtNode / CustomShaderArtNode -> SCanvas
                    std::visit(
                        [&](const auto& artVal) {
                            using A = std::decay_t<decltype(artVal)>;
                            if constexpr (std::is_same_v<A, stucanvas::art::VectorArtNode> ||
                                          std::is_same_v<A, stucanvas::art::CustomShaderArtNode>) {
                                vectorItems.push_back(VectorScene3DItem{
                                    .geometryNodeId = item.geometryNodeId,
                                    .modelMatrix = item.modelMatrix,
                                    .overrideVectorArtId = artId,
                                });
                            } else if constexpr (std::is_same_v<A, stucanvas::art::VolumeMaterialNode>) {
                                volumeItems.push_back(GeometryRenderItem{
                                    .geometryNodeId = item.geometryNodeId,
                                    .modelMatrix = item.modelMatrix,
                                    .overrideMaterialId = artId,
                                    .formatHint = fmt,
                                    .castShadows = item.castShadows,
                                    .receiveShadows = item.receiveShadows,
                                    .customUvs = item.customUvs,
                                });
                            } else if constexpr (std::is_same_v<A, stucanvas::art::CyclesMaterialNode>) {
                                cyclesItems.push_back(GeometryRenderItem{
                                    .geometryNodeId = item.geometryNodeId,
                                    .modelMatrix = item.modelMatrix,
                                    .overrideMaterialId = artId,
                                    .formatHint = fmt,
                                    .castShadows = item.castShadows,
                                    .receiveShadows = item.receiveShadows,
                                    .customUvs = item.customUvs,
                                });
                            } else if constexpr (std::is_same_v<A, stucanvas::art::LuisaMaterialNode>) {
                                luisaItems.push_back(GeometryRenderItem{
                                    .geometryNodeId = item.geometryNodeId,
                                    .modelMatrix = item.modelMatrix,
                                    .overrideMaterialId = artId,
                                    .formatHint = fmt,
                                    .castShadows = item.castShadows,
                                    .receiveShadows = item.receiveShadows,
                                    .customUvs = item.customUvs,
                                });
                            } else {
                                filamentItems.push_back(GeometryRenderItem{
                                    .geometryNodeId = item.geometryNodeId,
                                    .modelMatrix = item.modelMatrix,
                                    .overrideMaterialId = artId,
                                    .formatHint = fmt,
                                    .castShadows = item.castShadows && artVal.castShadows,
                                    .receiveShadows = item.receiveShadows && artVal.receiveShadows,
                                    .customUvs = item.customUvs,
                                });
                            }
                        },
                        *artOpt);
                }

                // Route format-wrapped Volume3d items to the active volumetric raytracer (Cycles or LuisaRender)
                if (!volumeItems.empty()) {
                    const bool routeToCycles =
                        (!cyclesItems.empty() && luisaItems.empty()) ||
                        (cyclesItems.empty() && luisaItems.empty() && d.pbrBackend == Scene3DBackend::Cycles);
                    auto& dst = routeToCycles ? cyclesItems : luisaItems;
                    dst.insert(dst.end(),
                               std::make_move_iterator(volumeItems.begin()),
                               std::make_move_iterator(volumeItems.end()));
                }

                auto buildPbrCfg = [&](Scene3DBackend backend,
                                       std::vector<GeometryRenderItem> itemsVec,
                                       std::array<float, 4> clearCol) {
                    ArtScene3DConfig pbrCfg{};
                    pbrCfg.backend = backend;
                    pbrCfg.camera = d.camera;
                    pbrCfg.clearColor = clearCol;
                    pbrCfg.rayTraceSamples = d.rayTraceSamples;
                    pbrCfg.rayTraceMaxBounces = d.rayTraceMaxBounces;
                    pbrCfg.rayTraceDenoise = d.rayTraceDenoise;
                    pbrCfg.items = std::move(itemsVec);
                    return pbrCfg;
                };

                auto buildVecCfg = [&](std::vector<VectorScene3DItem> itemsVec, std::array<float, 4> clearCol) {
                    VectorScene3DConfig vecCfg{};
                    vecCfg.viewProjectionMatrix = d.useExplicitViewProjection
                        ? d.viewProjectionMatrix
                        : buildVpFromCamera(d.camera);
                    vecCfg.cameraPosition = d.camera.eye;
                    vecCfg.lightDirection = d.lightDirection;
                    vecCfg.ambientColor = d.ambientColor;
                    vecCfg.ambientIntensity = d.ambientIntensity;
                    vecCfg.lights = d.vectorLights;
                    vecCfg.clearColor = clearCol;
                    vecCfg.items = std::move(itemsVec);
                    return vecCfg;
                };

                std::vector<GpuImageHandle> renderedLayers;
                auto nextClearColor = [&]() -> std::array<float, 4> {
                    return renderedLayers.empty() ? d.clearColor : std::array<float, 4>{0.0f, 0.0f, 0.0f, 0.0f};
                };

                if (!cyclesItems.empty()) {
                    renderedLayers.push_back(renderGeometryScene3D(
                        request.width, request.height, *d.geometry, *d.art,
                        buildPbrCfg(Scene3DBackend::Cycles, std::move(cyclesItems), nextClearColor())));
                }
                if (!luisaItems.empty()) {
                    renderedLayers.push_back(renderGeometryScene3D(
                        request.width, request.height, *d.geometry, *d.art,
                        buildPbrCfg(Scene3DBackend::LuisaRender, std::move(luisaItems), nextClearColor())));
                }
                if (!filamentItems.empty()) {
                    renderedLayers.push_back(renderGeometryScene3D(
                        request.width, request.height, *d.geometry, *d.art,
                        buildPbrCfg(Scene3DBackend::Filament, std::move(filamentItems), nextClearColor())));
                }
                if (!vectorItems.empty()) {
                    renderedLayers.push_back(drawVector3D(
                        request.width, request.height, *d.geometry, *d.art,
                        buildVecCfg(std::move(vectorItems), nextClearColor())));
                }

                if (renderedLayers.empty()) {
                    return renderGeometryScene3D(
                        request.width, request.height, *d.geometry, *d.art,
                        buildPbrCfg(d.pbrBackend, {}, d.clearColor));
                }
                if (renderedLayers.size() == 1U) {
                    return renderedLayers.front();
                }

                std::vector<BlendLayer> overlays;
                overlays.reserve(renderedLayers.size() - 1U);
                for (std::size_t i = 1U; i < renderedLayers.size(); ++i) {
                    BlendLayer layer{};
                    layer.image = renderedLayers[i];
                    overlays.push_back(layer);
                }
                return blendImages(renderedLayers.front(), overlays, request.width, request.height);
            }
        },
        request.desc);
}

GpuImageHandle GraphicsHub::renderSvgX(std::uint32_t width,
                                         std::uint32_t height,
                                         const stucanvas::svgx::SvgXDocument& doc,
                                         std::uint8_t msaaSamples,
                                         const Mat4d& perspectiveMatrix) {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::renderSvgX: null hub");
    }
    const GpuImageHandle target = impl_->acquirePooledImage(width, height, msaaSamples);

    Impl::PendingTask task{};
    task.kind = Impl::PendingTask::Kind::RenderSvgX;
    task.target = target;
    task.svgDoc = doc;
    if (perspectiveMatrix.cols != Mat4d::identity().cols) {
        task.svgPerspective = perspectiveMatrix;
        task.hasSvgPerspective = true;
    }
    task.assignedTimeline = ++impl_->nextTimelineVal;
    impl_->pendingTasks.push_back(std::move(task));
    return target;
}

GpuImageHandle GraphicsHub::drawSvgX(std::uint32_t width,
                                       std::uint32_t height,
                                       const stucanvas::svgx::SvgXDocument& doc,
                                       const Mat4d& perspectiveMatrix,
                                       std::uint8_t msaaSamples) {
    return renderSvgX(width, height, doc, msaaSamples, perspectiveMatrix);
}

GpuImageHandle GraphicsHub::renderScene3D(std::uint32_t width,
                                            std::uint32_t height,
                                            const Scene3DConfig& scene) {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::renderScene3D: null hub");
    }
    const GpuImageHandle target =
        impl_->acquirePooledImage(width, height, scene.msaaSamples);

    Impl::PendingTask task{};
    task.kind = Impl::PendingTask::Kind::RenderScene3D;
    task.target = target;
    task.scene3d = scene;
    impl_->pendingTasks.push_back(std::move(task));
    return target;
}

GpuImageHandle GraphicsHub::drawScene3D(
    std::uint32_t width,
    std::uint32_t height,
    const stucanvas::geometry::GeometryGraph& geometry,
    const stucanvas::art::ArtStore& art,
    const ArtScene3DConfig& config) {
    return renderGeometryScene3D(width, height, geometry, art, config);
}

GpuImageHandle GraphicsHub::renderGeometryScene3D(
    std::uint32_t width,
    std::uint32_t height,
    const stucanvas::geometry::GeometryGraph& geometry,
    const stucanvas::art::ArtStore& art,
    const ArtScene3DConfig& config) {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::renderGeometryScene3D: null hub");
    }
    if (config.backend == Scene3DBackend::Cycles) {
        return impl_->dispatchCyclesScene3D(width, height, geometry, art, config);
    }
    if (config.backend == Scene3DBackend::LuisaRender) {
        return impl_->dispatchLuisaScene3D(width, height, geometry, art, config);
    }
    const GpuImageHandle target =
        impl_->acquirePooledImage(width, height, config.msaaSamples);

    Scene3DConfig scene{};
    scene.camera = config.camera;
    scene.clearColor = config.clearColor;
    scene.msaaSamples = config.msaaSamples;

    Impl::PendingTask task{};
    task.kind = Impl::PendingTask::Kind::RenderScene3D;
    task.target = target;
    task.hasArtData = true;

    std::unordered_map<std::uint32_t, std::int32_t> textureIdToIdx;
    auto resolveTexture = [&](std::uint32_t texId) -> std::int32_t {
        if (texId == 0) {
            return -1;
        }
        if (auto it = textureIdToIdx.find(texId); it != textureIdToIdx.end()) {
            return it->second;
        }
        const stucanvas::art::TextureAsset* tex = art.findTexture(texId);
        if (tex == nullptr) {
            throw std::runtime_error("GraphicsHub::renderGeometryScene3D: unknown texture id");
        }
        const auto idx = static_cast<std::int32_t>(task.artTextures.size());
        filament_bridge::FilamentTextureInput ti{};
        ti.width = tex->width;
        ti.height = tex->height;
        ti.format = static_cast<std::uint8_t>(tex->format);
        ti.wrapU = static_cast<std::uint8_t>(tex->wrapU);
        ti.wrapV = static_cast<std::uint8_t>(tex->wrapV);
        ti.minFilter = static_cast<std::uint8_t>(tex->minFilter);
        ti.magFilter = static_cast<std::uint8_t>(tex->magFilter);
        ti.contentHash = tex->contentHash;
        const bool alreadyOnGpu =
            (tex->contentHash != 0 && impl_->filamentCtx != nullptr &&
             impl_->filamentCtx->hasCachedTexture(tex->contentHash));
        if (!alreadyOnGpu) {
            ti.rgbaBytes = tex->rgbaBytes;
            ti.floatPixels = tex->floatPixels;
        }
        task.artTextures.push_back(std::move(ti));
        textureIdToIdx.emplace(texId, idx);
        return idx;
    };

    {
        std::vector<std::uint32_t> evalTargets;
        evalTargets.reserve(config.items.size());
        for (const auto& item : config.items) {
            evalTargets.push_back(item.geometryNodeId);
        }
        geometry.evaluate(evalTargets);
    }
    const auto& assets = geometry.assets();
    scene.meshes.reserve(config.items.size());
    task.artMeshMaterials.reserve(config.items.size());

    for (const auto& item : config.items) {
        const auto& gnode = geometry.node(item.geometryNodeId);
        std::uint32_t matId = item.overrideMaterialId;
        if (matId == 0) {
            matId = gnode.artMaterialId;
        }
        if (matId == 0) {
            matId = art.boundMaterialForGeometry(item.geometryNodeId);
        }

        const stucanvas::art::MaterialNode* mnode = nullptr;
        filament_bridge::FilamentMaterialInput matInput{};
        if (matId != 0) {
            mnode = art.findMaterial(matId);
            if (mnode == nullptr) {
                throw std::runtime_error("GraphicsHub::renderGeometryScene3D: unknown material id");
            }
            matInput.baseColor = mnode->baseColor;
            matInput.metallic = mnode->metallic;
            matInput.roughness = mnode->roughness;
            matInput.reflectance = mnode->reflectance;
            matInput.emissive = mnode->emissive;
            matInput.emissiveIntensity = mnode->emissiveIntensity;
            matInput.normalScale = mnode->normalScale;
            matInput.clearCoat = mnode->clearCoat;
            matInput.clearCoatRoughness = mnode->clearCoatRoughness;
            matInput.sheenColor = mnode->sheenColor;
            matInput.sheenRoughness = mnode->sheenRoughness;
            matInput.anisotropy = mnode->anisotropy;
            matInput.anisotropyDirection = mnode->anisotropyDirection;
            matInput.ior = mnode->ior;
            matInput.uvScaleX = mnode->uvScaleX;
            matInput.uvScaleY = mnode->uvScaleY;
            matInput.uvOffsetX = mnode->uvOffsetX;
            matInput.uvOffsetY = mnode->uvOffsetY;
            matInput.uvRotationRad = mnode->uvRotationRad;
            matInput.mappingMode = static_cast<std::uint8_t>(mnode->mappingMode);
            matInput.triplanarSharpness = mnode->triplanarSharpness;
            matInput.baseColorMapIdx = resolveTexture(mnode->baseColorMapId);
            matInput.normalMapIdx = resolveTexture(mnode->normalMapId);
            matInput.metallicRoughnessMapIdx = resolveTexture(mnode->metallicRoughnessMapId);
            matInput.aoMapIdx = resolveTexture(mnode->aoMapId);
            matInput.emissiveMapIdx = resolveTexture(mnode->emissiveMapId);
        }

        Mesh3DInstance mi{};
        mi.modelMatrix = item.modelMatrix;
        mi.castShadows = item.castShadows;
        mi.receiveShadows = item.receiveShadows;
        if (!item.customUvs.empty()) {
            mi.uvs = item.customUvs;
        }
        if (mnode != nullptr) {
            mi.baseColor = mnode->baseColor;
            mi.metallic = mnode->metallic;
            mi.roughness = mnode->roughness;
        }

        const auto assetKind = assets.record(gnode.output).kind;
        auto appendTubeSegment = [&](const std::array<double, 3>& a, const std::array<double, 3>& b, double r) {
            const double dx = b[0] - a[0], dy = b[1] - a[1], dz = b[2] - a[2];
            const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (len <= 1e-12) return;
            const std::array<double, 3> dir{dx / len, dy / len, dz / len};
            const std::array<double, 3> ref = std::abs(dir[2]) < 0.9 ? std::array<double, 3>{0.0, 0.0, 1.0}
                                                                    : std::array<double, 3>{1.0, 0.0, 0.0};
            std::array<double, 3> u{
                ref[1] * dir[2] - ref[2] * dir[1],
                ref[2] * dir[0] - ref[0] * dir[2],
                ref[0] * dir[1] - ref[1] * dir[0]};
            const double ul = std::sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
            u = {u[0] / ul, u[1] / ul, u[2] / ul};
            const std::array<double, 3> v{
                dir[1] * u[2] - dir[2] * u[1],
                dir[2] * u[0] - dir[0] * u[2],
                dir[0] * u[1] - dir[1] * u[0]};
            constexpr int kSides = 8;
            const std::uint32_t base = static_cast<std::uint32_t>(mi.positions.size() / 3U);
            for (int ring = 0; ring < 2; ++ring) {
                const auto& c = (ring == 0) ? a : b;
                for (int s = 0; s < kSides; ++s) {
                    const double ang = 6.283185307179586 * static_cast<double>(s) / kSides;
                    const double cs = std::cos(ang), sn = std::sin(ang);
                    mi.positions.push_back(c[0] + r * (cs * u[0] + sn * v[0]));
                    mi.positions.push_back(c[1] + r * (cs * u[1] + sn * v[1]));
                    mi.positions.push_back(c[2] + r * (cs * u[2] + sn * v[2]));
                }
            }
            for (int s = 0; s < kSides; ++s) {
                const std::uint32_t n = static_cast<std::uint32_t>((s + 1) % kSides);
                const std::uint32_t i0 = base + static_cast<std::uint32_t>(s);
                const std::uint32_t i1 = base + n;
                const std::uint32_t i2 = base + kSides + static_cast<std::uint32_t>(s);
                const std::uint32_t i3 = base + kSides + n;
                mi.indices.insert(mi.indices.end(), {i0, i1, i3, i0, i3, i2});
            }
        };
        auto appendSphere = [&](const std::array<double, 3>& c, double r, int rings, int sectors) {
            const std::uint32_t base = static_cast<std::uint32_t>(mi.positions.size() / 3U);
            constexpr double kPi = 3.14159265358979323846;
            for (int ir = 0; ir <= rings; ++ir) {
                const double phi = kPi * static_cast<double>(ir) / static_cast<double>(rings);
                const double sp = std::sin(phi), cp = std::cos(phi);
                for (int is = 0; is <= sectors; ++is) {
                    const double theta = 2.0 * kPi * static_cast<double>(is) / static_cast<double>(sectors);
                    mi.positions.push_back(c[0] + r * sp * std::cos(theta));
                    mi.positions.push_back(c[1] + r * cp);
                    mi.positions.push_back(c[2] + r * sp * std::sin(theta));
                }
            }
            const int stride = sectors + 1;
            for (int ir = 0; ir < rings; ++ir) {
                for (int is = 0; is < sectors; ++is) {
                    const std::uint32_t i0 = base + static_cast<std::uint32_t>(ir * stride + is);
                    const std::uint32_t i1 = i0 + 1U;
                    const std::uint32_t i2 = i0 + static_cast<std::uint32_t>(stride);
                    const std::uint32_t i3 = i2 + 1U;
                    if (ir != 0) mi.indices.insert(mi.indices.end(), {i0, i2, i1});
                    if (ir + 1 != rings) mi.indices.insert(mi.indices.end(), {i1, i2, i3});
                }
            }
        };

        if (assetKind == stucanvas::geometry::AssetKind::Mesh3d) {
            const auto& meshRec = assets.mesh3(gnode.output);
            const double* posPtr = assets.mesh3Positions(meshRec);
            const std::uint32_t* idxPtr = assets.mesh3Indices(meshRec);
            mi.positions.assign(posPtr, posPtr + static_cast<std::size_t>(meshRec.positionCount) * 3U);
            mi.indices.assign(idxPtr, idxPtr + static_cast<std::size_t>(meshRec.triangleCount) * 3U);
        } else if (assetKind == stucanvas::geometry::AssetKind::Point2d ||
                   assetKind == stucanvas::geometry::AssetKind::Point3d) {
            const auto ps = mnode ? mnode->pointStyle : stucanvas::art::PointStyle{};
            const std::array<double, 3> c = (assetKind == stucanvas::geometry::AssetKind::Point2d)
                ? std::array<double, 3>{assets.point2(gnode.output).x, assets.point2(gnode.output).y, 0.0}
                : std::array<double, 3>{assets.point3(gnode.output).x, assets.point3(gnode.output).y, assets.point3(gnode.output).z};
            if (ps.useCustomColor) {
                matInput.baseColor = ps.color;
                mi.baseColor = ps.color;
            }
            if (ps.glowIntensity > 0.0f) {
                matInput.emissive = ps.haloColor;
                matInput.emissiveIntensity = std::max(matInput.emissiveIntensity, ps.glowIntensity);
            }
            appendSphere(c, ps.radius > 0.0 ? ps.radius : 0.06, 12, 18);
        } else if (assetKind == stucanvas::geometry::AssetKind::Line2d ||
                   assetKind == stucanvas::geometry::AssetKind::Ray2d ||
                   assetKind == stucanvas::geometry::AssetKind::Segment2d ||
                   assetKind == stucanvas::geometry::AssetKind::Line3d ||
                   assetKind == stucanvas::geometry::AssetKind::Ray3d ||
                   assetKind == stucanvas::geometry::AssetKind::Segment3d ||
                   assetKind == stucanvas::geometry::AssetKind::Circle2d ||
                   assetKind == stucanvas::geometry::AssetKind::Circle3d ||
                   assetKind == stucanvas::geometry::AssetKind::Arc2d ||
                   assetKind == stucanvas::geometry::AssetKind::Arc3d) {
            const auto cs = mnode ? mnode->curveStyle : stucanvas::art::CurveStyle{};
            std::vector<std::array<double, 3>> poly;
            bool closed = false;
            if (assetKind == stucanvas::geometry::AssetKind::Line2d) {
                const auto l = assets.line2(gnode.output);
                poly = {
                    {l.origin.x - l.direction.x * cs.infiniteExtent, l.origin.y - l.direction.y * cs.infiniteExtent, 0.0},
                    {l.origin.x + l.direction.x * cs.infiniteExtent, l.origin.y + l.direction.y * cs.infiniteExtent, 0.0}};
            } else if (assetKind == stucanvas::geometry::AssetKind::Ray2d) {
                const auto r = assets.ray2(gnode.output);
                poly = {
                    {r.origin.x, r.origin.y, 0.0},
                    {r.origin.x + r.direction.x * cs.infiniteExtent, r.origin.y + r.direction.y * cs.infiniteExtent, 0.0}};
            } else if (assetKind == stucanvas::geometry::AssetKind::Segment2d) {
                const auto s = assets.segment2(gnode.output);
                poly = {{s.a.x, s.a.y, 0.0}, {s.b.x, s.b.y, 0.0}};
            } else if (assetKind == stucanvas::geometry::AssetKind::Line3d) {
                const auto l = assets.line3(gnode.output);
                poly = {
                    {l.origin.x - l.direction.x * cs.infiniteExtent, l.origin.y - l.direction.y * cs.infiniteExtent, l.origin.z - l.direction.z * cs.infiniteExtent},
                    {l.origin.x + l.direction.x * cs.infiniteExtent, l.origin.y + l.direction.y * cs.infiniteExtent, l.origin.z + l.direction.z * cs.infiniteExtent}};
            } else if (assetKind == stucanvas::geometry::AssetKind::Ray3d) {
                const auto r = assets.ray3(gnode.output);
                poly = {
                    {r.origin.x, r.origin.y, r.origin.z},
                    {r.origin.x + r.direction.x * cs.infiniteExtent, r.origin.y + r.direction.y * cs.infiniteExtent, r.origin.z + r.direction.z * cs.infiniteExtent}};
            } else if (assetKind == stucanvas::geometry::AssetKind::Segment3d) {
                const auto s = assets.segment3(gnode.output);
                poly = {{s.a.x, s.a.y, s.a.z}, {s.b.x, s.b.y, s.b.z}};
            } else if (assetKind == stucanvas::geometry::AssetKind::Circle2d) {
                const auto c = assets.circle2(gnode.output);
                closed = true;
                const std::uint32_t segs = std::max(8U, cs.curveSegments);
                for (std::uint32_t i = 0; i < segs; ++i) {
                    const double ang = 6.283185307179586 * i / segs;
                    poly.push_back({c.center.x + c.radius * std::cos(ang), c.center.y + c.radius * std::sin(ang), 0.0});
                }
            } else if (assetKind == stucanvas::geometry::AssetKind::Circle3d) {
                const auto c = assets.circle3(gnode.output);
                closed = true;
                const std::array<double, 3> ref = std::abs(c.normal.z) < 0.9 ? std::array<double, 3>{0, 0, 1} : std::array<double, 3>{1, 0, 0};
                std::array<double, 3> u{ref[1] * c.normal.z - ref[2] * c.normal.y, ref[2] * c.normal.x - ref[0] * c.normal.z, ref[0] * c.normal.y - ref[1] * c.normal.x};
                const double ul = std::sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
                u = {u[0] / ul, u[1] / ul, u[2] / ul};
                const std::array<double, 3> v{c.normal.y * u[2] - c.normal.z * u[1], c.normal.z * u[0] - c.normal.x * u[2], c.normal.x * u[1] - c.normal.y * u[0]};
                const std::uint32_t segs = std::max(8U, cs.curveSegments);
                for (std::uint32_t i = 0; i < segs; ++i) {
                    const double ang = 6.283185307179586 * i / segs;
                    const double ca = std::cos(ang), sa = std::sin(ang);
                    poly.push_back({c.center.x + c.radius * (ca * u[0] + sa * v[0]),
                                    c.center.y + c.radius * (ca * u[1] + sa * v[1]),
                                    c.center.z + c.radius * (ca * u[2] + sa * v[2])});
                }
            } else if (assetKind == stucanvas::geometry::AssetKind::Arc2d) {
                const auto a = assets.arc2(gnode.output);
                const std::uint32_t segs = std::max(8U, cs.curveSegments);
                auto wrap2 = [](double x) { double r = std::fmod(x, 6.283185307179586); return r < 0.0 ? r + 6.283185307179586 : r; };
                double sw = a.counterClockwise ? wrap2(a.endAngleRad - a.startAngleRad) : wrap2(a.startAngleRad - a.endAngleRad);
                if (sw <= 0.0) sw += 6.283185307179586;
                for (std::uint32_t i = 0; i <= segs; ++i) {
                    const double u = static_cast<double>(i) / segs;
                    const double ang = a.counterClockwise ? (a.startAngleRad + u * sw) : (a.startAngleRad - u * sw);
                    poly.push_back({a.center.x + a.radius * std::cos(ang), a.center.y + a.radius * std::sin(ang), 0.0});
                }
            } else {
                const auto a = assets.arc3(gnode.output);
                const std::uint32_t segs = std::max(8U, cs.curveSegments);
                const std::array<double, 3> v{a.normal.y * a.uAxis.z - a.normal.z * a.uAxis.y,
                                              a.normal.z * a.uAxis.x - a.normal.x * a.uAxis.z,
                                              a.normal.x * a.uAxis.y - a.normal.y * a.uAxis.x};
                for (std::uint32_t i = 0; i <= segs; ++i) {
                    const double u = static_cast<double>(i) / segs;
                    const double ang = a.startAngleRad + u * (a.endAngleRad - a.startAngleRad);
                    const double ca = std::cos(ang), sa = std::sin(ang);
                    poly.push_back({a.center.x + a.radius * (ca * a.uAxis.x + sa * v[0]),
                                    a.center.y + a.radius * (ca * a.uAxis.y + sa * v[1]),
                                    a.center.z + a.radius * (ca * a.uAxis.z + sa * v[2])});
                }
            }
            const std::size_t segCount = closed ? poly.size() : (poly.size() > 1 ? poly.size() - 1 : 0);
            for (std::size_t i = 0; i < segCount; ++i) {
                if (cs.pattern == stucanvas::art::CurvePattern::Dashed && (i % 2U == 1U)) continue;
                if (cs.pattern == stucanvas::art::CurvePattern::Dotted && (i % 3U != 0U)) continue;
                appendTubeSegment(poly[i], poly[(i + 1) % poly.size()], cs.thickness);
            }
            if ((cs.arrowHead || assetKind == stucanvas::geometry::AssetKind::Ray2d || assetKind == stucanvas::geometry::AssetKind::Ray3d) &&
                poly.size() >= 2) {
                appendSphere(poly.back(), cs.thickness * 2.2, 8, 12);
            }
        } else if (assetKind == stucanvas::geometry::AssetKind::Plane3d) {
            const auto pl = assets.plane3(gnode.output);
            const auto ps = mnode ? mnode->planeStyle : stucanvas::art::PlaneStyle{};
            const std::array<double, 3> ref = std::abs(pl.normal.z) < 0.9 ? std::array<double, 3>{0, 0, 1} : std::array<double, 3>{1, 0, 0};
            std::array<double, 3> u{ref[1] * pl.normal.z - ref[2] * pl.normal.y, ref[2] * pl.normal.x - ref[0] * pl.normal.z, ref[0] * pl.normal.y - ref[1] * pl.normal.x};
            const double ul = std::sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
            u = {u[0] / ul, u[1] / ul, u[2] / ul};
            const std::array<double, 3> v{pl.normal.y * u[2] - pl.normal.z * u[1], pl.normal.z * u[0] - pl.normal.x * u[2], pl.normal.x * u[1] - pl.normal.y * u[0]};
            const double e = ps.halfExtent;
            mi.positions = {
                pl.origin.x - e * u[0] - e * v[0], pl.origin.y - e * u[1] - e * v[1], pl.origin.z - e * u[2] - e * v[2],
                pl.origin.x + e * u[0] - e * v[0], pl.origin.y + e * u[1] - e * v[1], pl.origin.z + e * u[2] - e * v[2],
                pl.origin.x + e * u[0] + e * v[0], pl.origin.y + e * u[1] + e * v[1], pl.origin.z + e * u[2] + e * v[2],
                pl.origin.x - e * u[0] + e * v[0], pl.origin.y - e * u[1] + e * v[1], pl.origin.z - e * u[2] + e * v[2]};
            mi.indices = {0, 1, 2, 0, 2, 3};
        } else if (assetKind == stucanvas::geometry::AssetKind::Patch3d) {
            const auto pat = assets.patch3(gnode.output);
            mi.positions = {
                pat.p0.x, pat.p0.y, pat.p0.z, pat.p1.x, pat.p1.y, pat.p1.z,
                pat.p2.x, pat.p2.y, pat.p2.z, pat.p3.x, pat.p3.y, pat.p3.z};
            mi.indices = {0, 1, 2, 0, 2, 3};
        } else if (assetKind == stucanvas::geometry::AssetKind::PointCloud2d ||
                   assetKind == stucanvas::geometry::AssetKind::PointCloud3d) {
            const auto ps = mnode ? mnode->pointStyle : stucanvas::art::PointStyle{};
            const double r = ps.radius > 0.0 ? ps.radius : 0.03;
            if (ps.useCustomColor) {
                matInput.baseColor = ps.color;
                mi.baseColor = ps.color;
            }
            if (ps.glowIntensity > 0.0f) {
                matInput.emissive = ps.haloColor;
                matInput.emissiveIntensity = std::max(matInput.emissiveIntensity, ps.glowIntensity);
            }
            if (assetKind == stucanvas::geometry::AssetKind::PointCloud2d) {
                const auto& cloud = assets.pointCloud2(gnode.output);
                const auto* pts = assets.pointCloud2Points(cloud);
                mi.positions.reserve(static_cast<std::size_t>(cloud.count) * 77U * 3U);
                mi.indices.reserve(static_cast<std::size_t>(cloud.count) * 360U);
                for (std::uint32_t i = 0; i < cloud.count; ++i) {
                    appendSphere({pts[i].x, pts[i].y, 0.0}, r, 6, 10);
                }
            } else {
                const auto& cloud = assets.pointCloud3(gnode.output);
                const auto* pts = assets.pointCloud3Points(cloud);
                mi.positions.reserve(static_cast<std::size_t>(cloud.count) * 77U * 3U);
                mi.indices.reserve(static_cast<std::size_t>(cloud.count) * 360U);
                for (std::uint32_t i = 0; i < cloud.count; ++i) {
                    appendSphere({pts[i].x, pts[i].y, pts[i].z}, r, 6, 10);
                }
            }
        } else {
            throw std::runtime_error("GraphicsHub::renderGeometryScene3D: unsupported geometry AssetKind");
        }

        scene.meshes.push_back(std::move(mi));
        task.artMeshMaterials.push_back(matInput);
    }

    const auto& artLights = art.lights();
    task.artLights.reserve(artLights.size());
    for (const auto& l : artLights) {
        filament_bridge::FilamentLightInput li{};
        li.kind = static_cast<std::uint8_t>(l.kind);
        li.position = l.position;
        li.direction = l.direction;
        li.color = l.color;
        li.intensity = l.intensity;
        li.falloff = l.falloff;
        li.spotInnerConeRad = l.spotInnerConeRad;
        li.spotOuterConeRad = l.spotOuterConeRad;
        li.castShadows = l.castShadows;
        li.studioSpace = l.studioSpace;
        task.artLights.push_back(li);
    }

    const auto& env = art.environment();
    task.artEnvironment.skyColor = env.skyColor;
    task.artEnvironment.skyAlpha = env.skyAlpha;
    task.artEnvironment.horizonColor = env.horizonColor;
    task.artEnvironment.groundColor = env.groundColor;
    task.artEnvironment.ambientColor = env.ambientColor;
    task.artEnvironment.iblIntensity = env.iblIntensity;
    task.artEnvironment.iblRotationRad = env.iblRotationRad;

    task.scene3d = std::move(scene);
    impl_->pendingTasks.push_back(std::move(task));
    return target;
}

GpuImageHandle GraphicsHub::Impl::dispatchCyclesScene3D(
    std::uint32_t width,
    std::uint32_t height,
    const stucanvas::geometry::GeometryGraph& geometry,
    const stucanvas::art::ArtStore& art,
    const ArtScene3DConfig& config) {
    if (width == 0 || height == 0) {
        throw std::runtime_error("GraphicsHub::drawScene3D(Cycles): invalid arguments");
    }
    const GpuImageHandle target = acquirePooledImage(width, height, 1);

    auto fnv1a64 = [](const void* data, std::size_t bytes, std::uint64_t seed = 14695981039346656037ULL) noexcept {
        const auto* p = static_cast<const std::uint8_t*>(data);
        std::uint64_t h = seed;
        for (std::size_t i = 0; i < bytes; ++i) {
            h ^= static_cast<std::uint64_t>(p[i]);
            h *= 1099511628211ULL;
        }
        return h;
    };

    std::vector<cycles_ipc::TextureRecord> texRecs;
    std::vector<std::uint8_t> texBlob;
    std::unordered_map<std::uint32_t, std::int32_t> texMap;
    auto resolveTex = [&](std::uint32_t texId) -> std::int32_t {
        if (texId == 0) return -1;
        if (auto it = texMap.find(texId); it != texMap.end()) return it->second;
        const auto* t = art.findTexture(texId);
        if (t == nullptr) return -1;
        const auto idx = static_cast<std::int32_t>(texRecs.size());
        cycles_ipc::TextureRecord tr{};
        tr.width = t->width;
        tr.height = t->height;
        tr.format = static_cast<std::uint8_t>(t->format);

        const std::uint8_t* rawPtr = nullptr;
        std::size_t rawBytes = 0;
        if (t->format == stucanvas::art::TextureFormat::Float32Rgba) {
            rawBytes = t->floatPixels.size() * sizeof(float);
            rawPtr = reinterpret_cast<const std::uint8_t*>(t->floatPixels.data());
        } else {
            rawBytes = t->rgbaBytes.size();
            rawPtr = t->rgbaBytes.data();
        }

        std::uint64_t th = t->contentHash;
        if (th == 0) {
            th = fnv1a64(&tr.width, sizeof(tr.width));
            th = fnv1a64(&tr.height, sizeof(tr.height), th);
            th = fnv1a64(&tr.format, sizeof(tr.format), th);
            th = fnv1a64(&rawBytes, sizeof(rawBytes), th);
            if (rawBytes > 0 && rawPtr != nullptr) {
                th = fnv1a64(rawPtr, rawBytes, th);
            }
        }
        tr.contentHash = th;

        // Only serialize pixel payload the first time this worker sees this texture hash
        if (rawBytes > 0 && rawPtr != nullptr && cyclesSentTextureHashes.insert(th).second) {
            tr.dataOffset = texBlob.size();
            tr.dataBytes = rawBytes;
            texBlob.insert(texBlob.end(), rawPtr, rawPtr + rawBytes);
        } else {
            tr.dataOffset = 0;
            tr.dataBytes = 0;
        }
        texRecs.push_back(tr);
        texMap.emplace(texId, idx);
        return idx;
    };

    std::vector<cycles_ipc::MaterialRecord> matRecs;
    std::vector<cycles_ipc::MeshRecord> meshRecs;
    std::vector<float> posBlob;
    std::vector<std::uint32_t> idxBlob;
    std::vector<cycles_ipc::InstanceRecord> instRecs;
    std::vector<cycles_ipc::VolumeMaterialRecord> volMatRecs;
    std::vector<cycles_ipc::VolumeRecord> volRecs;
    std::vector<float> volBlob;
    std::unordered_map<std::uint32_t, std::uint32_t> geomMap;

    {
        std::vector<std::uint32_t> evalTargets;
        evalTargets.reserve(config.items.size());
        for (const auto& item : config.items) {
            evalTargets.push_back(item.geometryNodeId);
        }
        geometry.evaluate(evalTargets);
    }
    const auto& assets = geometry.assets();
    for (const auto& item : config.items) {
        const auto& gnode = geometry.node(item.geometryNodeId);
        if (gnode.outputTag == stucanvas::geometry::AssetKind::Volume3d) {
            const auto& vrec = assets.volume3(gnode.output);
            const float* dPtr = assets.volume3Density(vrec);
            if (vrec.width == 0 || vrec.height == 0 || vrec.depth == 0 || dPtr == nullptr) {
                continue;
            }
            const std::uint32_t matId =
                (item.overrideMaterialId != 0)
                    ? item.overrideMaterialId
                    : (gnode.artMaterialId != 0 ? gnode.artMaterialId : art.boundMaterialForGeometry(item.geometryNodeId));
            cycles_ipc::VolumeMaterialRecord vmr{};
            if (const auto* vm = art.findVolumeMaterial(matId); vm != nullptr) {
                for (int c = 0; c < 4; ++c) vmr.scatteringColor[c] = vm->scatteringColor[static_cast<std::size_t>(c)];
                for (int c = 0; c < 3; ++c) vmr.absorptionColor[c] = vm->absorptionColor[static_cast<std::size_t>(c)];
                vmr.densityScale = vm->densityScale;
                vmr.anisotropy = vm->anisotropy;
                vmr.emissionStrength = vm->emissionStrength;
                for (int c = 0; c < 3; ++c) vmr.emissionColor[c] = vm->emissionColor[static_cast<std::size_t>(c)];
                vmr.blackbodyIntensity = vm->blackbodyIntensity;
                for (int c = 0; c < 3; ++c) vmr.blackbodyTint[c] = vm->blackbodyTint[static_cast<std::size_t>(c)];
                vmr.temperatureScale = vm->temperatureScale;
                vmr.stepSize = vm->stepSize;
            }
            const auto vmIdx = static_cast<std::uint32_t>(volMatRecs.size());
            volMatRecs.push_back(vmr);

            cycles_ipc::VolumeRecord vr{};
            vr.width = vrec.width;
            vr.height = vrec.height;
            vr.depth = vrec.depth;
            vr.volumeMaterialIdx = vmIdx;
            vr.boundsMin[0] = static_cast<float>(vrec.boundsMin.x);
            vr.boundsMin[1] = static_cast<float>(vrec.boundsMin.y);
            vr.boundsMin[2] = static_cast<float>(vrec.boundsMin.z);
            vr.boundsMax[0] = static_cast<float>(vrec.boundsMax.x);
            vr.boundsMax[1] = static_cast<float>(vrec.boundsMax.y);
            vr.boundsMax[2] = static_cast<float>(vrec.boundsMax.z);
            for (int c = 0; c < 16; ++c) {
                vr.modelMatrixCols[c] = static_cast<float>(item.modelMatrix.cols[static_cast<std::size_t>(c)]);
            }
            vr.contentHash = vrec.contentHash;
            vr.densityOffset = volBlob.size() * sizeof(float);
            if (vrec.fieldKind == stucanvas::geometry::VolumeFieldKind::LevelSet) {
                const float band = static_cast<float>(std::max(1e-4, vrec.voxelSize * 2.0));
                volBlob.reserve(volBlob.size() + vrec.voxelCount);
                for (std::uint32_t k = 0; k < vrec.voxelCount; ++k) {
                    const float sdf = dPtr[k];
                    volBlob.push_back(std::clamp(1.0f - sdf / band, 0.0f, 1.0f));
                }
            } else {
                volBlob.insert(volBlob.end(), dPtr, dPtr + vrec.voxelCount);
            }
            if (const float* tPtr = assets.volume3Temperature(vrec); tPtr != nullptr) {
                vr.hasTemperature = 1U;
                vr.temperatureOffset = volBlob.size() * sizeof(float);
                volBlob.insert(volBlob.end(), tPtr, tPtr + vrec.voxelCount);
            }
            if (const float* fPtr = assets.volume3Flame(vrec); fPtr != nullptr) {
                vr.hasFlame = 1U;
                vr.flameOffset = volBlob.size() * sizeof(float);
                volBlob.insert(volBlob.end(), fPtr, fPtr + vrec.voxelCount);
            }
            volRecs.push_back(vr);
            continue;
        }
        std::uint32_t meshIdx = 0;
        if (auto it = geomMap.find(item.geometryNodeId); it != geomMap.end()) {
            meshIdx = it->second;
        } else {
            const auto& meshRec = assets.mesh3(gnode.output);
            const double* pPtr = assets.mesh3Positions(meshRec);
            const std::uint32_t* iPtr = assets.mesh3Indices(meshRec);
            meshIdx = static_cast<std::uint32_t>(meshRecs.size());

            cycles_ipc::MeshRecord mr{};
            const std::size_t pCount = static_cast<std::size_t>(meshRec.positionCount) * 3U;
            const std::size_t iCount = static_cast<std::size_t>(meshRec.triangleCount) * 3U;
            std::uint64_t mh = fnv1a64(&meshRec.positionCount, sizeof(meshRec.positionCount));
            mh = fnv1a64(&meshRec.triangleCount, sizeof(meshRec.triangleCount), mh);
            mh = fnv1a64(pPtr, pCount * sizeof(double), mh);
            mh = fnv1a64(iPtr, iCount * sizeof(std::uint32_t), mh);
            mr.contentHash = mh;

            // Only serialize vertex/index payload the first time this worker sees this mesh hash
            if (cyclesSentMeshHashes.insert(mh).second) {
                mr.vertexCount = meshRec.positionCount;
                mr.triangleCount = meshRec.triangleCount;
                mr.positionsOffset = posBlob.size() * sizeof(float);
                mr.indicesOffset = idxBlob.size() * sizeof(std::uint32_t);
                for (std::size_t k = 0; k < pCount; ++k) {
                    posBlob.push_back(static_cast<float>(pPtr[k]));
                }
                idxBlob.insert(idxBlob.end(), iPtr, iPtr + iCount);
            } else {
                mr.vertexCount = 0;
                mr.triangleCount = 0;
                mr.positionsOffset = 0;
                mr.indicesOffset = 0;
            }
            meshRecs.push_back(mr);
            geomMap.emplace(item.geometryNodeId, meshIdx);
        }

        const std::uint32_t matId =
            (item.overrideMaterialId != 0)
                ? item.overrideMaterialId
                : (gnode.artMaterialId != 0 ? gnode.artMaterialId : art.boundMaterialForGeometry(item.geometryNodeId));
        cycles_ipc::MaterialRecord matRec{};
        if (const auto* mn = art.findMaterial(matId); mn != nullptr) {
            for (int c = 0; c < 4; ++c) matRec.baseColor[c] = mn->baseColor[static_cast<std::size_t>(c)];
            matRec.metallic = mn->metallic;
            matRec.roughness = mn->roughness;
            matRec.ior = mn->ior;
            for (int c = 0; c < 3; ++c) matRec.emissive[c] = mn->emissive[static_cast<std::size_t>(c)];
            matRec.emissiveIntensity = mn->emissiveIntensity;
            matRec.clearCoat = mn->clearCoat;
            matRec.clearCoatRoughness = mn->clearCoatRoughness;
            for (int c = 0; c < 3; ++c) matRec.sheenColor[c] = mn->sheenColor[static_cast<std::size_t>(c)];
            matRec.sheenRoughness = mn->sheenRoughness;
            matRec.anisotropy = mn->anisotropy;
            matRec.normalScale = mn->normalScale;
            matRec.uvScale[0] = mn->uvScaleX;
            matRec.uvScale[1] = mn->uvScaleY;
            matRec.baseColorTexIdx = resolveTex(mn->baseColorMapId);
            matRec.normalTexIdx = resolveTex(mn->normalMapId);
            matRec.mrTexIdx = resolveTex(mn->metallicRoughnessMapId);
        }
        const auto matIdx = static_cast<std::uint32_t>(matRecs.size());
        matRecs.push_back(matRec);

        cycles_ipc::InstanceRecord inst{};
        inst.meshIdx = meshIdx;
        inst.materialIdx = matIdx;
        for (int c = 0; c < 16; ++c) {
            inst.modelMatrixCols[c] = static_cast<float>(item.modelMatrix.cols[static_cast<std::size_t>(c)]);
        }
        instRecs.push_back(inst);
    }

    std::vector<cycles_ipc::LightRecord> lightRecs;
    for (const auto& l : art.lights()) {
        cycles_ipc::LightRecord lr{};
        lr.kind = static_cast<std::uint8_t>(l.kind);
        for (int c = 0; c < 3; ++c) {
            lr.position[c] = static_cast<float>(l.position[static_cast<std::size_t>(c)]);
            lr.direction[c] = static_cast<float>(l.direction[static_cast<std::size_t>(c)]);
            lr.color[c] = l.color[static_cast<std::size_t>(c)];
        }
        // Normalize Filament lux/cd scale into physical Cycles strength
        lr.intensity = (l.kind == stucanvas::art::LightKind::Directional)
            ? static_cast<float>(std::max(0.5, l.intensity * 0.000025))
            : static_cast<float>(std::max(1.0, l.intensity * 0.00025));
        lr.spotInnerConeRad = l.spotInnerConeRad;
        lr.spotOuterConeRad = l.spotOuterConeRad;
        lightRecs.push_back(lr);
    }

    const std::size_t headerTableBytes =
        texRecs.size() * sizeof(cycles_ipc::TextureRecord) +
        matRecs.size() * sizeof(cycles_ipc::MaterialRecord) +
        meshRecs.size() * sizeof(cycles_ipc::MeshRecord) +
        instRecs.size() * sizeof(cycles_ipc::InstanceRecord) +
        lightRecs.size() * sizeof(cycles_ipc::LightRecord) +
        volMatRecs.size() * sizeof(cycles_ipc::VolumeMaterialRecord) +
        volRecs.size() * sizeof(cycles_ipc::VolumeRecord);
    const std::size_t posOffset = headerTableBytes;
    const std::size_t posBytes = posBlob.size() * sizeof(float);
    const std::size_t idxOffset = posOffset + posBytes;
    const std::size_t idxBytes = idxBlob.size() * sizeof(std::uint32_t);
    const std::size_t texOffset = idxOffset + idxBytes;
    const std::size_t volOffset = texOffset + texBlob.size();
    const std::size_t volBytes = volBlob.size() * sizeof(float);
    const std::size_t totalSceneBytes = std::max<std::size_t>(64U, volOffset + volBytes);

    for (auto& mr : meshRecs) {
        if (mr.vertexCount > 0 || mr.triangleCount > 0) {
            mr.positionsOffset += posOffset;
            mr.indicesOffset += idxOffset;
        }
    }
    for (auto& tr : texRecs) {
        if (tr.dataBytes > 0) {
            tr.dataOffset += texOffset;
        }
    }
    for (auto& vr : volRecs) {
        vr.densityOffset += volOffset;
        if (vr.hasTemperature) vr.temperatureOffset += volOffset;
        if (vr.hasFlame) vr.flameOffset += volOffset;
    }

    const int sceneFd = ::memfd_create("sc_cycles_scene", MFD_CLOEXEC);
    if (sceneFd < 0 || ::ftruncate(sceneFd, static_cast<off_t>(totalSceneBytes)) != 0) {
        if (sceneFd >= 0) ::close(sceneFd);
        throw std::runtime_error("GraphicsHub::renderCyclesScene3D: memfd_create failed");
    }
    void* sceneMap = ::mmap(nullptr, totalSceneBytes, PROT_READ | PROT_WRITE, MAP_SHARED, sceneFd, 0);
    if (sceneMap == MAP_FAILED) {
        ::close(sceneFd);
        throw std::runtime_error("GraphicsHub::renderCyclesScene3D: mmap failed");
    }
    {
        auto* dst = static_cast<std::uint8_t*>(sceneMap);
        std::size_t cur = 0;
        auto writeVec = [&](const void* src, std::size_t n) {
            if (n > 0) {
                std::memcpy(dst + cur, src, n);
                cur += n;
            }
        };
        writeVec(texRecs.data(), texRecs.size() * sizeof(cycles_ipc::TextureRecord));
        writeVec(matRecs.data(), matRecs.size() * sizeof(cycles_ipc::MaterialRecord));
        writeVec(meshRecs.data(), meshRecs.size() * sizeof(cycles_ipc::MeshRecord));
        writeVec(instRecs.data(), instRecs.size() * sizeof(cycles_ipc::InstanceRecord));
        writeVec(lightRecs.data(), lightRecs.size() * sizeof(cycles_ipc::LightRecord));
        writeVec(volMatRecs.data(), volMatRecs.size() * sizeof(cycles_ipc::VolumeMaterialRecord));
        writeVec(volRecs.data(), volRecs.size() * sizeof(cycles_ipc::VolumeRecord));
        writeVec(posBlob.data(), posBytes);
        writeVec(idxBlob.data(), idxBytes);
        writeVec(texBlob.data(), texBlob.size());
        writeVec(volBlob.data(), volBytes);
        ::munmap(sceneMap, totalSceneBytes);
    }

    Impl::PendingTask task{};
    task.kind = Impl::PendingTask::Kind::RenderCycles3D;
    task.target = target;
    task.cyclesSceneFd = Impl::wrapFd(sceneFd);
    task.assignedTimeline = ++nextTimelineVal;

    auto& h = task.cyclesHeader;
    h.magic = cycles_ipc::kIpcMagic;
    h.version = cycles_ipc::kIpcVersion;
    h.width = width;
    h.height = height;
    h.samples = std::max(1U, config.rayTraceSamples);
    h.maxBounces = std::max(1U, config.rayTraceMaxBounces);
    h.deviceKind = static_cast<std::uint8_t>(cycles_ipc::DeviceKind::Auto);
    h.useDenoise = config.rayTraceDenoise ? 1U : 0U;
    h.volumeMaterialCount = static_cast<std::uint32_t>(volMatRecs.size());
    h.volumeCount = static_cast<std::uint32_t>(volRecs.size());
    h.exposure = 1.0f;
    h.cameraEye[0] = config.camera.eye.x;
    h.cameraEye[1] = config.camera.eye.y;
    h.cameraEye[2] = config.camera.eye.z;
    h.cameraTarget[0] = config.camera.target.x;
    h.cameraTarget[1] = config.camera.target.y;
    h.cameraTarget[2] = config.camera.target.z;
    h.cameraUp[0] = config.camera.up.x;
    h.cameraUp[1] = config.camera.up.y;
    h.cameraUp[2] = config.camera.up.z;
    h.fovDegrees = config.camera.fovDegrees;
    const auto& env = art.environment();
    for (int c = 0; c < 3; ++c) {
        h.envSkyColor[c] = env.skyColor[static_cast<std::size_t>(c)];
        h.envHorizonColor[c] = env.horizonColor[static_cast<std::size_t>(c)];
        h.envGroundColor[c] = env.groundColor[static_cast<std::size_t>(c)];
    }
    h.envIblIntensity = std::max(0.4f, env.iblIntensity / 50000.0f);
    for (int c = 0; c < 4; ++c) {
        h.clearColor[c] = config.clearColor[static_cast<std::size_t>(c)];
    }
    h.textureCount = static_cast<std::uint32_t>(texRecs.size());
    h.materialCount = static_cast<std::uint32_t>(matRecs.size());
    h.meshCount = static_cast<std::uint32_t>(meshRecs.size());
    h.instanceCount = static_cast<std::uint32_t>(instRecs.size());
    h.lightCount = static_cast<std::uint32_t>(lightRecs.size());
    h.sceneMemfdBytes = totalSceneBytes;
    h.outputMemfdBytes = static_cast<std::uint64_t>(width) * height * 4U;

    pendingTasks.push_back(std::move(task));
    return target;
}

GpuImageHandle GraphicsHub::Impl::dispatchLuisaScene3D(
    std::uint32_t width,
    std::uint32_t height,
    const stucanvas::geometry::GeometryGraph& geometry,
    const stucanvas::art::ArtStore& art,
    const ArtScene3DConfig& config) {
    if (width == 0 || height == 0) {
        throw std::runtime_error("GraphicsHub::drawScene3D(LuisaRender): invalid arguments");
    }
    const GpuImageHandle target = acquirePooledImage(width, height, 1);

    {
        std::vector<std::uint32_t> evalTargets;
        evalTargets.reserve(config.items.size());
        for (const auto& item : config.items) {
            evalTargets.push_back(item.geometryNodeId);
        }
        geometry.evaluate(evalTargets);
    }

    Impl::PendingTask::LuisaScenePayload payload{};
    payload.width = width;
    payload.height = height;
    payload.samples = std::max(1U, config.rayTraceSamples);
    payload.maxBounces = std::max(1U, config.rayTraceMaxBounces);
    payload.denoise = config.rayTraceDenoise;
    payload.cameraEye = {
        static_cast<float>(config.camera.eye.x),
        static_cast<float>(config.camera.eye.y),
        static_cast<float>(config.camera.eye.z),
    };
    payload.cameraTarget = {
        static_cast<float>(config.camera.target.x),
        static_cast<float>(config.camera.target.y),
        static_cast<float>(config.camera.target.z),
    };
    payload.cameraUp = {
        static_cast<float>(config.camera.up.x),
        static_cast<float>(config.camera.up.y),
        static_cast<float>(config.camera.up.z),
    };
    payload.fovDeg = config.camera.fovDegrees;
    payload.clearColor = config.clearColor;

    auto fnv1a64 = [](const void* data, std::size_t bytes, std::uint64_t seed = 14695981039346656037ULL) noexcept {
        const auto* p = static_cast<const std::uint8_t*>(data);
        std::uint64_t h = seed;
        for (std::size_t i = 0; i < bytes; ++i) {
            h ^= static_cast<std::uint64_t>(p[i]);
            h *= 1099511628211ULL;
        }
        return h;
    };

    std::unordered_map<std::uint32_t, std::int32_t> texMap;
    auto resolveTexture = [&](std::uint32_t texId) -> std::int32_t {
        if (texId == 0) return -1;
        if (auto it = texMap.find(texId); it != texMap.end()) return it->second;
        const auto* t = art.findTexture(texId);
        if (t == nullptr) return -1;
        const auto idx = static_cast<std::int32_t>(payload.textures.size());
        Impl::PendingTask::LuisaTextureStorage ts{};
        ts.width = t->width;
        ts.height = t->height;
        ts.format = (t->format == stucanvas::art::TextureFormat::Float32Rgba) ? 1U : 0U;
        ts.srgb = (t->format == stucanvas::art::TextureFormat::Rgba8Srgb) ? 1U : 0U;
        ts.wrapU = static_cast<std::uint8_t>(t->wrapU);
        ts.wrapV = static_cast<std::uint8_t>(t->wrapV);
        ts.filter = (t->minFilter == stucanvas::art::TextureFilter::Nearest) ? 0U : 1U;

        const std::uint8_t* rawPtr = nullptr;
        std::size_t rawBytes = 0;
        if (t->format == stucanvas::art::TextureFormat::Float32Rgba) {
            rawBytes = t->floatPixels.size() * sizeof(float);
            rawPtr = reinterpret_cast<const std::uint8_t*>(t->floatPixels.data());
        } else {
            rawBytes = t->rgbaBytes.size();
            rawPtr = t->rgbaBytes.data();
        }
        std::uint64_t th = t->contentHash;
        if (th == 0) {
            th = fnv1a64(&ts.width, sizeof(ts.width));
            th = fnv1a64(&ts.height, sizeof(ts.height), th);
            th = fnv1a64(&ts.format, sizeof(ts.format), th);
            th = fnv1a64(&rawBytes, sizeof(rawBytes), th);
            if (rawBytes > 0 && rawPtr != nullptr) {
                th = fnv1a64(rawPtr, rawBytes, th);
            }
        }
        ts.contentHash = th;
        // Only copy pixel payload the first time LuisaRender sees this texture hash
        if (rawBytes > 0 && rawPtr != nullptr && luisaSentTextureHashes.insert(th).second) {
            ts.bytes.assign(rawPtr, rawPtr + rawBytes);
        }
        payload.textures.push_back(std::move(ts));
        texMap.emplace(texId, idx);
        return idx;
    };

    std::unordered_map<std::uint32_t, std::uint32_t> matMap;
    auto resolveMaterial = [&](std::uint32_t matId) -> std::uint32_t {
        if (auto it = matMap.find(matId); it != matMap.end()) {
            return it->second;
        }
        StucanvasLuisaMaterialDesc mdesc{};
        mdesc.baseColor[0] = 0.8f;
        mdesc.baseColor[1] = 0.8f;
        mdesc.baseColor[2] = 0.85f;
        mdesc.baseColor[3] = 1.0f;
        mdesc.roughness = 0.45f;
        mdesc.ior = 1.5f;
        mdesc.normalScale = 1.0f;
        mdesc.baseColorTexIdx = -1;
        mdesc.normalTexIdx = -1;
        mdesc.metallicRoughnessTexIdx = -1;
        mdesc.aoTexIdx = -1;
        mdesc.emissiveTexIdx = -1;
        mdesc.doubleSided = 1;
        mdesc.remapRoughness = 1;
        mdesc.mappingMode = static_cast<std::uint8_t>(stucanvas::art::TextureMappingMode::TriplanarSmart);
        mdesc.triplanarSharpness = 6.0f;
        mdesc.uvScaleX = 1.0f;
        mdesc.uvScaleY = 1.0f;

        if (const auto* lm = art.findLuisaMaterial(matId); lm != nullptr) {
            for (int c = 0; c < 4; ++c) mdesc.baseColor[c] = lm->baseColor[static_cast<std::size_t>(c)];
            mdesc.metallic = lm->metallic;
            mdesc.roughness = lm->roughness;
            mdesc.ior = lm->ior;
            for (int c = 0; c < 3; ++c) mdesc.emissive[c] = lm->emissive[static_cast<std::size_t>(c)];
            mdesc.emissiveIntensity = lm->emissiveIntensity;
            mdesc.normalScale = lm->normalScale;
            mdesc.clearCoat = lm->clearCoat;
            mdesc.clearCoatRoughness = lm->clearCoatRoughness;
            for (int c = 0; c < 3; ++c) mdesc.sheenColor[c] = lm->sheenColor[static_cast<std::size_t>(c)];
            mdesc.sheenRoughness = lm->sheenRoughness;
            mdesc.anisotropy = lm->anisotropy;
            mdesc.specularTransmission = lm->specularTransmission;
            mdesc.diffuseTransmission = lm->diffuseTransmission;
            mdesc.specularTint = lm->specularTint;
            mdesc.sheenTint = lm->sheenTint;
            mdesc.flatness = lm->flatness;
            mdesc.baseColorTexIdx = resolveTexture(lm->baseColorMapId);
            mdesc.normalTexIdx = resolveTexture(lm->normalMapId);
            mdesc.metallicRoughnessTexIdx = resolveTexture(lm->metallicRoughnessMapId);
            mdesc.aoTexIdx = resolveTexture(lm->aoMapId);
            mdesc.emissiveTexIdx = resolveTexture(lm->emissiveMapId);
            mdesc.surfaceModel = static_cast<std::uint8_t>(lm->surfaceModel);
            mdesc.thin = lm->thin ? 1U : 0U;
            mdesc.remapRoughness = lm->remapRoughness ? 1U : 0U;
            mdesc.doubleSided = lm->doubleSided ? 1U : 0U;
            mdesc.mappingMode = static_cast<std::uint8_t>(lm->mappingMode);
            mdesc.triplanarSharpness = lm->triplanarSharpness;
            mdesc.uvScaleX = lm->uvScaleX;
            mdesc.uvScaleY = lm->uvScaleY;
            mdesc.uvOffsetX = lm->uvOffsetX;
            mdesc.uvOffsetY = lm->uvOffsetY;
            mdesc.uvRotationRad = lm->uvRotationRad;
        } else if (const auto* fm = art.findMaterial(matId); fm != nullptr) {
            for (int c = 0; c < 4; ++c) mdesc.baseColor[c] = fm->baseColor[static_cast<std::size_t>(c)];
            mdesc.metallic = fm->metallic;
            mdesc.roughness = fm->roughness;
            mdesc.ior = fm->ior;
            for (int c = 0; c < 3; ++c) mdesc.emissive[c] = fm->emissive[static_cast<std::size_t>(c)];
            mdesc.emissiveIntensity = fm->emissiveIntensity;
            mdesc.normalScale = fm->normalScale;
            mdesc.clearCoat = fm->clearCoat;
            mdesc.clearCoatRoughness = fm->clearCoatRoughness;
            for (int c = 0; c < 3; ++c) mdesc.sheenColor[c] = fm->sheenColor[static_cast<std::size_t>(c)];
            mdesc.sheenRoughness = fm->sheenRoughness;
            mdesc.anisotropy = fm->anisotropy;
            mdesc.baseColorTexIdx = resolveTexture(fm->baseColorMapId);
            mdesc.normalTexIdx = resolveTexture(fm->normalMapId);
            mdesc.metallicRoughnessTexIdx = resolveTexture(fm->metallicRoughnessMapId);
            mdesc.aoTexIdx = resolveTexture(fm->aoMapId);
            mdesc.emissiveTexIdx = resolveTexture(fm->emissiveMapId);
            mdesc.doubleSided = fm->doubleSided ? 1U : 0U;
            mdesc.mappingMode = static_cast<std::uint8_t>(fm->mappingMode);
            mdesc.triplanarSharpness = fm->triplanarSharpness;
            mdesc.uvScaleX = fm->uvScaleX;
            mdesc.uvScaleY = fm->uvScaleY;
            mdesc.uvOffsetX = fm->uvOffsetX;
            mdesc.uvOffsetY = fm->uvOffsetY;
            mdesc.uvRotationRad = fm->uvRotationRad;
        }

        const auto idx = static_cast<std::uint32_t>(payload.materials.size());
        payload.materials.push_back(mdesc);
        matMap.emplace(matId, idx);
        return idx;
    };

    const auto& assets = geometry.assets();
    std::unordered_map<std::uint64_t, std::uint32_t> meshMap;
    for (const auto& item : config.items) {
        const auto& gnode = geometry.node(item.geometryNodeId);
        std::uint32_t matId = item.overrideMaterialId;
        if (matId == 0) {
            matId = (gnode.artMaterialId != 0) ? gnode.artMaterialId : art.boundMaterialForGeometry(item.geometryNodeId);
        }
        if (gnode.outputTag == stucanvas::geometry::AssetKind::Volume3d) {
            const auto& vrec = assets.volume3(gnode.output);
            const float* dPtr = assets.volume3Density(vrec);
            if (vrec.width == 0 || vrec.height == 0 || vrec.depth == 0 || dPtr == nullptr) {
                continue;
            }
            Impl::PendingTask::LuisaVolumeStorage vs{};
            vs.desc.width = vrec.width;
            vs.desc.height = vrec.height;
            vs.desc.depth = vrec.depth;
            vs.desc.boundsMin[0] = static_cast<float>(vrec.boundsMin.x);
            vs.desc.boundsMin[1] = static_cast<float>(vrec.boundsMin.y);
            vs.desc.boundsMin[2] = static_cast<float>(vrec.boundsMin.z);
            vs.desc.boundsMax[0] = static_cast<float>(vrec.boundsMax.x);
            vs.desc.boundsMax[1] = static_cast<float>(vrec.boundsMax.y);
            vs.desc.boundsMax[2] = static_cast<float>(vrec.boundsMax.z);
            for (int r = 0; r < 4; ++r) {
                for (int c = 0; c < 4; ++c) {
                    vs.desc.modelMatrixRowMajor[r * 4 + c] =
                        static_cast<float>(item.modelMatrix.cols[static_cast<std::size_t>(c * 4 + r)]);
                }
            }
            // Affine inverse (rotation/scale + translation)
            {
                const float* m = vs.desc.modelMatrixRowMajor;
                const float a00 = m[0], a01 = m[1], a02 = m[2];
                const float a10 = m[4], a11 = m[5], a12 = m[6];
                const float a20 = m[8], a21 = m[9], a22 = m[10];
                const float det =
                    a00 * (a11 * a22 - a12 * a21) -
                    a01 * (a10 * a22 - a12 * a20) +
                    a02 * (a10 * a21 - a11 * a20);
                float* inv = vs.desc.invModelMatrixRowMajor;
                if (std::abs(det) > 1e-8f) {
                    const float idet = 1.0f / det;
                    inv[0] = (a11 * a22 - a12 * a21) * idet;
                    inv[1] = (a02 * a21 - a01 * a22) * idet;
                    inv[2] = (a01 * a12 - a02 * a11) * idet;
                    inv[4] = (a12 * a20 - a10 * a22) * idet;
                    inv[5] = (a00 * a22 - a02 * a20) * idet;
                    inv[6] = (a02 * a10 - a00 * a12) * idet;
                    inv[8] = (a10 * a21 - a11 * a20) * idet;
                    inv[9] = (a01 * a20 - a00 * a21) * idet;
                    inv[10] = (a00 * a11 - a01 * a10) * idet;
                    inv[3] = -(inv[0] * m[3] + inv[1] * m[7] + inv[2] * m[11]);
                    inv[7] = -(inv[4] * m[3] + inv[5] * m[7] + inv[6] * m[11]);
                    inv[11] = -(inv[8] * m[3] + inv[9] * m[7] + inv[10] * m[11]);
                } else {
                    inv[0] = inv[5] = inv[10] = inv[15] = 1.0f;
                }
                inv[12] = inv[13] = inv[14] = 0.0f;
                inv[15] = 1.0f;
            }
            vs.desc.contentHash = vrec.contentHash;
            stucanvas::art::VolumeMaterialNode vm{};
            if (const auto* foundVm = art.findVolumeMaterial(matId); foundVm != nullptr) {
                vm = *foundVm;
            }
            for (int c = 0; c < 3; ++c) {
                vs.desc.scatteringColor[c] = vm.scatteringColor[static_cast<std::size_t>(c)];
                vs.desc.absorptionColor[c] = vm.absorptionColor[static_cast<std::size_t>(c)];
                vs.desc.emissionColor[c] = vm.emissionColor[static_cast<std::size_t>(c)];
            }
            vs.desc.densityScale = vm.densityScale;
            vs.desc.anisotropy = vm.anisotropy;
            vs.desc.emissionStrength = vm.emissionStrength;
            vs.desc.blackbodyIntensity = vm.blackbodyIntensity;

            const float* tPtr = assets.volume3Temperature(vrec);
            const float* fPtr = assets.volume3Flame(vrec);
            const float band = static_cast<float>(std::max(1e-4, vrec.voxelSize * 2.0));
            vs.voxelsRgba.resize(static_cast<std::size_t>(vrec.voxelCount) * 4U);
            float maxD = 0.0f;
            for (std::uint32_t k = 0; k < vrec.voxelCount; ++k) {
                const float d = (vrec.fieldKind == stucanvas::geometry::VolumeFieldKind::LevelSet)
                    ? std::clamp(1.0f - dPtr[k] / band, 0.0f, 1.0f)
                    : std::max(0.0f, dPtr[k]);
                maxD = std::max(maxD, d);
                vs.voxelsRgba[k * 4U + 0U] = d;
                vs.voxelsRgba[k * 4U + 1U] = tPtr ? tPtr[k] : 0.0f;
                vs.voxelsRgba[k * 4U + 2U] = fPtr ? fPtr[k] : 0.0f;
                vs.voxelsRgba[k * 4U + 3U] = 0.0f;
            }
            vs.desc.maxDensity = std::max(1e-4f, maxD);
            payload.volumes.push_back(std::move(vs));
            continue;
        }
        const std::uint32_t matIdx = resolveMaterial(matId);
        const auto& matDesc = payload.materials[matIdx];

        const std::uint64_t meshKey =
            (static_cast<std::uint64_t>(item.geometryNodeId) << 32U) | static_cast<std::uint64_t>(matIdx);
        std::uint32_t meshIdx = 0;
        if (auto it = meshMap.find(meshKey); it != meshMap.end() && item.customUvs.empty()) {
            meshIdx = it->second;
        } else {
            const auto& meshRec = assets.mesh3(gnode.output);
            const double* pPtr = assets.mesh3Positions(meshRec);
            const std::uint32_t* iPtr = assets.mesh3Indices(meshRec);
            if (meshRec.positionCount == 0 || meshRec.triangleCount == 0 || pPtr == nullptr || iPtr == nullptr) {
                continue;
            }
            Impl::PendingTask::LuisaMeshStorage ms{};
            const std::uint32_t vCount = meshRec.positionCount;
            const std::uint32_t tCount = meshRec.triangleCount;
            computeCreaseSplitCornerNormals(pPtr, vCount, iPtr, tCount, ms.normals);

            const bool hasCustomUvs =
                (!item.customUvs.empty() && item.customUvs.size() == static_cast<std::size_t>(vCount) * 2U);
            const bool useTriplanar =
                !hasCustomUvs &&
                matDesc.mappingMode == static_cast<std::uint8_t>(stucanvas::art::TextureMappingMode::TriplanarSmart);
            const float cosR = std::cos(matDesc.uvRotationRad);
            const float sinR = std::sin(matDesc.uvRotationRad);
            auto transformUv = [&](float u, float v) -> std::pair<float, float> {
                const float su = u * matDesc.uvScaleX;
                const float sv = v * matDesc.uvScaleY;
                const float ru = su * cosR - sv * sinR + matDesc.uvOffsetX;
                const float rv = su * sinR + sv * cosR + matDesc.uvOffsetY;
                return {ru, rv};
            };

            ms.positions.reserve(static_cast<std::size_t>(tCount) * 9U);
            ms.uvs.reserve(static_cast<std::size_t>(tCount) * 6U);
            ms.indices.resize(static_cast<std::size_t>(tCount) * 3U);

            std::uint32_t outVert = 0;
            for (std::uint32_t t = 0; t < tCount; ++t) {
                // Compute triangle face normal for Smart Triplanar projection
                int domAxis = 1; // 0=X, 1=Y, 2=Z
                if (useTriplanar) {
                    const std::uint32_t i0 = iPtr[t * 3U + 0U];
                    const std::uint32_t i1 = iPtr[t * 3U + 1U];
                    const std::uint32_t i2 = iPtr[t * 3U + 2U];
                    if (i0 < vCount && i1 < vCount && i2 < vCount) {
                        const double ax = pPtr[i1 * 3U + 0U] - pPtr[i0 * 3U + 0U];
                        const double ay = pPtr[i1 * 3U + 1U] - pPtr[i0 * 3U + 1U];
                        const double az = pPtr[i1 * 3U + 2U] - pPtr[i0 * 3U + 2U];
                        const double bx = pPtr[i2 * 3U + 0U] - pPtr[i0 * 3U + 0U];
                        const double by = pPtr[i2 * 3U + 1U] - pPtr[i0 * 3U + 1U];
                        const double bz = pPtr[i2 * 3U + 2U] - pPtr[i0 * 3U + 2U];
                        const double fnx = std::abs(ay * bz - az * by);
                        const double fny = std::abs(az * bx - ax * bz);
                        const double fnz = std::abs(ax * by - ay * bx);
                        if (fnx >= fny && fnx >= fnz) domAxis = 0;
                        else if (fny >= fnx && fny >= fnz) domAxis = 1;
                        else domAxis = 2;
                    }
                }
                for (std::uint32_t c = 0; c < 3U; ++c) {
                    const std::uint32_t vi = iPtr[t * 3U + c];
                    if (vi < vCount) {
                        const float px = static_cast<float>(pPtr[vi * 3U + 0U]);
                        const float py = static_cast<float>(pPtr[vi * 3U + 1U]);
                        const float pz = static_cast<float>(pPtr[vi * 3U + 2U]);
                        ms.positions.push_back(px);
                        ms.positions.push_back(py);
                        ms.positions.push_back(pz);
                        float rawU = 0.0f, rawV = 0.0f;
                        if (hasCustomUvs) {
                            rawU = item.customUvs[vi * 2U + 0U];
                            rawV = item.customUvs[vi * 2U + 1U];
                        } else if (useTriplanar) {
                            if (domAxis == 0) { rawU = pz; rawV = py; }
                            else if (domAxis == 1) { rawU = px; rawV = pz; }
                            else { rawU = px; rawV = py; }
                        } else {
                            rawU = px;
                            rawV = pz;
                        }
                        const auto [tu, tv] = transformUv(rawU, rawV);
                        ms.uvs.push_back(tu);
                        ms.uvs.push_back(tv);
                    } else {
                        ms.positions.push_back(0.0f);
                        ms.positions.push_back(0.0f);
                        ms.positions.push_back(0.0f);
                        ms.uvs.push_back(0.0f);
                        ms.uvs.push_back(0.0f);
                    }
                    ms.indices[t * 3U + c] = outVert++;
                }
            }
            meshIdx = static_cast<std::uint32_t>(payload.meshes.size());
            payload.meshes.push_back(std::move(ms));
            if (item.customUvs.empty()) {
                meshMap.emplace(meshKey, meshIdx);
            }
        }

        StucanvasLuisaInstanceDesc inst{};
        inst.meshIndex = meshIdx;
        inst.materialIndex = matIdx;
        // Convert column-major Mat4d to row-major float[16]
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                inst.modelMatrixRowMajor[r * 4 + c] = static_cast<float>(item.modelMatrix.cols[static_cast<std::size_t>(c * 4 + r)]);
            }
        }
        payload.instances.push_back(inst);
    }

    Impl::PendingTask task{};
    task.kind = Impl::PendingTask::Kind::RenderLuisa3D;
    task.target = target;
    task.assignedTimeline = ++nextTimelineVal;
    task.luisaPayload = std::move(payload);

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
                                          std::uint8_t msaaSamples) {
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
    if (layers.size() > 16) {
        throw std::runtime_error("GraphicsHub::blendImages: max 16 layers per dispatch");
    }
    for (const auto& l : layers) {
        auto& lSlot = impl_->getImageSlot(l.image);
        lSlot.lastUsedEpoch = impl_->currentEpoch;
        if (outW == 0 || outH == 0) {
            outW = lSlot.width;
            outH = lSlot.height;
        }
    }
    if (outW == 0 || outH == 0) {
        throw std::runtime_error("GraphicsHub::blendImages: non-zero output dimensions required");
    }

    const GpuImageHandle target = impl_->acquirePooledImage(outW, outH, msaaSamples);
    const std::uint64_t signalVal = impl_->nextTimelineVal.fetch_add(1, std::memory_order_relaxed) + 1;

    Impl::PendingTask task{};
    task.kind = Impl::PendingTask::Kind::BlendImages;
    task.target = target;
    task.background = background;
    task.blendLayers = layers;
    task.assignedTimeline = signalVal;
    impl_->pendingTasks.push_back(std::move(task));
    return target;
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
            if (node->outputWidth == 0 || node->outputHeight == 0 ||
                node->geometry == nullptr || node->art == nullptr) {
                throw std::runtime_error("GraphicsHub::reduceCompositeDag: DrawGeometry3D requires valid geometry/art and non-zero size");
            }
            GpuImageHandle outHandle = renderGeometryScene3D(
                node->outputWidth, node->outputHeight, *node->geometry, *node->art, node->scene3dConfig);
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

GpuTimelineSync GraphicsHub::submitAndReclaim() {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::submitAndReclaim: null hub");
    }

    ++impl_->currentEpoch;
    impl_->reclaimCompleted(false);
    auto tasks = std::move(impl_->pendingTasks);
    impl_->pendingTasks.clear();

    for (auto& task : tasks) {
        if (task.target.slot != 0 && task.target.slot <= impl_->images.size()) {
            auto& ts = impl_->images[task.target.slot - 1];
            if (ts.alive) {
                ts.pendingWrite = false;
                ts.lastUsedEpoch = impl_->currentEpoch;
            }
        }
        if (task.background.slot != 0 && task.background.slot <= impl_->images.size()) {
            auto& bs = impl_->images[task.background.slot - 1];
            if (bs.alive) {
                bs.lastUsedEpoch = impl_->currentEpoch;
            }
        }
        for (const auto& bl : task.blendLayers) {
            if (bl.image.slot != 0 && bl.image.slot <= impl_->images.size()) {
                auto& ls = impl_->images[bl.image.slot - 1];
                if (ls.alive) {
                    ls.lastUsedEpoch = impl_->currentEpoch;
                }
            }
        }
        switch (task.kind) {
            case Impl::PendingTask::Kind::RenderSvgX: {
                auto& slot = impl_->getImageSlot(task.target);
                auto surface = impl_->wrapImageSurface(slot);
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
                if (task.svgDoc.width > 0.0 && task.svgDoc.height > 0.0) {
                    const SkScalar sx = static_cast<SkScalar>(slot.width) / static_cast<SkScalar>(task.svgDoc.width);
                    const SkScalar sy = static_cast<SkScalar>(slot.height) / static_cast<SkScalar>(task.svgDoc.height);
                    canvas->scale(sx, sy);
                }
                renderNode(canvas, task.svgDoc.root);
                canvas->restore();
                impl_->syncImageLayoutFromSurface(slot, surface.get());
                impl_->grContext->flushAndSubmit(GrSyncCpu::kNo);
                if (impl_->timelineSemaphore != VK_NULL_HANDLE && impl_->graphicsQueue != VK_NULL_HANDLE) {
                    const std::uint64_t signalVal = task.assignedTimeline;
                    VkSemaphoreSubmitInfo sigInfo{
                        VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO, nullptr,
                        impl_->timelineSemaphore, signalVal, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0};
                    VkSubmitInfo2 syncSubmit{};
                    syncSubmit.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
                    syncSubmit.signalSemaphoreInfoCount = 1;
                    syncSubmit.pSignalSemaphoreInfos = &sigInfo;
                    if (vkQueueSubmit2(impl_->graphicsQueue, 1, &syncSubmit, VK_NULL_HANDLE) == VK_SUCCESS) {
                        slot.lastSignalVal = signalVal;
                        impl_->lastSubmittedSignal = std::max(impl_->lastSubmittedSignal, signalVal);
                    }
                }
                break;
            }
            case Impl::PendingTask::Kind::RenderLuisa3D: {
                auto& slot = impl_->getImageSlot(task.target);
                impl_->ensureLuisaBridge();

                const auto& lp = task.luisaPayload;
                std::vector<StucanvasLuisaTextureDesc> cTextures;
                cTextures.reserve(lp.textures.size());
                for (const auto& t : lp.textures) {
                    StucanvasLuisaTextureDesc ct{};
                    ct.width = t.width;
                    ct.height = t.height;
                    ct.format = t.format;
                    ct.srgb = t.srgb;
                    ct.wrapU = t.wrapU;
                    ct.wrapV = t.wrapV;
                    ct.filter = t.filter;
                    ct.contentHash = t.contentHash;
                    ct.data = t.bytes.empty() ? nullptr : t.bytes.data();
                    ct.dataBytes = t.bytes.size();
                    cTextures.push_back(ct);
                }
                std::vector<StucanvasLuisaMeshDesc> cMeshes;
                cMeshes.reserve(lp.meshes.size());
                for (const auto& m : lp.meshes) {
                    StucanvasLuisaMeshDesc cm{};
                    cm.positions = m.positions.data();
                    cm.normals = m.normals.empty() ? nullptr : m.normals.data();
                    cm.uvs = m.uvs.empty() ? nullptr : m.uvs.data();
                    cm.indices = m.indices.data();
                    cm.vertexCount = static_cast<std::uint32_t>(m.positions.size() / 3U);
                    cm.triangleCount = static_cast<std::uint32_t>(m.indices.size() / 3U);
                    cMeshes.push_back(cm);
                }

                StucanvasLuisaRenderRequest req{};
                req.width = lp.width;
                req.height = lp.height;
                req.samples = lp.samples;
                req.maxBounces = lp.maxBounces;
                req.denoise = lp.denoise ? 1U : 0U;
                for (int c = 0; c < 3; ++c) {
                    req.cameraEye[c] = lp.cameraEye[static_cast<std::size_t>(c)];
                    req.cameraTarget[c] = lp.cameraTarget[static_cast<std::size_t>(c)];
                    req.cameraUp[c] = lp.cameraUp[static_cast<std::size_t>(c)];
                }
                req.fovDeg = lp.fovDeg;
                for (int c = 0; c < 4; ++c) {
                    req.clearColor[c] = lp.clearColor[static_cast<std::size_t>(c)];
                }
                req.textures = cTextures.empty() ? nullptr : cTextures.data();
                req.textureCount = static_cast<std::uint32_t>(cTextures.size());
                req.meshes = cMeshes.empty() ? nullptr : cMeshes.data();
                req.meshCount = static_cast<std::uint32_t>(cMeshes.size());
                req.materials = lp.materials.empty() ? nullptr : lp.materials.data();
                req.materialCount = static_cast<std::uint32_t>(lp.materials.size());
                std::vector<StucanvasLuisaVolumeDesc> cVolumes;
                cVolumes.reserve(lp.volumes.size());
                for (const auto& v : lp.volumes) {
                    StucanvasLuisaVolumeDesc cv = v.desc;
                    cv.voxelsRgba = v.voxelsRgba.empty() ? nullptr : v.voxelsRgba.data();
                    cVolumes.push_back(cv);
                }
                req.instances = lp.instances.empty() ? nullptr : lp.instances.data();
                req.instanceCount = static_cast<std::uint32_t>(lp.instances.size());
                req.volumes = cVolumes.empty() ? nullptr : cVolumes.data();
                req.volumeCount = static_cast<std::uint32_t>(cVolumes.size());

                const std::size_t rgbaBytes = static_cast<std::size_t>(slot.width) * slot.height * 4U;
                impl_->luisaScratchRgba.resize(rgbaBytes);
                const int rc = impl_->luisaFnRender(
                    impl_->luisaBridgeCtx, &req, impl_->luisaScratchRgba.data());
                if (rc != 0) {
                    throw std::runtime_error("GraphicsHub::submitAndReclaim(RenderLuisa3D): LuisaRender failed");
                }

                auto surface = impl_->wrapImageSurface(slot);
                if (!surface) {
                    throw std::runtime_error("GraphicsHub::submitAndReclaim(RenderLuisa3D): failed to wrap VkImage");
                }
                const SkImageInfo pmInfo = SkImageInfo::Make(
                    static_cast<int>(slot.width),
                    static_cast<int>(slot.height),
                    kRGBA_8888_SkColorType,
                    kUnpremul_SkAlphaType);
                SkPixmap pm(pmInfo, impl_->luisaScratchRgba.data(), static_cast<std::size_t>(slot.width) * 4U);
                surface->writePixels(pm, 0, 0);
                impl_->syncImageLayoutFromSurface(slot, surface.get());
                impl_->grContext->flushAndSubmit(GrSyncCpu::kNo);
                if (impl_->timelineSemaphore != VK_NULL_HANDLE && impl_->graphicsQueue != VK_NULL_HANDLE) {
                    const std::uint64_t signalVal = task.assignedTimeline;
                    VkSemaphoreSubmitInfo sigInfo{
                        VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO, nullptr,
                        impl_->timelineSemaphore, signalVal, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0};
                    VkSubmitInfo2 syncSubmit{};
                    syncSubmit.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
                    syncSubmit.signalSemaphoreInfoCount = 1;
                    syncSubmit.pSignalSemaphoreInfos = &sigInfo;
                    if (vkQueueSubmit2(impl_->graphicsQueue, 1, &syncSubmit, VK_NULL_HANDLE) == VK_SUCCESS) {
                        slot.lastSignalVal = signalVal;
                        impl_->lastSubmittedSignal = std::max(impl_->lastSubmittedSignal, signalVal);
                    }
                }
                break;
            }
            case Impl::PendingTask::Kind::RenderScene3D: {
                auto& slot = impl_->getImageSlot(task.target);
                if (impl_->grContext) {
                    impl_->grContext->flushAndSubmit(GrSyncCpu::kNo);
                }
                if (!impl_->filamentCtx) {
                    filament_bridge::FilamentInitInfo initInfo{};
                    initInfo.instance = impl_->instance;
                    initInfo.physicalDevice = impl_->physicalDevice;
                    initInfo.device = impl_->device;
                    initInfo.graphicsQueueFamily = impl_->graphicsQueueFamily;
                    initInfo.graphicsQueueIndex = 0;
                    initInfo.debugUtilsEnabled = impl_->messengerActive;
                    impl_->filamentCtx = std::make_unique<filament_bridge::FilamentContext>(initInfo);
                }
                if (slot.depthImage == VK_NULL_HANDLE) {
                    VkImageCreateInfo depthInfo{};
                    depthInfo.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
                    depthInfo.imageType = VK_IMAGE_TYPE_2D;
                    depthInfo.format = VK_FORMAT_D32_SFLOAT;
                    depthInfo.extent = {slot.width, slot.height, 1};
                    depthInfo.mipLevels = 1;
                    depthInfo.arrayLayers = 1;
                    depthInfo.samples = VK_SAMPLE_COUNT_1_BIT;
                    depthInfo.tiling = VK_IMAGE_TILING_OPTIMAL;
                    depthInfo.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
                    depthInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
                    depthInfo.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
                    if (vma_bridge::createImage(impl_->allocator,
                                                &depthInfo,
                                                &slot.depthImage,
                                                &slot.depthAllocation) != VK_SUCCESS) {
                        throw std::runtime_error("GraphicsHub::submit(RenderScene3D): depth alloc failed");
                    }
                }
                const auto& sc = task.scene3d;
                filament_bridge::FilamentRenderRequest req{};
                req.colorImageHandle = reinterpret_cast<std::uint64_t>(slot.image);
                req.depthImageHandle = reinterpret_cast<std::uint64_t>(slot.depthImage);
                req.width = slot.width;
                req.height = slot.height;
                const std::uint8_t rawMsaa = sc.msaaSamples > 0 ? sc.msaaSamples : slot.msaaSamples;
                req.msaaSamples = (rawMsaa >= 8) ? 8 : ((rawMsaa >= 4) ? 4 : ((rawMsaa >= 2) ? 2 : 1));
                req.clearColor = sc.clearColor;
                req.sunDirection = {sc.sunLight.direction.x, sc.sunLight.direction.y, sc.sunLight.direction.z};
                req.sunColor = sc.sunLight.color;
                req.sunIntensity = sc.sunLight.intensity;
                req.camera.orthographic = (sc.camera.projection == CameraProjection::Orthographic);
                req.camera.eye = {sc.camera.eye.x, sc.camera.eye.y, sc.camera.eye.z};
                req.camera.target = {sc.camera.target.x, sc.camera.target.y, sc.camera.target.z};
                req.camera.up = {sc.camera.up.x, sc.camera.up.y, sc.camera.up.z};
                req.camera.fovDegrees = sc.camera.fovDegrees;
                req.camera.nearPlane = sc.camera.nearPlane;
                req.camera.farPlane = sc.camera.farPlane;
                req.camera.orthoLeft = sc.camera.orthoLeft;
                req.camera.orthoRight = sc.camera.orthoRight;
                req.camera.orthoBottom = sc.camera.orthoBottom;
                req.camera.orthoTop = sc.camera.orthoTop;
                req.camera.exposureAperture = sc.camera.exposureAperture;
                req.camera.exposureShutterSpeed = sc.camera.exposureShutterSpeed;
                req.camera.exposureIso = sc.camera.exposureIso;
                if (task.hasArtData) {
                    req.environment = task.artEnvironment;
                    req.lights = task.artLights;
                    req.textures = task.artTextures;
                }
                req.meshes.reserve(sc.meshes.size());
                for (std::size_t idx = 0; idx < sc.meshes.size(); ++idx) {
                    const auto& m = sc.meshes[idx];
                    filament_bridge::FilamentMeshInput mi{};
                    mi.positions = m.positions.data();
                    mi.vertexCount = m.positions.size() / 3U;
                    mi.normals = m.normals.empty() ? nullptr : m.normals.data();
                    mi.uvs = m.uvs.empty() ? nullptr : m.uvs.data();
                    mi.indices = m.indices.data();
                    mi.indexCount = m.indices.size();
                    mi.modelCols = m.modelMatrix.cols;
                    mi.castShadows = m.castShadows;
                    mi.receiveShadows = m.receiveShadows;
                    if (task.hasArtData && idx < task.artMeshMaterials.size()) {
                        mi.material = task.artMeshMaterials[idx];
                    } else {
                        mi.material.baseColor = m.baseColor;
                        mi.material.metallic = m.metallic;
                        mi.material.roughness = m.roughness;
                    }
                    req.meshes.push_back(mi);
                }
                static_cast<void>(impl_->filamentCtx->render(req));
                slot.layout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                break;
            }
            case Impl::PendingTask::Kind::RenderCycles3D: {
                auto& slot = impl_->getImageSlot(task.target);
                impl_->ensureCyclesWorker(task.cyclesWorkerPath);
                impl_->ensureCyclesOutMemfd(task.cyclesHeader.outputMemfdBytes);

                struct iovec iov{};
                iov.iov_base = &task.cyclesHeader;
                iov.iov_len = sizeof(task.cyclesHeader);

                union {
                    char buf[CMSG_SPACE(sizeof(int) * 2)];
                    struct cmsghdr align;
                } ctrl{};

                struct msghdr msg{};
                msg.msg_iov = &iov;
                msg.msg_iovlen = 1;
                msg.msg_control = ctrl.buf;
                msg.msg_controllen = sizeof(ctrl.buf);

                struct cmsghdr* cmsg = CMSG_FIRSTHDR(&msg);
                cmsg->cmsg_level = SOL_SOCKET;
                cmsg->cmsg_type = SCM_RIGHTS;
                cmsg->cmsg_len = CMSG_LEN(sizeof(int) * 2);
                const int sceneFdVal = task.cyclesSceneFd ? *task.cyclesSceneFd : -1;
                int fds[2]{sceneFdVal, impl_->cyclesOutFd};
                std::memcpy(CMSG_DATA(cmsg), fds, sizeof(fds));

                const ssize_t sent = ::sendmsg(impl_->cyclesSockFd, &msg, 0);
                task.cyclesSceneFd.reset();
                if (sent <= 0) {
                    throw std::runtime_error("GraphicsHub::submit(RenderCycles3D): sendmsg failed");
                }

                cycles_ipc::RenderReply reply{};
                auto* rptr = reinterpret_cast<std::uint8_t*>(&reply);
                std::size_t got = 0;
                while (got < sizeof(reply)) {
                    const ssize_t r = ::recv(impl_->cyclesSockFd, rptr + got, sizeof(reply) - got, 0);
                    if (r <= 0) {
                        throw std::runtime_error("GraphicsHub::submit(RenderCycles3D): worker disconnected");
                    }
                    got += static_cast<std::size_t>(r);
                }
                if (reply.status != 0) {
                    throw std::runtime_error("GraphicsHub::submit(RenderCycles3D): Cycles worker render failed");
                }

                auto surface = impl_->wrapImageSurface(slot);
                if (!surface) {
                    throw std::runtime_error("GraphicsHub::submit(RenderCycles3D): failed to wrap VkImage");
                }
                const SkImageInfo pmInfo = SkImageInfo::Make(
                    static_cast<int>(slot.width),
                    static_cast<int>(slot.height),
                    kRGBA_8888_SkColorType,
                    kUnpremul_SkAlphaType);
                SkPixmap pm(pmInfo, impl_->cyclesOutMap, static_cast<std::size_t>(slot.width) * 4U);
                surface->writePixels(pm, 0, 0);
                impl_->syncImageLayoutFromSurface(slot, surface.get());
                impl_->grContext->flushAndSubmit(GrSyncCpu::kNo);
                if (impl_->timelineSemaphore != VK_NULL_HANDLE && impl_->graphicsQueue != VK_NULL_HANDLE) {
                    const std::uint64_t signalVal = task.assignedTimeline;
                    VkSemaphoreSubmitInfo sigInfo{
                        VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO, nullptr,
                        impl_->timelineSemaphore, signalVal, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0};
                    VkSubmitInfo2 syncSubmit{};
                    syncSubmit.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
                    syncSubmit.signalSemaphoreInfoCount = 1;
                    syncSubmit.pSignalSemaphoreInfos = &sigInfo;
                    if (vkQueueSubmit2(impl_->graphicsQueue, 1, &syncSubmit, VK_NULL_HANDLE) == VK_SUCCESS) {
                        slot.lastSignalVal = signalVal;
                        impl_->lastSubmittedSignal = std::max(impl_->lastSubmittedSignal, signalVal);
                    }
                }
                break;
            }
            case Impl::PendingTask::Kind::BlendImages: {
                while (impl_->retireQueue.size() >= 8U) {
                    const std::uint64_t oldestSig = impl_->retireQueue.front().signalValue;
                    if (oldestSig > 0) {
                        waitTimeline(oldestSig);
                    }
                    impl_->reclaimCompleted(false);
                    if (oldestSig == 0) {
                        break;
                    }
                }
                auto& targetSlot = impl_->getImageSlot(task.target);
                const bool hasBg = (task.background.slot != 0);
                Impl::ImageSlot* bgSlot = hasBg ? &impl_->getImageSlot(task.background) : nullptr;
                if (impl_->grContext) {
                    impl_->grContext->flushAndSubmit(GrSyncCpu::kNo);
                }

                struct alignas(16) BlendLayerGpu {
                    float position[2];
                    float size[2];
                    float scale[2];
                    float opacity;
                    std::uint32_t blendMode;
                    float borderRadius;
                    float borderWidth;
                    std::uint32_t texIndex;
                    std::uint32_t pad0;
                    float borderColor[4];
                    float shadowColor[4];
                    float shadowBlur;
                    float pad1[3];
                };
                static_assert(sizeof(BlendLayerGpu) == 96);

                std::uint64_t maxWaitTimeline = 0;
                std::vector<BlendLayerGpu> gpuLayers;
                std::vector<Impl::ImageSlot*> layerSlots;
                gpuLayers.reserve(task.blendLayers.size());
                layerSlots.reserve(task.blendLayers.size());

                for (std::size_t i = 0; i < task.blendLayers.size(); ++i) {
                    const auto& l = task.blendLayers[i];
                    maxWaitTimeline = std::max(maxWaitTimeline, l.waitTimelineValue);
                    auto& lSlot = impl_->getImageSlot(l.image);
                    layerSlots.push_back(&lSlot);

                    BlendLayerGpu gl{};
                    gl.position[0] = l.posX;
                    gl.position[1] = l.posY;
                    gl.size[0] = static_cast<float>(lSlot.width);
                    gl.size[1] = static_cast<float>(lSlot.height);
                    gl.scale[0] = l.scaleX;
                    gl.scale[1] = l.scaleY;
                    gl.opacity = l.opacity;
                    gl.blendMode = static_cast<std::uint32_t>(l.blendMode);
                    gl.borderRadius = l.borderRadius;
                    gl.borderWidth = l.borderWidth;
                    gl.texIndex = static_cast<std::uint32_t>(i);
                    for (int c = 0; c < 4; ++c) {
                        gl.borderColor[c] = l.borderColor[c];
                        gl.shadowColor[c] = l.shadowColor[c];
                    }
                    gl.shadowBlur = l.shadowBlur;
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
                if (vma_bridge::createBuffer(impl_->allocator, &bufInfo, true, &layerBuf, &layerAlloc) != VK_SUCCESS) {
                    throw std::runtime_error("GraphicsHub::submit(BlendImages): BDA buffer alloc failed");
                }
                if (!gpuLayers.empty()) {
                    void* mapped = nullptr;
                    if (vma_bridge::mapMemory(impl_->allocator, layerAlloc, &mapped) == VK_SUCCESS &&
                        mapped != nullptr) {
                        std::memcpy(mapped, gpuLayers.data(), gpuLayers.size() * sizeof(BlendLayerGpu));
                        vma_bridge::flushAllocation(impl_->allocator, layerAlloc, 0, layerBufSize);
                        vma_bridge::unmapMemory(impl_->allocator, layerAlloc);
                    }
                }

                VkBufferDeviceAddressInfo bdaInfo{};
                bdaInfo.sType = VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO;
                bdaInfo.buffer = layerBuf;
                const VkDeviceAddress layersBda = vkGetBufferDeviceAddress(impl_->device, &bdaInfo);

                auto makeView = [&](VkImage img) -> VkImageView {
                    VkImageViewCreateInfo vi{};
                    vi.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
                    vi.image = img;
                    vi.viewType = VK_IMAGE_VIEW_TYPE_2D;
                    vi.format = VK_FORMAT_R8G8B8A8_UNORM;
                    vi.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                    VkImageView view = VK_NULL_HANDLE;
                    if (vkCreateImageView(impl_->device, &vi, nullptr, &view) != VK_SUCCESS) {
                        throw std::runtime_error("GraphicsHub::submit(BlendImages): vkCreateImageView failed");
                    }
                    return view;
                };

                VkImageView outView = makeView(targetSlot.image);
                VkImageView bgView = hasBg ? makeView(bgSlot->image) : makeView(targetSlot.image);
                std::vector<VkImageView> allViews;
                allViews.reserve(layerSlots.size() + 2U);
                allViews.push_back(outView);
                allViews.push_back(bgView);
                for (auto* ls : layerSlots) {
                    allViews.push_back(makeView(ls->image));
                }

                VkDescriptorSetAllocateInfo dsAlloc{};
                dsAlloc.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
                dsAlloc.descriptorPool = impl_->blendDescPool;
                dsAlloc.descriptorSetCount = 1;
                dsAlloc.pSetLayouts = &impl_->blendDescLayout;
                VkDescriptorSet descSet = VK_NULL_HANDLE;
                if (vkAllocateDescriptorSets(impl_->device, &dsAlloc, &descSet) != VK_SUCCESS) {
                    for (auto v : allViews) vkDestroyImageView(impl_->device, v, nullptr);
                    vma_bridge::destroyBuffer(impl_->allocator, layerBuf, layerAlloc);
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
                    impl_->device, static_cast<std::uint32_t>(writes.size()), writes.data(), 0, nullptr);

                VkCommandBufferAllocateInfo cmdAlloc{};
                cmdAlloc.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
                cmdAlloc.commandPool = impl_->commandPool;
                cmdAlloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
                cmdAlloc.commandBufferCount = 1;
                VkCommandBuffer cmd = VK_NULL_HANDLE;
                vkAllocateCommandBuffers(impl_->device, &cmdAlloc, &cmd);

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
                for (auto* ls : layerSlots) {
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
                impl_->pfnCmdBindShaders(cmd, 1, &stage, &impl_->blendShader);
                vkCmdBindDescriptorSets(
                    cmd, VK_PIPELINE_BIND_POINT_COMPUTE, impl_->blendPipeLayout, 0, 1, &descSet, 0, nullptr);

                struct BlendPush {
                    std::uint64_t layersAddress;
                    std::uint32_t bgWidth;
                    std::uint32_t bgHeight;
                    std::uint32_t layerCount;
                    std::uint32_t hasBackground;
                } push{
                    layersBda,
                    targetSlot.width,
                    targetSlot.height,
                    static_cast<std::uint32_t>(gpuLayers.size()),
                    hasBg ? 1U : 0U};
                vkCmdPushConstants(
                    cmd, impl_->blendPipeLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), &push);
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
                waitSemInfo.semaphore = impl_->timelineSemaphore;
                waitSemInfo.value = maxWaitTimeline;
                waitSemInfo.stageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;

                VkCommandBufferSubmitInfo cmdSub{};
                cmdSub.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO;
                cmdSub.commandBuffer = cmd;

                VkSemaphoreSubmitInfo sigSemInfo{};
                sigSemInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
                sigSemInfo.semaphore = impl_->timelineSemaphore;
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

                if (vkQueueSubmit2(impl_->graphicsQueue, 1, &submit2, VK_NULL_HANDLE) != VK_SUCCESS) {
                    vkFreeCommandBuffers(impl_->device, impl_->commandPool, 1, &cmd);
                    vkFreeDescriptorSets(impl_->device, impl_->blendDescPool, 1, &descSet);
                    for (auto v : allViews) vkDestroyImageView(impl_->device, v, nullptr);
                    vma_bridge::destroyBuffer(impl_->allocator, layerBuf, layerAlloc);
                    throw std::runtime_error("GraphicsHub::submit(BlendImages): vkQueueSubmit2 failed");
                }

                targetSlot.lastSignalVal = signalVal;
                impl_->lastSubmittedSignal = std::max(impl_->lastSubmittedSignal, signalVal);

                Impl::RetiredGpuResources ret{};
                ret.signalValue = signalVal;
                ret.cmd = cmd;
                ret.descSet = descSet;
                ret.views = std::move(allViews);
                ret.layerBuf = layerBuf;
                ret.layerAlloc = layerAlloc;
                impl_->retireQueue.push_back(std::move(ret));
                break;
            }
            case Impl::PendingTask::Kind::EncodeVideoFrame: {
                while (impl_->retireQueue.size() >= 8U) {
                    const std::uint64_t oldestSig = impl_->retireQueue.front().signalValue;
                    if (oldestSig > 0) {
                        waitTimeline(oldestSig);
                    }
                    impl_->reclaimCompleted(false);
                    if (oldestSig == 0) {
                        break;
                    }
                }
                if (!impl_->ffmpegCtx || !impl_->ffmpegCtx->isHardwareEncodeSupported() ||
                    !impl_->shaderObjectEnabled || impl_->nv12Shader == VK_NULL_HANDLE) {
                    throw std::runtime_error("GraphicsHub::submit(EncodeVideoFrame): Vulkan Video hardware encode not active");
                }
                auto& srcSlot = impl_->getImageSlot(task.target);
                auto acquired = impl_->ffmpegCtx->acquireNv12Frame(task.videoEncoder.sessionId, task.videoPts);

                VkImageView srcView = VK_NULL_HANDLE;
                VkImageView yView = VK_NULL_HANDLE;
                VkImageView uvView = VK_NULL_HANDLE;
                std::vector<VkImageView> allViews;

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
                    if (vkCreateImageView(impl_->device, &ivInfo, nullptr, &view) != VK_SUCCESS) {
                        throw std::runtime_error("GraphicsHub::submit(EncodeVideoFrame): vkCreateImageView failed");
                    }
                    allViews.push_back(view);
                    return view;
                };

                try {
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
                    for (auto v : allViews) vkDestroyImageView(impl_->device, v, nullptr);
                    impl_->ffmpegCtx->releaseUnusedFrame(acquired);
                    throw;
                }

                VkDescriptorSet descSet = VK_NULL_HANDLE;
                VkDescriptorSetAllocateInfo dsAlloc{};
                dsAlloc.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
                dsAlloc.descriptorPool = impl_->nv12DescPool;
                dsAlloc.descriptorSetCount = 1;
                dsAlloc.pSetLayouts = &impl_->nv12DescLayout;
                if (vkAllocateDescriptorSets(impl_->device, &dsAlloc, &descSet) != VK_SUCCESS) {
                    for (auto v : allViews) vkDestroyImageView(impl_->device, v, nullptr);
                    impl_->ffmpegCtx->releaseUnusedFrame(acquired);
                    throw std::runtime_error("GraphicsHub::submit(EncodeVideoFrame): vkAllocateDescriptorSets failed");
                }

                VkDescriptorImageInfo srcInfo{VK_NULL_HANDLE, srcView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
                VkDescriptorImageInfo yInfo{VK_NULL_HANDLE, yView, VK_IMAGE_LAYOUT_GENERAL};
                VkDescriptorImageInfo uvInfo{VK_NULL_HANDLE, uvView, VK_IMAGE_LAYOUT_GENERAL};
                std::array<VkWriteDescriptorSet, 3> writes{};
                writes[0] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, descSet, 0, 0, 1, VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, &srcInfo, nullptr, nullptr};
                writes[1] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, descSet, 1, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, &yInfo, nullptr, nullptr};
                writes[2] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, descSet, 2, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, &uvInfo, nullptr, nullptr};
                vkUpdateDescriptorSets(impl_->device, static_cast<std::uint32_t>(writes.size()), writes.data(), 0, nullptr);

                VkCommandBuffer cmd = VK_NULL_HANDLE;
                VkCommandBufferAllocateInfo cmdAlloc{};
                cmdAlloc.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
                cmdAlloc.commandPool = impl_->commandPool;
                cmdAlloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
                cmdAlloc.commandBufferCount = 1;
                if (vkAllocateCommandBuffers(impl_->device, &cmdAlloc, &cmd) != VK_SUCCESS) {
                    vkFreeDescriptorSets(impl_->device, impl_->nv12DescPool, 1, &descSet);
                    for (auto v : allViews) vkDestroyImageView(impl_->device, v, nullptr);
                    impl_->ffmpegCtx->releaseUnusedFrame(acquired);
                    throw std::runtime_error("GraphicsHub::submit(EncodeVideoFrame): vkAllocateCommandBuffers failed");
                }

                VkCommandBufferBeginInfo beginInfo{};
                beginInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
                beginInfo.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
                vkBeginCommandBuffer(cmd, &beginInfo);

                std::vector<VkImageMemoryBarrier2> barriers;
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
                srcSlot.layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

                const VkShaderStageFlagBits computeStage = VK_SHADER_STAGE_COMPUTE_BIT;
                impl_->pfnCmdBindShaders(cmd, 1, &computeStage, &impl_->nv12Shader);
                vkCmdBindDescriptorSets(
                    cmd, VK_PIPELINE_BIND_POINT_COMPUTE, impl_->nv12PipeLayout, 0, 1, &descSet, 0, nullptr);

                struct Nv12Push {
                    std::uint32_t width;
                    std::uint32_t height;
                } push{srcSlot.width, srcSlot.height};
                vkCmdPushConstants(
                    cmd, impl_->nv12PipeLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), &push);
                vkCmdDispatch(cmd, ((srcSlot.width + 1U) / 2U + 7U) / 8U, ((srcSlot.height + 1U) / 2U + 7U) / 8U, 1U);

                barriers.clear();
                pushBarrier(nv12Img0, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_VIDEO_ENCODE_SRC_KHR,
                            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                            VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_READ_BIT);
                if (!acquired.multiplaneSingleImage && nv12Img1 != VK_NULL_HANDLE) {
                    pushBarrier(nv12Img1, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_VIDEO_ENCODE_SRC_KHR,
                                VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                                VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_READ_BIT);
                }
                VkDependencyInfo depPost{};
                depPost.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
                depPost.imageMemoryBarrierCount = static_cast<std::uint32_t>(barriers.size());
                depPost.pImageMemoryBarriers = barriers.data();
                vkCmdPipelineBarrier2(cmd, &depPost);

                vkEndCommandBuffer(cmd);

                std::vector<VkSemaphoreSubmitInfo> waitSems;
                if (srcSlot.lastSignalVal > 0) {
                    VkSemaphoreSubmitInfo ws{};
                    ws.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
                    ws.semaphore = impl_->timelineSemaphore;
                    ws.value = srcSlot.lastSignalVal;
                    ws.stageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
                    waitSems.push_back(ws);
                }
                const VkSemaphore sem0 = reinterpret_cast<VkSemaphore>(acquired.sem0);
                const VkSemaphore sem1 = reinterpret_cast<VkSemaphore>(acquired.sem1);
                if (sem0 != VK_NULL_HANDLE && acquired.semValue0 > 0) {
                    VkSemaphoreSubmitInfo ws{};
                    ws.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
                    ws.semaphore = sem0;
                    ws.value = acquired.semValue0;
                    ws.stageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
                    waitSems.push_back(ws);
                }
                if (!acquired.multiplaneSingleImage && sem1 != VK_NULL_HANDLE && sem1 != sem0 && acquired.semValue1 > 0) {
                    VkSemaphoreSubmitInfo ws{};
                    ws.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
                    ws.semaphore = sem1;
                    ws.value = acquired.semValue1;
                    ws.stageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
                    waitSems.push_back(ws);
                }

                const std::uint64_t signalVal = task.assignedTimeline;
                const std::uint64_t newSemVal0 = acquired.semValue0 + 1U;
                const std::uint64_t newSemVal1 = acquired.semValue1 + 1U;
                std::vector<VkSemaphoreSubmitInfo> sigSems;
                {
                    VkSemaphoreSubmitInfo ss{};
                    ss.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
                    ss.semaphore = impl_->timelineSemaphore;
                    ss.value = signalVal;
                    ss.stageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
                    sigSems.push_back(ss);
                }
                if (sem0 != VK_NULL_HANDLE) {
                    VkSemaphoreSubmitInfo ss{};
                    ss.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
                    ss.semaphore = sem0;
                    ss.value = newSemVal0;
                    ss.stageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
                    sigSems.push_back(ss);
                }
                if (!acquired.multiplaneSingleImage && sem1 != VK_NULL_HANDLE && sem1 != sem0) {
                    VkSemaphoreSubmitInfo ss{};
                    ss.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
                    ss.semaphore = sem1;
                    ss.value = newSemVal1;
                    ss.stageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
                    sigSems.push_back(ss);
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

                if (vkQueueSubmit2(impl_->graphicsQueue, 1, &submit2, VK_NULL_HANDLE) != VK_SUCCESS) {
                    vkFreeCommandBuffers(impl_->device, impl_->commandPool, 1, &cmd);
                    vkFreeDescriptorSets(impl_->device, impl_->nv12DescPool, 1, &descSet);
                    for (auto v : allViews) vkDestroyImageView(impl_->device, v, nullptr);
                    impl_->ffmpegCtx->releaseUnusedFrame(acquired);
                    throw std::runtime_error("GraphicsHub::submit(EncodeVideoFrame): vkQueueSubmit2 failed");
                }

                impl_->ffmpegCtx->commitNv12Frame(
                    task.videoEncoder.sessionId,
                    acquired,
                    VK_IMAGE_LAYOUT_VIDEO_ENCODE_SRC_KHR,
                    VK_IMAGE_LAYOUT_VIDEO_ENCODE_SRC_KHR,
                    newSemVal0,
                    newSemVal1);

                impl_->lastSubmittedSignal = std::max(impl_->lastSubmittedSignal, signalVal);

                Impl::RetiredGpuResources ret{};
                ret.signalValue = signalVal;
                ret.cmd = cmd;
                ret.descPool = impl_->nv12DescPool;
                ret.descSet = descSet;
                ret.views = std::move(allViews);
                impl_->retireQueue.push_back(std::move(ret));
                break;
            }
            case Impl::PendingTask::Kind::PresentWindow: {
                while (impl_->retireQueue.size() >= 8U) {
                    const std::uint64_t oldestSig = impl_->retireQueue.front().signalValue;
                    if (oldestSig > 0) {
                        waitTimeline(oldestSig);
                    }
                    impl_->reclaimCompleted(false);
                    if (oldestSig == 0) {
                        break;
                    }
                }
                auto& ws = impl_->getPresentWindowSlot(task.presentWindow);
                if (ws.closedByUser) {
                    break;
                }
                auto& srcSlot = impl_->getImageSlot(task.target);
                if (impl_->grContext) {
                    impl_->grContext->flushAndSubmit(GrSyncCpu::kNo);
                }

                if (ws.needsRecreate || ws.swapchain == VK_NULL_HANDLE) {
                    vkDeviceWaitIdle(impl_->device);
                    impl_->createSwapchainResources(ws);
                    ws.needsRecreate = false;
                }
                if (ws.swapchain == VK_NULL_HANDLE || ws.swapchainImages.empty() ||
                    ws.imageAvailableSems.empty()) {
                    break;
                }

                const std::size_t syncIdx = ws.frameSyncIndex % ws.imageAvailableSems.size();
                if (syncIdx < ws.syncSlotTimelines.size() && ws.syncSlotTimelines[syncIdx] > 0) {
                    waitTimeline(ws.syncSlotTimelines[syncIdx]);
                }
                VkSemaphore imgAvailSem = ws.imageAvailableSems[syncIdx];
                std::uint32_t imgIdx = 0;
                VkResult acqRes = vkAcquireNextImageKHR(
                    impl_->device, ws.swapchain, UINT64_MAX, imgAvailSem, VK_NULL_HANDLE, &imgIdx);
                if (acqRes == VK_ERROR_OUT_OF_DATE_KHR) {
                    vkDeviceWaitIdle(impl_->device);
                    impl_->createSwapchainResources(ws);
                    ws.needsRecreate = false;
                    if (ws.swapchain == VK_NULL_HANDLE || ws.swapchainImages.empty()) {
                        break;
                    }
                    const std::size_t retryIdx = ws.frameSyncIndex % ws.imageAvailableSems.size();
                    imgAvailSem = ws.imageAvailableSems[retryIdx];
                    acqRes = vkAcquireNextImageKHR(
                        impl_->device, ws.swapchain, UINT64_MAX, imgAvailSem, VK_NULL_HANDLE, &imgIdx);
                }
                if (acqRes == VK_SUBOPTIMAL_KHR) {
                    ws.needsRecreate = true;
                } else if (acqRes != VK_SUCCESS) {
                    ws.needsRecreate = true;
                    break;
                }

                VkCommandBufferAllocateInfo cmdAlloc{};
                cmdAlloc.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
                cmdAlloc.commandPool = impl_->commandPool;
                cmdAlloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
                cmdAlloc.commandBufferCount = 1;
                VkCommandBuffer cmd = VK_NULL_HANDLE;
                vkAllocateCommandBuffers(impl_->device, &cmdAlloc, &cmd);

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
                    wsTimeline.semaphore = impl_->timelineSemaphore;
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
                sigSems[0].semaphore = impl_->timelineSemaphore;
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

                if (vkQueueSubmit2(impl_->graphicsQueue, 1, &submit2, VK_NULL_HANDLE) != VK_SUCCESS) {
                    vkFreeCommandBuffers(impl_->device, impl_->commandPool, 1, &cmd);
                    throw std::runtime_error("GraphicsHub::submit(PresentWindow): vkQueueSubmit2 failed");
                }

                impl_->lastSubmittedSignal = std::max(impl_->lastSubmittedSignal, signalVal);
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

                const VkResult presRes = vkQueuePresentKHR(impl_->graphicsQueue, &presInfo);
                if (presRes == VK_ERROR_OUT_OF_DATE_KHR || presRes == VK_SUBOPTIMAL_KHR) {
                    ws.needsRecreate = true;
                }

                Impl::RetiredGpuResources ret{};
                ret.signalValue = signalVal;
                ret.cmd = cmd;
                impl_->retireQueue.push_back(std::move(ret));
                break;
            }
            case Impl::PendingTask::Kind::DrawImGui: {
                auto& ws = impl_->getPresentWindowSlot(task.presentWindow);
                auto& dstSlot = impl_->getImageSlot(task.target);

                if (impl_->imguiRenderPass == VK_NULL_HANDLE) {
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
                    if (vkCreateRenderPass(impl_->device, &rpInfo, nullptr, &impl_->imguiRenderPass) != VK_SUCCESS) {
                        throw std::runtime_error("GraphicsHub::submit(DrawImGui): vkCreateRenderPass failed");
                    }
                }

                if (!impl_->imguiInitialized) {
                    IMGUI_CHECKVERSION();
                    ImGui::CreateContext();
                    ImGui::StyleColorsDark();
                    ImGui_ImplSDL3_InitForVulkan(ws.sdlWindow);

                    ImGui_ImplVulkan_InitInfo initInfo{};
                    initInfo.ApiVersion = impl_->vulkanApiVersion;
                    initInfo.Instance = impl_->instance;
                    initInfo.PhysicalDevice = impl_->physicalDevice;
                    initInfo.Device = impl_->device;
                    initInfo.QueueFamily = impl_->graphicsQueueFamily;
                    initInfo.Queue = impl_->graphicsQueue;
                    initInfo.DescriptorPoolSize = 64;
                    initInfo.MinImageCount = 2;
                    initInfo.ImageCount = 2;
                    initInfo.PipelineInfoMain.RenderPass = impl_->imguiRenderPass;
                    initInfo.PipelineInfoMain.MSAASamples = VK_SAMPLE_COUNT_1_BIT;
                    if (!ImGui_ImplVulkan_Init(&initInfo)) {
                        throw std::runtime_error("GraphicsHub::submit(DrawImGui): ImGui_ImplVulkan_Init failed");
                    }
                    impl_->imguiInitialized = true;
                    impl_->imguiWindow = ws.sdlWindow;
                } else if (impl_->imguiWindow != ws.sdlWindow) {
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
                if (vkCreateImageView(impl_->device, &ivInfo, nullptr, &dstView) != VK_SUCCESS) {
                    throw std::runtime_error("GraphicsHub::submit(DrawImGui): vkCreateImageView failed");
                }

                VkFramebufferCreateInfo fbInfo{};
                fbInfo.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
                fbInfo.renderPass = impl_->imguiRenderPass;
                fbInfo.attachmentCount = 1;
                fbInfo.pAttachments = &dstView;
                fbInfo.width = dstSlot.width;
                fbInfo.height = dstSlot.height;
                fbInfo.layers = 1;
                VkFramebuffer fb = VK_NULL_HANDLE;
                if (vkCreateFramebuffer(impl_->device, &fbInfo, nullptr, &fb) != VK_SUCCESS) {
                    vkDestroyImageView(impl_->device, dstView, nullptr);
                    throw std::runtime_error("GraphicsHub::submit(DrawImGui): vkCreateFramebuffer failed");
                }

                VkCommandBufferAllocateInfo cmdAlloc{};
                cmdAlloc.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
                cmdAlloc.commandPool = impl_->commandPool;
                cmdAlloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
                cmdAlloc.commandBufferCount = 1;
                VkCommandBuffer cmd = VK_NULL_HANDLE;
                vkAllocateCommandBuffers(impl_->device, &cmdAlloc, &cmd);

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
                rpBegin.renderPass = impl_->imguiRenderPass;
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
                VkSemaphoreSubmitInfo sigInfo{VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO, nullptr, impl_->timelineSemaphore, signalVal, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0};
                VkSubmitInfo2 submitInfo{};
                submitInfo.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
                submitInfo.commandBufferInfoCount = 1;
                submitInfo.pCommandBufferInfos = &cmdInfo;
                submitInfo.signalSemaphoreInfoCount = 1;
                submitInfo.pSignalSemaphoreInfos = &sigInfo;
                if (vkQueueSubmit2(impl_->graphicsQueue, 1, &submitInfo, VK_NULL_HANDLE) != VK_SUCCESS) {
                    vkFreeCommandBuffers(impl_->device, impl_->commandPool, 1, &cmd);
                    vkDestroyFramebuffer(impl_->device, fb, nullptr);
                    vkDestroyImageView(impl_->device, dstView, nullptr);
                    throw std::runtime_error("GraphicsHub::submit(DrawImGui): vkQueueSubmit2 failed");
                }

                dstSlot.layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                dstSlot.lastSignalVal = signalVal;
                impl_->lastSubmittedSignal = signalVal;

                Impl::RetiredGpuResources ret{};
                ret.signalValue = signalVal;
                ret.cmd = cmd;
                ret.views.push_back(dstView);
                ret.fb = fb;
                impl_->retireQueue.push_back(std::move(ret));
                break;
            }
            case Impl::PendingTask::Kind::RenderVector3D: {
                auto& dstSlot = impl_->getImageSlot(task.target);
                const auto& vpPayload = task.vectorPayload;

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
                    if (vma_bridge::createImage(impl_->allocator, &depthInfo, &dstSlot.depthImage, &dstSlot.depthAllocation) != VK_SUCCESS) {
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
                if (vkCreateImageView(impl_->device, &colorViewInfo, nullptr, &colorView) != VK_SUCCESS) {
                    throw std::runtime_error("GraphicsHub::submit(RenderVector3D): vkCreateImageView(color) failed");
                }

                VkImageViewCreateInfo depthViewInfo{};
                depthViewInfo.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
                depthViewInfo.image = dstSlot.depthImage;
                depthViewInfo.viewType = VK_IMAGE_VIEW_TYPE_2D;
                depthViewInfo.format = VK_FORMAT_D32_SFLOAT;
                depthViewInfo.subresourceRange = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 1, 0, 1};
                VkImageView depthView = VK_NULL_HANDLE;
                if (vkCreateImageView(impl_->device, &depthViewInfo, nullptr, &depthView) != VK_SUCCESS) {
                    vkDestroyImageView(impl_->device, colorView, nullptr);
                    throw std::runtime_error("GraphicsHub::submit(RenderVector3D): vkCreateImageView(depth) failed");
                }

                const std::uint64_t signalVal = task.assignedTimeline;
                Impl::RetiredGpuResources ret{};
                ret.signalValue = signalVal;
                ret.views.push_back(colorView);
                ret.views.push_back(depthView);

                auto uploadBdaBuffer = [&](const void* src, std::size_t bytes) -> VkDeviceAddress {
                    VkBufferCreateInfo bInfo{};
                    bInfo.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
                    bInfo.size = std::max<std::size_t>(16U, bytes);
                    bInfo.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT;
                    bInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
                    VkBuffer buf = VK_NULL_HANDLE;
                    void* alloc = nullptr;
                    if (vma_bridge::createBuffer(impl_->allocator, &bInfo, true, &buf, &alloc) != VK_SUCCESS) {
                        throw std::runtime_error("GraphicsHub::submit(RenderVector3D): createBuffer(BDA) failed");
                    }
                    ret.extraBuffers.emplace_back(buf, alloc);
                    void* mapped = nullptr;
                    if (vma_bridge::mapMemory(impl_->allocator, alloc, &mapped) != VK_SUCCESS) {
                        throw std::runtime_error("GraphicsHub::submit(RenderVector3D): mapMemory failed");
                    }
                    if (bytes > 0 && src != nullptr) {
                        std::memcpy(mapped, src, bytes);
                    }
                    vma_bridge::flushAllocation(impl_->allocator, alloc, 0, bytes);
                    vma_bridge::unmapMemory(impl_->allocator, alloc);
                    VkBufferDeviceAddressInfo addrInfo{VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO, nullptr, buf};
                    return vkGetBufferDeviceAddress(impl_->device, &addrInfo);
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
                    if (b.kind == Impl::PendingTask::VectorBatch::Kind::Points && b.count > 1U && b.data.size() >= b.count * 4U) {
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
                cmdAlloc.commandPool = impl_->commandPool;
                cmdAlloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
                cmdAlloc.commandBufferCount = 1;
                VkCommandBuffer cmd = VK_NULL_HANDLE;
                vkAllocateCommandBuffers(impl_->device, &cmdAlloc, &cmd);
                ret.cmd = cmd;

                VkCommandBufferBeginInfo beginInfo{};
                beginInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
                beginInfo.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
                vkBeginCommandBuffer(cmd, &beginInfo);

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
                if (impl_->pfnCmdSetPolygonModeEXT) impl_->pfnCmdSetPolygonModeEXT(cmd, VK_POLYGON_MODE_FILL);
                if (impl_->pfnCmdSetRasterizationSamplesEXT) impl_->pfnCmdSetRasterizationSamplesEXT(cmd, VK_SAMPLE_COUNT_1_BIT);
                const VkSampleMask sampleMask = 0x1U;
                if (impl_->pfnCmdSetSampleMaskEXT) impl_->pfnCmdSetSampleMaskEXT(cmd, VK_SAMPLE_COUNT_1_BIT, &sampleMask);
                if (impl_->pfnCmdSetAlphaToCoverageEnableEXT) impl_->pfnCmdSetAlphaToCoverageEnableEXT(cmd, VK_FALSE);
                if (impl_->pfnCmdSetVertexInputEXT) impl_->pfnCmdSetVertexInputEXT(cmd, 0, nullptr, 0, nullptr);

                const VkBool32 blendOn = VK_TRUE;
                if (impl_->pfnCmdSetColorBlendEnableEXT) impl_->pfnCmdSetColorBlendEnableEXT(cmd, 0, 1, &blendOn);
                VkColorBlendEquationEXT blendEq{};
                blendEq.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
                blendEq.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
                blendEq.colorBlendOp = VK_BLEND_OP_ADD;
                blendEq.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
                blendEq.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
                blendEq.alphaBlendOp = VK_BLEND_OP_ADD;
                if (impl_->pfnCmdSetColorBlendEquationEXT) impl_->pfnCmdSetColorBlendEquationEXT(cmd, 0, 1, &blendEq);
                const VkColorComponentFlags rgbaMask =
                    VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
                if (impl_->pfnCmdSetColorWriteMaskEXT) impl_->pfnCmdSetColorWriteMaskEXT(cmd, 0, 1, &rgbaMask);

                const VkShaderStageFlagBits allStages[5]{
                    VK_SHADER_STAGE_VERTEX_BIT,
                    VK_SHADER_STAGE_TESSELLATION_CONTROL_BIT,
                    VK_SHADER_STAGE_TESSELLATION_EVALUATION_BIT,
                    VK_SHADER_STAGE_GEOMETRY_BIT,
                    VK_SHADER_STAGE_FRAGMENT_BIT,
                };

                for (const auto& d : draws) {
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
                            isPts ? impl_->scanvasPointVert : impl_->scanvasLineVert,
                            VK_NULL_HANDLE, VK_NULL_HANDLE, VK_NULL_HANDLE,
                            isPts ? impl_->scanvasPointFrag : impl_->scanvasLineFrag,
                        };
                        impl_->pfnCmdBindShaders(cmd, 5, allStages, shaders);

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
                            std::array<float, 3> ambientColor;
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
                        pc.radiusOrHalfW = isPts ? std::max(0.5f, d.art.strokeWidthPx) : std::max(0.5f, d.art.strokeWidthPx * 0.5f);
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
                        pc.ptr = d.dataAddr;
                        pc.lights = lightsAddr;
                        pc.ambientColor = vpPayload.ambientColor;
                        pc.lightCount = vpPayload.lightCount;
                        pc.shadingMode = d.art.enableLighting ? static_cast<std::uint32_t>(d.art.shadingMode) : 2U;
                        pc.emissiveIntensity = d.art.emissiveIntensity;
                        pc.ambientStrength = d.art.ambientStrength;
                        pc.diffuseStrength = d.art.diffuseStrength;
                        vkCmdPushConstants(cmd, impl_->scanvasPipeLayout,
                                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                           0, sizeof(pc), &pc);
                        vkCmdDraw(cmd, isPts ? 3U : 6U, d.count, 0, 0);
                    } else if (d.kind == Impl::PendingTask::VectorBatch::Kind::Mesh) {
                        const VkShaderEXT shaders[5]{
                            impl_->scanvasMeshVert,
                            VK_NULL_HANDLE, VK_NULL_HANDLE, VK_NULL_HANDLE,
                            impl_->scanvasMeshFrag,
                        };
                        impl_->pfnCmdBindShaders(cmd, 5, allStages, shaders);

                        struct alignas(16) MeshPc {
                            std::array<float, 16> vp;
                            std::array<float, 4> primary;
                            std::array<float, 4> secondary;
                            std::array<float, 3> camPos;
                            float ambient;
                            std::array<float, 3> ambientColor;
                            float diffuse;
                            float specular;
                            float shininess;
                            std::uint32_t colorMode;
                            std::uint32_t shadingMode;
                            std::uint32_t wireframeOverlay;
                            float fresnelStrength;
                            float fresnelPower;
                            float gridScale;
                            float emissiveIntensity;
                            float backlightWrap;
                            std::uint32_t lightCount;
                            std::uint32_t pad0;
                            VkDeviceAddress vertices;
                            VkDeviceAddress indices;
                            VkDeviceAddress lights;
                            std::uint32_t pad1;
                            std::uint32_t pad2;
                        } pc{};
                        static_assert(sizeof(MeshPc) == 208);
                        pc.vp = vpPayload.vp;
                        pc.primary = d.art.primaryColor;
                        pc.secondary = d.art.secondaryColor;
                        pc.camPos = vpPayload.camPos;
                        pc.ambient = d.art.ambientStrength;
                        pc.ambientColor = vpPayload.ambientColor;
                        pc.diffuse = d.art.diffuseStrength;
                        pc.specular = d.art.specularStrength;
                        pc.shininess = d.art.shininess;
                        pc.colorMode = static_cast<std::uint32_t>(d.art.colorMode);
                        pc.shadingMode = d.art.enableLighting ? static_cast<std::uint32_t>(d.art.shadingMode) : 2U;
                        pc.wireframeOverlay = d.art.wireframeOverlay ? 1U : 0U;
                        pc.fresnelStrength = d.art.fresnelStrength;
                        pc.fresnelPower = d.art.fresnelPower;
                        pc.gridScale = d.art.gridScale;
                        pc.emissiveIntensity = d.art.emissiveIntensity;
                        pc.backlightWrap = d.art.backlightWrap;
                        pc.lightCount = vpPayload.lightCount;
                        pc.vertices = d.dataAddr;
                        pc.indices = d.idxAddr;
                        pc.lights = lightsAddr;
                        vkCmdPushConstants(cmd, impl_->scanvasPipeLayout,
                                           VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                                           0, sizeof(pc), &pc);
                        vkCmdDraw(cmd, d.count, 1, 0, 0);
                    } else {
                        const auto pair = impl_->getOrCompileCustomSlangShader(d.customArt);
                        const VkShaderEXT shaders[5]{
                            pair.vert,
                            VK_NULL_HANDLE, VK_NULL_HANDLE, VK_NULL_HANDLE,
                            pair.frag,
                        };
                        impl_->pfnCmdBindShaders(cmd, 5, allStages, shaders);

                        struct alignas(16) CustomMeshPc {
                            std::array<float, 16> vp;
                            std::array<float, 4> primary;
                            std::array<float, 4> secondary;
                            std::array<float, 4> params0;
                            std::array<float, 4> params1;
                            std::array<float, 3> camPos;
                            float timeSec;
                            std::array<float, 3> ambientColor;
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
                        pc.ambientColor = vpPayload.ambientColor;
                        pc.lightCount = vpPayload.lightCount;
                        pc.vertices = d.dataAddr;
                        pc.indices = d.idxAddr;
                        pc.lights = lightsAddr;
                        vkCmdPushConstants(cmd, impl_->scanvasPipeLayout,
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
                vkEndCommandBuffer(cmd);

                VkCommandBufferSubmitInfo cmdInfo{VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO, nullptr, cmd, 0};
                VkSemaphoreSubmitInfo sigInfo{
                    VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO, nullptr,
                    impl_->timelineSemaphore, signalVal, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, 0};
                VkSubmitInfo2 submitInfo{};
                submitInfo.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
                submitInfo.commandBufferInfoCount = 1;
                submitInfo.pCommandBufferInfos = &cmdInfo;
                submitInfo.signalSemaphoreInfoCount = 1;
                submitInfo.pSignalSemaphoreInfos = &sigInfo;
                if (vkQueueSubmit2(impl_->graphicsQueue, 1, &submitInfo, VK_NULL_HANDLE) != VK_SUCCESS) {
                    throw std::runtime_error("GraphicsHub::submit(RenderVector3D): vkQueueSubmit2 failed");
                }

                dstSlot.layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                dstSlot.lastSignalVal = signalVal;
                impl_->lastSubmittedSignal = std::max(impl_->lastSubmittedSignal, signalVal);
                impl_->retireQueue.push_back(std::move(ret));
                break;
            }
            case Impl::PendingTask::Kind::RetireImage: {
                break;
            }
        }
        if (task.target || task.background || !task.blendLayers.empty()) {
            Impl::RetiredGpuResources pin{};
            pin.signalValue = impl_->lastSubmittedSignal;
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
                impl_->retireQueue.push_back(std::move(pin));
            }
        }
    }

    impl_->reclaimCompleted(false);
    return GpuTimelineSync{impl_->lastSubmittedSignal};
}

void GraphicsHub::waitIdle() {
    if (impl_ == nullptr) {
        return;
    }
    if (!impl_->pendingTasks.empty()) {
        static_cast<void>(submitAndReclaim());
    }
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
        static_cast<void>(submitAndReclaim());
    }
    auto& slot = impl_->getImageSlot(target);
    if (slot.lastSignalVal > 0) {
        waitTimeline(slot.lastSignalVal);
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

void GraphicsHub::exportPng(GpuImageHandle target, std::string_view filePath) {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::exportPng: null hub");
    }
    if (!impl_->pendingTasks.empty()) {
        static_cast<void>(submitAndReclaim());
    }
    auto& slot = impl_->getImageSlot(target);
    if (slot.lastSignalVal > 0) {
        waitTimeline(slot.lastSignalVal);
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
    if (!stb_bridge::writePng(pathStr.c_str(), width, height, rgbaPixels)) {
        throw std::runtime_error("GraphicsHub::exportRgbaToPng: stbi_write_png failed");
    }
}

} // namespace stucanvas::graphics
