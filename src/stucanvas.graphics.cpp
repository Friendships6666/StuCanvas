module;

#include "stucanvas.vma_impl.h"
#include "stucanvas.stb_impl.h"
#include "stucanvas.filament_impl.h"
#include "stucanvas.ffmpeg_impl.h"
#include "cycles_ipc_protocol.h"
#include "image_blend_spv.h"
#include "rgba_to_nv12_spv.h"

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <SDL3/SDL.h>
#include <SDL3/SDL_vulkan.h>

#include "include/core/SkAlphaType.h"
#include "include/core/SkBlendMode.h"
#include "include/core/SkBlurTypes.h"
#include "include/core/SkCanvas.h"
#include "include/core/SkColor.h"
#include "include/core/SkColorFilter.h"
#include "include/core/SkColorSpace.h"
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
            case stucanvas::svgx::SvgXPathVerb::Close:
                builder.close();
                break;
        }
    }
    return builder.detach();
}

void collectClipPaths(const stucanvas::svgx::SvgXGroup& group, SkPathBuilder& combined) {
    for (const auto& child : group.children) {
        if (child.kind == stucanvas::svgx::SvgXNodeKind::Path) {
            SkPath p = buildSkPath(child.path.segments, child.path.fill.rule);
            const SkMatrix m = toSkMatrix(group.transform);
            p = p.makeTransform(m);
            combined.addPath(p);
        } else if (child.kind == stucanvas::svgx::SvgXNodeKind::Group) {
            collectClipPaths(child.group, combined);
        } else if (child.kind == stucanvas::svgx::SvgXNodeKind::Text) {
            collectClipPaths(child.text.flattened, combined);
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
    if (attrs.trimPath.enabled) {
        chainPe(SkTrimPathEffect::Make(
            static_cast<SkScalar>(attrs.trimPath.startT),
            static_cast<SkScalar>(attrs.trimPath.stopT),
            attrs.trimPath.inverted ? SkTrimPathEffect::Mode::kInverted : SkTrimPathEffect::Mode::kNormal));
    }
    if (pe) {
        paint.setPathEffect(pe);
    }

    // Shaders (SweepGradient / PerlinNoise / SkSL RuntimeEffect)
    if (attrs.sweepGradient.enabled && !attrs.sweepGradient.stops.empty()) {
        std::vector<SkColor4f> colors;
        std::vector<float> pos;
        colors.reserve(attrs.sweepGradient.stops.size());
        pos.reserve(attrs.sweepGradient.stops.size());
        for (const auto& stop : attrs.sweepGradient.stops) {
            colors.push_back(toSkColor4f(stop.color, 1.0));
            pos.push_back(static_cast<float>(stop.offset));
        }
        const SkGradient::Colors gradColors(
            SkSpan<const SkColor4f>(colors.data(), colors.size()),
            SkSpan<const float>(pos.data(), pos.size()),
            toSkTileMode(attrs.sweepGradient.tileMode));
        const SkGradient grad(gradColors, toSkGradientInterpolation(attrs));
        const SkMatrix lm = toSkMatrix(attrs.sweepGradient.transform);
        if (auto shader = SkShaders::SweepGradient(
                SkPoint::Make(static_cast<SkScalar>(attrs.sweepGradient.cx),
                              static_cast<SkScalar>(attrs.sweepGradient.cy)),
                static_cast<SkScalar>(attrs.sweepGradient.startAngle),
                static_cast<SkScalar>(attrs.sweepGradient.endAngle),
                grad,
                &lm)) {
            paint.setShader(shader);
        }
    }

    if (attrs.perlinNoise.enabled) {
        const SkISize tileSize = SkISize::Make(attrs.perlinNoise.tileWidth, attrs.perlinNoise.tileHeight);
        const SkISize* tilePtr = (tileSize.width() > 0 && tileSize.height() > 0) ? &tileSize : nullptr;
        sk_sp<SkShader> noiseShader = attrs.perlinNoise.fractal
            ? SkShaders::MakeFractalNoise(static_cast<SkScalar>(attrs.perlinNoise.baseFreqX),
                                          static_cast<SkScalar>(attrs.perlinNoise.baseFreqY),
                                          attrs.perlinNoise.numOctaves,
                                          static_cast<SkScalar>(attrs.perlinNoise.seed),
                                          tilePtr)
            : SkShaders::MakeTurbulence(static_cast<SkScalar>(attrs.perlinNoise.baseFreqX),
                                        static_cast<SkScalar>(attrs.perlinNoise.baseFreqY),
                                        attrs.perlinNoise.numOctaves,
                                        static_cast<SkScalar>(attrs.perlinNoise.seed),
                                        tilePtr);
        if (noiseShader) {
            paint.setShader(noiseShader);
        }
    }

    if (!attrs.skslShader.empty()) {
        auto result = SkRuntimeEffect::MakeForShader(SkString(attrs.skslShader.data(), attrs.skslShader.size()));
        if (result.effect) {
            sk_sp<SkData> uniformData;
            if (!attrs.skslUniforms.empty()) {
                uniformData = SkData::MakeWithCopy(attrs.skslUniforms.data(),
                                                   attrs.skslUniforms.size() * sizeof(float));
            }
            if (auto shader = result.effect->makeShader(uniformData, {})) {
                paint.setShader(shader);
            }
        }
    }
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
    switch (node.kind) {
        case stucanvas::svgx::SvgXNodeKind::Group:
            renderGroup(canvas, node.group, node.skia);
            break;
        case stucanvas::svgx::SvgXNodeKind::Path:
            renderPath(canvas, node.path, node.skia);
            break;
        case stucanvas::svgx::SvgXNodeKind::Image:
            renderImage(canvas, node.image, node.skia);
            break;
        case stucanvas::svgx::SvgXNodeKind::Text:
            renderGroup(canvas, node.text.flattened, node.skia);
            break;
    }
}

} // namespace

struct GraphicsHub::Impl {
    struct ImageSlot {
        bool alive{false};
        bool inPool{false};
        bool pendingWrite{false};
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
            BlendImages,
            EncodeVideoFrame,
            PresentWindow,
            RetireImage
        };
        Kind kind{Kind::RenderSvgX};
        GpuImageHandle target{};
        GpuImageHandle background{};
        stucanvas::svgx::SvgXDocument svgDoc{};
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
        std::uint64_t assignedTimeline{0};
        cycles_ipc::RenderRequestHeader cyclesHeader{};
        int cyclesSceneFd{-1};
        std::string cyclesWorkerPath{};
    };

    struct RetiredGpuResources {
        std::uint64_t signalValue{0};
        VkCommandBuffer cmd{VK_NULL_HANDLE};
        VkDescriptorPool descPool{VK_NULL_HANDLE};
        VkDescriptorSet descSet{VK_NULL_HANDLE};
        std::vector<VkImageView> views{};
        VkBuffer layerBuf{VK_NULL_HANDLE};
        void* layerAlloc{nullptr};
        GpuImageHandle retiredImage{};
    };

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

    std::uint32_t gpuVendorId{0};
    std::uint32_t gpuDeviceId{0};
    std::uint32_t gpuDriverVersion{0};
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

        std::string workerBin = explicitPath;
        if (workerBin.empty()) {
            if (const char* envWorker = std::getenv("STUCANVAS_CYCLES_WORKER");
                envWorker != nullptr && envWorker[0] != '\0' && ::access(envWorker, X_OK) == 0) {
                workerBin = envWorker;
            }
        }
        if (workerBin.empty()) {
            const std::array<const char*, 5> candidates{
                "third_party/cycles/build/bin/stucanvas_cycles_worker",
                "../third_party/cycles/build/bin/stucanvas_cycles_worker",
                "../../third_party/cycles/build/bin/stucanvas_cycles_worker",
                "./stucanvas_cycles_worker",
                "/opt/stucanvas/libexec/stucanvas/cycles/stucanvas_cycles_worker"};
            for (const char* cand : candidates) {
                if (::access(cand, X_OK) == 0) {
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
            const std::size_t slashPos = workerBin.find_last_of('/');
            if (slashPos != std::string::npos) {
                const std::string openjphPath = workerBin.substr(0, slashPos) + "/../../lib/linux_x64/openjph/lib";
                ::setenv("LD_LIBRARY_PATH", openjphPath.c_str(), 1);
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
            }
        }

        if (physicalDevice == VK_NULL_HANDLE) {
            cleanup();
            throw std::runtime_error("GraphicsHub: no physical device with graphics queue found");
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
            if (pfnCreateShaders == nullptr || pfnGetShaderBinaryData == nullptr ||
                pfnDestroyShader == nullptr || pfnCmdBindShaders == nullptr) {
                shaderObjectEnabled = false;
            }
        }

        if (const char* home = std::getenv("HOME"); home != nullptr && *home != '\0') {
            cacheDirStr = (std::filesystem::path(home) / ".StuCanvas" / "cache").string();
        } else {
            cacheDirStr = (std::filesystem::current_path() / ".StuCanvas" / "cache").string();
        }

        if (shaderObjectEnabled) {
            initBlendPipeline();
            initNv12Pipeline();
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
        shutdownCyclesWorker();
        cleanup();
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
            if (r.layerBuf != VK_NULL_HANDLE && allocator != nullptr) {
                vma_bridge::destroyBuffer(allocator, r.layerBuf, r.layerAlloc);
            }
            if (r.retiredImage.slot != 0 && r.retiredImage.slot <= images.size()) {
                auto& slot = images[r.retiredImage.slot - 1];
                if (slot.alive) {
                    slot.inPool = true;
                    slot.pendingWrite = false;
                    slot.lastUsedEpoch = currentEpoch;
                }
            }
        }
        retireQueue = std::move(remaining);

        // Epoch-based liveness & stale pool eviction
        for (auto& slot : images) {
            if (!slot.alive || slot.pendingWrite) {
                continue;
            }
            if (!slot.inPool && slot.lastSignalVal <= completed &&
                currentEpoch >= slot.lastUsedEpoch + 4U) {
                slot.inPool = true;
                slot.lastUsedEpoch = currentEpoch;
            }
            if (slot.inPool && (forceAll || (currentEpoch >= slot.lastUsedEpoch + 64U))) {
                if (allocator != nullptr) {
                    if (slot.image != VK_NULL_HANDLE) {
                        vma_bridge::destroyImage(allocator, slot.image, slot.allocation);
                    }
                    if (slot.depthImage != VK_NULL_HANDLE) {
                        vma_bridge::destroyImage(allocator, slot.depthImage, slot.depthAllocation);
                    }
                }
                slot = ImageSlot{};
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

        // Compute FNV-1a 64-bit hash of SPIR-V + GPU identity
        std::uint64_t spirvHash = 14695981039346656037ULL;
        const auto* spirvBytes = reinterpret_cast<const std::uint8_t*>(kImageBlendSpirv);
        const std::size_t spirvSize = sizeof(kImageBlendSpirv);
        for (std::size_t i = 0; i < spirvSize; ++i) {
            spirvHash ^= spirvBytes[i];
            spirvHash *= 1099511628211ULL;
        }

        struct ShaderCacheHeader {
            std::uint32_t magic{0x5343424EU}; // "SCBN"
            std::uint32_t vendorId{0};
            std::uint32_t deviceId{0};
            std::uint32_t driverVersion{0};
            std::uint64_t hash{0};
            std::uint64_t binarySize{0};
        };

        std::ostringstream hexName;
        hexName << "image_blend_" << std::hex << std::setw(16) << std::setfill('0') << spirvHash << ".bin";
        const std::filesystem::path cachePath = std::filesystem::path(cacheDirStr) / hexName.str();

        if (enableShaderCache && std::filesystem::exists(cachePath)) {
            std::ifstream in(cachePath, std::ios::binary);
            ShaderCacheHeader hdr{};
            if (in.read(reinterpret_cast<char*>(&hdr), sizeof(hdr)) &&
                hdr.magic == 0x5343424EU &&
                hdr.vendorId == gpuVendorId &&
                hdr.deviceId == gpuDeviceId &&
                hdr.driverVersion == gpuDriverVersion &&
                hdr.hash == spirvHash &&
                hdr.binarySize > 0 && hdr.binarySize < (64ULL * 1024ULL * 1024ULL)) {
                std::vector<std::uint8_t> binData(static_cast<std::size_t>(hdr.binarySize));
                if (in.read(reinterpret_cast<char*>(binData.data()), static_cast<std::streamsize>(hdr.binarySize))) {
                    VkShaderCreateInfoEXT binInfo{};
                    binInfo.sType = VK_STRUCTURE_TYPE_SHADER_CREATE_INFO_EXT;
                    binInfo.stage = VK_SHADER_STAGE_COMPUTE_BIT;
                    binInfo.codeType = VK_SHADER_CODE_TYPE_BINARY_EXT;
                    binInfo.codeSize = binData.size();
                    binInfo.pCode = binData.data();
                    binInfo.pName = "main";
                    binInfo.setLayoutCount = 1;
                    binInfo.pSetLayouts = &blendDescLayout;
                    binInfo.pushConstantRangeCount = 1;
                    binInfo.pPushConstantRanges = &pcRange;
                    if (pfnCreateShaders(device, 1, &binInfo, nullptr, &blendShader) == VK_SUCCESS) {
                        return;
                    }
                    blendShader = VK_NULL_HANDLE;
                }
            }
        }

        VkShaderCreateInfoEXT spvInfo{};
        spvInfo.sType = VK_STRUCTURE_TYPE_SHADER_CREATE_INFO_EXT;
        spvInfo.stage = VK_SHADER_STAGE_COMPUTE_BIT;
        spvInfo.codeType = VK_SHADER_CODE_TYPE_SPIRV_EXT;
        spvInfo.codeSize = spirvSize;
        spvInfo.pCode = kImageBlendSpirv;
        spvInfo.pName = "main";
        spvInfo.setLayoutCount = 1;
        spvInfo.pSetLayouts = &blendDescLayout;
        spvInfo.pushConstantRangeCount = 1;
        spvInfo.pPushConstantRanges = &pcRange;
        if (pfnCreateShaders(device, 1, &spvInfo, nullptr, &blendShader) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreateShadersEXT (SPIR-V) failed");
        }

        if (enableShaderCache) {
            std::size_t binSize = 0;
            if (pfnGetShaderBinaryData(device, blendShader, &binSize, nullptr) == VK_SUCCESS && binSize > 0) {
                std::vector<std::uint8_t> binData(binSize);
                if (pfnGetShaderBinaryData(device, blendShader, &binSize, binData.data()) == VK_SUCCESS) {
                    std::error_code ec;
                    std::filesystem::create_directories(cacheDirStr, ec);
                    std::ofstream out(cachePath, std::ios::binary | std::ios::trunc);
                    if (out) {
                        ShaderCacheHeader hdr{};
                        hdr.vendorId = gpuVendorId;
                        hdr.deviceId = gpuDeviceId;
                        hdr.driverVersion = gpuDriverVersion;
                        hdr.hash = spirvHash;
                        hdr.binarySize = binSize;
                        out.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));
                        out.write(reinterpret_cast<const char*>(binData.data()),
                                  static_cast<std::streamsize>(binSize));
                    }
                }
            }
        }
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

        std::uint64_t spirvHash = 14695981039346656037ULL;
        const auto* spirvBytes = reinterpret_cast<const std::uint8_t*>(kRgbaToNv12Spirv);
        const std::size_t spirvSize = sizeof(kRgbaToNv12Spirv);
        for (std::size_t i = 0; i < spirvSize; ++i) {
            spirvHash ^= spirvBytes[i];
            spirvHash *= 1099511628211ULL;
        }

        struct ShaderCacheHeader {
            std::uint32_t magic{0x53434E56U};
            std::uint32_t vendorId{0};
            std::uint32_t deviceId{0};
            std::uint32_t driverVersion{0};
            std::uint64_t hash{0};
            std::uint64_t binarySize{0};
        };

        std::ostringstream hexName;
        hexName << "rgba_to_nv12_" << std::hex << std::setw(16) << std::setfill('0') << spirvHash << ".bin";
        const std::filesystem::path cachePath = std::filesystem::path(cacheDirStr) / hexName.str();

        if (enableShaderCache && std::filesystem::exists(cachePath)) {
            std::ifstream in(cachePath, std::ios::binary);
            ShaderCacheHeader hdr{};
            if (in.read(reinterpret_cast<char*>(&hdr), sizeof(hdr)) &&
                hdr.magic == 0x53434E56U &&
                hdr.vendorId == gpuVendorId &&
                hdr.deviceId == gpuDeviceId &&
                hdr.driverVersion == gpuDriverVersion &&
                hdr.hash == spirvHash &&
                hdr.binarySize > 0 && hdr.binarySize < (64ULL * 1024ULL * 1024ULL)) {
                std::vector<std::uint8_t> binData(static_cast<std::size_t>(hdr.binarySize));
                if (in.read(reinterpret_cast<char*>(binData.data()), static_cast<std::streamsize>(hdr.binarySize))) {
                    VkShaderCreateInfoEXT binInfo{};
                    binInfo.sType = VK_STRUCTURE_TYPE_SHADER_CREATE_INFO_EXT;
                    binInfo.stage = VK_SHADER_STAGE_COMPUTE_BIT;
                    binInfo.codeType = VK_SHADER_CODE_TYPE_BINARY_EXT;
                    binInfo.codeSize = binData.size();
                    binInfo.pCode = binData.data();
                    binInfo.pName = "main";
                    binInfo.setLayoutCount = 1;
                    binInfo.pSetLayouts = &nv12DescLayout;
                    binInfo.pushConstantRangeCount = 1;
                    binInfo.pPushConstantRanges = &pcRange;
                    if (pfnCreateShaders(device, 1, &binInfo, nullptr, &nv12Shader) == VK_SUCCESS) {
                        return;
                    }
                    nv12Shader = VK_NULL_HANDLE;
                }
            }
        }

        VkShaderCreateInfoEXT spvInfo{};
        spvInfo.sType = VK_STRUCTURE_TYPE_SHADER_CREATE_INFO_EXT;
        spvInfo.stage = VK_SHADER_STAGE_COMPUTE_BIT;
        spvInfo.codeType = VK_SHADER_CODE_TYPE_SPIRV_EXT;
        spvInfo.codeSize = spirvSize;
        spvInfo.pCode = kRgbaToNv12Spirv;
        spvInfo.pName = "main";
        spvInfo.setLayoutCount = 1;
        spvInfo.pSetLayouts = &nv12DescLayout;
        spvInfo.pushConstantRangeCount = 1;
        spvInfo.pPushConstantRanges = &pcRange;
        if (pfnCreateShaders(device, 1, &spvInfo, nullptr, &nv12Shader) != VK_SUCCESS) {
            throw std::runtime_error("GraphicsHub: vkCreateShadersEXT (nv12 SPIR-V) failed");
        }

        if (enableShaderCache) {
            std::size_t binSize = 0;
            if (pfnGetShaderBinaryData(device, nv12Shader, &binSize, nullptr) == VK_SUCCESS && binSize > 0) {
                std::vector<std::uint8_t> binData(binSize);
                if (pfnGetShaderBinaryData(device, nv12Shader, &binSize, binData.data()) == VK_SUCCESS) {
                    std::error_code ec;
                    std::filesystem::create_directories(cacheDirStr, ec);
                    std::ofstream out(cachePath, std::ios::binary | std::ios::trunc);
                    if (out) {
                        ShaderCacheHeader hdr{};
                        hdr.vendorId = gpuVendorId;
                        hdr.deviceId = gpuDeviceId;
                        hdr.driverVersion = gpuDriverVersion;
                        hdr.hash = spirvHash;
                        hdr.binarySize = binSize;
                        out.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));
                        out.write(reinterpret_cast<const char*>(binData.data()),
                                  static_cast<std::streamsize>(binSize));
                    }
                }
            }
        }
    }

    ImageSlot& getImageSlot(GpuImageHandle handle) {
        if (handle.slot == 0 || handle.slot > images.size() ||
            !images[handle.slot - 1].alive || images[handle.slot - 1].inPool) {
            throw std::runtime_error("GraphicsHub: invalid or reclaimed GpuImageHandle");
        }
        return images[handle.slot - 1];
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

        for (std::size_t i = 0; i < images.size(); ++i) {
            auto& slot = images[i];
            if (slot.alive && slot.inPool && !slot.pendingWrite &&
                slot.width == width && slot.height == height &&
                slot.msaaSamples == normalizedMsaa &&
                slot.lastSignalVal <= completed) {
                slot.inPool = false;
                slot.pendingWrite = true;
                slot.lastUsedEpoch = currentEpoch;
                return GpuImageHandle{static_cast<std::uint32_t>(i + 1)};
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

        ImageSlot slot{};
        slot.alive = true;
        slot.inPool = false;
        slot.pendingWrite = true;
        slot.width = width;
        slot.height = height;
        slot.msaaSamples = normalizedMsaa;
        slot.image = image;
        slot.allocation = allocation;
        slot.layout = VK_IMAGE_LAYOUT_UNDEFINED;
        slot.lastUsedEpoch = currentEpoch;

        for (std::size_t i = 0; i < images.size(); ++i) {
            if (!images[i].alive) {
                images[i] = slot;
                return GpuImageHandle{static_cast<std::uint32_t>(i + 1)};
            }
        }
        images.push_back(slot);
        return GpuImageHandle{static_cast<std::uint32_t>(images.size())};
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
    : impl_(new Impl(config)) {}

GraphicsHub::GraphicsHub(GraphicsHub&& other) noexcept
    : impl_(std::exchange(other.impl_, nullptr)) {}

GraphicsHub& GraphicsHub::operator=(GraphicsHub&& other) noexcept {
    if (this != &other) {
        delete impl_;
        impl_ = std::exchange(other.impl_, nullptr);
    }
    return *this;
}

GraphicsHub::~GraphicsHub() {
    delete impl_;
}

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
        static_cast<void>(submit());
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
        static_cast<void>(submit());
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

NormalizationFrame3D computeSceneNormalization(const Scene3DConfig& scene) noexcept {
    if (scene.useLockedNormalization) {
        return NormalizationFrame3D{
            scene.lockedNormalization.center,
            scene.lockedNormalization.scale > 0.0 ? scene.lockedNormalization.scale : 1.0};
    }
    if (!scene.enableGlobalNormalization) {
        return NormalizationFrame3D{{0.0, 0.0, 0.0}, 1.0};
    }
    double minX = std::numeric_limits<double>::infinity();
    double minY = std::numeric_limits<double>::infinity();
    double minZ = std::numeric_limits<double>::infinity();
    double maxX = -std::numeric_limits<double>::infinity();
    double maxY = -std::numeric_limits<double>::infinity();
    double maxZ = -std::numeric_limits<double>::infinity();
    bool hasAny = false;

    for (const auto& m : scene.meshes) {
        const std::size_t vCount = m.positions.size() / 3U;
        const auto& c = m.modelMatrix.cols;
        for (std::size_t i = 0; i < vCount; ++i) {
            hasAny = true;
            const double x = m.positions[i * 3U + 0];
            const double y = m.positions[i * 3U + 1];
            const double z = m.positions[i * 3U + 2];
            const double wx = c[0] * x + c[4] * y + c[8] * z + c[12];
            const double wy = c[1] * x + c[5] * y + c[9] * z + c[13];
            const double wz = c[2] * x + c[6] * y + c[10] * z + c[14];
            minX = std::min(minX, wx);
            minY = std::min(minY, wy);
            minZ = std::min(minZ, wz);
            maxX = std::max(maxX, wx);
            maxY = std::max(maxY, wy);
            maxZ = std::max(maxZ, wz);
        }
    }

    if (!hasAny) {
        return NormalizationFrame3D{{0.0, 0.0, 0.0}, 1.0};
    }
    const double cx = 0.5 * (minX + maxX);
    const double cy = 0.5 * (minY + maxY);
    const double cz = 0.5 * (minZ + maxZ);
    const double hx = 0.5 * (maxX - minX);
    const double hy = 0.5 * (maxY - minY);
    const double hz = 0.5 * (maxZ - minZ);
    const double maxHalf = std::max({hx, hy, hz, 1e-12});
    return NormalizationFrame3D{Vec3d{cx, cy, cz}, 1.0 / maxHalf};
}

} // namespace

GpuImageHandle GraphicsHub::renderSvgX(std::uint32_t width,
                                         std::uint32_t height,
                                         const stucanvas::svgx::SvgXDocument& doc,
                                         std::uint8_t msaaSamples) {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::renderSvgX: null hub");
    }
    const GpuImageHandle target = impl_->acquirePooledImage(width, height, msaaSamples);

    Impl::PendingTask task{};
    task.kind = Impl::PendingTask::Kind::RenderSvgX;
    task.target = target;
    task.svgDoc = doc;
    impl_->pendingTasks.push_back(std::move(task));
    return target;
}

GpuImageHandle GraphicsHub::renderScene3D(std::uint32_t width,
                                            std::uint32_t height,
                                            const Scene3DConfig& scene,
                                            NormalizationFrame3D* outNormalization) {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::renderScene3D: null hub");
    }
    const GpuImageHandle target =
        impl_->acquirePooledImage(width, height, scene.msaaSamples);

    const NormalizationFrame3D norm = computeSceneNormalization(scene);
    if (outNormalization != nullptr) {
        *outNormalization = norm;
    }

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
    const ArtScene3DConfig& config,
    NormalizationFrame3D* outNormalization) {
    return renderGeometryScene3D(width, height, geometry, art, config, outNormalization);
}

GpuImageHandle GraphicsHub::renderGeometryScene3D(
    std::uint32_t width,
    std::uint32_t height,
    const stucanvas::geometry::GeometryGraph& geometry,
    const stucanvas::art::ArtStore& art,
    const ArtScene3DConfig& config,
    NormalizationFrame3D* outNormalization) {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::renderGeometryScene3D: null hub");
    }
    if (config.backend == Scene3DBackend::Cycles) {
        if (outNormalization != nullptr) {
            *outNormalization = NormalizationFrame3D{};
        }
        return impl_->dispatchCyclesScene3D(width, height, geometry, art, config);
    }
    const GpuImageHandle target =
        impl_->acquirePooledImage(width, height, config.msaaSamples);

    Scene3DConfig scene{};
    scene.camera = config.camera;
    scene.clearColor = config.clearColor;
    scene.msaaSamples = config.msaaSamples;
    scene.enableGlobalNormalization = config.enableGlobalNormalization;
    scene.useLockedNormalization = config.useLockedNormalization;
    scene.lockedNormalization = config.lockedNormalization;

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

    const auto& assets = geometry.assets();
    scene.meshes.reserve(config.items.size());
    task.artMeshMaterials.reserve(config.items.size());

    for (const auto& item : config.items) {
        const auto& gnode = geometry.node(item.geometryNodeId);
        const auto& meshRec = assets.mesh3(gnode.output);
        const double* posPtr = assets.mesh3Positions(meshRec);
        const std::uint32_t* idxPtr = assets.mesh3Indices(meshRec);

        Mesh3DInstance mi{};
        mi.positions.assign(posPtr, posPtr + static_cast<std::size_t>(meshRec.positionCount) * 3U);
        mi.indices.assign(idxPtr, idxPtr + static_cast<std::size_t>(meshRec.triangleCount) * 3U);
        mi.modelMatrix = item.modelMatrix;
        mi.castShadows = item.castShadows;
        mi.receiveShadows = item.receiveShadows;
        if (!item.customUvs.empty()) {
            mi.uvs = item.customUvs;
        }

        std::uint32_t matId = item.overrideMaterialId;
        if (matId == 0) {
            matId = gnode.artMaterialId;
        }
        if (matId == 0) {
            matId = art.boundMaterialForGeometry(item.geometryNodeId);
        }

        filament_bridge::FilamentMaterialInput matInput{};
        if (matId != 0) {
            const stucanvas::art::MaterialNode* mnode = art.findMaterial(matId);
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
            mi.baseColor = mnode->baseColor;
            mi.metallic = mnode->metallic;
            mi.roughness = mnode->roughness;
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

    const NormalizationFrame3D norm = computeSceneNormalization(scene);
    if (outNormalization != nullptr) {
        *outNormalization = norm;
    }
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

        std::uint64_t th = fnv1a64(&tr.width, sizeof(tr.width));
        th = fnv1a64(&tr.height, sizeof(tr.height), th);
        th = fnv1a64(&tr.format, sizeof(tr.format), th);
        th = fnv1a64(&rawBytes, sizeof(rawBytes), th);
        if (rawBytes > 0 && rawPtr != nullptr) {
            const std::size_t step = std::max<std::size_t>(1U, rawBytes / 4096U);
            for (std::size_t off = 0; off < rawBytes; off += step) {
                th ^= static_cast<std::uint64_t>(rawPtr[off]);
                th *= 1099511628211ULL;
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
    std::unordered_map<std::uint32_t, std::uint32_t> geomMap;

    const auto& assets = geometry.assets();
    for (const auto& item : config.items) {
        const auto& gnode = geometry.node(item.geometryNodeId);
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
            ? std::max(0.5f, l.intensity * 0.000025f)
            : std::max(1.0f, l.intensity * 0.00025f);
        lr.spotInnerConeRad = l.spotInnerConeRad;
        lr.spotOuterConeRad = l.spotOuterConeRad;
        lightRecs.push_back(lr);
    }

    const std::size_t headerTableBytes =
        texRecs.size() * sizeof(cycles_ipc::TextureRecord) +
        matRecs.size() * sizeof(cycles_ipc::MaterialRecord) +
        meshRecs.size() * sizeof(cycles_ipc::MeshRecord) +
        instRecs.size() * sizeof(cycles_ipc::InstanceRecord) +
        lightRecs.size() * sizeof(cycles_ipc::LightRecord);
    const std::size_t posOffset = headerTableBytes;
    const std::size_t posBytes = posBlob.size() * sizeof(float);
    const std::size_t idxOffset = posOffset + posBytes;
    const std::size_t idxBytes = idxBlob.size() * sizeof(std::uint32_t);
    const std::size_t texOffset = idxOffset + idxBytes;
    const std::size_t totalSceneBytes = std::max<std::size_t>(64U, texOffset + texBlob.size());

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
        writeVec(posBlob.data(), posBytes);
        writeVec(idxBlob.data(), idxBytes);
        writeVec(texBlob.data(), texBlob.size());
        ::munmap(sceneMap, totalSceneBytes);
    }

    Impl::PendingTask task{};
    task.kind = Impl::PendingTask::Kind::RenderCycles3D;
    task.target = target;
    task.cyclesSceneFd = sceneFd;

    auto& h = task.cyclesHeader;
    h.magic = cycles_ipc::kIpcMagic;
    h.version = cycles_ipc::kIpcVersion;
    h.width = width;
    h.height = height;
    h.samples = std::max(1U, config.rayTraceSamples);
    h.maxBounces = std::max(1U, config.rayTraceMaxBounces);
    h.deviceKind = static_cast<std::uint8_t>(cycles_ipc::DeviceKind::Auto);
    h.useDenoise = config.rayTraceDenoise ? 1U : 0U;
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

GpuTimelineSync GraphicsHub::submit() {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::submit: null hub");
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
                if (task.svgDoc.width > 0.0 && task.svgDoc.height > 0.0) {
                    const SkScalar sx = static_cast<SkScalar>(slot.width) / static_cast<SkScalar>(task.svgDoc.width);
                    const SkScalar sy = static_cast<SkScalar>(slot.height) / static_cast<SkScalar>(task.svgDoc.height);
                    canvas->scale(sx, sy);
                }
                renderNode(canvas, task.svgDoc.root);
                canvas->restore();
                impl_->syncImageLayoutFromSurface(slot, surface.get());
                impl_->grContext->flushAndSubmit(GrSyncCpu::kNo);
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
                req.enableGlobalNormalization = sc.enableGlobalNormalization;
                req.useLockedNormalization = sc.useLockedNormalization;
                req.lockedCenter = {sc.lockedNormalization.center.x, sc.lockedNormalization.center.y, sc.lockedNormalization.center.z};
                req.lockedScale = sc.lockedNormalization.scale;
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
                int fds[2]{task.cyclesSceneFd, impl_->cyclesOutFd};
                std::memcpy(CMSG_DATA(cmsg), fds, sizeof(fds));

                const ssize_t sent = ::sendmsg(impl_->cyclesSockFd, &msg, 0);
                if (task.cyclesSceneFd >= 0) {
                    ::close(task.cyclesSceneFd);
                    task.cyclesSceneFd = -1;
                }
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
            case Impl::PendingTask::Kind::RetireImage: {
                Impl::RetiredGpuResources ret{};
                ret.signalValue = impl_->lastSubmittedSignal;
                ret.retiredImage = task.target;
                impl_->retireQueue.push_back(std::move(ret));
                break;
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
        static_cast<void>(submit());
    }
    if (impl_->device != VK_NULL_HANDLE) {
        vkDeviceWaitIdle(impl_->device);
    }
    impl_->reclaimCompleted(true);
}

std::vector<std::uint8_t> GraphicsHub::readbackRgba(GpuImageHandle target) {
    if (impl_ == nullptr) {
        throw std::runtime_error("GraphicsHub::readbackRgba: null hub");
    }
    if (!impl_->pendingTasks.empty()) {
        static_cast<void>(submit());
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
        static_cast<void>(submit());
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
