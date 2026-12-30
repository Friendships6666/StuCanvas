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


namespace stucanvas::graphics {

namespace {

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


namespace graphics_detail {
void renderSvgXNode(SkCanvas* canvas,
                    const stucanvas::svgx::SvgXNode& node,
                    const stucanvas::svgx::SvgXTransform& parentAbs) {
    renderNode(canvas, node, parentAbs);
}
} // namespace graphics_detail

} // namespace stucanvas::graphics
