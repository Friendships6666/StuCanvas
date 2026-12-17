module;

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

module stucanvas.geometry;

#include "geometry_vector_path_ops.h"

namespace stucanvas::geometry::detail {
namespace {

Point3d subtract(Point3d a, Point3d b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

Point3d divide(Point3d p, double divisor) {
    return {p.x / divisor, p.y / divisor, p.z / divisor};
}

Point3d cross(Point3d a, Point3d b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

double dot(Point3d a, Point3d b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

double length(Point3d p) {
    return std::hypot(p.x, p.y, p.z);
}

bool isFinite(Point3d p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

std::size_t pointCount(VectorPathVerb verb) {
    switch (verb) {
    case VectorPathVerb::MoveTo:
    case VectorPathVerb::LineTo: return 1;
    case VectorPathVerb::QuadTo:
    case VectorPathVerb::ConicTo: return 2;
    case VectorPathVerb::CubicTo: return 3;
    case VectorPathVerb::Close: return 0;
    }
    throw std::invalid_argument("VectorPath3d: invalid path verb");
}

void preparePlane(VectorPathDraw& draw, const std::vector<Point3d>& controls, double tolerance) {
    if (controls.empty()) return;
    const auto origin = controls.front();
    double span = 0;
    Point3d baseline{};
    for (const auto point : controls) {
        const auto delta = subtract(point, origin);
        const auto len = length(delta);
        if (!std::isfinite(len)) throw std::invalid_argument("VectorPath3d: path extent is not finite");
        if (len > span) {
            span = len;
            baseline = delta;
        }
    }
    Point3d u{1, 0, 0};
    Point3d normal{0, 0, 1};
    if (span != 0) {
        u = divide(baseline, span);
        double maxArea = 0;
        for (const auto point : controls) {
            const auto axis = cross(u, divide(subtract(point, origin), span));
            const auto area = length(axis);
            if (area > maxArea) {
                normal = axis;
                maxArea = area;
            }
        }
        if (maxArea > 0) normal = divide(normal, maxArea);
        else {
            // The closed path is collinear and contributes no fill area.
            const auto axis = std::abs(u.x) < 0.8 ? Point3d{1, 0, 0} : Point3d{0, 1, 0};
            normal = cross(u, axis);
            normal = divide(normal, length(normal));
        }
    }
    const auto v = cross(normal, u);
    draw.planeOrigin = origin;
    draw.planeU = u;
    draw.planeV = v;
    for (const auto point : controls) {
        const auto delta = subtract(point, origin);
        if (draw.style.fill && std::abs(dot(delta, normal)) > tolerance) {
            throw std::invalid_argument("VectorPath3d: filled paths must be coplanar, including control points");
        }
        const auto x = dot(delta, u);
        const auto y = dot(delta, v);
        if (!std::isfinite(x) || !std::isfinite(y)) throw std::invalid_argument("VectorPath3d: invalid plane bounds");
        draw.planeBounds[0] = std::min(draw.planeBounds[0], x);
        draw.planeBounds[1] = std::min(draw.planeBounds[1], y);
        draw.planeBounds[2] = std::max(draw.planeBounds[2], x);
        draw.planeBounds[3] = std::max(draw.planeBounds[3], y);
    }
}

VectorPathDraw makeDraw(std::vector<VectorPathSegment> segments, VectorPathStyle style, double tolerance) {
    if (!std::isfinite(style.strokeWidth) || style.strokeWidth < 0 || !std::isfinite(tolerance) || tolerance < 0) {
        throw std::invalid_argument("VectorPath3d: expected finite, non-negative stroke width and coplanar tolerance");
    }
    if (style.fillRule != svgx::SvgXFillRule::NonZero && style.fillRule != svgx::SvgXFillRule::EvenOdd) {
        throw std::invalid_argument("VectorPath3d: invalid fill rule");
    }
    std::vector<Point3d> controls;
    controls.reserve(segments.size());
    bool open = false;
    bool drawn = false;
    const auto checkClosed = [&] {
        if (style.fill && open && drawn) throw std::invalid_argument("VectorPath3d: filled contours must end with Close");
    };
    for (const auto& segment : segments) {
        if (segment.verb == VectorPathVerb::MoveTo) {
            checkClosed();
            open = true;
            drawn = false;
        } else if (!open) {
            throw std::invalid_argument("VectorPath3d: each contour must begin with MoveTo");
        } else if (segment.verb == VectorPathVerb::Close) {
            open = false;
        } else {
            drawn = true;
        }
        if (segment.verb == VectorPathVerb::ConicTo &&
            (!std::isfinite(segment.weight) || segment.weight <= 0)) {
            throw std::invalid_argument("VectorPath3d: conic weight must be finite and positive");
        }
        const std::array points{segment.p0, segment.p1, segment.p2};
        for (std::size_t i = 0; i < pointCount(segment.verb); ++i) {
            if (!isFinite(points[i])) throw std::invalid_argument("VectorPath3d: path coordinates must be finite");
            controls.push_back(points[i]);
        }
    }
    checkClosed();
    VectorPathDraw draw{.style = style, .segments = std::move(segments)};
    preparePlane(draw, controls, tolerance);
    return draw;
}

svgx::SvgXTransform compose(const svgx::SvgXTransform& a, const svgx::SvgXTransform& b) {
    return {.sx = a.sx * b.sx + a.kx * b.ky, .ky = a.ky * b.sx + a.sy * b.ky,
        .kx = a.sx * b.kx + a.kx * b.sy, .sy = a.ky * b.kx + a.sy * b.sy,
        .tx = a.sx * b.tx + a.kx * b.ty + a.tx, .ty = a.ky * b.tx + a.sy * b.ty + a.ty};
}

double opacity(double alpha) {
    if (!std::isfinite(alpha)) throw std::invalid_argument("SvgXToSCanvas: opacity must be finite");
    return std::clamp(alpha, 0.0, 1.0);
}

std::optional<svgx::SvgXColor> solidPaint(bool present, const svgx::SvgXPaint& paint, double alpha) {
    if (!present || paint.kind == svgx::SvgXPaintKind::None || alpha == 0) return std::nullopt;
    if (paint.kind != svgx::SvgXPaintKind::Color) {
        throw std::invalid_argument("SvgXToSCanvas: only solid path colors are supported");
    }
    auto color = paint.color;
    color.a = static_cast<std::uint8_t>(std::lround(color.a * alpha * opacity(paint.opacity)));
    return color.a == 0 ? std::nullopt : std::optional{color};
}

VectorPathSegment convert(const svgx::SvgXPathSegment& source, const svgx::SvgXTransform& t) {
    const auto point = [&](double x, double y) -> Point3d {
        return {t.sx * x + t.kx * y + t.tx, t.ky * x + t.sy * y + t.ty, 0.0};
    };
    using Verb = svgx::SvgXPathVerb;
    switch (source.verb) {
    case Verb::MoveTo: return {.verb = VectorPathVerb::MoveTo, .p0 = point(source.x0, source.y0)};
    case Verb::LineTo: return {.verb = VectorPathVerb::LineTo, .p0 = point(source.x0, source.y0)};
    case Verb::QuadTo: return {.verb = VectorPathVerb::QuadTo, .p0 = point(source.x0, source.y0), .p1 = point(source.x1, source.y1)};
    case Verb::CubicTo: return {.verb = VectorPathVerb::CubicTo, .p0 = point(source.x0, source.y0),
        .p1 = point(source.x1, source.y1), .p2 = point(source.x2, source.y2)};
    case Verb::ConicTo: return {.verb = VectorPathVerb::ConicTo, .p0 = point(source.x0, source.y0),
        .p1 = point(source.x1, source.y1), .weight = source.weight};
    case Verb::Close: return {.verb = VectorPathVerb::Close};
    }
    throw std::invalid_argument("SvgXToSCanvas: invalid path verb");
}

std::vector<VectorPathSegment> closeForFill(const std::vector<VectorPathSegment>& segments, bool& changed) {
    std::vector<VectorPathSegment> result;
    result.reserve(segments.size());
    bool needsClose = false;
    const auto close = [&] {
        if (!needsClose) return;
        result.push_back({.verb = VectorPathVerb::Close});
        changed = true;
    };
    for (const auto& segment : segments) {
        if (segment.verb == VectorPathVerb::MoveTo) close();
        needsClose = segment.verb != VectorPathVerb::MoveTo && segment.verb != VectorPathVerb::Close;
        result.push_back(segment);
    }
    close();
    return result;
}

void appendPath(SCanvasAsset& out, const svgx::SvgXPath& path, const svgx::SvgXTransform& transform, double alpha) {
    if (!path.visible || path.segments.empty()) return;
    const double strokeScale = 0.5 * (std::hypot(transform.sx, transform.ky) + std::hypot(transform.kx, transform.sy));
    VectorPathStyle style{
        .fill = solidPaint(path.fill.present, path.fill.paint, alpha * opacity(path.fill.opacity)),
        .stroke = solidPaint(path.stroke.present && path.stroke.width > 0, path.stroke.paint,
                             alpha * opacity(path.stroke.opacity)),
        .strokeWidth = path.stroke.present ? path.stroke.width * strokeScale : 0,
        .fillRule = path.fill.rule,
        .strokeCap = path.stroke.lineCap,
        .strokeJoin = path.stroke.lineJoin,
    };
    if (!style.fill && !style.stroke) return;
    if (style.stroke && !path.stroke.dasharray.empty()) {
        throw std::invalid_argument("SvgXToSCanvas: dashed strokes are not supported");
    }
    std::vector<VectorPathSegment> segments;
    segments.reserve(path.segments.size());
    Point3d start{};
    bool closed = false;
    for (const auto& source : path.segments) {
        const auto segment = convert(source, transform);
        if (segment.verb == VectorPathVerb::MoveTo) {
            start = segment.p0;
        } else if (closed) {
            if (segment.verb == VectorPathVerb::Close) continue;
            // SVG allows a drawing command directly after Close, starting at the previous subpath origin.
            segments.push_back({.verb = VectorPathVerb::MoveTo, .p0 = start});
        }
        closed = segment.verb == VectorPathVerb::Close;
        segments.push_back(segment);
    }
    bool implicitClose = false;
    auto fillSegments = style.fill ? closeForFill(segments, implicitClose) : std::vector<VectorPathSegment>{};
    const bool strokeFirst = path.paintOrder == svgx::SvgXPaintOrder::StrokeAndFill;
    const auto firstDraw = out.draws.size();
    if (style.fill && style.stroke && (implicitClose || strokeFirst)) {
        auto fill = style;
        auto stroke = style;
        fill.stroke.reset();
        stroke.fill.reset();
        if (strokeFirst) out.draws.push_back(makeDraw(std::move(segments), stroke, 0));
        out.draws.push_back(makeDraw(std::move(fillSegments), fill, 0));
        if (!strokeFirst) out.draws.push_back(makeDraw(std::move(segments), stroke, 0));
    } else {
        out.draws.push_back(makeDraw(implicitClose ? std::move(fillSegments) : std::move(segments), style, 0));
    }
    const bool split = out.draws.size() - firstDraw > 1;
    for (std::size_t i = firstDraw; i < out.draws.size(); ++i) {
        auto& draw = out.draws[i];
        draw.importedStrokeScale = strokeScale;
        draw.inheritedOpacity = alpha;
        draw.continuesWritePath = i != firstDraw;
        draw.hasSeparateStroke = split && !draw.style.stroke;
    }
}

void appendNode(SCanvasAsset& out, const svgx::SvgXNode& node, const svgx::SvgXTransform& parent, double alpha) {
    alpha *= opacity(node.skia.alpha);
    if (alpha == 0) return;
    if (const auto* path = node.tryPath(); path && !path->visible) return;
    if (node.skia.blendMode != svgx::SvgXBlendMode::SrcOver || node.skia.trimPath.enabled ||
        node.skia.clipRRect.enabled) {
        throw std::invalid_argument("SvgXToSCanvas: blend modes, trimmed paths and rounded clips are not supported");
    }
    const auto* group = node.tryGroup();
    if (const auto* text = node.tryText()) group = &text->flattened;
    if (group) {
        alpha *= opacity(group->opacity);
        if (alpha == 0) return;
        if (group->clipPath.present || group->mask.present || !group->filters.empty() ||
            group->blendMode != svgx::SvgXBlendMode::SrcOver) {
            throw std::invalid_argument("SvgXToSCanvas: group clips, masks, filters and blend modes are not supported");
        }
        const auto transform = compose(parent, group->transform);
        std::vector<const svgx::SvgXNode*> ordered;
        ordered.reserve(group->children.size());
        for (const auto& child : group->children) ordered.push_back(&child);
        std::stable_sort(ordered.begin(), ordered.end(), [](auto a, auto b) { return a->skia.zIndex < b->skia.zIndex; });
        for (const auto* child : ordered) appendNode(out, *child, transform, alpha);
    } else if (const auto* path = node.tryPath()) {
        appendPath(out, *path, parent, alpha);
    } else {
        throw std::invalid_argument("SvgXToSCanvas: raster images are not supported");
    }
}

} // namespace

SCanvasAsset buildVectorPaths(const VectorPath3dDesc& desc) {
    SCanvasAsset out;
    out.draws.push_back(makeDraw(desc.segments, desc.style, desc.coplanarTolerance));
    return out;
}

SCanvasAsset buildVectorPathsFromSvgX(const svgx::SvgXDocument& doc, const SvgXToSCanvasDesc&) {
    if (!std::isfinite(doc.width) || !std::isfinite(doc.height) || doc.width < 0 || doc.height < 0) {
        throw std::invalid_argument("SvgXToSCanvas: invalid canvas size");
    }
    SCanvasAsset out;
    out.svgxCanvasSize = std::array{doc.width, doc.height};
    appendNode(out, doc.root, {}, 1.0);
    return out;
}

namespace {

double writeEasing(SvgXWriteEasing easing, double t) {
    t = std::clamp(t, 0.0, 1.0);
    switch (easing) {
    case SvgXWriteEasing::Linear: return t;
    case SvgXWriteEasing::SmoothStep: return t * t * (3.0 - 2.0 * t);
    case SvgXWriteEasing::EaseInOutCubic:
        return t < 0.5 ? 4.0 * t * t * t : 1.0 - std::pow(2.0 - 2.0 * t, 3.0) * 0.5;
    case SvgXWriteEasing::EaseOutCubic: return 1.0 - std::pow(1.0 - t, 3.0);
    case SvgXWriteEasing::EaseInOutQuad:
        return t < 0.5 ? 2.0 * t * t : 1.0 - std::pow(2.0 - 2.0 * t, 2.0) * 0.5;
    }
    return t;
}

svgx::SvgXColor fadeColor(svgx::SvgXColor color, double factor) {
    color.a = static_cast<std::uint8_t>(std::lround(color.a * std::clamp(factor, 0.0, 1.0)));
    return color;
}

} // namespace

SCanvasAsset applySCanvasWriteAnimation(const SCanvasAsset& source, double progress,
                                       const SvgXWriteAnimationConfig& config) {
    SCanvasAsset out = source;
    const auto count = static_cast<std::size_t>(std::count_if(out.draws.begin(), out.draws.end(),
        [](const auto& draw) { return !draw.continuesWritePath; }));
    const double global = config.reverse ? 1.0 - progress : progress;
    const double strokeRatio = std::clamp(config.strokeRatio, 0.01, 1.0);
    const double fillStart = std::clamp(config.fillStartRatio, 0.0, 0.999);
    std::size_t cursor = 0;
    for (auto& draw : out.draws) {
        if (!draw.continuesWritePath) ++cursor;
        const auto index = static_cast<double>(cursor > 0 ? cursor - 1 : 0);
        double local = global;
        if (count > 1 && config.order == SvgXWriteOrder::Sequential) {
            local = global * static_cast<double>(count) - index;
        } else if (count > 1 && config.order == SvgXWriteOrder::Staggered) {
            const double lag = std::clamp(config.lagRatio, 0.0, 1.0);
            const double span = 1.0 / (1.0 + lag * static_cast<double>(count - 1));
            local = (global - index * lag * span) / span;
        }
        local = std::clamp(local, 0.0, 1.0);
        const double strokeT = writeEasing(config.strokeEasing, local / strokeRatio);
        const double fillT = writeEasing(config.fillEasing, (local - fillStart) / (1.0 - fillStart));
        auto& style = draw.style;
        const bool synthesized = (!style.stroke || style.strokeWidth <= 0) &&
            !draw.hasSeparateStroke && config.synthesizeStrokeIfMissing;
        if (synthesized) {
            style.stroke = config.inheritFillColorForSynthesizedStroke && style.fill
                ? *style.fill : fadeColor(config.synthesizedStrokeColor, draw.inheritedOpacity);
            style.strokeWidth = std::max(0.0, config.synthesizedStrokeWidth * draw.importedStrokeScale);
            style.strokeCap = config.strokeCap;
            style.strokeJoin = config.strokeJoin;
        }
        if (style.stroke) {
            if (config.overrideStrokeColor) style.stroke = fadeColor(*config.overrideStrokeColor, draw.inheritedOpacity);
            if (config.overrideStrokeWidth) style.strokeWidth = std::max(0.0, *config.overrideStrokeWidth * draw.importedStrokeScale);
            if (synthesized && config.fadeOutSynthesizedStrokeAfterFill) style.stroke = fadeColor(*style.stroke, 1.0 - fillT);
            draw.strokeProgress *= strokeT;
            if (strokeT <= 1e-4 || style.stroke->a == 0 || style.strokeWidth <= 0) style.stroke.reset();
        }
        if (style.fill) {
            style.fill = fadeColor(*style.fill, fillT);
            if (fillT <= 1e-4 || style.fill->a == 0) style.fill.reset();
        }
    }
    return out;
}

} // namespace stucanvas::geometry::detail
