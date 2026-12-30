module;

#include "modeling_sculpt.h"
#include "modeling_kernels.h"
#include "modeling_cgal.h"
#include "modeling_manifold.h"
#include "modeling_occt.h"
#include "modeling_openvdb.h"

#include <stuplot/utils/interval.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <numeric>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

module stucanvas.modeling;

#include "modeling_svgx.h"
#include "modeling_vector_path.h"


#include "modeling_internal.h"

namespace stucanvas::modeling {
using namespace modeling_detail;

// ============================================================================
// Mat4d
// ============================================================================

bool Mat4d::isIdentity() const noexcept {
    constexpr std::array<double, 16> kIdentRowMajor{
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0
    };
    for (std::size_t i = 0; i < 16; ++i) {
        if (std::abs(rows[i] - kIdentRowMajor[i]) > 1e-12) {
            return false;
        }
    }
    return true;
}

Point3d Mat4d::transformPoint(Point3d p) const noexcept {
    const double x = rows[0] * p.x + rows[1] * p.y + rows[2] * p.z + rows[3];
    const double y = rows[4] * p.x + rows[5] * p.y + rows[6] * p.z + rows[7];
    const double z = rows[8] * p.x + rows[9] * p.y + rows[10] * p.z + rows[11];
    const double w = rows[12] * p.x + rows[13] * p.y + rows[14] * p.z + rows[15];
    if (std::abs(w - 1.0) > 1e-12 && std::abs(w) > 1e-15) {
        return {x / w, y / w, z / w};
    }
    return {x, y, z};
}

Point3d Mat4d::transformVector(Point3d v) const noexcept {
    return {
        rows[0] * v.x + rows[1] * v.y + rows[2] * v.z,
        rows[4] * v.x + rows[5] * v.y + rows[6] * v.z,
        rows[8] * v.x + rows[9] * v.y + rows[10] * v.z
    };
}

Mat4d Mat4d::operator*(const Mat4d& rhsRowMajor) const noexcept {
    Mat4d outRowMajor{};
    for (std::size_t r = 0; r < 4; ++r) {
        for (std::size_t c = 0; c < 4; ++c) {
            double sum = 0.0;
            for (std::size_t k = 0; k < 4; ++k) {
                sum += rows[r * 4 + k] * rhsRowMajor.rows[k * 4 + c];
            }
            outRowMajor.rows[r * 4 + c] = sum;
        }
    }
    return outRowMajor;
}


// ============================================================================
// Vector & SvgX2d
// ============================================================================

Vector Vector::fromVectorPath(const VectorPath3dDesc& desc) {
    return Vector(detail::buildVectorPaths(desc));
}

Vector Vector::fromSvgX(const SvgX2d& svgx, const SvgXToVectorDesc& desc) {
    return Vector(detail::buildVectorPathsFromSvgX(svgx.document(), desc));
}

void Vector::applyWriteImpl(double progress, const SvgXWriteAnimationConfig& config) {
    mutableAsset() = detail::applyVectorWriteAnimation(readAsset(), progress, config);
}

void Vector::applyMorphImpl(const Vector& target, double progress) {
    const double t = std::clamp(progress, 0.0, 1.0);
    auto& out = mutableAsset();
    const auto& dst = target.readAsset();
    const std::size_t n = std::min(out.draws.size(), dst.draws.size());
    for (std::size_t i = 0; i < n; ++i) {
        auto& aSegs = out.draws[i].segments;
        const auto& bSegs = dst.draws[i].segments;
        const std::size_t sn = std::min(aSegs.size(), bSegs.size());
        for (std::size_t j = 0; j < sn; ++j) {
            auto lerpPt = [t](Point3d p, Point3d q) -> Point3d {
                return {p.x + (q.x - p.x) * t, p.y + (q.y - p.y) * t, p.z + (q.z - p.z) * t};
            };
            aSegs[j].p0 = lerpPt(aSegs[j].p0, bSegs[j].p0);
            aSegs[j].p1 = lerpPt(aSegs[j].p1, bSegs[j].p1);
            aSegs[j].p2 = lerpPt(aSegs[j].p2, bSegs[j].p2);
        }
    }
}

SvgX2d SvgX2d::fromRaw(stucanvas::svgx::SvgXDocument doc) {
    return SvgX2d(std::move(doc));
}

SvgX2d SvgX2d::fromRaw(RawSvgX2dDesc desc) {
    stucanvas::svgx::SvgXDocument doc{};
    doc.width = desc.width;
    doc.height = desc.height;
    doc.root.payload = stucanvas::svgx::SvgXGroup{};
    auto& rootChildren = doc.root.asGroup().children;

    double maxX = 0.0;
    double maxY = 0.0;
    auto trackPt = [&](double x, double y) noexcept {
        if (x > maxX) maxX = x;
        if (y > maxY) maxY = y;
    };

    for (auto& pDesc : desc.paths) {
        stucanvas::svgx::SvgXPath path{};
        if (!pDesc.segments.empty()) {
            for (const auto& s : pDesc.segments) {
                trackPt(s.x0, s.y0);
                if (s.verb == stucanvas::svgx::SvgXPathVerb::QuadTo ||
                    s.verb == stucanvas::svgx::SvgXPathVerb::ConicTo ||
                    s.verb == stucanvas::svgx::SvgXPathVerb::CubicTo) {
                    trackPt(s.x1, s.y1);
                }
                if (s.verb == stucanvas::svgx::SvgXPathVerb::CubicTo) {
                    trackPt(s.x2, s.y2);
                }
            }
            path.segments = std::move(pDesc.segments);
        } else if (!pDesc.points.empty()) {
            path.segments.reserve(pDesc.points.size() + (pDesc.closed ? 1U : 0U));
            for (std::size_t i = 0; i < pDesc.points.size(); ++i) {
                const auto& pt = pDesc.points[i];
                trackPt(pt.x, pt.y);
                path.segments.push_back(stucanvas::svgx::SvgXPathSegment{
                    .verb = (i == 0U) ? stucanvas::svgx::SvgXPathVerb::MoveTo
                                      : stucanvas::svgx::SvgXPathVerb::LineTo,
                    .x0 = pt.x,
                    .y0 = pt.y,
                });
            }
            if (pDesc.closed) {
                path.segments.push_back(stucanvas::svgx::SvgXPathSegment{
                    .verb = stucanvas::svgx::SvgXPathVerb::Close,
                });
            }
        }

        if (pDesc.fillColor.has_value()) {
            path.fill.present = true;
            path.fill.paint.kind = stucanvas::svgx::SvgXPaintKind::Color;
            path.fill.paint.color = *pDesc.fillColor;
            path.fill.opacity = std::clamp(pDesc.fillOpacity, 0.0, 1.0);
        } else {
            path.fill.present = false;
        }
        if (pDesc.strokeColor.has_value()) {
            path.stroke.present = true;
            path.stroke.paint.kind = stucanvas::svgx::SvgXPaintKind::Color;
            path.stroke.paint.color = *pDesc.strokeColor;
            path.stroke.width = std::max(0.0, pDesc.strokeWidth);
            path.stroke.opacity = std::clamp(pDesc.strokeOpacity, 0.0, 1.0);
            path.stroke.lineCap = pDesc.lineCap;
            path.stroke.lineJoin = pDesc.lineJoin;
        } else {
            path.stroke.present = false;
        }

        stucanvas::svgx::SvgXNode node{};
        node.id = std::move(pDesc.id);
        node.payload = std::move(path);
        rootChildren.push_back(std::move(node));
    }

    for (auto& rawNode : desc.nodes) {
        rootChildren.push_back(std::move(rawNode));
    }

    if (doc.width <= 0.0) doc.width = (maxX > 0.0) ? maxX : 100.0;
    if (doc.height <= 0.0) doc.height = (maxY > 0.0) ? maxY : 100.0;
    return SvgX2d(std::move(doc));
}

SvgX2d SvgX2d::fromSvg(std::string_view svgXml) {
    return SvgX2d(stucanvas::svgx::parseSvgX(svgXml));
}

SvgX2d SvgX2d::fromContours(const SvgXFlattenedContours& contours) {
    return SvgX2d(detail::createSvgXFromContours(contours));
}

namespace {
void applyStrokeOnlyStyle(stucanvas::svgx::SvgXDocument& doc, stucanvas::svgx::SvgXColor stroke, double strokeWidth) {
    doc.forEach([&](stucanvas::svgx::SvgXNode& node) {
        if (node.kind() == stucanvas::svgx::SvgXNodeKind::Path) {
            node.setFillColor({0, 0, 0, 0});
            node.setStrokeColor(stroke);
            node.setStrokeWidth(strokeWidth);
        }
    });
}

void applyFillOnlyStyle(stucanvas::svgx::SvgXDocument& doc, stucanvas::svgx::SvgXColor fill) {
    doc.forEach([&](stucanvas::svgx::SvgXNode& node) {
        if (node.kind() == stucanvas::svgx::SvgXNodeKind::Path) {
            node.setFillColor(fill);
            node.setStrokeColor({0, 0, 0, 0});
            node.setStrokeWidth(0.0);
        }
    });
}
} // namespace

SvgX2d SvgX2d::fromCircle(const Circle2d& c, stucanvas::svgx::SvgXColor stroke, double strokeWidth) {
    SvgXFlattenedContours fc{};
    const double pad = c.radius + strokeWidth + 4.0;
    fc.width = std::max(1.0, c.center.x + pad);
    fc.height = std::max(1.0, c.center.y + pad);
    std::vector<std::array<double, 2>> ring;
    constexpr int kSteps = 48;
    ring.reserve(kSteps);
    for (int i = 0; i < kSteps; ++i) {
        const double a = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(kSteps);
        ring.push_back({c.center.x + c.radius * std::cos(a), c.center.y + c.radius * std::sin(a)});
    }
    fc.contours.push_back(std::move(ring));
    fc.closed.push_back(true);
    fc.pathRingCounts.push_back(1U);
    fc.pathFillRules.push_back(0U);
    auto doc = detail::createSvgXFromContours(fc);
    applyStrokeOnlyStyle(doc, stroke, strokeWidth);
    return SvgX2d(std::move(doc));
}

SvgX2d SvgX2d::fromRectangle(const Rectangle2d& r, stucanvas::svgx::SvgXColor stroke, double strokeWidth) {
    SvgXFlattenedContours fc{};
    fc.width = std::max(1.0, r.maximum.x + strokeWidth + 4.0);
    fc.height = std::max(1.0, r.maximum.y + strokeWidth + 4.0);
    fc.contours.push_back({
        {r.minimum.x, r.minimum.y},
        {r.maximum.x, r.minimum.y},
        {r.maximum.x, r.maximum.y},
        {r.minimum.x, r.maximum.y}
    });
    fc.closed.push_back(true);
    fc.pathRingCounts.push_back(1U);
    fc.pathFillRules.push_back(0U);
    auto doc = detail::createSvgXFromContours(fc);
    applyStrokeOnlyStyle(doc, stroke, strokeWidth);
    return SvgX2d(std::move(doc));
}

SvgX2d SvgX2d::fromSegment(const Segment2d& s, stucanvas::svgx::SvgXColor stroke, double strokeWidth) {
    return fromLineSegments(LineSegments2d::fromSegments(std::vector<Segment2d>{s}), stroke, strokeWidth);
}

SvgX2d SvgX2d::fromLineSegments(const LineSegments2d& segs, stucanvas::svgx::SvgXColor stroke, double strokeWidth) {
    SvgXFlattenedContours fc{};
    double maxX = 1.0, maxY = 1.0;
    for (const auto& s : segs.segments()) {
        maxX = std::max({maxX, s.a.x, s.b.x});
        maxY = std::max({maxY, s.a.y, s.b.y});
        fc.contours.push_back({{s.a.x, s.a.y}, {s.b.x, s.b.y}});
        fc.closed.push_back(false);
        fc.pathRingCounts.push_back(1U);
        fc.pathFillRules.push_back(0U);
    }
    fc.width = maxX + strokeWidth + 4.0;
    fc.height = maxY + strokeWidth + 4.0;
    auto doc = detail::createSvgXFromContours(fc);
    applyStrokeOnlyStyle(doc, stroke, strokeWidth);
    return SvgX2d(std::move(doc));
}

SvgX2d SvgX2d::fromPointCloud(const PointCloud2d& cloud, double pointRadius, stucanvas::svgx::SvgXColor fill) {
    SvgXFlattenedContours fc{};
    double effRadius = pointRadius;
    stucanvas::svgx::SvgXColor effFill = fill;
    if (cloud.art().inlineVectorArt.has_value()) {
        const auto& va = *cloud.art().inlineVectorArt;
        if (pointRadius == 2.0 && va.strokeWidthPx > 0.0f) {
            effRadius = static_cast<double>(va.strokeWidthPx) * 0.5;
        }
        if (fill.r == 255 && fill.g == 255 && fill.b == 255 && fill.a == 255) {
            const auto toB = [](float v) -> std::uint8_t {
                const float cl = std::clamp(v, 0.0f, 1.0f);
                return static_cast<std::uint8_t>(std::lround(cl * 255.0f));
            };
            effFill = {toB(va.primaryColor[0]), toB(va.primaryColor[1]), toB(va.primaryColor[2]), toB(va.primaryColor[3])};
        }
    }
    const double r = std::max(1e-4, effRadius);
    double maxX = 1.0, maxY = 1.0;
    constexpr int kSteps = 12;
    fc.contours.reserve(cloud.points().size());
    fc.closed.reserve(cloud.points().size());
    fc.pathRingCounts.reserve(cloud.points().size());
    fc.pathFillRules.reserve(cloud.points().size());
    for (const auto& pt : cloud.points()) {
        maxX = std::max(maxX, pt.x + r);
        maxY = std::max(maxY, pt.y + r);
        std::vector<std::array<double, 2>> ring;
        ring.reserve(kSteps);
        for (int i = 0; i < kSteps; ++i) {
            const double a = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(kSteps);
            ring.push_back({pt.x + r * std::cos(a), pt.y + r * std::sin(a)});
        }
        fc.contours.push_back(std::move(ring));
        fc.closed.push_back(true);
        fc.pathRingCounts.push_back(1U);
        fc.pathFillRules.push_back(0U);
    }
    fc.width = maxX + 4.0;
    fc.height = maxY + 4.0;
    auto doc = detail::createSvgXFromContours(fc);
    applyFillOnlyStyle(doc, effFill);
    return SvgX2d(std::move(doc));
}

SvgX2d SvgX2d::fromImplicitContour(const ScalarImplicit2DFunc& fn, Rectangle2d domain, int resolution, stucanvas::svgx::SvgXColor stroke, double strokeWidth) {
    return LineSegments2d::fromImplicitContour(fn, domain, resolution).toSvgX(stroke, strokeWidth);
}

SvgX2d SvgX2d::fromParametricCurve(const ScalarParametric2DFunc& fn, double tMin, double tMax, int samples, stucanvas::svgx::SvgXColor stroke, double strokeWidth) {
    return LineSegments2d::fromParametricCurve(fn, tMin, tMax, samples).toSvgX(stroke, strokeWidth);
}

void SvgX2d::applyTransformImpl(const stucanvas::svgx::SvgXTransform& tx, std::string_view targetId, bool replaceExisting) {
    mutableDoc() = detail::applySvgXTransform(readDoc(), tx, targetId, replaceExisting);
}

void SvgX2d::applyRotateAroundImpl(Point2d pivot, double angleDeg) {
    const double rad = angleDeg * kDegToRad;
    const double c = std::cos(rad);
    const double s = std::sin(rad);
    if (std::abs(pivot.x) > 1e-12 || std::abs(pivot.y) > 1e-12) {
        applyTransformImpl({.sx = 1.0, .sy = 1.0, .tx = -pivot.x, .ty = -pivot.y}, "", false);
    }
    applyTransformImpl({.sx = c, .ky = s, .kx = -s, .sy = c}, "", false);
    if (std::abs(pivot.x) > 1e-12 || std::abs(pivot.y) > 1e-12) {
        applyTransformImpl({.sx = 1.0, .sy = 1.0, .tx = pivot.x, .ty = pivot.y}, "", false);
    }
}

namespace {

Point2d computeAnchorOnRect(const Rectangle2d& r, SvgXAlign align) noexcept {
    const double cx = 0.5 * (r.minimum.x + r.maximum.x);
    const double cy = 0.5 * (r.minimum.y + r.maximum.y);
    switch (align) {
    case SvgXAlign::TopLeft:      return {r.minimum.x, r.minimum.y};
    case SvgXAlign::TopCenter:    return {cx, r.minimum.y};
    case SvgXAlign::TopRight:     return {r.maximum.x, r.minimum.y};
    case SvgXAlign::CenterLeft:   return {r.minimum.x, cy};
    case SvgXAlign::CenterRight:  return {r.maximum.x, cy};
    case SvgXAlign::BottomLeft:   return {r.minimum.x, r.maximum.y};
    case SvgXAlign::BottomCenter: return {cx, r.maximum.y};
    case SvgXAlign::BottomRight:  return {r.maximum.x, r.maximum.y};
    case SvgXAlign::Center:
    default:                      return {cx, cy};
    }
}

} // namespace

Rectangle2d SvgX2d::bounds() const { return inspect().bounds; }

SvgXInspection2d SvgX2d::inspect() const {
    const auto fc = flatten(8U, false);
    SvgXInspection2d report{.contours = fc.contours.size(),
        .closedContours = static_cast<std::size_t>(std::count(fc.closed.begin(), fc.closed.end(), true))};
    auto& [lo, hi] = report.bounds;
    for (const auto& contour : fc.contours) {
        for (const auto& pt : contour) {
            if (report.points++ == 0) lo = hi = Point2d{.x = pt[0], .y = pt[1]};
            lo.x = std::min(lo.x, pt[0]);
            lo.y = std::min(lo.y, pt[1]);
            hi.x = std::max(hi.x, pt[0]);
            hi.y = std::max(hi.y, pt[1]);
        }
    }
    if (!report.points) hi = {.x = readDoc().width, .y = readDoc().height};
    return report;
}

Point2d SvgX2d::size() const {
    const Rectangle2d b = bounds();
    return {b.maximum.x - b.minimum.x, b.maximum.y - b.minimum.y};
}

Point2d SvgX2d::center() const {
    const Rectangle2d b = bounds();
    return {0.5 * (b.minimum.x + b.maximum.x), 0.5 * (b.minimum.y + b.maximum.y)};
}

Point2d SvgX2d::anchorPoint(SvgXAlign align) const {
    return computeAnchorOnRect(bounds(), align);
}

void SvgX2d::applyPlaceAtImpl(Point2d target, SvgXAlign anchor) {
    if (!std::isfinite(target.x) || !std::isfinite(target.y))
        throw std::invalid_argument("placeAt: expected a finite target");
    const Point2d src = anchorPoint(anchor);
    applyTransformImpl({.sx = 1.0, .sy = 1.0, .tx = target.x - src.x, .ty = target.y - src.y}, "", false);
}

void SvgX2d::applyFitIntoImpl(const Rectangle2d& rect, SvgXAlign align, bool preserveAspect) {
    const Rectangle2d b = bounds();
    const double curW = b.maximum.x - b.minimum.x;
    const double curH = b.maximum.y - b.minimum.y;
    const double dstW = std::max(0.0, rect.maximum.x - rect.minimum.x);
    const double dstH = std::max(0.0, rect.maximum.y - rect.minimum.y);
    if (curW <= 1e-12 || curH <= 1e-12 || dstW <= 1e-12 || dstH <= 1e-12) {
        return;
    }
    double sx = dstW / curW;
    double sy = dstH / curH;
    if (preserveAspect) {
        const double s = std::min(sx, sy);
        sx = s;
        sy = s;
    }
    applyTransformImpl({.sx = sx, .sy = sy}, "", false);
    applyPlaceAtImpl(computeAnchorOnRect(rect, align), align);
}

void SvgX2d::applyAlignInImpl(const Rectangle2d& container, SvgXAlign align, Point2d offset) {
    const Point2d target = computeAnchorOnRect(container, align);
    applyPlaceAtImpl({target.x + offset.x, target.y + offset.y}, align);
}

void SvgX2d::applyAlignToImpl(const SvgX2d& other, SvgXAlign selfAnchor, SvgXAlign otherAnchor, Point2d offset) {
    const Point2d target = other.anchorPoint(otherAnchor);
    applyPlaceAtImpl({target.x + offset.x, target.y + offset.y}, selfAnchor);
}

SvgX2d SvgX2d::merge(std::span<const SvgX2d> items) {
    stucanvas::svgx::SvgXDocument doc{};
    doc.root.payload = stucanvas::svgx::SvgXGroup{};
    auto& children = doc.root.asGroup().children;
    double maxW = 0.0;
    double maxH = 0.0;
    for (const auto& item : items) {
        const auto& d = item.document();
        maxW = std::max(maxW, d.width);
        maxH = std::max(maxH, d.height);
        children.push_back(d.root);
    }
    SvgX2d out(std::move(doc));
    const Rectangle2d b = out.bounds();
    out.mutableDoc().width = std::max(maxW, b.maximum.x);
    out.mutableDoc().height = std::max(maxH, b.maximum.y);
    return out;
}

SvgX2d SvgX2d::layoutRow(std::span<const SvgX2d> items, double gap, SvgXAlign verticalAlign) {
    if (items.empty()) return {};
    double maxH = 0.0;
    std::vector<Rectangle2d> itemBounds;
    itemBounds.reserve(items.size());
    for (const auto& item : items) {
        const Rectangle2d b = item.bounds();
        itemBounds.push_back(b);
        maxH = std::max(maxH, b.maximum.y - b.minimum.y);
    }
    double cursorX = 0.0;
    std::vector<SvgX2d> placed;
    placed.reserve(items.size());
    for (std::size_t i = 0; i < items.size(); ++i) {
        const Rectangle2d& b = itemBounds[i];
        const double w = b.maximum.x - b.minimum.x;
        const double h = b.maximum.y - b.minimum.y;
        double targetY = 0.0;
        switch (verticalAlign) {
        case SvgXAlign::TopLeft:
        case SvgXAlign::TopCenter:
        case SvgXAlign::TopRight:
            targetY = 0.0;
            break;
        case SvgXAlign::BottomLeft:
        case SvgXAlign::BottomCenter:
        case SvgXAlign::BottomRight:
            targetY = maxH - h;
            break;
        default:
            targetY = 0.5 * (maxH - h);
            break;
        }
        placed.push_back(items[i].placeAt({cursorX, targetY}, SvgXAlign::TopLeft));
        cursorX += w + gap;
    }
    return merge(placed);
}

SvgX2d SvgX2d::layoutColumn(std::span<const SvgX2d> items, double gap, SvgXAlign horizontalAlign) {
    if (items.empty()) return {};
    double maxW = 0.0;
    std::vector<Rectangle2d> itemBounds;
    itemBounds.reserve(items.size());
    for (const auto& item : items) {
        const Rectangle2d b = item.bounds();
        itemBounds.push_back(b);
        maxW = std::max(maxW, b.maximum.x - b.minimum.x);
    }
    double cursorY = 0.0;
    std::vector<SvgX2d> placed;
    placed.reserve(items.size());
    for (std::size_t i = 0; i < items.size(); ++i) {
        const Rectangle2d& b = itemBounds[i];
        const double w = b.maximum.x - b.minimum.x;
        const double h = b.maximum.y - b.minimum.y;
        double targetX = 0.0;
        switch (horizontalAlign) {
        case SvgXAlign::TopLeft:
        case SvgXAlign::CenterLeft:
        case SvgXAlign::BottomLeft:
            targetX = 0.0;
            break;
        case SvgXAlign::TopRight:
        case SvgXAlign::CenterRight:
        case SvgXAlign::BottomRight:
            targetX = maxW - w;
            break;
        default:
            targetX = 0.5 * (maxW - w);
            break;
        }
        placed.push_back(items[i].placeAt({targetX, cursorY}, SvgXAlign::TopLeft));
        cursorY += h + gap;
    }
    return merge(placed);
}

void SvgX2d::applyWriteImpl(double progress, const SvgXWriteAnimationConfig& cfg) {
    mutableDoc() = detail::applySvgXWriteAnimation(readDoc(), progress, cfg);
}

void SvgX2d::applyWarpImpl(const SvgXWarpConfig& cfg) {
    mutableDoc() = detail::applySvgXWarp(readDoc(), cfg);
}

void SvgX2d::applyLocalWarpImpl(const SvgXLocalWarpConfig& cfg) {
    mutableDoc() = detail::applySvgXLocalWarp(readDoc(), cfg);
}

void SvgX2d::applyWarpRegionImpl(SvgXRegionSelector sel, std::function<Point2d(const SvgXPointSample&)> fn) {
    if (!fn) return;
    SvgXFlattenedContours fc = flatten(16U, false);
    for (std::size_t ci = 0; ci < fc.contours.size(); ++ci) {
        auto& contour = fc.contours[ci];
        for (std::size_t pi = 0; pi < contour.size(); ++pi) {
            const SvgXPointSample sample{
                .contourIndex = ci,
                .pointIndex = pi,
                .position = {contour[pi][0], contour[pi][1]},
            };
            const double w = sel.eval(sample);
            if (w <= 0.0) continue;
            const Point2d next = fn(sample);
            contour[pi][0] = sample.position.x * (1.0 - w) + next.x * w;
            contour[pi][1] = sample.position.y * (1.0 - w) + next.y * w;
        }
    }
    mutableDoc() = detail::createSvgXFromContours(fc);
}

void SvgX2d::applyBooleanImpl(const SvgX2d& other, SvgXBooleanOp op) {
    mutableDoc() = detail::applySvgXBoolean(readDoc(), other.readDoc(), op);
}

void SvgX2d::applyCutImpl(const SvgXCutConfig& cfg) {
    mutableDoc() = detail::applySvgXCut(readDoc(), cfg);
}

void SvgX2d::applyCutByImpl(const SvgX2d& cutter, SvgXCutSide side) {
    mutableDoc() = detail::applySvgXCutByDocument(readDoc(), cutter.readDoc(), side);
}

void SvgX2d::applyMorphImpl(const SvgX2d& target, const SvgXMorphConfig& cfg) {
    mutableDoc() = detail::applySvgXMorph(readDoc(), target.readDoc(), cfg);
}

void SvgX2d::applyFeatureMorphImpl(const SvgX2d& target, const SvgXFeatureMorphConfig& cfg) {
    mutableDoc() = detail::applySvgXFeatureMorph(readDoc(), target.readDoc(), cfg);
}

SvgXFlattenedContours SvgX2d::flatten(std::uint32_t curveSubdivisions, bool expandStrokes) const {
    return detail::extractSvgXContours(readDoc(), curveSubdivisions, expandStrokes);
}

LineSegments2d SvgX2d::toLineSegments(std::uint32_t curveSubdivisions) const {
    const auto fc = flatten(curveSubdivisions, false);
    std::vector<Segment2d> segs{};
    for (std::size_t i = 0; i < fc.contours.size(); ++i) {
        const auto& c = fc.contours[i];
        if (c.size() < 2) continue;
        for (std::size_t j = 0; j + 1 < c.size(); ++j) {
            segs.push_back({{c[j][0], c[j][1]}, {c[j + 1][0], c[j + 1][1]}});
        }
        if (i < fc.closed.size() && fc.closed[i] && c.size() >= 3) {
            segs.push_back({{c.back()[0], c.back()[1]}, {c.front()[0], c.front()[1]}});
        }
    }
    return LineSegments2d::fromSegments(std::move(segs));
}

PointCloud2d SvgX2d::toPointCloud(std::uint32_t curveSubdivisions) const {
    const auto fc = flatten(curveSubdivisions, false);
    std::vector<Point2d> pts{};
    for (const auto& c : fc.contours) {
        for (const auto& pt : c) {
            pts.push_back({pt[0], pt[1]});
        }
    }
    return PointCloud2d::fromPoints(std::move(pts));
}

Mesh2d SvgX2d::toMesh2d(std::uint32_t curveSubdivisions) const {
    const auto fc = flatten(curveSubdivisions, false);
    if (fc.contours.empty()) return {};
    std::vector<double> xy;
    std::vector<std::uint32_t> ringCounts;
    for (const auto& c : fc.contours) {
        ringCounts.push_back(static_cast<std::uint32_t>(c.size()));
        for (const auto& pt : c) {
            xy.push_back(pt[0]);
            xy.push_back(pt[1]);
        }
    }
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_triangulate_svgx_paths2(
        xy.data(), ringCounts.data(),
        fc.pathRingCounts.data(), fc.pathFillRules.data(),
        static_cast<std::uint32_t>(fc.pathRingCounts.size()), &g.buf), "SvgX2d::toMesh2d");
    if (!g.buf.triangle_count) return {};
    std::vector<Point2d> positions{};
    positions.reserve(g.buf.vertex_count);
    for (std::uint64_t i = 0; i < g.buf.vertex_count; ++i) {
        positions.push_back({g.buf.positions_xyz[i * 3], g.buf.positions_xyz[i * 3 + 1]});
    }
    std::vector<std::uint32_t> indices(g.buf.triangle_indices, g.buf.triangle_indices + g.buf.triangle_count * 3U);
    return Mesh2d::fromRaw(std::move(positions), std::move(indices));
}

Mesh3d SvgX2d::toMesh3d(double height, std::uint32_t curveSubdivisions) const {
    const auto fc = flatten(curveSubdivisions, false);
    if (fc.contours.empty()) return {};
    std::vector<double> xy;
    std::vector<std::uint32_t> ringCounts;
    for (const auto& c : fc.contours) {
        ringCounts.push_back(static_cast<std::uint32_t>(c.size()));
        for (const auto& pt : c) {
            xy.push_back(pt[0]);
            xy.push_back(pt[1]);
        }
    }
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_extrude_svgx_paths2(
        xy.data(), ringCounts.data(),
        fc.pathRingCounts.data(), fc.pathFillRules.data(),
        static_cast<std::uint32_t>(fc.pathRingCounts.size()),
        height, 1U, 1U, &g.buf), "SvgX2d::toMesh3d");
    if (!g.buf.triangle_count) return {};
    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    assignFromBuffer(g.buf, pos, idx);
    return Mesh3d::fromRaw(std::move(pos), std::move(idx));
}

Vector SvgX2d::toVector(const SvgXToVectorDesc& desc) const {
    return Vector::fromSvgX(*this, desc);
}

// ============================================================================
// Analytic 2D/3D Constructions & Plots
// ============================================================================

double distance(Point2d a, Point2d b) noexcept {
    return std::hypot(b.x - a.x, b.y - a.y);
}

double distance(Point3d a, Point3d b) noexcept {
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double dz = b.z - a.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

Line2d perpendicularLine(const Line2d& line, Point2d through) {
    if (!std::isfinite(line.direction.x) || !std::isfinite(line.direction.y) ||
        !std::isfinite(through.x) || !std::isfinite(through.y)) {
        throw std::invalid_argument("perpendicularLine: inputs must be finite");
    }
    const double l = std::hypot(line.direction.x, line.direction.y);
    if (l <= 1e-12) {
        throw std::invalid_argument("perpendicularLine: line direction must be non-zero");
    }
    return {through, {-line.direction.y / l, line.direction.x / l}};
}

Line2d parallelLine(const Line2d& line, Point2d through) {
    if (!std::isfinite(line.direction.x) || !std::isfinite(line.direction.y) ||
        !std::isfinite(through.x) || !std::isfinite(through.y)) {
        throw std::invalid_argument("parallelLine: inputs must be finite");
    }
    const double l = std::hypot(line.direction.x, line.direction.y);
    if (l <= 1e-12) {
        throw std::invalid_argument("parallelLine: line direction must be non-zero");
    }
    return {through, {line.direction.x / l, line.direction.y / l}};
}

std::vector<Line2d> tangentLines(const Circle2d& circle, Point2d through) {
    if (!std::isfinite(circle.center.x) || !std::isfinite(circle.center.y) ||
        !std::isfinite(circle.radius) || !(circle.radius > 0.0) ||
        !std::isfinite(through.x) || !std::isfinite(through.y)) {
        throw std::invalid_argument("tangentLines: circle radius must be positive and coordinates finite");
    }
    const double dx = through.x - circle.center.x;
    const double dy = through.y - circle.center.y;
    const double d2 = dx * dx + dy * dy;
    const double r2 = circle.radius * circle.radius;
    if (d2 < r2 - 1e-12) return {};
    if (std::abs(d2 - r2) <= 1e-12) {
        const double d = std::sqrt(d2);
        return {{through, {-dy / d, dx / d}}};
    }
    const double d = std::sqrt(d2);
    const double a = std::acos(std::clamp(circle.radius / d, -1.0, 1.0));
    const double base = std::atan2(dy, dx);
    std::vector<Line2d> out;
    for (const double s : {1.0, -1.0}) {
        const double ang = base + s * a;
        const Point2d tp{circle.center.x + circle.radius * std::cos(ang), circle.center.y + circle.radius * std::sin(ang)};
        const double tx = tp.x - through.x;
        const double ty = tp.y - through.y;
        const double tl = std::hypot(tx, ty);
        out.push_back({through, {tx / tl, ty / tl}});
    }
    return out;
}

std::vector<Line2d> commonTangentLines(const Circle2d& c1, const Circle2d& c2) {
    if (!std::isfinite(c1.radius) || !(c1.radius > 0.0) ||
        !std::isfinite(c2.radius) || !(c2.radius > 0.0)) {
        throw std::invalid_argument("commonTangentLines: circle radii must be positive and finite");
    }
    const double dx = c2.center.x - c1.center.x;
    const double dy = c2.center.y - c1.center.y;
    const double d = std::hypot(dx, dy);
    if (d <= 1e-12) return {};
    std::vector<Line2d> out;
    const double ux = dx / d, uy = dy / d;
    for (const double sign2 : {1.0, -1.0}) {
        const double c = (c1.radius - sign2 * c2.radius) / d;
        if (c * c > 1.0 + 1e-12) continue;
        const double h = std::sqrt(std::max(0.0, 1.0 - c * c));
        for (const double k : {1.0, -1.0}) {
            if (h <= 1e-12 && k < 0.0) continue;
            const double nx = ux * c - k * h * uy;
            const double ny = uy * c + k * h * ux;
            const Point2d p1{c1.center.x + c1.radius * nx, c1.center.y + c1.radius * ny};
            out.push_back({p1, {-ny, nx}});
        }
    }
    return out;
}

std::vector<Point2d> intersectPoints(const Line2d& a, const Line2d& b) {
    const double det = a.direction.x * b.direction.y - a.direction.y * b.direction.x;
    if (std::abs(det) <= 1e-12) return {};
    const double dx = b.origin.x - a.origin.x;
    const double dy = b.origin.y - a.origin.y;
    const double t = (dx * b.direction.y - dy * b.direction.x) / det;
    return {{a.origin.x + t * a.direction.x, a.origin.y + t * a.direction.y}};
}

std::vector<Point2d> intersectPoints(const Line2d& line, const Circle2d& circle) {
    const double dl = std::hypot(line.direction.x, line.direction.y);
    if (dl <= 1e-15) return {};
    const double dx = line.direction.x / dl, dy = line.direction.y / dl;
    const double fx = line.origin.x - circle.center.x;
    const double fy = line.origin.y - circle.center.y;
    const double b = 2.0 * (fx * dx + fy * dy);
    const double c = fx * fx + fy * fy - circle.radius * circle.radius;
    const double disc = b * b - 4.0 * c;
    if (disc < -1e-12) return {};
    if (disc <= 1e-12) {
        const double t = -0.5 * b;
        return {{line.origin.x + t * dx, line.origin.y + t * dy}};
    }
    const double s = std::sqrt(disc);
    const double t1 = 0.5 * (-b - s);
    const double t2 = 0.5 * (-b + s);
    return {
        {line.origin.x + t1 * dx, line.origin.y + t1 * dy},
        {line.origin.x + t2 * dx, line.origin.y + t2 * dy}
    };
}

std::vector<Point2d> intersectPoints(const Circle2d& a, const Circle2d& b) {
    if (!std::isfinite(a.radius) || !(a.radius > 0.0) ||
        !std::isfinite(b.radius) || !(b.radius > 0.0)) {
        throw std::invalid_argument("intersectPoints: circle radii must be positive and finite");
    }
    const double dx = b.center.x - a.center.x;
    const double dy = b.center.y - a.center.y;
    const double d = std::hypot(dx, dy);
    if (d <= 1e-12 || d > a.radius + b.radius + 1e-12 || d < std::abs(a.radius - b.radius) - 1e-12) {
        return {};
    }
    const double l = (a.radius * a.radius - b.radius * b.radius + d * d) / (2.0 * d);
    const double h2 = std::max(0.0, a.radius * a.radius - l * l);
    const double h = std::sqrt(h2);
    const double px = a.center.x + (l * dx) / d;
    const double py = a.center.y + (l * dy) / d;
    if (h <= 1e-12) return {{px, py}};
    const double rx = (-dy * h) / d;
    const double ry = (dx * h) / d;
    return {{px + rx, py + ry}, {px - rx, py - ry}};
}

Point2d projectPoint(const Line2d& line, Point2d pt) {
    const double l2 = line.direction.x * line.direction.x + line.direction.y * line.direction.y;
    if (l2 <= 1e-15) return line.origin;
    const double t = ((pt.x - line.origin.x) * line.direction.x + (pt.y - line.origin.y) * line.direction.y) / l2;
    return {line.origin.x + t * line.direction.x, line.origin.y + t * line.direction.y};
}

Point2d projectPoint(const Circle2d& circle, Point2d pt) {
    const double dx = pt.x - circle.center.x;
    const double dy = pt.y - circle.center.y;
    const double d = std::hypot(dx, dy);
    if (d <= 1e-15) return {circle.center.x + circle.radius, circle.center.y};
    return {circle.center.x + circle.radius * dx / d, circle.center.y + circle.radius * dy / d};
}

Point3d projectPoint(const Plane3d& plane, Point3d pt) {
    if (!std::isfinite(plane.origin.x) || !std::isfinite(plane.origin.y) || !std::isfinite(plane.origin.z) ||
        !std::isfinite(plane.normal.x) || !std::isfinite(plane.normal.y) || !std::isfinite(plane.normal.z) ||
        !std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
        throw std::invalid_argument("projectPoint: plane and point must be finite");
    }
    const double n2 = plane.normal.x * plane.normal.x + plane.normal.y * plane.normal.y + plane.normal.z * plane.normal.z;
    if (n2 <= 1e-12) {
        throw std::invalid_argument("projectPoint: plane normal must be non-zero");
    }
    const double d = ((pt.x - plane.origin.x) * plane.normal.x +
                      (pt.y - plane.origin.y) * plane.normal.y +
                      (pt.z - plane.origin.z) * plane.normal.z) / n2;
    return {pt.x - d * plane.normal.x, pt.y - d * plane.normal.y, pt.z - d * plane.normal.z};
}

Point2d pointOnObject(const Circle2d& circle, double tRad) {
    return {circle.center.x + circle.radius * std::cos(tRad), circle.center.y + circle.radius * std::sin(tRad)};
}

Point2d pointOnObject(const Segment2d& seg, double t) {
    return {seg.a.x + t * (seg.b.x - seg.a.x), seg.a.y + t * (seg.b.y - seg.a.y)};
}

// ============================================================================
// Discrete & Plotting FBIP Implementations
// ============================================================================

namespace {
Point2d rotatePoint2d(Point2d p, Point2d pivot, double c, double s) noexcept {
    const double dx = p.x - pivot.x;
    const double dy = p.y - pivot.y;
    return {pivot.x + dx * c - dy * s, pivot.y + dx * s + dy * c};
}
} // namespace

LineSegments2d LineSegments2d::fromSegments(std::vector<Segment2d> segments) {
    LineSegments2d out{};
    out.segments_ = std::move(segments);
    return out;
}

LineSegments2d LineSegments2d::fromSegments(std::span<const Segment2d> segments) {
    return fromSegments(std::vector<Segment2d>(segments.begin(), segments.end()));
}

LineSegments2d LineSegments2d::fromImplicitContour(const ScalarImplicit2DFunc& fn, Rectangle2d domain, int resolution) {
    struct Ctx { const ScalarImplicit2DFunc* fn; };
    Ctx ctx{&fn};
    auto eval = [](double x, double y, void* u) -> double {
        return (*static_cast<Ctx*>(u)->fn)(x, y);
    };
    const double span = std::max(domain.maximum.x - domain.minimum.x, domain.maximum.y - domain.minimum.y);
    const double edgeLen = std::max(1e-4, span / static_cast<double>(std::max(4, resolution)));
    ScPointListGuard g{{}, sc_manifold_ops_release_points};
    checkStatus(sc_manifold_implicit_contour_2d(
        eval, &ctx,
        domain.minimum.x, domain.maximum.x, domain.minimum.y, domain.maximum.y,
        edgeLen, 0.0, &g.buf), "LineSegments2d::fromImplicitContour");
    LineSegments2d out{};
    out.segments_.reserve(g.buf.count);
    for (std::uint64_t i = 0; i < g.buf.count; ++i) {
        const std::uint64_t base = i * 4U;
        out.segments_.push_back({{g.buf.coords[base], g.buf.coords[base + 1]}, {g.buf.coords[base + 2], g.buf.coords[base + 3]}});
    }
    return out;
}

LineSegments2d LineSegments2d::fromParametricCurve(const ScalarParametric2DFunc& fn, double tMin, double tMax, int samples) {
    struct Ctx { const ScalarParametric2DFunc* fn; };
    Ctx ctx{&fn};
    auto evalX = [](double t, void* u) -> double { return (*static_cast<Ctx*>(u)->fn)(t)[0]; };
    auto evalY = [](double t, void* u) -> double { return (*static_cast<Ctx*>(u)->fn)(t)[1]; };
    ScPointListGuard g{{}, sc_occt_release_points};
    checkStatus(sc_occt_parametric_curve_2d(evalX, evalY, &ctx, tMin, tMax, static_cast<std::uint32_t>(std::max(2, samples)), 0.005, &g.buf), "LineSegments2d::fromParametricCurve");
    LineSegments2d out{};
    const std::uint64_t ptCount = g.buf.count;
    if (ptCount >= 2U) {
        out.segments_.reserve(ptCount - 1U);
        for (std::uint64_t i = 0; i + 1 < ptCount; ++i) {
            out.segments_.push_back({
                {g.buf.coords[i * 3], g.buf.coords[i * 3 + 1]},
                {g.buf.coords[(i + 1) * 3], g.buf.coords[(i + 1) * 3 + 1]}
            });
        }
    }
    return out;
}

LineSegments2d LineSegments2d::merge(std::span<const LineSegments2d> items) {
    LineSegments2d out{};
    std::size_t total = 0U;
    for (const auto& item : items) total += item.segments_.size();
    out.segments_.reserve(total);
    for (const auto& item : items) {
        out.segments_.insert(out.segments_.end(), item.segments_.begin(), item.segments_.end());
    }
    return out;
}

void LineSegments2d::applyTranslateImpl(Point2d delta) {
    for (auto& s : segments_) {
        s.a.x += delta.x;
        s.a.y += delta.y;
        s.b.x += delta.x;
        s.b.y += delta.y;
    }
}

void LineSegments2d::applyRotateAroundImpl(Point2d pivot, double angleDeg) {
    const double rad = angleDeg * kDegToRad;
    const double c = std::cos(rad);
    const double s = std::sin(rad);
    for (auto& seg : segments_) {
        seg.a = rotatePoint2d(seg.a, pivot, c, s);
        seg.b = rotatePoint2d(seg.b, pivot, c, s);
    }
}

void LineSegments2d::applyScaleImpl(Point2d factors) {
    for (auto& s : segments_) {
        s.a.x *= factors.x;
        s.a.y *= factors.y;
        s.b.x *= factors.x;
        s.b.y *= factors.y;
    }
}

Rectangle2d LineSegments2d::bounds() const noexcept {
    if (segments_.empty()) return {};
    Rectangle2d b{segments_.front().a, segments_.front().a};
    for (const auto& s : segments_) {
        b.minimum.x = std::min({b.minimum.x, s.a.x, s.b.x});
        b.minimum.y = std::min({b.minimum.y, s.a.y, s.b.y});
        b.maximum.x = std::max({b.maximum.x, s.a.x, s.b.x});
        b.maximum.y = std::max({b.maximum.y, s.a.y, s.b.y});
    }
    return b;
}

SvgX2d LineSegments2d::toSvgX(stucanvas::svgx::SvgXColor stroke, double strokeWidth) const {
    return SvgX2d::fromLineSegments(*this, stroke, strokeWidth);
}

PointCloud2d LineSegments2d::toPointCloud() const {
    std::vector<Point2d> pts{};
    pts.reserve(segments_.size() * 2U);
    for (const auto& s : segments_) {
        pts.push_back(s.a);
        pts.push_back(s.b);
    }
    return PointCloud2d::fromPoints(std::move(pts));
}

Polyline3d Polyline3d::fromPoints(std::vector<Point3d> points) {
    Polyline3d out{};
    out.points_ = std::move(points);
    return out;
}

Polyline3d Polyline3d::fromPoints(std::span<const Point3d> points) {
    return fromPoints(std::vector<Point3d>(points.begin(), points.end()));
}

Polyline3d Polyline3d::fromParametricCurve(const ScalarParametric3DCurveFunc& fn, double tMin, double tMax, int samples) {
    const int n = std::max(2, samples);
    Polyline3d out{};
    out.points_.reserve(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) {
        const double t = tMin + (tMax - tMin) * static_cast<double>(i) / static_cast<double>(n - 1);
        const auto p = fn(t);
        out.points_.push_back({p[0], p[1], p[2]});
    }
    return out;
}

void Polyline3d::applyTranslateImpl(Point3d delta) {
    if (!std::isfinite(delta.x) || !std::isfinite(delta.y) || !std::isfinite(delta.z)) {
        throw std::invalid_argument("Polyline3d::translate: delta must be finite");
    }
    for (auto& p : points_) {
        p.x += delta.x;
        p.y += delta.y;
        p.z += delta.z;
    }
}

void Polyline3d::applyRotateImpl(Point3d eulerDeg) {
    if (!std::isfinite(eulerDeg.x) || !std::isfinite(eulerDeg.y) || !std::isfinite(eulerDeg.z)) {
        throw std::invalid_argument("Polyline3d::rotate: euler angles must be finite");
    }
    const Mat4d rotRowMajor = makeEulerDegMat(eulerDeg);
    applyTransformImpl(rotRowMajor);
}

void Polyline3d::applyScaleImpl(Point3d factors) {
    if (!std::isfinite(factors.x) || !std::isfinite(factors.y) || !std::isfinite(factors.z) ||
        factors.x == 0.0 || factors.y == 0.0 || factors.z == 0.0) {
        throw std::invalid_argument("Polyline3d::scale: scale factors must be finite and non-zero");
    }
    for (auto& p : points_) {
        p.x *= factors.x;
        p.y *= factors.y;
        p.z *= factors.z;
    }
}

void Polyline3d::applyTransformImpl(const Mat4d& matrixRowMajor) {
    for (const double v : matrixRowMajor.rows) {
        if (!std::isfinite(v)) {
            throw std::invalid_argument("Polyline3d::transform: matrix entries must be finite");
        }
    }
    for (auto& p : points_) {
        p = matrixRowMajor.transformPoint(p);
    }
}

Mesh3d Polyline3d::toPipe(double radius, int segments) const {
    return Mesh3d::pipe(points_, radius, segments);
}

Mesh2d Mesh2d::fromRaw(std::vector<Point2d> positions, std::vector<std::uint32_t> indices) {
    if (indices.size() % 3U != 0U) {
        throw std::invalid_argument("Mesh2d::fromRaw: indices length must be a multiple of 3");
    }
    for (const auto& p : positions) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
            throw std::invalid_argument("Mesh2d::fromRaw: positions must be finite");
        }
    }
    for (const std::uint32_t idx : indices) {
        if (idx >= positions.size()) {
            throw std::invalid_argument("Mesh2d::fromRaw: triangle index out of bounds");
        }
    }
    Mesh2d out{};
    out.positions_ = std::move(positions);
    out.indices_ = std::move(indices);
    return out;
}

void Mesh2d::applyTranslateImpl(Point2d delta) {
    for (auto& p : positions_) {
        p.x += delta.x;
        p.y += delta.y;
    }
}

void Mesh2d::applyRotateAroundImpl(Point2d pivot, double angleDeg) {
    const double rad = angleDeg * kDegToRad;
    const double c = std::cos(rad);
    const double s = std::sin(rad);
    for (auto& p : positions_) {
        p = rotatePoint2d(p, pivot, c, s);
    }
}

void Mesh2d::applyScaleImpl(Point2d factors) {
    if (!std::isfinite(factors.x) || !std::isfinite(factors.y) ||
        std::abs(factors.x) <= 1e-12 || std::abs(factors.y) <= 1e-12) {
        throw std::invalid_argument("Mesh2d::scale: scale factors must be finite and non-zero");
    }
    for (auto& p : positions_) {
        p.x *= factors.x;
        p.y *= factors.y;
    }
    if (factors.x * factors.y < 0.0) {
        for (std::size_t t = 0; t + 2 < indices_.size(); t += 3) {
            std::swap(indices_[t + 1], indices_[t + 2]);
        }
    }
}

// ============================================================================
// Non-Template By-Value FBIP Chained Operators (Out-of-Line)
// ============================================================================

LineSegments2d LineSegments2d::translate(this LineSegments2d self, Point2d delta) {
    self.applyTranslateImpl(delta);
    return self;
}

LineSegments2d LineSegments2d::rotate(this LineSegments2d self, double angleDeg) {
    return std::move(self).rotateAround({0.0, 0.0}, angleDeg);
}

LineSegments2d LineSegments2d::rotateAround(this LineSegments2d self, Point2d pivot, double angleDeg) {
    self.applyRotateAroundImpl(pivot, angleDeg);
    return self;
}

LineSegments2d LineSegments2d::scale(this LineSegments2d self, double uniform) {
    return std::move(self).scale(Point2d{uniform, uniform});
}

LineSegments2d LineSegments2d::scale(this LineSegments2d self, Point2d factors) {
    self.applyScaleImpl(factors);
    return self;
}

Polyline3d Polyline3d::translate(this Polyline3d self, Point3d delta) {
    self.applyTranslateImpl(delta);
    return self;
}

Polyline3d Polyline3d::rotate(this Polyline3d self, Point3d eulerDeg) {
    self.applyRotateImpl(eulerDeg);
    return self;
}

Polyline3d Polyline3d::scale(this Polyline3d self, double uniform) {
    return std::move(self).scale(Point3d{uniform, uniform, uniform});
}

Polyline3d Polyline3d::scale(this Polyline3d self, Point3d factors) {
    self.applyScaleImpl(factors);
    return self;
}

Polyline3d Polyline3d::transform(this Polyline3d self, const Mat4d& matrixRowMajor) {
    self.applyTransformImpl(matrixRowMajor);
    return self;
}

Mesh2d Mesh2d::translate(this Mesh2d self, Point2d delta) {
    self.applyTranslateImpl(delta);
    return self;
}

Mesh2d Mesh2d::rotate(this Mesh2d self, double angleDeg) {
    return std::move(self).rotateAround({0.0, 0.0}, angleDeg);
}

Mesh2d Mesh2d::rotateAround(this Mesh2d self, Point2d pivot, double angleDeg) {
    self.applyRotateAroundImpl(pivot, angleDeg);
    return self;
}

Mesh2d Mesh2d::scale(this Mesh2d self, double uniform) {
    return std::move(self).scale(Point2d{uniform, uniform});
}

Mesh2d Mesh2d::scale(this Mesh2d self, Point2d factors) {
    self.applyScaleImpl(factors);
    return self;
}

Mesh3d Mesh3d::translate(this Mesh3d self, Point3d delta) {
    self.applyTranslateImpl(delta);
    return self;
}

Mesh3d Mesh3d::rotate(this Mesh3d self, Point3d eulerDeg) {
    self.applyRotateImpl(eulerDeg);
    return self;
}

Mesh3d Mesh3d::rotateAround(this Mesh3d self, const Line3d& axis, double angleDeg) {
    self.applyRotateAroundImpl(axis, angleDeg);
    return self;
}

Mesh3d Mesh3d::scale(this Mesh3d self, Point3d factors) {
    self.applyScaleImpl(factors);
    return self;
}

Mesh3d Mesh3d::scale(this Mesh3d self, double uniform) {
    self.applyScaleImpl({uniform, uniform, uniform});
    return self;
}

Mesh3d Mesh3d::transform(this Mesh3d self, const Mat4d& matrixRowMajor) {
    for (const double v : matrixRowMajor.rows) {
        if (!std::isfinite(v)) {
            throw std::invalid_argument("Mesh3d::transform: matrix entries must be finite");
        }
    }
    self.pendingTransformRowMajor_ = matrixRowMajor * self.pendingTransformRowMajor_;
    const auto& r = self.pendingTransformRowMajor_.rows;
    const double det3 =
        r[0] * (r[5] * r[10] - r[6] * r[9]) -
        r[1] * (r[4] * r[10] - r[6] * r[8]) +
        r[2] * (r[4] * r[9] - r[5] * r[8]);
    if (det3 < 0.0) {
        self.flushTransform();
    }
    return self;
}

Mesh3d Mesh3d::mirror(this Mesh3d self, const Plane3d& plane) {
    self.applyMirrorImpl(plane);
    return self;
}

Mesh3d Mesh3d::trim(this Mesh3d self, Plane3d plane) {
    self.applyTrimImpl(plane);
    return self;
}

Mesh3d Mesh3d::slice(this Mesh3d self, Plane3d plane) {
    self.applySliceImpl(plane);
    return self;
}

Mesh3d Mesh3d::hull(this Mesh3d self) {
    self.applyHullImpl();
    return self;
}

Mesh3d Mesh3d::offset(this Mesh3d self, double dist, double voxelEdge) {
    self.applyOffsetImpl(dist, voxelEdge);
    return self;
}

Mesh3d Mesh3d::shell(this Mesh3d self, double thickness, double voxelEdge) {
    self.applyShellImpl(thickness, voxelEdge);
    return self;
}

Mesh3d Mesh3d::solidify(this Mesh3d self, double thickness) {
    self.applySolidifyImpl(thickness);
    return self;
}

Mesh3d Mesh3d::refine(this Mesh3d self, double maxEdgeLength) {
    self.applyRefineImpl(maxEdgeLength);
    return self;
}

Mesh3d Mesh3d::smoothRefine(this Mesh3d self, double minSharpDeg, double minSmoothness, int subdivisions) {
    self.applySmoothRefineImpl(minSharpDeg, minSmoothness, subdivisions);
    return self;
}

Mesh3d Mesh3d::remesh(this Mesh3d self, double targetEdgeLength, int iters) {
    self.applyRemeshImpl(targetEdgeLength, iters);
    return self;
}

Mesh3d Mesh3d::clip(this Mesh3d self, Plane3d plane, bool closeClip) {
    self.applyClipImpl(plane, closeClip);
    return self;
}

Mesh3d Mesh3d::corefineClip(this Mesh3d self, const Mesh3d& clipper, bool closeClip) {
    self.applyCorefineClipImpl(clipper, closeClip);
    return self;
}

Mesh3d Mesh3d::alphaWrap(this Mesh3d self, double relativeAlpha, double relativeOffset) {
    self.applyAlphaWrapImpl(relativeAlpha, relativeOffset);
    return self;
}

Mesh3d Mesh3d::optimalBoundingBox(this Mesh3d self) {
    self.applyOptimalBoundingBoxImpl();
    return self;
}

Mesh3d Mesh3d::tangentialRelax(this Mesh3d self, int iterations) {
    self.applyTangentialRelaxImpl(iterations);
    return self;
}

Mesh3d Mesh3d::geodesicDistanceAttribute(this Mesh3d self, Point3d sourcePoint, std::string attrName) {
    self.applyGeodesicDistanceAttributeImpl(sourcePoint, std::move(attrName));
    return self;
}

Mesh3d Mesh3d::sdfSegmentation(this Mesh3d self, std::uint32_t clusters, double smoothingLambda, std::string attrName) {
    self.applySdfSegmentationImpl(clusters, smoothingLambda, std::move(attrName));
    return self;
}

Mesh3d Mesh3d::smooth(this Mesh3d self, int iters, double timeStep, MeshVertexSelector sel) {
    self.applySmoothImpl(iters, timeStep, std::move(sel));
    return self;
}

Mesh3d Mesh3d::repair(this Mesh3d self) {
    self.applyRepairImpl();
    return self;
}

Mesh3d Mesh3d::simplify(this Mesh3d self, double targetEdgeRatio) {
    self.applySimplifyImpl(targetEdgeRatio);
    return self;
}

Mesh3d Mesh3d::fillHoles(this Mesh3d self) {
    self.applyFillHolesImpl();
    return self;
}

Mesh3d Mesh3d::keepLargest(this Mesh3d self) {
    self.applyKeepLargestImpl();
    return self;
}

Mesh3d Mesh3d::subdivideLoop(this Mesh3d self, int iters) {
    self.applySubdivideLoopImpl(iters);
    return self;
}

Mesh3d Mesh3d::subdivideCatmullClark(this Mesh3d self, int iters) {
    self.applySubdivideCatmullClarkImpl(iters);
    return self;
}

Mesh3d Mesh3d::subdivideDooSabin(this Mesh3d self, int iters) {
    self.applySubdivideDooSabinImpl(iters);
    return self;
}

Mesh3d Mesh3d::subdivideSqrt3(this Mesh3d self, int iters) {
    self.applySubdivideSqrt3Impl(iters);
    return self;
}

Mesh3d Mesh3d::dual(this Mesh3d self) {
    self.applyDualImpl();
    return self;
}

Mesh3d Mesh3d::pokeFaces(this Mesh3d self, double offsetMeters) {
    self.applyPokeFacesImpl(offsetMeters);
    return self;
}

Mesh3d Mesh3d::bevelEdges(this Mesh3d self, double width, int segments, MeshEdgeSelector sel) {
    self.applyBevelEdgesImpl(width, segments, std::move(sel));
    return self;
}

Mesh3d Mesh3d::extrudeFaces(this Mesh3d self, double distance, MeshFaceSelector sel) {
    self.applyExtrudeFacesImpl(distance, std::move(sel));
    return self;
}

Mesh3d Mesh3d::insetFaces(this Mesh3d self, double thickness, double depth, MeshFaceSelector sel) {
    self.applyInsetFacesImpl(thickness, depth, std::move(sel));
    return self;
}

Mesh3d Mesh3d::shrinkwrap(this Mesh3d self, const Mesh3d& target) {
    self.applyShrinkwrapImpl(target);
    return self;
}

Mesh3d Mesh3d::fair(this Mesh3d self) {
    self.applyFairImpl();
    return self;
}

Mesh3d Mesh3d::voxelizeRemesh(this Mesh3d self, double voxelSize) {
    self.applyVoxelizeRemeshImpl(voxelSize);
    return self;
}

Mesh3d Mesh3d::flipNormals(this Mesh3d self) {
    self.applyFlipNormalsImpl();
    return self;
}
Mesh3d Mesh3d::orientOutward(this Mesh3d self) {
    self.applyOrientOutwardImpl();
    return self;
}
Mesh3d Mesh3d::parameterizeUv(this Mesh3d self, UvParameterizationMethod method, double chartAngleDeg, double islandMargin) {
    self.applyParameterizeUvImpl(method, chartAngleDeg, islandMargin);
    return self;
}
Mesh3d Mesh3d::autoUv(this Mesh3d self, double chartAngleDeg, double islandMargin) {
    self.applyParameterizeUvImpl(UvParameterizationMethod::Arap, chartAngleDeg, islandMargin);
    return self;
}
Mesh3d Mesh3d::thicken(this Mesh3d self, double offsetMeters) {
    self.applyThickenImpl(offsetMeters);
    return self;
}
Mesh3d Mesh3d::extrudeAlong(this Mesh3d self, Point3d delta) {
    self.applyExtrudeAlongImpl(delta);
    return self;
}
Mesh3d Mesh3d::remeshPlanarPatches(this Mesh3d self, double maxAngleDeg, double maxOffset) {
    self.applyRemeshPlanarPatchesImpl(maxAngleDeg, maxOffset);
    return self;
}
Mesh3d Mesh3d::removeSelfIntersections(this Mesh3d self) {
    self.applyRemoveSelfIntersectionsImpl();
    return self;
}
Mesh3d Mesh3d::autorefine(this Mesh3d self) {
    self.applyAutorefineImpl();
    return self;
}
Mesh3d Mesh3d::approximateVsa(this Mesh3d self, std::uint32_t maxProxies, double minErrorDrop) {
    self.applyApproximateVsaImpl(maxProxies, minErrorDrop);
    return self;
}

Mesh3d Mesh3d::weldVertices(this Mesh3d self, double eps) {
    self.applyWeldVerticesImpl(eps);
    return self;
}

Mesh3d Mesh3d::symmetrize(this Mesh3d self, const Plane3d& plane) {
    self.applySymmetrizeImpl(plane);
    return self;
}

Mesh3d Mesh3d::splitEdges(this Mesh3d self) {
    self.applySplitEdgesImpl();
    return self;
}

Mesh3d Mesh3d::triangulateSpike(this Mesh3d self, double offsetMeters) {
    self.applyTriangulateSpikeImpl(offsetMeters);
    return self;
}

Mesh3d Mesh3d::bend(this Mesh3d self, const Line3d& axis, double angleDeg) {
    self.applyBendImpl(axis, angleDeg);
    return self;
}

Mesh3d Mesh3d::twist(this Mesh3d self, const Line3d& axis, double angleDeg) {
    self.applyTwistImpl(axis, angleDeg);
    return self;
}

Mesh3d Mesh3d::taper(this Mesh3d self, const Line3d& axis, double factor) {
    self.applyTaperImpl(axis, factor);
    return self;
}

Mesh3d Mesh3d::shear(this Mesh3d self, const Line3d& axis, double fx, double fy) {
    self.applyShearImpl(axis, fx, fy);
    return self;
}

Mesh3d Mesh3d::waveDeform(this Mesh3d self, double amp, double wavelength, double phase, bool radial) {
    self.applyWaveDeformImpl(amp, wavelength, phase, radial);
    return self;
}

Mesh3d Mesh3d::displaceNoise(this Mesh3d self, double amp, double freq, int octaves, std::uint32_t seed, MeshVertexSelector sel) {
    self.applyDisplaceNoiseImpl(amp, freq, octaves, seed, std::move(sel));
    return self;
}

Mesh3d Mesh3d::displaceSinusoidal(this Mesh3d self, double amp, double fx, double fy, double fz, double phase) {
    self.applyDisplaceSinusoidalImpl(amp, fx, fy, fz, phase);
    return self;
}

Mesh3d Mesh3d::warpTwistRadial(this Mesh3d self, double twistRate, double radialAmp) {
    self.applyWarpTwistRadialImpl(twistRate, radialAmp);
    return self;
}

Mesh3d Mesh3d::spherify(this Mesh3d self, double radius, double factor, Point3d center) {
    self.applySpherifyImpl(radius, factor, center);
    return self;
}

Mesh3d Mesh3d::latticeDeform(this Mesh3d self, Point3d bulge, double bendFactor) {
    self.applyLatticeDeformImpl(bulge, bendFactor);
    return self;
}

Mesh3d Mesh3d::sculptGrab(this Mesh3d self, Point3d center, double radius, Point3d delta) {
    self.applySculptGrabImpl(center, radius, delta);
    return self;
}

Mesh3d Mesh3d::sculptPinch(this Mesh3d self, Point3d center, double radius, double strength) {
    self.applySculptPinchImpl(center, radius, strength);
    return self;
}

Mesh3d Mesh3d::flattenRegion(this Mesh3d self, MeshVertexSelector sel, Plane3d plane, double strength) {
    self.applyFlattenRegionImpl(std::move(sel), plane, strength);
    return self;
}

Mesh3d Mesh3d::inflate(this Mesh3d self, double distance, MeshVertexSelector sel) {
    self.applyInflateImpl(distance, std::move(sel));
    return self;
}

Mesh3d Mesh3d::deformRegion(this Mesh3d self, MeshVertexSelector sel, std::function<Point3d(const MeshVertexSample&)> fn) {
    self.applyDeformRegionImpl(std::move(sel), std::move(fn));
    return self;
}

Mesh3d Mesh3d::sculptDab(this Mesh3d self, Point3d center, SculptBrushDesc desc, Point3d direction) {
    self.applySculptDabImpl(center, desc, direction);
    return self;
}

Mesh3d Mesh3d::sculptStroke(this Mesh3d self, std::vector<Point3d> path, SculptBrushDesc desc) {
    self.applySculptStrokeImpl(path, desc);
    return self;
}

Mesh3d Mesh3d::sculptRegion(this Mesh3d self, MeshVertexSelector sel, SculptBrushDesc desc, Point3d direction) {
    self.applySculptRegionImpl(std::move(sel), desc, direction);
    return self;
}

Mesh3d Mesh3d::sculptArap(this Mesh3d self, SculptArapDesc desc) {
    self.applySculptArapImpl(desc);
    return self;
}

Mesh3d Mesh3d::remeshRegion(this Mesh3d self, MeshFaceSelector sel, double targetEdgeLength, int iterations, bool protectBoundary) {
    self.applyRemeshRegionImpl(std::move(sel), targetEdgeLength, iterations, protectBoundary);
    return self;
}

Mesh3d Mesh3d::fairRegion(this Mesh3d self, MeshVertexSelector sel, std::uint32_t continuity) {
    self.applyFairRegionImpl(std::move(sel), continuity);
    return self;
}

Mesh3d Mesh3d::relaxRegion(this Mesh3d self, MeshVertexSelector sel, int iterations, bool preserveShape) {
    self.applyRelaxRegionImpl(std::move(sel), iterations, preserveShape);
    return self;
}

Mesh3d Mesh3d::manifoldSmooth(this Mesh3d self, double minSharpAngleDeg, double minSmoothness, double targetEdgeLength) {
    self.applyManifoldSmoothImpl(minSharpAngleDeg, minSmoothness, targetEdgeLength);
    return self;
}

Mesh3d Mesh3d::sculptTrim(this Mesh3d self, const Mesh3d& cutter, BooleanOperation op, double bevelSmoothRadius) {
    if (self.empty() || cutter.empty()) return std::move(self).boolean(cutter,op);
    self.applySculptTrimImpl(cutter, op, bevelSmoothRadius);
    return self;
}

Mesh3d Mesh3d::sculptShrinkwrap(this Mesh3d self, const Mesh3d& target, MeshVertexSelector sel, double offset, double blend) {
    self.applySculptShrinkwrapImpl(target, std::move(sel), offset, blend);
    return self;
}

Mesh3d Mesh3d::arrayLinear(this Mesh3d self, std::uint32_t count, Point3d step, double stepScale) {
    self.applyArrayLinearImpl(count, step, stepScale);
    return self;
}

Mesh3d Mesh3d::arrayRadial(this Mesh3d self, std::uint32_t count, const Line3d& axis, double totalAngleDeg) {
    self.applyArrayRadialImpl(count, axis, totalAngleDeg);
    return self;
}

Mesh3d Mesh3d::arrayCurveSpiral(this Mesh3d self, std::uint32_t count, const Line3d& axis, double radius, double pitch, double turns) {
    self.applyArrayCurveSpiralImpl(count, axis, radius, pitch, turns);
    return self;
}

Mesh3d Mesh3d::scatterOn(this Mesh3d self, const Mesh3d& target, std::uint32_t count, std::uint32_t seed, double scale) {
    self.applyScatterOnImpl(target, count, seed, scale);
    return self;
}

Mesh3d Mesh3d::wireframe(this Mesh3d self, double radius, int segments) {
    self.applyWireframeImpl(radius, segments);
    return self;
}

namespace {
// An empty operand has no geometry to send to a mesh, BRep or VDB kernel.
template<typename Geometry>
bool resolveEmptyBoolean(Geometry& lhs, const Geometry& rhs, BooleanOperation op) {
    if (!lhs.empty() && !rhs.empty()) return false;
    if (op==BooleanOperation::Union && lhs.empty()) lhs=rhs;
    if (op==BooleanOperation::Intersection) lhs={};
    return true;
}
}

Mesh3d Mesh3d::boolean(this Mesh3d self, const Mesh3d& other, BooleanOperation op, MeshBooleanMode mode) {
    if (!resolveEmptyBoolean(self,other,op)) self.applyBooleanImpl(other, op, mode);
    return self;
}

Mesh3d Mesh3d::unite(this Mesh3d self, const Mesh3d& other, MeshBooleanMode mode) {
    return std::move(self).boolean(other, BooleanOperation::Union, mode);
}

Mesh3d Mesh3d::subtract(this Mesh3d self, const Mesh3d& other, MeshBooleanMode mode) {
    return std::move(self).boolean(other, BooleanOperation::Difference, mode);
}

Mesh3d Mesh3d::intersect(this Mesh3d self, const Mesh3d& other, MeshBooleanMode mode) {
    return std::move(self).boolean(other, BooleanOperation::Intersection, mode);
}

Mesh3d Mesh3d::morphTo(this Mesh3d self, const Mesh3d& target, double t, double voxelEdge) {
    self.applyMorphImpl(target, t, voxelEdge);
    return self;
}

Mesh3d Mesh3d::withVertexColors(this Mesh3d self, std::vector<float> rgba) {
    self.mutableData().vertexColors = std::move(rgba);
    return self;
}

Mesh3d Mesh3d::withAttribute(this Mesh3d self, MeshNamedAttribute attr) {
    self.setAttributeImpl(std::move(attr));
    return self;
}

Mesh3d Mesh3d::paintRegion(this Mesh3d self, MeshVertexSelector sel, std::array<float, 4> rgba, bool blend) {
    self.applyPaintRegionImpl(std::move(sel), rgba, blend);
    return self;
}

Brep3d Brep3d::translate(this Brep3d self, Point3d delta) {
    self.applyTransformImpl(delta, {}, 1.0);
    return self;
}

Brep3d Brep3d::rotate(this Brep3d self, Point3d eulerDeg) {
    self.applyTransformImpl({}, eulerDeg, 1.0);
    return self;
}

Brep3d Brep3d::rotateAround(this Brep3d self, const Line3d& axis, double angleDeg) {
    self.applyRotateAroundImpl(axis, angleDeg);
    return self;
}

Brep3d Brep3d::scale(this Brep3d self, double uniform) {
    self.applyTransformImpl({}, {}, uniform);
    return self;
}

Brep3d Brep3d::mirror(this Brep3d self, const Plane3d& plane) {
    self.applyMirrorImpl(plane.origin, plane.normal);
    return self;
}

Brep3d Brep3d::fillet(this Brep3d self, double radius, BrepEdgeSelector sel) {
    self.applyFilletImpl(radius, std::move(sel));
    return self;
}

Brep3d Brep3d::chamfer(this Brep3d self, double distance, BrepEdgeSelector sel) {
    self.applyChamferImpl(distance, std::move(sel));
    return self;
}

Brep3d Brep3d::draft(this Brep3d self, BrepFaceSelector sel, const Line3d& pullAxis, double angleDeg) {
    self.applyDraftImpl(std::move(sel), pullAxis, angleDeg);
    return self;
}

Brep3d Brep3d::shell(this Brep3d self, BrepFaceSelector sel, double thickness) {
    self.applyShellImpl(std::move(sel), thickness);
    return self;
}

Brep3d Brep3d::offset(this Brep3d self, double offsetDist) {
    self.applyOffsetImpl(offsetDist);
    return self;
}

Brep3d Brep3d::slice(this Brep3d self, Plane3d plane) {
    self.applySliceImpl(plane);
    return self;
}

Brep3d Brep3d::boolean(this Brep3d self, const Brep3d& other, BooleanOperation op, double fuzzyTol) {
    if (!resolveEmptyBoolean(self,other,op)) self.applyBooleanImpl(other, op, fuzzyTol);
    return self;
}

Brep3d Brep3d::unite(this Brep3d self, const Brep3d& other, double fuzzyTol) {
    return std::move(self).boolean(other, BooleanOperation::Union, fuzzyTol);
}

Brep3d Brep3d::unite(this Brep3d self, std::span<const Brep3d> others, double fuzzyTol) {
    return others.empty() ? std::move(self) : std::move(self).unite(compound(others), fuzzyTol);
}

Brep3d Brep3d::subtract(this Brep3d self, const Brep3d& other, double fuzzyTol) {
    return std::move(self).boolean(other, BooleanOperation::Difference, fuzzyTol);
}

Brep3d Brep3d::subtract(this Brep3d self, std::span<const Brep3d> others, double fuzzyTol) {
    return others.empty() ? std::move(self) : std::move(self).subtract(compound(others), fuzzyTol);
}

Brep3d Brep3d::intersect(this Brep3d self, const Brep3d& other, double fuzzyTol) {
    return std::move(self).boolean(other, BooleanOperation::Intersection, fuzzyTol);
}

Brep3d Brep3d::arrayLinear(this Brep3d self, std::uint32_t count, Point3d step) {
    self.applyArrayLinearImpl(count, step);
    return self;
}

Brep3d Brep3d::arrayRadial(this Brep3d self, std::uint32_t count, const Line3d& axis, double totalAngleDeg) {
    self.applyArrayRadialImpl(count, axis, totalAngleDeg);
    return self;
}

Volume3d Volume3d::translate(this Volume3d self, Point3d delta) {
    self.applyTransformImpl(delta, {0.0, 0.0, 0.0}, {1.0, 1.0, 1.0});
    return self;
}

Volume3d Volume3d::rotate(this Volume3d self, Point3d eulerDeg) {
    self.applyTransformImpl({0.0, 0.0, 0.0}, eulerDeg, {1.0, 1.0, 1.0});
    return self;
}

Volume3d Volume3d::scale(this Volume3d self, Point3d factors) {
    self.applyTransformImpl({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, factors);
    return self;
}

Volume3d Volume3d::scale(this Volume3d self, double uniform) {
    self.applyTransformImpl({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {uniform, uniform, uniform});
    return self;
}

Volume3d Volume3d::offset(this Volume3d self, double offsetWorld, VolumeRegionSelector sel) {
    self.applyOffsetImpl(offsetWorld, std::move(sel));
    return self;
}

Volume3d Volume3d::dilate(this Volume3d self, double worldDistance, VolumeRegionSelector sel) {
    self.applyOffsetImpl(-std::abs(worldDistance), std::move(sel));
    return self;
}

Volume3d Volume3d::erode(this Volume3d self, double worldDistance, VolumeRegionSelector sel) {
    self.applyOffsetImpl(std::abs(worldDistance), std::move(sel));
    return self;
}

Volume3d Volume3d::fillet(this Volume3d self, int iterations, VolumeRegionSelector sel) {
    self.applyFilterImpl(VolumeFilterKind::Fillet, iterations, 1, std::move(sel));
    return self;
}

Volume3d Volume3d::filter(this Volume3d self, VolumeFilterKind kind, int iterations, int width, VolumeRegionSelector sel) {
    self.applyFilterImpl(kind, iterations, width, std::move(sel));
    return self;
}

Volume3d Volume3d::smooth(this Volume3d self, int iterations, int filterWidth, VolumeRegionSelector sel) {
    self.applySmoothImpl(iterations, filterWidth, std::move(sel));
    return self;
}

Volume3d Volume3d::rebuildLevelSet(this Volume3d self, double isovalue, double halfWidth) {
    self.applyRebuildLevelSetImpl(isovalue, halfWidth);
    return self;
}

Volume3d Volume3d::morphTo(this Volume3d self, const Volume3d& target, double t) {
    self.applyMorphToImpl(target, t);
    return self;
}

Volume3d Volume3d::sculptField(this Volume3d self, VolumeRegionSelector sel, std::function<float(const VolumeVoxelSample&)> fn) {
    self.applySculptFieldImpl(std::move(sel), std::move(fn));
    return self;
}

Volume3d Volume3d::resample(this Volume3d self, double newVoxelSize) {
    self.applyResampleImpl(newVoxelSize);
    return self;
}

Volume3d Volume3d::sdfToFog(this Volume3d self, double cutoffDistance) {
    self.applySdfToFogImpl(cutoffDistance);
    return self;
}

Volume3d Volume3d::boolean(this Volume3d self, const Volume3d& other, BooleanOperation op) {
    if (!resolveEmptyBoolean(self,other,op)) self.applyBooleanImpl(other, op);
    return self;
}

Volume3d Volume3d::unite(this Volume3d self, const Volume3d& other) {
    return std::move(self).boolean(other, BooleanOperation::Union);
}

Volume3d Volume3d::subtract(this Volume3d self, const Volume3d& other) {
    return std::move(self).boolean(other, BooleanOperation::Difference);
}

Volume3d Volume3d::intersect(this Volume3d self, const Volume3d& other) {
    return std::move(self).boolean(other, BooleanOperation::Intersection);
}

Volume3d Volume3d::composite(this Volume3d self, const Volume3d& other, VolumeCompositeOp op) {
    self.applyCompositeImpl(other, op);
    return self;
}

Volume3d Volume3d::clipBox(this Volume3d self, Point3d minPt, Point3d maxPt) {
    self.applyClipBoxImpl(minPt, maxPt);
    return self;
}

Volume3d Volume3d::clipBy(this Volume3d self, const Volume3d& maskVolume, bool invert) {
    self.applyClipByImpl(maskVolume, invert);
    return self;
}

Volume3d Volume3d::gradientMagnitude(this Volume3d self) {
    self.applyDifferentialFieldImpl(0);
    return self;
}

Volume3d Volume3d::laplacianField(this Volume3d self) {
    self.applyDifferentialFieldImpl(1);
    return self;
}

Volume3d Volume3d::meanCurvatureField(this Volume3d self) {
    self.applyDifferentialFieldImpl(2);
    return self;
}

SvgX2d SvgX2d::transform(this SvgX2d self, const stucanvas::svgx::SvgXTransform& tx, std::string_view targetId, bool replaceExisting) {
    self.applyTransformImpl(tx, targetId, replaceExisting);
    return self;
}

SvgX2d SvgX2d::translate(this SvgX2d self, Point2d delta) {
    return std::move(self).transform({.sx = 1.0, .sy = 1.0, .tx = delta.x, .ty = delta.y});
}

SvgX2d SvgX2d::scale(this SvgX2d self, double uniform) {
    return std::move(self).transform({.sx = uniform, .sy = uniform});
}

SvgX2d SvgX2d::scale(this SvgX2d self, Point2d factors) {
    return std::move(self).transform({.sx = factors.x, .sy = factors.y});
}

SvgX2d SvgX2d::rotate(this SvgX2d self, double angleDeg) {
    return std::move(self).rotateAround({0.0, 0.0}, angleDeg);
}

SvgX2d SvgX2d::rotateAround(this SvgX2d self, Point2d pivot, double angleDeg) {
    self.applyRotateAroundImpl(pivot, angleDeg);
    return self;
}

SvgX2d SvgX2d::placeAt(this SvgX2d self, Point2d target, SvgXAlign anchor) {
    self.applyPlaceAtImpl(target, anchor);
    return self;
}

SvgX2d SvgX2d::fitInto(this SvgX2d self, const Rectangle2d& rect, SvgXAlign align, bool preserveAspect) {
    self.applyFitIntoImpl(rect, align, preserveAspect);
    return self;
}

SvgX2d SvgX2d::alignIn(this SvgX2d self, const Rectangle2d& container, SvgXAlign align, Point2d offset) {
    self.applyAlignInImpl(container, align, offset);
    return self;
}

SvgX2d SvgX2d::alignTo(this SvgX2d self, const SvgX2d& other, SvgXAlign selfAnchor, SvgXAlign otherAnchor, Point2d offset) {
    self.applyAlignToImpl(other, selfAnchor, otherAnchor, offset);
    return self;
}

SvgX2d SvgX2d::unite(this SvgX2d self, const SvgX2d& other) {
    return std::move(self).boolean(other, SvgXBooleanOp::Union);
}

SvgX2d SvgX2d::subtract(this SvgX2d self, const SvgX2d& other) {
    return std::move(self).boolean(other, SvgXBooleanOp::Difference);
}

SvgX2d SvgX2d::intersect(this SvgX2d self, const SvgX2d& other) {
    return std::move(self).boolean(other, SvgXBooleanOp::Intersection);
}

SvgX2d SvgX2d::boolean(this SvgX2d self, const SvgX2d& other, SvgXBooleanOp op) {
    self.applyBooleanImpl(other, op);
    return self;
}

SvgX2d SvgX2d::cut(this SvgX2d self, const SvgXCutConfig& cfg) {
    self.applyCutImpl(cfg);
    return self;
}

SvgX2d SvgX2d::cutBy(this SvgX2d self, const SvgX2d& cutter, SvgXCutSide side) {
    self.applyCutByImpl(cutter, side);
    return self;
}


} // namespace stucanvas::modeling
