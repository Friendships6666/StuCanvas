module;

#include "modeling_cgal_point_cloud.h"
#include "modeling_kernels.h"
#include "modeling_occt.h"
#include "modeling_openvdb.h"

#include <stuplot/stuplot.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

module stucanvas.modeling;

#include "modeling_internal.h"

namespace stucanvas::modeling {
using namespace modeling_detail;

namespace {

Point2d rotatePoint2d(Point2d p, Point2d pivot, double c, double s) noexcept {
    const double dx = p.x - pivot.x;
    const double dy = p.y - pivot.y;
    return {pivot.x + dx * c - dy * s, pivot.y + dx * s + dy * c};
}

std::vector<double> packPoints3(const std::vector<Point3d>& pts) {
    std::vector<double> xyz;
    xyz.reserve(pts.size() * 3U);
    for (const auto& p : pts) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
            throw std::invalid_argument("PointCloud3d: point coordinates must be finite");
        }
        xyz.push_back(p.x);
        xyz.push_back(p.y);
        xyz.push_back(p.z);
    }
    return xyz;
}

std::vector<double> packPoints2(const std::vector<Point2d>& pts) {
    std::vector<double> xy;
    xy.reserve(pts.size() * 2U);
    for (const auto& p : pts) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
            throw std::invalid_argument("PointCloud2d: point coordinates must be finite");
        }
        xy.push_back(p.x);
        xy.push_back(p.y);
    }
    return xy;
}

void unpackPointCloud3(const ScPointCloud3Buffer& buf,
                       std::vector<Point3d>& points,
                       std::vector<Point3d>& normals) {
    points.resize(static_cast<std::size_t>(buf.point_count));
    for (std::uint64_t i = 0; i < buf.point_count; ++i) {
        points[static_cast<std::size_t>(i)] = {
            buf.points_xyz[i * 3U + 0U],
            buf.points_xyz[i * 3U + 1U],
            buf.points_xyz[i * 3U + 2U]
        };
    }
    if (buf.normals_xyz != nullptr) {
        normals.resize(static_cast<std::size_t>(buf.point_count));
        for (std::uint64_t i = 0; i < buf.point_count; ++i) {
            normals[static_cast<std::size_t>(i)] = {
                buf.normals_xyz[i * 3U + 0U],
                buf.normals_xyz[i * 3U + 1U],
                buf.normals_xyz[i * 3U + 2U]
            };
        }
    } else {
        normals.clear();
    }
}

} // namespace

// ============================================================================
// PointCloud2d Factories & Interval Function Plotting
// ============================================================================

PointCloud2d PointCloud2d::fromPoints(std::vector<Point2d> points) {
    PointCloud2d out{};
    out.points_ = std::move(points);
    return out;
}

PointCloud2d PointCloud2d::fromPoints(std::span<const Point2d> points) {
    return fromPoints(std::vector<Point2d>(points.begin(), points.end()));
}

PointCloud2d PointCloud2d::fromRaw(std::span<const double> xy) {
    if ((xy.size() % 2U) != 0U) {
        throw std::invalid_argument("PointCloud2d::fromRaw: xy length must be a multiple of 2");
    }
    std::vector<Point2d> pts;
    pts.reserve(xy.size() / 2U);
    for (std::size_t i = 0; i < xy.size(); i += 2U) {
        if (!std::isfinite(xy[i]) || !std::isfinite(xy[i + 1U])) {
            throw std::invalid_argument("PointCloud2d::fromRaw: coordinates must be finite");
        }
        pts.push_back({xy[i], xy[i + 1U]});
    }
    return fromPoints(std::move(pts));
}

PointCloud2d PointCloud2d::fromImplicit(const ImplicitPlot2DFunc& fn, Rectangle2d domain, int resolution) {
    if (!fn) throw std::invalid_argument("PointCloud2d::fromImplicit: function must not be null");
    if (resolution <= 0) throw std::invalid_argument("PointCloud2d::fromImplicit: resolution must be positive");
    if (!std::isfinite(domain.minimum.x) || !std::isfinite(domain.minimum.y) ||
        !std::isfinite(domain.maximum.x) || !std::isfinite(domain.maximum.y) ||
        !(domain.maximum.x > domain.minimum.x && domain.maximum.y > domain.minimum.y)) {
        throw std::invalid_argument("PointCloud2d::fromImplicit: domain must be finite with maximum > minimum");
    }
    const double span = std::max(domain.maximum.x - domain.minimum.x, domain.maximum.y - domain.minimum.y);
    return fromImplicitAdaptive(fn, domain, span / static_cast<double>(resolution), 32U);
}

PointCloud2d PointCloud2d::fromImplicitAdaptive(const ImplicitPlot2DFunc& fn, Rectangle2d domain,
                                                double samplingThreshold, std::uint64_t maxRecursionDepth) {
    if (!fn) throw std::invalid_argument("PointCloud2d::fromImplicitAdaptive: function must not be null");
    if (!std::isfinite(domain.minimum.x) || !std::isfinite(domain.minimum.y) ||
        !std::isfinite(domain.maximum.x) || !std::isfinite(domain.maximum.y) ||
        !(domain.maximum.x > domain.minimum.x && domain.maximum.y > domain.minimum.y)) {
        throw std::invalid_argument("PointCloud2d::fromImplicitAdaptive: domain must be finite with maximum > minimum");
    }
    if (!std::isfinite(samplingThreshold) || !(samplingThreshold > 0.0)) {
        throw std::invalid_argument("PointCloud2d::fromImplicitAdaptive: samplingThreshold must be positive and finite");
    }
    if (maxRecursionDepth == 0U) {
        throw std::invalid_argument("PointCloud2d::fromImplicitAdaptive: maxRecursionDepth must be >= 1");
    }
    std::vector<StuPlot::Point2D<double>> raw;
    StuPlot::IntervalPlot2DDescriptor desc{};
    desc.function = fn;
    desc.result = &raw;
    desc.x_min = domain.minimum.x;
    desc.x_max = domain.maximum.x;
    desc.y_min = domain.minimum.y;
    desc.y_max = domain.maximum.y;
    desc.sampling_threshold = samplingThreshold;
    desc.max_recursion_depth = maxRecursionDepth;
    StuPlot::plot_interval_2D(desc);

    PointCloud2d out{};
    out.points_.reserve(raw.size());
    for (const auto& p : raw) out.points_.push_back({p.x, p.y});
    return out;
}

PointCloud2d PointCloud2d::fromParametric(const ParametricPlot2DFunc& fn, double tMin, double tMax, int samples) {
    if (!fn) throw std::invalid_argument("PointCloud2d::fromParametric: function must not be null");
    if (!std::isfinite(tMin) || !std::isfinite(tMax) || !(tMax > tMin)) {
        throw std::invalid_argument("PointCloud2d::fromParametric: parameter range must be finite with tMax > tMin");
    }
    if (samples < 2) {
        throw std::invalid_argument("PointCloud2d::fromParametric: samples must be >= 2");
    }
    // Estimate spatial scale from coarse probe so StuPlot point_spacing is scale-invariant
    double minX = std::numeric_limits<double>::infinity(), maxX = -std::numeric_limits<double>::infinity();
    double minY = std::numeric_limits<double>::infinity(), maxY = -std::numeric_limits<double>::infinity();
    constexpr int kProbe = 16;
    for (int i = 0; i <= kProbe; ++i) {
        const double t = tMin + (tMax - tMin) * static_cast<double>(i) / static_cast<double>(kProbe);
        const auto res = fn(PlotInterval{interval::Interval<double>{t, t}});
        for (const auto& iv : res[0].intervals) {
            if (std::isfinite(iv.lower)) minX = std::min(minX, iv.lower);
            if (std::isfinite(iv.upper)) maxX = std::max(maxX, iv.upper);
        }
        for (const auto& iv : res[1].intervals) {
            if (std::isfinite(iv.lower)) minY = std::min(minY, iv.lower);
            if (std::isfinite(iv.upper)) maxY = std::max(maxY, iv.upper);
        }
    }
    const bool validProbe = std::isfinite(minX) && std::isfinite(maxX) && std::isfinite(minY) && std::isfinite(maxY);
    const double span = validProbe ? std::max({1e-6, maxX - minX, maxY - minY}) : 20.0;
    const double pad = span * 2.0 + 1.0;

    const std::uint64_t depth = std::clamp<std::uint64_t>(
        static_cast<std::uint64_t>(std::ceil(std::log2(static_cast<double>(samples)))), 1U, 16U);
    std::vector<StuPlot::Point2D<double>> raw;
    StuPlot::ParametricPlot2DDescriptor desc{};
    desc.x_func = [&fn](const PlotInterval& t) { return fn(t)[0]; };
    desc.y_func = [&fn](const PlotInterval& t) { return fn(t)[1]; };
    desc.result = &raw;
    desc.x_min = validProbe ? (minX - pad) : -1e6;
    desc.x_max = validProbe ? (maxX + pad) : 1e6;
    desc.y_min = validProbe ? (minY - pad) : -1e6;
    desc.y_max = validProbe ? (maxY + pad) : 1e6;
    desc.t_min = tMin;
    desc.t_max = tMax;
    desc.max_recursion_depth = depth;
    desc.point_spacing = std::max(1e-7, span / (static_cast<double>(samples) * 2.0));
    StuPlot::plot_parametric_2D(desc);

    PointCloud2d out{};
    out.points_.reserve(raw.size());
    for (const auto& p : raw) out.points_.push_back({p.x, p.y});
    return out;
}

PointCloud2d PointCloud2d::merge(std::span<const PointCloud2d> items) {
    PointCloud2d out{};
    std::size_t total = 0U;
    for (const auto& item : items) total += item.points_.size();
    out.points_.reserve(total);
    for (const auto& item : items) {
        out.points_.insert(out.points_.end(), item.points_.begin(), item.points_.end());
    }
    return out;
}

// ============================================================================
// PointCloud2d FBIP Operators & Queries
// ============================================================================

void PointCloud2d::applyTranslateImpl(Point2d delta) {
    if (!std::isfinite(delta.x) || !std::isfinite(delta.y)) {
        throw std::invalid_argument("PointCloud2d::translate: delta must be finite");
    }
    for (auto& p : points_) {
        p.x += delta.x;
        p.y += delta.y;
    }
}

void PointCloud2d::applyRotateAroundImpl(Point2d pivot, double angleDeg) {
    if (!std::isfinite(pivot.x) || !std::isfinite(pivot.y) || !std::isfinite(angleDeg)) {
        throw std::invalid_argument("PointCloud2d::rotateAround: pivot and angle must be finite");
    }
    const double rad = angleDeg * kDegToRad;
    const double c = std::cos(rad);
    const double s = std::sin(rad);
    for (auto& p : points_) {
        p = rotatePoint2d(p, pivot, c, s);
    }
}

void PointCloud2d::applyScaleImpl(Point2d factors) {
    if (!std::isfinite(factors.x) || !std::isfinite(factors.y) ||
        factors.x == 0.0 || factors.y == 0.0) {
        throw std::invalid_argument("PointCloud2d::scale: scale factors must be finite and non-zero");
    }
    for (auto& p : points_) {
        p.x *= factors.x;
        p.y *= factors.y;
    }
}

void PointCloud2d::applyRemoveOutliersImpl(std::uint32_t neighbors, double removePercent) {
    if (neighbors < 2U || !std::isfinite(removePercent) || !(removePercent >= 0.0 && removePercent < 100.0)) {
        throw std::invalid_argument("PointCloud2d::removeOutliers: neighbors must be >= 2 and removePercent in [0, 100)");
    }
    if (points_.size() < 4U) return;
    std::vector<double> xyz;
    xyz.reserve(points_.size() * 3U);
    for (const auto& p : points_) {
        xyz.push_back(p.x); xyz.push_back(p.y); xyz.push_back(0.0);
    }
    ScPointCloud3Buffer buf{};
    struct Guard { ScPointCloud3Buffer& b; ~Guard() { sc_cgal_pc3_release(&b); } } guard{buf};
    checkStatus(sc_cgal_pc3_remove_outliers(xyz.data(), points_.size(), neighbors, removePercent, &buf),
                "PointCloud2d::removeOutliers");
    points_.resize(static_cast<std::size_t>(buf.point_count));
    for (std::uint64_t i = 0; i < buf.point_count; ++i) {
        points_[static_cast<std::size_t>(i)] = {buf.points_xyz[i * 3U + 0U], buf.points_xyz[i * 3U + 1U]};
    }
}

void PointCloud2d::applySimplifyGridImpl(double cellSize) {
    if (!std::isfinite(cellSize) || !(cellSize > 0.0)) {
        throw std::invalid_argument("PointCloud2d::simplifyGrid: cellSize must be positive and finite");
    }
    if (points_.empty()) return;
    std::vector<double> xyz;
    xyz.reserve(points_.size() * 3U);
    for (const auto& p : points_) {
        xyz.push_back(p.x); xyz.push_back(p.y); xyz.push_back(0.0);
    }
    ScPointCloud3Buffer buf{};
    struct Guard { ScPointCloud3Buffer& b; ~Guard() { sc_cgal_pc3_release(&b); } } guard{buf};
    checkStatus(sc_cgal_pc3_simplify_grid(xyz.data(), points_.size(), cellSize, &buf),
                "PointCloud2d::simplifyGrid");
    points_.resize(static_cast<std::size_t>(buf.point_count));
    for (std::uint64_t i = 0; i < buf.point_count; ++i) {
        points_[static_cast<std::size_t>(i)] = {buf.points_xyz[i * 3U + 0U], buf.points_xyz[i * 3U + 1U]};
    }
}

void PointCloud2d::applyFilterImpl(const std::function<bool(Point2d)>& predicate) {
    if (!predicate) return;
    std::vector<Point2d> kept;
    kept.reserve(points_.size());
    for (const auto& p : points_) {
        if (predicate(p)) kept.push_back(p);
    }
    points_ = std::move(kept);
}

PointCloud2d PointCloud2d::translate(this PointCloud2d self, Point2d delta) {
    self.applyTranslateImpl(delta);
    return self;
}

PointCloud2d PointCloud2d::rotate(this PointCloud2d self, double angleDeg) {
    return std::move(self).rotateAround({0.0, 0.0}, angleDeg);
}

PointCloud2d PointCloud2d::rotateAround(this PointCloud2d self, Point2d pivot, double angleDeg) {
    self.applyRotateAroundImpl(pivot, angleDeg);
    return self;
}

PointCloud2d PointCloud2d::scale(this PointCloud2d self, double uniform) {
    return std::move(self).scale(Point2d{uniform, uniform});
}

PointCloud2d PointCloud2d::scale(this PointCloud2d self, Point2d factors) {
    self.applyScaleImpl(factors);
    return self;
}

PointCloud2d PointCloud2d::removeOutliers(this PointCloud2d self, std::uint32_t neighbors, double removePercent) {
    self.applyRemoveOutliersImpl(neighbors, removePercent);
    return self;
}

PointCloud2d PointCloud2d::simplifyGrid(this PointCloud2d self, double cellSize) {
    self.applySimplifyGridImpl(cellSize);
    return self;
}

PointCloud2d PointCloud2d::filter(this PointCloud2d self, std::function<bool(Point2d)> predicate) {
    self.applyFilterImpl(predicate);
    return self;
}

PointCloud2d PointCloud2d::cropRect(this PointCloud2d self, Rectangle2d domain) {
    const double minX = std::min(domain.minimum.x, domain.maximum.x);
    const double maxX = std::max(domain.minimum.x, domain.maximum.x);
    const double minY = std::min(domain.minimum.y, domain.maximum.y);
    const double maxY = std::max(domain.minimum.y, domain.maximum.y);
    self.applyFilterImpl([=](Point2d p) {
        return p.x >= minX && p.x <= maxX && p.y >= minY && p.y <= maxY;
    });
    return self;
}

Rectangle2d PointCloud2d::bounds() const noexcept {
    if (points_.empty()) return {};
    Rectangle2d b{points_.front(), points_.front()};
    for (const auto& p : points_) {
        b.minimum.x = std::min(b.minimum.x, p.x);
        b.minimum.y = std::min(b.minimum.y, p.y);
        b.maximum.x = std::max(b.maximum.x, p.x);
        b.maximum.y = std::max(b.maximum.y, p.y);
    }
    return b;
}

std::vector<Point2d> PointCloud2d::convexHull() const {
    if (points_.size() < 3U) return points_;
    const auto xy = packPoints2(points_);
    ScPointCloud2Buffer buf{};
    struct Guard { ScPointCloud2Buffer& b; ~Guard() { sc_cgal_pc2_release(&b); } } guard{buf};
    checkStatus(sc_cgal_pc2_convex_hull(xy.data(), points_.size(), &buf), "PointCloud2d::convexHull");
    std::vector<Point2d> hull;
    hull.reserve(static_cast<std::size_t>(buf.point_count));
    for (std::uint64_t i = 0; i < buf.point_count; ++i) {
        hull.push_back({buf.points_xy[i * 2U + 0U], buf.points_xy[i * 2U + 1U]});
    }
    return hull;
}

PointCloud3d PointCloud2d::toPointCloud3d(double z) const {
    if (!std::isfinite(z)) throw std::invalid_argument("PointCloud2d::toPointCloud3d: z must be finite");
    std::vector<Point3d> pts;
    pts.reserve(points_.size());
    for (const auto& p : points_) pts.push_back({p.x, p.y, z});
    return PointCloud3d::fromPoints(std::move(pts));
}

SvgX2d PointCloud2d::toSvgX(double pointRadius, stucanvas::svgx::SvgXColor fill) const {
    return SvgX2d::fromPointCloud(*this, pointRadius, fill);
}

// ============================================================================
// PointCloud3d Factories & Interval Function Plotting
// ============================================================================

PointCloud3d PointCloud3d::fromPoints(std::vector<Point3d> points) {
    PointCloud3d out{};
    out.points_ = std::move(points);
    return out;
}

PointCloud3d PointCloud3d::fromPoints(std::span<const Point3d> points) {
    return fromPoints(std::vector<Point3d>(points.begin(), points.end()));
}

PointCloud3d PointCloud3d::fromRaw(std::span<const double> xyz) {
    if ((xyz.size() % 3U) != 0U) {
        throw std::invalid_argument("PointCloud3d::fromRaw: xyz length must be a multiple of 3");
    }
    std::vector<Point3d> pts;
    pts.reserve(xyz.size() / 3U);
    for (std::size_t i = 0; i < xyz.size(); i += 3U) {
        if (!std::isfinite(xyz[i]) || !std::isfinite(xyz[i + 1U]) || !std::isfinite(xyz[i + 2U])) {
            throw std::invalid_argument("PointCloud3d::fromRaw: coordinates must be finite");
        }
        pts.push_back({xyz[i], xyz[i + 1U], xyz[i + 2U]});
    }
    return fromPoints(std::move(pts));
}

PointCloud3d PointCloud3d::fromMeshVertices(const Mesh3d& mesh) {
    const auto pos = mesh.positions();
    return fromRaw(pos);
}

PointCloud3d PointCloud3d::fromImplicit(const ImplicitPlot3DFunc& fn, Point3d boundsMin, Point3d boundsMax, int resolution) {
    if (!fn) throw std::invalid_argument("PointCloud3d::fromImplicit: function must not be null");
    if (resolution <= 0) throw std::invalid_argument("PointCloud3d::fromImplicit: resolution must be positive");
    if (!std::isfinite(boundsMin.x) || !std::isfinite(boundsMin.y) || !std::isfinite(boundsMin.z) ||
        !std::isfinite(boundsMax.x) || !std::isfinite(boundsMax.y) || !std::isfinite(boundsMax.z) ||
        !(boundsMax.x > boundsMin.x && boundsMax.y > boundsMin.y && boundsMax.z > boundsMin.z)) {
        throw std::invalid_argument("PointCloud3d::fromImplicit: bounds must be finite with boundsMax > boundsMin");
    }
    const double span = std::max({boundsMax.x - boundsMin.x, boundsMax.y - boundsMin.y, boundsMax.z - boundsMin.z});
    return fromImplicitAdaptive(fn, boundsMin, boundsMax, span / static_cast<double>(resolution), 24U);
}

PointCloud3d PointCloud3d::fromImplicitAdaptive(const ImplicitPlot3DFunc& fn, Point3d boundsMin, Point3d boundsMax,
                                                double samplingThreshold, std::uint64_t maxRecursionDepth) {
    if (!fn) throw std::invalid_argument("PointCloud3d::fromImplicitAdaptive: function must not be null");
    if (!std::isfinite(boundsMin.x) || !std::isfinite(boundsMin.y) || !std::isfinite(boundsMin.z) ||
        !std::isfinite(boundsMax.x) || !std::isfinite(boundsMax.y) || !std::isfinite(boundsMax.z) ||
        !(boundsMax.x > boundsMin.x && boundsMax.y > boundsMin.y && boundsMax.z > boundsMin.z)) {
        throw std::invalid_argument("PointCloud3d::fromImplicitAdaptive: bounds must be finite with boundsMax > boundsMin");
    }
    if (!std::isfinite(samplingThreshold) || !(samplingThreshold > 0.0)) {
        throw std::invalid_argument("PointCloud3d::fromImplicitAdaptive: samplingThreshold must be positive and finite");
    }
    if (maxRecursionDepth == 0U) {
        throw std::invalid_argument("PointCloud3d::fromImplicitAdaptive: maxRecursionDepth must be >= 1");
    }
    std::vector<StuPlot::Point3D<double>> raw;
    StuPlot::IntervalPlot3DDescriptor desc{};
    desc.function = fn;
    desc.result = &raw;
    desc.x_min = boundsMin.x;
    desc.x_max = boundsMax.x;
    desc.y_min = boundsMin.y;
    desc.y_max = boundsMax.y;
    desc.z_min = boundsMin.z;
    desc.z_max = boundsMax.z;
    desc.sampling_threshold = samplingThreshold;
    desc.max_recursion_depth = maxRecursionDepth;
    StuPlot::plot_interval_3D(desc);

    PointCloud3d out{};
    out.points_.reserve(raw.size());
    for (const auto& p : raw) out.points_.push_back({p.x, p.y, p.z});
    return out;
}

PointCloud3d PointCloud3d::fromParametric(const ParametricPlot3DFunc& fn, double uMin, double uMax,
                                          double vMin, double vMax, int uSamples, int vSamples) {
    if (!fn) throw std::invalid_argument("PointCloud3d::fromParametric: function must not be null");
    if (!std::isfinite(uMin) || !std::isfinite(uMax) || !(uMax > uMin) ||
        !std::isfinite(vMin) || !std::isfinite(vMax) || !(vMax > vMin)) {
        throw std::invalid_argument("PointCloud3d::fromParametric: parameter ranges must be finite with max > min");
    }
    if (uSamples < 2 || vSamples < 2) {
        throw std::invalid_argument("PointCloud3d::fromParametric: uSamples and vSamples must be >= 2");
    }
    // Estimate spatial scale from coarse 5x5 probe so StuPlot point_spacing is scale-invariant
    double minX = std::numeric_limits<double>::infinity(), maxX = -std::numeric_limits<double>::infinity();
    double minY = std::numeric_limits<double>::infinity(), maxY = -std::numeric_limits<double>::infinity();
    double minZ = std::numeric_limits<double>::infinity(), maxZ = -std::numeric_limits<double>::infinity();
    constexpr int kProbe = 4;
    for (int iu = 0; iu <= kProbe; ++iu) {
        const double u = uMin + (uMax - uMin) * static_cast<double>(iu) / static_cast<double>(kProbe);
        const PlotInterval pu{interval::Interval<double>{u, u}};
        for (int iv = 0; iv <= kProbe; ++iv) {
            const double v = vMin + (vMax - vMin) * static_cast<double>(iv) / static_cast<double>(kProbe);
            const auto res = fn(pu, PlotInterval{interval::Interval<double>{v, v}});
            for (const auto& b : res[0].intervals) {
                if (std::isfinite(b.lower)) minX = std::min(minX, b.lower);
                if (std::isfinite(b.upper)) maxX = std::max(maxX, b.upper);
            }
            for (const auto& b : res[1].intervals) {
                if (std::isfinite(b.lower)) minY = std::min(minY, b.lower);
                if (std::isfinite(b.upper)) maxY = std::max(maxY, b.upper);
            }
            for (const auto& b : res[2].intervals) {
                if (std::isfinite(b.lower)) minZ = std::min(minZ, b.lower);
                if (std::isfinite(b.upper)) maxZ = std::max(maxZ, b.upper);
            }
        }
    }
    const bool validProbe = std::isfinite(minX) && std::isfinite(maxX) &&
                            std::isfinite(minY) && std::isfinite(maxY) &&
                            std::isfinite(minZ) && std::isfinite(maxZ);
    const double span = validProbe ? std::max({1e-6, maxX - minX, maxY - minY, maxZ - minZ}) : 20.0;
    const double pad = span * 2.0 + 1.0;

    const int n = std::max(uSamples, vSamples);
    const std::uint64_t depth = std::clamp<std::uint64_t>(
        static_cast<std::uint64_t>(std::ceil(std::log2(static_cast<double>(n)))), 1U, 8U);
    std::vector<StuPlot::Point3D<double>> raw;
    StuPlot::ParametricPlot3DDescriptor desc{};
    desc.x_func = [&fn](const PlotInterval& u, const PlotInterval& v) { return fn(u, v)[0]; };
    desc.y_func = [&fn](const PlotInterval& u, const PlotInterval& v) { return fn(u, v)[1]; };
    desc.z_func = [&fn](const PlotInterval& u, const PlotInterval& v) { return fn(u, v)[2]; };
    desc.result = &raw;
    desc.x_min = validProbe ? (minX - pad) : -1e6;
    desc.x_max = validProbe ? (maxX + pad) : 1e6;
    desc.y_min = validProbe ? (minY - pad) : -1e6;
    desc.y_max = validProbe ? (maxY + pad) : 1e6;
    desc.z_min = validProbe ? (minZ - pad) : -1e6;
    desc.z_max = validProbe ? (maxZ + pad) : 1e6;
    desc.u_min = uMin;
    desc.u_max = uMax;
    desc.v_min = vMin;
    desc.v_max = vMax;
    desc.max_recursion_depth = depth;
    desc.point_spacing = std::max(1e-6, span / static_cast<double>(n));
    StuPlot::plot_parametric_3D(desc);

    PointCloud3d out{};
    out.points_.reserve(raw.size());
    for (const auto& p : raw) out.points_.push_back({p.x, p.y, p.z});
    return out;
}

PointCloud3d PointCloud3d::merge(std::span<const PointCloud3d> items) {
    PointCloud3d out{};
    std::size_t total = 0U;
    bool allHaveNormals = !items.empty();
    for (const auto& item : items) {
        total += item.points_.size();
        if (!item.empty() && !item.hasNormals()) allHaveNormals = false;
    }
    out.points_.reserve(total);
    if (allHaveNormals) out.normals_.reserve(total);
    for (const auto& item : items) {
        out.points_.insert(out.points_.end(), item.points_.begin(), item.points_.end());
        if (allHaveNormals) {
            out.normals_.insert(out.normals_.end(), item.normals_.begin(), item.normals_.end());
        }
    }
    return out;
}

// ============================================================================
// PointCloud3d FBIP Chained Operators (CGAL Point_set_processing_3)
// ============================================================================

void PointCloud3d::applyTranslateImpl(Point3d delta) {
    if (!std::isfinite(delta.x) || !std::isfinite(delta.y) || !std::isfinite(delta.z)) {
        throw std::invalid_argument("PointCloud3d::translate: delta must be finite");
    }
    for (auto& p : points_) {
        p.x += delta.x;
        p.y += delta.y;
        p.z += delta.z;
    }
}

void PointCloud3d::applyRotateImpl(Point3d eulerDeg) {
    if (!std::isfinite(eulerDeg.x) || !std::isfinite(eulerDeg.y) || !std::isfinite(eulerDeg.z)) {
        throw std::invalid_argument("PointCloud3d::rotate: euler angles must be finite");
    }
    const Mat4d rotRowMajor = makeEulerDegMat(eulerDeg);
    applyTransformImpl(rotRowMajor);
}

void PointCloud3d::applyScaleImpl(Point3d factors) {
    if (!std::isfinite(factors.x) || !std::isfinite(factors.y) || !std::isfinite(factors.z) ||
        factors.x == 0.0 || factors.y == 0.0 || factors.z == 0.0) {
        throw std::invalid_argument("PointCloud3d::scale: scale factors must be finite and non-zero");
    }
    for (auto& p : points_) {
        p.x *= factors.x;
        p.y *= factors.y;
        p.z *= factors.z;
    }
    if (hasNormals()) {
        for (auto& n : normals_) {
            const double ix = n.x / factors.x;
            const double iy = n.y / factors.y;
            const double iz = n.z / factors.z;
            const double len = std::sqrt(ix * ix + iy * iy + iz * iz);
            if (len > 1e-12) n = {ix / len, iy / len, iz / len};
        }
    }
}

void PointCloud3d::applyTransformImpl(const Mat4d& matrixRowMajor) {
    for (const double v : matrixRowMajor.rows) {
        if (!std::isfinite(v)) {
            throw std::invalid_argument("PointCloud3d::transform: matrix entries must be finite");
        }
    }
    for (auto& p : points_) {
        p = matrixRowMajor.transformPoint(p);
    }
    if (hasNormals()) {
        // Exact normal transformation via inverse-transpose of the 3x3 linear block A: (A^-1)^T = cof(A) / det(A)
        const double a00 = matrixRowMajor.rows[0], a01 = matrixRowMajor.rows[1], a02 = matrixRowMajor.rows[2];
        const double a10 = matrixRowMajor.rows[4], a11 = matrixRowMajor.rows[5], a12 = matrixRowMajor.rows[6];
        const double a20 = matrixRowMajor.rows[8], a21 = matrixRowMajor.rows[9], a22 = matrixRowMajor.rows[10];
        const double c00 = a11 * a22 - a12 * a21;
        const double c01 = -(a10 * a22 - a12 * a20);
        const double c02 = a10 * a21 - a11 * a20;
        const double c10 = -(a01 * a22 - a02 * a21);
        const double c11 = a00 * a22 - a02 * a20;
        const double c12 = -(a00 * a21 - a01 * a20);
        const double c20 = a01 * a12 - a02 * a11;
        const double c21 = -(a00 * a12 - a02 * a10);
        const double c22 = a00 * a11 - a01 * a10;
        const double det = a00 * c00 + a01 * c01 + a02 * c02;
        if (std::abs(det) > 1e-18) {
            const double invDet = 1.0 / det;
            for (auto& n : normals_) {
                const double nx = (c00 * n.x + c01 * n.y + c02 * n.z) * invDet;
                const double ny = (c10 * n.x + c11 * n.y + c12 * n.z) * invDet;
                const double nz = (c20 * n.x + c21 * n.y + c22 * n.z) * invDet;
                const double len = std::sqrt(nx * nx + ny * ny + nz * nz);
                if (len > 1e-12) n = {nx / len, ny / len, nz / len};
            }
        }
    }
}

void PointCloud3d::applyRemoveOutliersImpl(std::uint32_t neighbors, double removePercent) {
    const auto xyz = packPoints3(points_);
    ScPointCloud3Buffer buf{};
    struct Guard { ScPointCloud3Buffer& b; ~Guard() { sc_cgal_pc3_release(&b); } } guard{buf};
    checkStatus(sc_cgal_pc3_remove_outliers(xyz.data(), points_.size(), neighbors, removePercent, &buf),
                "PointCloud3d::removeOutliers");
    unpackPointCloud3(buf, points_, normals_);
}

void PointCloud3d::applySmoothJetImpl(std::uint32_t neighbors, std::uint32_t degreeFitting) {
    const auto xyz = packPoints3(points_);
    ScPointCloud3Buffer buf{};
    struct Guard { ScPointCloud3Buffer& b; ~Guard() { sc_cgal_pc3_release(&b); } } guard{buf};
    checkStatus(sc_cgal_pc3_smooth_jet(xyz.data(), points_.size(), neighbors, degreeFitting, &buf),
                "PointCloud3d::smoothJet");
    unpackPointCloud3(buf, points_, normals_);
}

void PointCloud3d::applySmoothBilateralImpl(std::uint32_t neighbors, double sharpnessAngleDeg, std::uint32_t iterations) {
    const auto xyz = packPoints3(points_);
    std::vector<double> nxyz;
    if (hasNormals()) nxyz = packPoints3(normals_);
    ScPointCloud3Buffer buf{};
    struct Guard { ScPointCloud3Buffer& b; ~Guard() { sc_cgal_pc3_release(&b); } } guard{buf};
    checkStatus(sc_cgal_pc3_smooth_bilateral(
        xyz.data(), nxyz.empty() ? nullptr : nxyz.data(), points_.size(),
        neighbors, sharpnessAngleDeg, iterations, &buf), "PointCloud3d::smoothBilateral");
    unpackPointCloud3(buf, points_, normals_);
}

void PointCloud3d::applySimplifyGridImpl(double cellSize) {
    const auto xyz = packPoints3(points_);
    ScPointCloud3Buffer buf{};
    struct Guard { ScPointCloud3Buffer& b; ~Guard() { sc_cgal_pc3_release(&b); } } guard{buf};
    checkStatus(sc_cgal_pc3_simplify_grid(xyz.data(), points_.size(), cellSize, &buf),
                "PointCloud3d::simplifyGrid");
    unpackPointCloud3(buf, points_, normals_);
}

void PointCloud3d::applySimplifyHierarchyImpl(std::uint32_t maxClusterSize, double maxSurfaceVariation) {
    const auto xyz = packPoints3(points_);
    ScPointCloud3Buffer buf{};
    struct Guard { ScPointCloud3Buffer& b; ~Guard() { sc_cgal_pc3_release(&b); } } guard{buf};
    checkStatus(sc_cgal_pc3_simplify_hierarchy(xyz.data(), points_.size(), maxClusterSize, maxSurfaceVariation, &buf),
                "PointCloud3d::simplifyHierarchy");
    unpackPointCloud3(buf, points_, normals_);
}

void PointCloud3d::applySimplifyWlopImpl(double retainPercent, double neighborRadius) {
    const auto xyz = packPoints3(points_);
    ScPointCloud3Buffer buf{};
    struct Guard { ScPointCloud3Buffer& b; ~Guard() { sc_cgal_pc3_release(&b); } } guard{buf};
    checkStatus(sc_cgal_pc3_simplify_wlop(xyz.data(), points_.size(), retainPercent, neighborRadius, &buf),
                "PointCloud3d::simplifyWlop");
    unpackPointCloud3(buf, points_, normals_);
}

void PointCloud3d::applyUpsampleEdgeAwareImpl(double edgeSensitivity, double sharpnessAngleDeg,
                                              double neighborRadius, std::uint32_t targetPointCount) {
    const auto xyz = packPoints3(points_);
    std::vector<double> nxyz;
    if (hasNormals()) nxyz = packPoints3(normals_);
    ScPointCloud3Buffer buf{};
    struct Guard { ScPointCloud3Buffer& b; ~Guard() { sc_cgal_pc3_release(&b); } } guard{buf};
    checkStatus(sc_cgal_pc3_upsample_edge_aware(
        xyz.data(), nxyz.empty() ? nullptr : nxyz.data(), points_.size(),
        edgeSensitivity, sharpnessAngleDeg, neighborRadius, targetPointCount, &buf),
        "PointCloud3d::upsampleEdgeAware");
    unpackPointCloud3(buf, points_, normals_);
}

void PointCloud3d::applyEstimateNormalsImpl(std::uint32_t neighbors, bool useVcm) {
    const auto xyz = packPoints3(points_);
    ScPointCloud3Buffer buf{};
    struct Guard { ScPointCloud3Buffer& b; ~Guard() { sc_cgal_pc3_release(&b); } } guard{buf};
    checkStatus(sc_cgal_pc3_estimate_normals(xyz.data(), points_.size(), neighbors, useVcm ? 1U : 0U, &buf),
                "PointCloud3d::estimateNormals");
    unpackPointCloud3(buf, points_, normals_);
}

void PointCloud3d::applyFilterImpl(const std::function<bool(Point3d)>& predicate) {
    if (!predicate) return;
    const bool keepN = hasNormals();
    std::vector<Point3d> keptP;
    std::vector<Point3d> keptN;
    keptP.reserve(points_.size());
    if (keepN) keptN.reserve(normals_.size());
    for (std::size_t i = 0; i < points_.size(); ++i) {
        if (predicate(points_[i])) {
            keptP.push_back(points_[i]);
            if (keepN) keptN.push_back(normals_[i]);
        }
    }
    points_ = std::move(keptP);
    normals_ = std::move(keptN);
}

PointCloud3d PointCloud3d::translate(this PointCloud3d self, Point3d delta) {
    self.applyTranslateImpl(delta);
    return self;
}

PointCloud3d PointCloud3d::rotate(this PointCloud3d self, Point3d eulerDeg) {
    self.applyRotateImpl(eulerDeg);
    return self;
}

PointCloud3d PointCloud3d::scale(this PointCloud3d self, double uniform) {
    return std::move(self).scale(Point3d{uniform, uniform, uniform});
}

PointCloud3d PointCloud3d::scale(this PointCloud3d self, Point3d factors) {
    self.applyScaleImpl(factors);
    return self;
}

PointCloud3d PointCloud3d::transform(this PointCloud3d self, const Mat4d& matrixRowMajor) {
    self.applyTransformImpl(matrixRowMajor);
    return self;
}

PointCloud3d PointCloud3d::removeOutliers(this PointCloud3d self, std::uint32_t neighbors, double removePercent) {
    self.applyRemoveOutliersImpl(neighbors, removePercent);
    return self;
}

PointCloud3d PointCloud3d::smoothJet(this PointCloud3d self, std::uint32_t neighbors, std::uint32_t degreeFitting) {
    self.applySmoothJetImpl(neighbors, degreeFitting);
    return self;
}

PointCloud3d PointCloud3d::smoothBilateral(this PointCloud3d self, std::uint32_t neighbors,
                                           double sharpnessAngleDeg, std::uint32_t iterations) {
    self.applySmoothBilateralImpl(neighbors, sharpnessAngleDeg, iterations);
    return self;
}

PointCloud3d PointCloud3d::simplifyGrid(this PointCloud3d self, double cellSize) {
    self.applySimplifyGridImpl(cellSize);
    return self;
}

PointCloud3d PointCloud3d::simplifyHierarchy(this PointCloud3d self, std::uint32_t maxClusterSize,
                                             double maxSurfaceVariation) {
    self.applySimplifyHierarchyImpl(maxClusterSize, maxSurfaceVariation);
    return self;
}

PointCloud3d PointCloud3d::simplifyWlop(this PointCloud3d self, double retainPercent, double neighborRadius) {
    self.applySimplifyWlopImpl(retainPercent, neighborRadius);
    return self;
}

PointCloud3d PointCloud3d::upsampleEdgeAware(this PointCloud3d self, double edgeSensitivity,
                                             double sharpnessAngleDeg, double neighborRadius,
                                             std::uint32_t targetPointCount) {
    self.applyUpsampleEdgeAwareImpl(edgeSensitivity, sharpnessAngleDeg, neighborRadius, targetPointCount);
    return self;
}

PointCloud3d PointCloud3d::estimateNormals(this PointCloud3d self, std::uint32_t neighbors, bool useVcm) {
    self.applyEstimateNormalsImpl(neighbors, useVcm);
    return self;
}

PointCloud3d PointCloud3d::withNormals(this PointCloud3d self, std::vector<Point3d> normals) {
    if (!normals.empty() && normals.size() != self.points_.size()) {
        throw std::invalid_argument("PointCloud3d::withNormals: normals count must match point count");
    }
    for (const auto& n : normals) {
        if (!std::isfinite(n.x) || !std::isfinite(n.y) || !std::isfinite(n.z)) {
            throw std::invalid_argument("PointCloud3d::withNormals: normal components must be finite");
        }
    }
    self.normals_ = std::move(normals);
    return self;
}

PointCloud3d PointCloud3d::filter(this PointCloud3d self, std::function<bool(Point3d)> predicate) {
    self.applyFilterImpl(predicate);
    return self;
}

PointCloud3d PointCloud3d::cropBox(this PointCloud3d self, Point3d boundsMin, Point3d boundsMax) {
    const double minX = std::min(boundsMin.x, boundsMax.x);
    const double maxX = std::max(boundsMin.x, boundsMax.x);
    const double minY = std::min(boundsMin.y, boundsMax.y);
    const double maxY = std::max(boundsMin.y, boundsMax.y);
    const double minZ = std::min(boundsMin.z, boundsMax.z);
    const double maxZ = std::max(boundsMin.z, boundsMax.z);
    self.applyFilterImpl([=](Point3d p) {
        return p.x >= minX && p.x <= maxX &&
               p.y >= minY && p.y <= maxY &&
               p.z >= minZ && p.z <= maxZ;
    });
    return self;
}

// ============================================================================
// PointCloud3d Queries & Surface Reconstruction Conversions
// ============================================================================

Bounds3d PointCloud3d::bounds() const noexcept {
    if (points_.empty()) return {};
    Bounds3d b{points_.front(), points_.front()};
    for (const auto& p : points_) {
        b.minimum.x = std::min(b.minimum.x, p.x);
        b.minimum.y = std::min(b.minimum.y, p.y);
        b.minimum.z = std::min(b.minimum.z, p.z);
        b.maximum.x = std::max(b.maximum.x, p.x);
        b.maximum.y = std::max(b.maximum.y, p.y);
        b.maximum.z = std::max(b.maximum.z, p.z);
    }
    return b;
}

double PointCloud3d::averageSpacing(std::uint32_t neighbors) const {
    const auto xyz = packPoints3(points_);
    double spacing = 0.0;
    checkStatus(sc_cgal_pc3_average_spacing(xyz.data(), points_.size(), neighbors, &spacing),
                "PointCloud3d::averageSpacing");
    return spacing;
}

BoundingSphere3d PointCloud3d::boundingSphere() const {
    const auto xyz = packPoints3(points_);
    double c[3]{0.0, 0.0, 0.0};
    double r = 0.0;
    checkStatus(sc_cgal_pc3_bounding_sphere(xyz.data(), points_.size(), c, &r),
                "PointCloud3d::boundingSphere");
    return BoundingSphere3d{.center = {c[0], c[1], c[2]}, .radius = r};
}

std::vector<PointCloud3d> PointCloud3d::cluster(double neighborRadius) const {
    if (points_.empty()) return {};
    const auto xyz = packPoints3(points_);
    ScPointClusterBuffer buf{};
    struct Guard { ScPointClusterBuffer& b; ~Guard() { sc_cgal_pc3_release_clusters(&b); } } guard{buf};
    checkStatus(sc_cgal_pc3_cluster(xyz.data(), points_.size(), neighborRadius, &buf),
                "PointCloud3d::cluster");
    std::vector<std::vector<Point3d>> buckets(buf.cluster_count);
    std::vector<std::vector<Point3d>> normalBuckets(hasNormals() ? buf.cluster_count : 0U);
    for (std::uint64_t i = 0; i < buf.point_count; ++i) {
        const std::uint32_t cid = buf.cluster_ids[i];
        if (cid < buf.cluster_count) {
            buckets[cid].push_back(points_[static_cast<std::size_t>(i)]);
            if (hasNormals()) normalBuckets[cid].push_back(normals_[static_cast<std::size_t>(i)]);
        }
    }
    std::vector<PointCloud3d> out;
    out.reserve(buckets.size());
    for (std::size_t c = 0; c < buckets.size(); ++c) {
        if (buckets[c].empty()) continue;
        PointCloud3d pc = PointCloud3d::fromPoints(std::move(buckets[c]));
        if (hasNormals()) pc.normals_ = std::move(normalBuckets[c]);
        out.push_back(std::move(pc));
    }
    return out;
}

std::vector<DetectedPointCloudShape3d> PointCloud3d::detectShapes(std::uint32_t minPoints,
                                                                  double epsilon,
                                                                  double normalThreshold) const {
    const auto xyz = packPoints3(points_);
    std::vector<double> nxyz;
    if (hasNormals()) nxyz = packPoints3(normals_);
    ScDetectedShapeListBuffer buf{};
    struct Guard { ScDetectedShapeListBuffer& b; ~Guard() { sc_cgal_pc3_release_shapes(&b); } } guard{buf};
    checkStatus(sc_cgal_pc3_detect_shapes(
        xyz.data(), nxyz.empty() ? nullptr : nxyz.data(), points_.size(),
        minPoints, epsilon, normalThreshold, &buf), "PointCloud3d::detectShapes");
    std::vector<DetectedPointCloudShape3d> out;
    out.reserve(static_cast<std::size_t>(buf.shape_count));
    for (std::uint64_t i = 0; i < buf.shape_count; ++i) {
        const auto& s = buf.shapes[i];
        out.push_back(DetectedPointCloudShape3d{
            .kind = static_cast<PointCloudShapeKind>(s.kind),
            .inlierCount = s.inlier_count,
            .center = {s.center_xyz[0], s.center_xyz[1], s.center_xyz[2]},
            .axis = {s.axis_xyz[0], s.axis_xyz[1], s.axis_xyz[2]},
            .radius = s.radius,
            .secondaryParam = s.secondary_param
        });
    }
    return out;
}

Mesh3d PointCloud3d::toMesh(double relativeAlpha, double relativeOffset) const {
    return Mesh3d::fromPointCloud(points_, relativeAlpha, relativeOffset);
}

Mesh3d PointCloud3d::toAdvancingFrontMesh(double radiusRatioBound, double beta) const {
    return Mesh3d::fromAdvancingFront(points_, radiusRatioBound, beta);
}

Mesh3d PointCloud3d::toConvexHull() const {
    return Mesh3d::convexHull(points_);
}

Mesh3d PointCloud3d::toAlphaShapeMesh(double alpha, bool solidOnly) const {
    return Mesh3d::fromAlphaShape(points_, alpha, solidOnly);
}

Mesh3d PointCloud3d::toPoissonMesh(double smAngleDeg, double smRadiusFactor,
                                   double smDistanceFactor, std::uint32_t normalNeighbors) const {
    if (hasNormals()) {
        return Mesh3d::fromPoisson(points_, normals_, smAngleDeg, smRadiusFactor, smDistanceFactor, static_cast<int>(normalNeighbors));
    }
    return Mesh3d::fromPoisson(points_, std::span<const Point3d>{}, smAngleDeg, smRadiusFactor, smDistanceFactor, static_cast<int>(normalNeighbors));
}

Mesh3d PointCloud3d::toScaleSpaceMesh(std::uint32_t smoothIterations, std::uint32_t neighbors,
                                      bool useAdvancingFront) const {
    return Mesh3d::fromScaleSpace(points_, static_cast<int>(smoothIterations), static_cast<int>(neighbors), useAdvancingFront);
}

Mesh3d PointCloud3d::toDelaunay2dMesh() const {
    return Mesh3d::fromDelaunay2d(points_);
}

} // namespace stucanvas::modeling
