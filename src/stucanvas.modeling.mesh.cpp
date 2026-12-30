module;

#include "modeling_sculpt.h"
#include "modeling_sculpt_modern.h"
#include "modeling_kernels.h"
#include "modeling_cgal.h"
#include "modeling_cgal_recon.h"
#include "modeling_cgal_uv_ops.h"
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
#include <set>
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
#include "modeling_mirror.h"

namespace stucanvas::modeling {
using namespace modeling_detail;

// ============================================================================
// Mesh3d Factories
// ============================================================================

Point3d Bounds3d::center() const noexcept {
    return {.x = std::midpoint(minimum.x, maximum.x), .y = std::midpoint(minimum.y, maximum.y),
            .z = std::midpoint(minimum.z, maximum.z)};
}

Point3d Bounds3d::size() const noexcept {
    return {.x = maximum.x - minimum.x, .y = maximum.y - minimum.y, .z = maximum.z - minimum.z};
}

Bounds3d Mesh3d::bounds() const {
    Bounds3d b{};
    if (empty()) return b;
    for (std::size_t i = 0; i + 2 < readData().positions.size(); i += 3) {
        const auto p = pendingTransformRowMajor_.transformPoint(
            {.x = readData().positions[i], .y = readData().positions[i + 1], .z = readData().positions[i + 2]});
        if (i == 0) b.minimum = b.maximum = p;
        b.minimum.x = std::min(b.minimum.x, p.x);
        b.minimum.y = std::min(b.minimum.y, p.y);
        b.minimum.z = std::min(b.minimum.z, p.z);
        b.maximum.x = std::max(b.maximum.x, p.x);
        b.maximum.y = std::max(b.maximum.y, p.y);
        b.maximum.z = std::max(b.maximum.z, p.z);
    }
    return b;
}

Bounds3d Brep3d::bounds() const {
    if (empty()) return {};
    double lo[3]{}, hi[3]{};
    checkStatus(sc_occt_bounds(shape_->id, lo, hi), "Brep3d::bounds");
    return {.minimum = {.x = lo[0], .y = lo[1], .z = lo[2]},
            .maximum = {.x = hi[0], .y = hi[1], .z = hi[2]}};
}

namespace {
Point3d placementDelta(Point3d center, Point3d target) {
    const Point3d delta{.x = target.x - center.x, .y = target.y - center.y, .z = target.z - center.z};
    if (!std::isfinite(delta.x) || !std::isfinite(delta.y) || !std::isfinite(delta.z))
        throw std::invalid_argument("placeAt: expected a finite translation");
    return delta;
}
}

Mesh3d Mesh3d::placeAt(this Mesh3d self, Point3d target) {
    const auto delta = placementDelta(self.center(), target);
    return std::move(self).translate(delta);
}

Brep3d Brep3d::placeAt(this Brep3d self, Point3d target) {
    const auto delta = placementDelta(self.center(), target);
    return std::move(self).translate(delta);
}

MeshInspection3d Mesh3d::inspect() const {
    if (empty()) return {};
    MeshInspection3d report{.bounds = bounds(), .vertices = vertexCount(), .triangles = triangleCount(),
                            .validation = validate()};
    const auto& v = report.validation;
    if (v.valid && v.closed && !v.selfIntersecting) report.metrics = measure();
    return report;
}

BrepInspection3d Brep3d::inspect() const {
    return {.bounds = bounds(), .topology = stats(), .metrics = measure()};
}

Brep3d Brep3d::roundedBox(Point3d size, double radius, bool centered) {
    if (!std::isfinite(size.x) || !std::isfinite(size.y) || !std::isfinite(size.z) ||
        !(radius > 0.0 && radius < 0.5 * std::min({size.x, size.y, size.z})))
        throw std::invalid_argument("roundedBox: finite dimensions and 0 < radius < half the shortest side required");
    return box(size, centered).fillet(radius);
}

Mesh3d Mesh3d::roundedBox(Point3d size, double radius, bool centered, double angularToleranceRadians) {
    if (!(angularToleranceRadians > 0 && angularToleranceRadians <= std::numbers::pi))
        throw std::invalid_argument("roundedBox: angular tolerance must be in (0, pi]");
    return Brep3d::roundedBox(size, radius, centered).tessellate(radius * 0.05, angularToleranceRadians);
}

Mesh3d Mesh3d::box(Point3d size, bool centered) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_primitive_cube(size.x, size.y, size.z, centered ? 1 : 0, &g.buf), "Mesh3d::box");
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::boxBounds(Point3d minPt, Point3d maxPt) {
    const Point3d size{
        std::abs(maxPt.x - minPt.x),
        std::abs(maxPt.y - minPt.y),
        std::abs(maxPt.z - minPt.z)
    };
    const Point3d center{
        0.5 * (minPt.x + maxPt.x),
        0.5 * (minPt.y + maxPt.y),
        0.5 * (minPt.z + maxPt.z)
    };
    return box(size, true).translate(center);
}

Mesh3d Mesh3d::sphere(double radius, int segments) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_primitive_sphere(radius, segments, &g.buf), "Mesh3d::sphere");
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::cylinder(double radius, double height, int segments, bool centered) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_primitive_cylinder(height, radius, radius, segments, centered ? 1 : 0, &g.buf), "Mesh3d::cylinder");
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::cone(double radiusA, double radiusB, double height, int segments, bool centered) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_primitive_cylinder(height, radiusA, radiusB, segments, centered ? 1 : 0, &g.buf), "Mesh3d::cone");
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::torus(double majorRadius, double minorRadius, int segments) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_primitive_torus(majorRadius, minorRadius, segments, &g.buf), "Mesh3d::torus");
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::wedge(Point3d size, double ltx) {
    return Brep3d::wedge(size, ltx).tessellate();
}

Mesh3d Mesh3d::screw(double length, double majorRadius, double minorRadius, double pitch, int segments, bool centered) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_primitive_screw(length, majorRadius, minorRadius, pitch, segments, centered ? 1 : 0, &g.buf), "Mesh3d::screw");
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::icosphere(double radius, int subdivisions) {
    if (subdivisions < 0) {
        throw std::invalid_argument("Mesh3d::icosphere: subdivisions must be >= 0");
    }
    Mesh3d out;
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_icosphere_mesh3(radius, static_cast<std::uint32_t>(subdivisions), 0.0, 0.0, 0.0, &g.buf), "Mesh3d::icosphere");
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::grid(double sizeX, double sizeY, int segX, int segY) {
    if (segX < 1 || segY < 1) {
        throw std::invalid_argument("Mesh3d::grid: segX and segY must be >= 1");
    }
    Mesh3d out;
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_grid_mesh3(sizeX, sizeY, static_cast<std::uint32_t>(segX), static_cast<std::uint32_t>(segY), &g.buf), "Mesh3d::grid");
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::capsule(double radius, double height, int segments) {
    if (segments < 3) {
        throw std::invalid_argument("Mesh3d::capsule: segments must be >= 3");
    }
    Mesh3d out;
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_capsule_mesh3(radius, height, static_cast<std::uint32_t>(segments), 2U, &g.buf), "Mesh3d::capsule");
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::platonic(PlatonicKind kind, double radius) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_platonic_mesh3(static_cast<std::uint8_t>(kind), radius, 0.0, 0.0, 0.0, &g.buf), "Mesh3d::platonic");
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::patch(const Patch3d& p, int uSeg, int vSeg) {
    const int nu = std::max(1, uSeg);
    const int nv = std::max(1, vSeg);
    Mesh3d out;
    out.mutableData().positions.reserve(static_cast<std::size_t>((nu + 1) * (nv + 1)) * 3U);
    out.mutableData().indices.reserve(static_cast<std::size_t>(nu * nv) * 6U);
    for (int iv = 0; iv <= nv; ++iv) {
        const double v = static_cast<double>(iv) / static_cast<double>(nv);
        for (int iu = 0; iu <= nu; ++iu) {
            const double u = static_cast<double>(iu) / static_cast<double>(nu);
            const double w0 = (1.0 - u) * (1.0 - v);
            const double w1 = u * (1.0 - v);
            const double w2 = u * v;
            const double w3 = (1.0 - u) * v;
            out.mutableData().positions.push_back(w0 * p.p0.x + w1 * p.p1.x + w2 * p.p2.x + w3 * p.p3.x);
            out.mutableData().positions.push_back(w0 * p.p0.y + w1 * p.p1.y + w2 * p.p2.y + w3 * p.p3.y);
            out.mutableData().positions.push_back(w0 * p.p0.z + w1 * p.p1.z + w2 * p.p2.z + w3 * p.p3.z);
        }
    }
    const std::uint32_t stride = static_cast<std::uint32_t>(nu + 1);
    for (int iv = 0; iv < nv; ++iv) {
        for (int iu = 0; iu < nu; ++iu) {
            const std::uint32_t a = static_cast<std::uint32_t>(iv) * stride + static_cast<std::uint32_t>(iu);
            const std::uint32_t b = a + 1;
            const std::uint32_t c = a + stride;
            const std::uint32_t d = c + 1;
            out.mutableData().indices.push_back(a); out.mutableData().indices.push_back(b); out.mutableData().indices.push_back(d);
            out.mutableData().indices.push_back(a); out.mutableData().indices.push_back(d); out.mutableData().indices.push_back(c);
        }
    }
    return out;
}

Mesh3d Mesh3d::fromRaw(std::vector<double> positionsXyz, std::vector<std::uint32_t> triangleIndices) {
    if ((positionsXyz.size() % 3U) != 0U) {
        throw std::invalid_argument("Mesh3d::fromRaw: positionsXyz length must be a multiple of 3");
    }
    if ((triangleIndices.size() % 3U) != 0U) {
        throw std::invalid_argument("Mesh3d::fromRaw: triangleIndices length must be a multiple of 3");
    }
    for (const double c : positionsXyz) {
        if (!std::isfinite(c)) {
            throw std::invalid_argument("Mesh3d::fromRaw: vertex coordinates must be finite");
        }
    }
    const std::size_t vCount = positionsXyz.size() / 3U;
    for (const std::uint32_t idx : triangleIndices) {
        if (idx >= vCount) {
            throw std::invalid_argument("Mesh3d::fromRaw: triangle index out of vertex bounds");
        }
    }
    Mesh3d out;
    out.mutableData().positions = std::move(positionsXyz);
    out.mutableData().indices = std::move(triangleIndices);
    return out;
}

Mesh3d Mesh3d::fromRaw(std::span<const Point3d> positions, std::span<const std::uint32_t> triangleIndices) {
    if ((triangleIndices.size() % 3U) != 0U) {
        throw std::invalid_argument("Mesh3d::fromRaw: triangleIndices length must be a multiple of 3");
    }
    for (const auto& p : positions) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
            throw std::invalid_argument("Mesh3d::fromRaw: vertex coordinates must be finite");
        }
    }
    for (const std::uint32_t idx : triangleIndices) {
        if (idx >= positions.size()) {
            throw std::invalid_argument("Mesh3d::fromRaw: triangle index out of vertex bounds");
        }
    }
    Mesh3d out;
    out.mutableData().positions.reserve(positions.size() * 3U);
    for (const auto& p : positions) {
        out.mutableData().positions.push_back(p.x);
        out.mutableData().positions.push_back(p.y);
        out.mutableData().positions.push_back(p.z);
    }
    out.mutableData().indices.assign(triangleIndices.begin(), triangleIndices.end());
    return out;
}

Mesh3d Mesh3d::fromRaw(RawMesh3dDesc desc) {
    Mesh3d out;
    auto& d = out.mutableData();
    if (!desc.positions.empty()) {
        d.positions.reserve(desc.positions.size() * 3U);
        for (const auto& p : desc.positions) {
            d.positions.push_back(p.x);
            d.positions.push_back(p.y);
            d.positions.push_back(p.z);
        }
    } else {
        if ((desc.positionsXyz.size() % 3U) != 0U) {
            throw std::invalid_argument("Mesh3d::fromRaw: positionsXyz length must be a multiple of 3");
        }
        d.positions = std::move(desc.positionsXyz);
    }

    const std::size_t vCount = d.positions.size() / 3U;
    if (!desc.indices.empty()) {
        if ((desc.indices.size() % 3U) != 0U) {
            throw std::invalid_argument("Mesh3d::fromRaw: triangle indices length must be a multiple of 3");
        }
        for (const std::uint32_t idx : desc.indices) {
            if (idx >= vCount) {
                throw std::invalid_argument("Mesh3d::fromRaw: triangle index out of vertex bounds");
            }
        }
        d.indices = std::move(desc.indices);
    } else if (!desc.polygons.empty()) {
        for (const auto& poly : desc.polygons) {
            if (poly.size() < 3U) {
                throw std::invalid_argument("Mesh3d::fromRaw: each polygon face must have at least 3 vertices");
            }
            for (const std::uint32_t idx : poly) {
                if (idx >= vCount) {
                    throw std::invalid_argument("Mesh3d::fromRaw: polygon vertex index out of bounds");
                }
            }
            if (poly.size()==3) {
                d.indices.insert(d.indices.end(),poly.begin(),poly.end());
                continue;
            }
            const auto first=d.indices.size();
            d.indices.resize(first+3*(poly.size()-2));
            if (sc_art_triangulate_face3(d.positions.data(),poly.data(),poly.size(),d.indices.data()+first))
                throw std::invalid_argument("Mesh3d::fromRaw: polygon triangulation failed");
        }
    }

    if (!desc.uvs.empty()) {
        if (desc.uvs.size() != vCount * 2U) {
            throw std::invalid_argument("Mesh3d::fromRaw: uvs length must equal 2 * vertexCount");
        }
        d.uvs = std::move(desc.uvs);
    }
    if (!desc.vertexColors.empty()) {
        if (desc.vertexColors.size() != vCount * 4U) {
            throw std::invalid_argument("Mesh3d::fromRaw: vertexColors length must equal 4 * vertexCount");
        }
        d.vertexColors = std::move(desc.vertexColors);
    }
    if (!desc.attributes.empty()) {
        d.attributes = std::move(desc.attributes);
    }
    return out;
}

Mesh3d Mesh3d::fromImplicit(const ScalarImplicit3DFunc& fn, Point3d boundsMin, Point3d boundsMax, int resolution) {
    if (!fn) {
        throw std::invalid_argument("Mesh3d::fromImplicit: function must not be null");
    }
    if (!std::isfinite(boundsMin.x) || !std::isfinite(boundsMin.y) || !std::isfinite(boundsMin.z) ||
        !std::isfinite(boundsMax.x) || !std::isfinite(boundsMax.y) || !std::isfinite(boundsMax.z) ||
        !(boundsMax.x > boundsMin.x && boundsMax.y > boundsMin.y && boundsMax.z > boundsMin.z)) {
        throw std::invalid_argument("Mesh3d::fromImplicit: bounds must be finite with boundsMax > boundsMin");
    }
    if (resolution <= 0) {
        throw std::invalid_argument("Mesh3d::fromImplicit: resolution must be positive");
    }
    struct Ctx { const ScalarImplicit3DFunc* fn; };
    Ctx ctx{&fn};
    auto eval = [](double x, double y, double z, void* u) -> double {
        return (*static_cast<Ctx*>(u)->fn)(x, y, z);
    };
    const double span = std::max({boundsMax.x - boundsMin.x, boundsMax.y - boundsMin.y, boundsMax.z - boundsMin.z});
    const double edgeLen = std::max(1e-12, span / static_cast<double>(std::max(4, resolution)));
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_implicit_surface_mesh3(
        eval, &ctx,
        boundsMin.x, boundsMax.x, boundsMin.y, boundsMax.y, boundsMin.z, boundsMax.z,
        edgeLen, 0.0, 1e-4, &g.buf), "Mesh3d::fromImplicit(scalar)");
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::fromImplicit(const ImplicitPlot3DFunc& fn, Point3d boundsMin, Point3d boundsMax, int resolution) {
    ScalarImplicit3DFunc scalarFn = [fn](double x, double y, double z) -> double {
        const auto iv = fn(
            PlotInterval{interval::Interval<double>{x, x}},
            PlotInterval{interval::Interval<double>{y, y}},
            PlotInterval{interval::Interval<double>{z, z}});
        if (iv.intervals.empty()) return 1.0;
        const auto& b = iv.intervals.front();
        return 0.5 * (b.lower + b.upper);
    };
    return fromImplicit(scalarFn, boundsMin, boundsMax, resolution);
}

Mesh3d Mesh3d::fromParametric(const ScalarParametric3DFunc& fn, double uMin, double uMax, double vMin, double vMax, int uSeg, int vSeg) {
    if (!fn) {
        throw std::invalid_argument("Mesh3d::fromParametric: function must not be null");
    }
    if (!std::isfinite(uMin) || !std::isfinite(uMax) || !std::isfinite(vMin) || !std::isfinite(vMax) ||
        !(uMax > uMin && vMax > vMin)) {
        throw std::invalid_argument("Mesh3d::fromParametric: parameter ranges must be finite with max > min");
    }
    if (uSeg < 2 || vSeg < 2) {
        throw std::invalid_argument("Mesh3d::fromParametric: uSeg and vSeg must be >= 2");
    }
    struct Ctx { const ScalarParametric3DFunc* fn; };
    Ctx ctx{&fn};
    auto evalX = [](double u, double v, void* user) -> double { return (*static_cast<Ctx*>(user)->fn)(u, v)[0]; };
    auto evalY = [](double u, double v, void* user) -> double { return (*static_cast<Ctx*>(user)->fn)(u, v)[1]; };
    auto evalZ = [](double u, double v, void* user) -> double { return (*static_cast<Ctx*>(user)->fn)(u, v)[2]; };
    ScOcctMeshGuard g{};
    checkStatus(sc_occt_parametric_surface_mesh3(
        evalX, evalY, evalZ, &ctx,
        uMin, uMax, vMin, vMax,
        static_cast<std::uint32_t>(std::max(2, uSeg)),
        static_cast<std::uint32_t>(std::max(2, vSeg)),
        0.01, &g.buf), "Mesh3d::fromParametric");
    Mesh3d out;
    assignFromOcctBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::fromParametric(const ParametricPlot3DFunc& fn, double uMin, double uMax, double vMin, double vMax, int uSeg, int vSeg) {
    ScalarParametric3DFunc scalarFn = [fn](double u, double v) -> std::array<double, 3> {
        const auto res = fn(
            PlotInterval{interval::Interval<double>{u, u}},
            PlotInterval{interval::Interval<double>{v, v}});
        auto mid = [](const PlotInterval& iv) -> double {
            if (iv.intervals.empty()) return 0.0;
            const auto& b = iv.intervals.front();
            return 0.5 * (b.lower + b.upper);
        };
        return {mid(res[0]), mid(res[1]), mid(res[2])};
    };
    return fromParametric(scalarFn, uMin, uMax, vMin, vMax, uSeg, vSeg);
}

Mesh3d Mesh3d::extrudeCircle(double radius, double height, int segments) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_extrude_circle(radius, height, segments, &g.buf), "Mesh3d::extrudeCircle");
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::extrudeRectangle(double sizeX, double sizeY, double height, bool centered) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_extrude_square(sizeX, sizeY, height, centered ? 1 : 0, &g.buf), "Mesh3d::extrudeRectangle");
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::extrudePolygon(std::span<const Point2d> polygon, double height, bool centered) {
    std::vector<double> xy;
    xy.reserve(polygon.size() * 2U);
    for (const auto& p : polygon) {
        xy.push_back(p.x);
        xy.push_back(p.y);
    }
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_extrude_polygon2(xy.data(), polygon.size(), height, centered ? 1 : 0, &g.buf), "Mesh3d::extrudePolygon");
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

namespace {
std::vector<double> revolutionProfile(std::span<const Point2d> points, double angleDeg) {
    if (!(angleDeg > 0 && angleDeg <= 360))
        throw std::invalid_argument("revolvePolygon: angle must be in (0, 360] degrees");
    if (points.size() > 1 && points.front().x == points.back().x && points.front().y == points.back().y)
        points = points.first(points.size() - 1);
    if (points.size() < 3) throw std::invalid_argument("revolvePolygon: need at least three points");
    std::vector<double> xy;
    xy.reserve(points.size() * 2);
    auto previous = points.back();
    double twiceArea = 0;
    for (const auto p : points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || p.x < 0 ||
            (previous.x == p.x && previous.y == p.y))
            throw std::invalid_argument("revolvePolygon: expected finite points, nonnegative radii and nonzero edges");
        twiceArea += (previous.x - points.front().x) * (p.y - points.front().y) -
                     (previous.y - points.front().y) * (p.x - points.front().x);
        previous = p;
    }
    if (!std::isfinite(twiceArea) || twiceArea == 0)
        throw std::invalid_argument("revolvePolygon: degenerate profile");
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto p = points[twiceArea > 0 ? i : points.size() - 1 - i];
        xy.push_back(p.x);
        xy.push_back(p.y);
    }
    return xy;
}
}

Mesh3d Mesh3d::revolvePolygon(std::span<const Point2d> profile, double angleDeg, int segments) {
    if (segments < 3) throw std::invalid_argument("revolvePolygon: need at least three segments");
    const auto xy = revolutionProfile(profile, angleDeg);
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_revolve_polygon(xy.data(), xy.size() / 2, segments, angleDeg, &g.buf),
                "Mesh3d::revolvePolygon");
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Brep3d Brep3d::revolvePolygon(std::span<const Point2d> profile, double angleDeg) {
    const auto xy = revolutionProfile(profile, angleDeg);
    std::uint32_t id = 0;
    checkStatus(sc_occt_revolve_polygon(xy.data(), xy.size() / 2, angleDeg * kDegToRad, &id),
                "Brep3d::revolvePolygon");
    return Brep3d(wrapOcctShape(id));
}

Mesh3d Mesh3d::revolveCircle(Point2d center, double radius, double angleDeg, int segments) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_revolve_circle(center.x, center.y, radius, segments, angleDeg, &g.buf), "Mesh3d::revolveCircle");
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::revolveRectangle(Rectangle2d rect, double angleDeg, int segments) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_revolve_rectangle(rect.minimum.x, rect.minimum.y, rect.maximum.x, rect.maximum.y, segments, angleDeg, &g.buf), "Mesh3d::revolveRectangle");
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::loftCircles(Point3d c0, double r0, Point3d c1, double r1, int segments) {
    return Brep3d::loftCircles(c0, r0, c1, r1).tessellate(0.01, std::max(0.05, 6.28318530718 / std::max(8, segments)));
}

Mesh3d Mesh3d::loftRectangles(Rectangle2d r0, double z0, Rectangle2d r1, double z1) {
    return Brep3d::loftRectangles(r0, z0, r1, z1).tessellate();
}

Mesh3d Mesh3d::sweepCircle(Point3d p0, Point3d p1, double radius, int segments) {
    if (!std::isfinite(p0.x) || !std::isfinite(p0.y) || !std::isfinite(p0.z) ||
        !std::isfinite(p1.x) || !std::isfinite(p1.y) || !std::isfinite(p1.z)) {
        throw std::invalid_argument("Mesh3d::sweepCircle: endpoints must be finite");
    }
    if (!std::isfinite(radius) || !(radius > 0.0)) {
        throw std::invalid_argument("Mesh3d::sweepCircle: radius must be positive and finite");
    }
    if (segments < 3) {
        throw std::invalid_argument("Mesh3d::sweepCircle: segments must be >= 3");
    }
    const Point3d d{p1.x - p0.x, p1.y - p0.y, p1.z - p0.z};
    const double len = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
    if (len <= 1e-12) {
        return sphere(radius, segments).translate(p0);
    }
    const Point3d dir{d.x / len, d.y / len, d.z / len};
    Point3d up = std::abs(dir.z) < 0.9 ? Point3d{0.0, 0.0, 1.0} : Point3d{1.0, 0.0, 0.0};
    Point3d xAxis{
        up.y * dir.z - up.z * dir.y,
        up.z * dir.x - up.x * dir.z,
        up.x * dir.y - up.y * dir.x
    };
    const double xLen = std::sqrt(xAxis.x * xAxis.x + xAxis.y * xAxis.y + xAxis.z * xAxis.z);
    xAxis.x /= xLen; xAxis.y /= xLen; xAxis.z /= xLen;
    const Point3d yAxis{
        dir.y * xAxis.z - dir.z * xAxis.y,
        dir.z * xAxis.x - dir.x * xAxis.z,
        dir.x * xAxis.y - dir.y * xAxis.x
    };
    Mat4d frameRowMajor{
        xAxis.x, yAxis.x, dir.x, p0.x,
        xAxis.y, yAxis.y, dir.y, p0.y,
        xAxis.z, yAxis.z, dir.z, p0.z,
        0.0, 0.0, 0.0, 1.0
    };
    return cylinder(radius, len, segments, false).transform(frameRowMajor);
}

Mesh3d Mesh3d::pipe(std::span<const Point3d> spine, double radius, int segments) {
    if (spine.size() < 2U) {
        throw std::invalid_argument("Mesh3d::pipe: spine must contain at least 2 points");
    }
    if (!std::isfinite(radius) || !(radius > 0.0)) {
        throw std::invalid_argument("Mesh3d::pipe: radius must be positive and finite");
    }
    for (const auto& p : spine) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
            throw std::invalid_argument("Mesh3d::pipe: spine coordinates must be finite");
        }
    }
    const int segs = std::max(6, segments);

    auto sub3 = [](Point3d a, Point3d b) -> Point3d { return {a.x - b.x, a.y - b.y, a.z - b.z}; };
    auto add3 = [](Point3d a, Point3d b) -> Point3d { return {a.x + b.x, a.y + b.y, a.z + b.z}; };
    auto mul3 = [](Point3d a, double s) -> Point3d { return {a.x * s, a.y * s, a.z * s}; };
    auto dot3 = [](Point3d a, Point3d b) -> double { return a.x * b.x + a.y * b.y + a.z * b.z; };
    auto cross3 = [](Point3d a, Point3d b) -> Point3d {
        return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
    };
    auto len3 = [&](Point3d a) -> double { return std::sqrt(dot3(a, a)); };
    auto norm3 = [&](Point3d a) -> Point3d {
        const double l = len3(a);
        return (l > 1e-12) ? Point3d{a.x / l, a.y / l, a.z / l} : Point3d{0.0, 1.0, 0.0};
    };

    // 1. Clean consecutive duplicate points and detect closed loop
    std::vector<Point3d> ctrl;
    ctrl.reserve(spine.size());
    for (const auto& p : spine) {
        if (ctrl.empty() || len3(sub3(p, ctrl.back())) > 1e-9) {
            ctrl.push_back(p);
        }
    }
    if (ctrl.size() < 2U) return {};
    bool closed = false;
    if (ctrl.size() >= 3U && len3(sub3(ctrl.front(), ctrl.back())) < 1e-6) {
        closed = true;
        ctrl.pop_back();
    }
    if (closed && ctrl.size()<3)
        throw std::invalid_argument("Mesh3d::pipe: path retraces itself");

    // 2. Overshoot-free quadratic corner filleting so bends are smooth without Runge overshoot
    std::vector<Point3d> path;
    constexpr int kCornerSubdivs = 6;
    if (ctrl.size() == 2U && !closed) {
        path = ctrl;
    } else {
        const std::size_t n = ctrl.size();
        path.reserve(n * (kCornerSubdivs + 2U));
        if (!closed) path.push_back(ctrl.front());
        const std::size_t startIdx = closed ? 0U : 1U;
        const std::size_t endIdx = closed ? n : (n - 1U);
        for (std::size_t i = startIdx; i < endIdx; ++i) {
            const Point3d pPrev = ctrl[(i + n - 1U) % n];
            const Point3d pCurr = ctrl[i];
            const Point3d pNext = ctrl[(i + 1U) % n];
            const Point3d vIn = sub3(pCurr, pPrev);
            const Point3d vOut = sub3(pNext, pCurr);
            const double lIn = len3(vIn);
            const double lOut = len3(vOut);
            if (lIn < 1e-9 || lOut < 1e-9) continue;
            const Point3d dIn = mul3(vIn, 1.0 / lIn);
            const Point3d dOut = mul3(vOut, 1.0 / lOut);
            const double cosine=std::clamp(dot3(dIn,dOut),-1.0,1.0);
            if (cosine<=-1.0+1e-12)
                throw std::invalid_argument("Mesh3d::pipe: path reverses direction");
            if (cosine > 0.9995) {
                path.push_back(pCurr);
                continue;
            }
            // At the midpoint of a symmetric quadratic bend, curvature radius
            // is setback*cos²(turn/2)/sin(turn/2). Leave room for the inner wall.
            const double minSetback=radius*std::sqrt(2*(1-cosine))/(1+cosine);
            const double preferred=std::min({lIn*0.35,lOut*0.35,radius*2.5});
            const double fillet=std::min({lIn*0.49,lOut*0.49,std::max(preferred,1.15*minSetback)});
            const Point3d q0 = sub3(pCurr, mul3(dIn, fillet));
            const Point3d q2 = add3(pCurr, mul3(dOut, fillet));
            for (int k = 0; k <= kCornerSubdivs; ++k) {
                const double t = static_cast<double>(k) / static_cast<double>(kCornerSubdivs);
                const double u = 1.0 - t;
                const Point3d pt = add3(add3(mul3(q0, u * u), mul3(pCurr, 2.0 * u * t)), mul3(q2, t * t));
                if (path.empty() || len3(sub3(pt, path.back())) > 1e-9) {
                    path.push_back(pt);
                }
            }
        }
        if (!closed) {
            if (path.empty() || len3(sub3(ctrl.back(), path.back())) > 1e-9) {
                path.push_back(ctrl.back());
            }
        }
    }
    const std::size_t m = path.size();
    if (m < 2U) return {};

    // 3. Rotation-Minimizing Frames (Parallel Transport) along path
    // A tiny last segment can rotate an entire end ring far enough to fold
    // through its neighbor. Estimate tangents over a physical arc interval,
    // keeping the sampled centerline (including both endpoints) unchanged.
    std::vector<double> arc(m);
    for (std::size_t i=1;i<m;++i) arc[i]=arc[i-1]+len3(sub3(path[i],path[i-1]));
    const double length=arc.back()+(closed ? len3(sub3(path.front(),path.back())) : 0);
    const auto sample=[&](double s) {
        if (closed) {
            if (s<0) s+=length;
            if (s>=length) s-=length;
        } else {
            if (s<=0) return path.front();
            if (s>=length) return path.back();
        }
        const auto next=static_cast<std::size_t>(std::upper_bound(arc.begin(),arc.end(),s)-arc.begin());
        const auto prev=next-1;
        const double span=(next==m ? length : arc[next])-arc[prev];
        return add3(path[prev],mul3(sub3(path[next%m],path[prev]),(s-arc[prev])/span));
    };
    const double window=0.25*std::min(length,radius);
    std::vector<Point3d> tangents(m);
    for (std::size_t i=0;i<m;++i)
        tangents[i]=norm3(sub3(sample(arc[i]+window),sample(arc[i]-window)));

    std::vector<Point3d> normals(m);
    std::vector<Point3d> binormals(m);
    const Point3d ref = (std::abs(tangents[0].y) < 0.9) ? Point3d{0.0, 1.0, 0.0} : Point3d{1.0, 0.0, 0.0};
    normals[0] = norm3(cross3(ref, tangents[0]));
    binormals[0] = norm3(cross3(tangents[0], normals[0]));

    const auto transport=[&](Point3d n,Point3d from,Point3d to) {
        const auto axis=cross3(from,to);
        const double sinA=len3(axis);
        if (sinA>1e-10) {
            const auto k=mul3(axis,1.0/sinA);
            const double cosA=std::clamp(dot3(from,to),-1.0,1.0);
            n=add3(add3(mul3(n,cosA),mul3(cross3(k,n),sinA)),mul3(k,dot3(k,n)*(1-cosA)));
        }
        return norm3(sub3(n,mul3(to,dot3(n,to))));
    };
    for (std::size_t i=1;i<m;++i) {
        normals[i]=transport(normals[i-1],tangents[i-1],tangents[i]);
        binormals[i]=norm3(cross3(tangents[i],normals[i]));
    }
    // Complete the last transport before computing holonomy. Distribute the
    // residual angle by length, not by the number of samples near each bend.
    double twistPerLength=0;
    if (closed) {
        const auto end=transport(normals.back(),tangents.back(),tangents.front());
        const double angle=std::atan2(dot3(cross3(end,normals.front()),tangents.front()),
                                      dot3(end,normals.front()));
        twistPerLength=angle/length;
    }

    // 4. Emit ring vertices & watertight triangle indices
    const std::size_t ringVerts = static_cast<std::size_t>(segs);
    std::vector<Point3d> positions;
    positions.reserve(m * ringVerts + (closed ? 0U : 2U));
    for (std::size_t i = 0; i < m; ++i) {
        const double twist=twistPerLength*arc[i];
        for (int s = 0; s < segs; ++s) {
            const double theta = 2.0 * kPi * static_cast<double>(s) / static_cast<double>(segs) + twist;
            const double ct = std::cos(theta);
            const double st = std::sin(theta);
            const Point3d radial = add3(mul3(normals[i], ct * radius), mul3(binormals[i], st * radius));
            positions.push_back(add3(path[i], radial));
        }
    }

    std::vector<std::uint32_t> indices;
    const std::size_t segCount = closed ? m : (m - 1U);
    indices.reserve(segCount * ringVerts * 6U + (closed ? 0U : ringVerts * 6U));
    for (std::size_t i = 0; i < segCount; ++i) {
        const std::uint32_t r0 = static_cast<std::uint32_t>(i * ringVerts);
        const std::uint32_t r1 = static_cast<std::uint32_t>(((i + 1U) % m) * ringVerts);
        for (std::size_t s = 0; s < ringVerts; ++s) {
            const std::uint32_t sNext = static_cast<std::uint32_t>((s + 1U) % ringVerts);
            const std::uint32_t a = r0 + static_cast<std::uint32_t>(s);
            const std::uint32_t b = r0 + sNext;
            const std::uint32_t c = r1 + sNext;
            const std::uint32_t d = r1 + static_cast<std::uint32_t>(s);
            indices.push_back(a); indices.push_back(b); indices.push_back(c);
            indices.push_back(a); indices.push_back(c); indices.push_back(d);
        }
    }

    if (!closed) {
        const std::uint32_t startCenter = static_cast<std::uint32_t>(positions.size());
        positions.push_back(path.front());
        const std::uint32_t endCenter = static_cast<std::uint32_t>(positions.size());
        positions.push_back(path.back());
        const std::uint32_t lastRing = static_cast<std::uint32_t>((m - 1U) * ringVerts);
        for (std::size_t s = 0; s < ringVerts; ++s) {
            const std::uint32_t sNext = static_cast<std::uint32_t>((s + 1U) % ringVerts);
            indices.push_back(startCenter);
            indices.push_back(sNext);
            indices.push_back(static_cast<std::uint32_t>(s));

            indices.push_back(endCenter);
            indices.push_back(lastRing + static_cast<std::uint32_t>(s));
            indices.push_back(lastRing + sNext);
        }
    }

    auto pipe=Mesh3d::fromRaw(positions,indices);
    if (m>2 && !pipe.isManifold())
        throw std::invalid_argument("Mesh3d::pipe: swept surface intersects itself");
    return pipe;
}

Mesh3d Mesh3d::triangulate2d(std::span<const std::vector<Point2d>> rings) {
    std::vector<double> xy;
    std::vector<std::uint32_t> counts;
    counts.reserve(rings.size());
    for (const auto& ring : rings) {
        counts.push_back(static_cast<std::uint32_t>(ring.size()));
        for (const auto& p : ring) {
            xy.push_back(p.x);
            xy.push_back(p.y);
        }
    }
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_triangulate_polygons2(xy.data(), counts.data(), static_cast<std::uint32_t>(counts.size()), &g.buf), "Mesh3d::triangulate2d");
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::triangulate3d(std::span<const Point3d> polygon) {
    if (polygon.size() < 3U) {
        throw std::invalid_argument("Mesh3d::triangulate3d: polygon must have at least 3 vertices");
    }
    for (const auto& p : polygon) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
            throw std::invalid_argument("Mesh3d::triangulate3d: polygon coordinates must be finite");
        }
    }
    // Newell's method for robust polygon plane normal across all vertices
    Point3d n{0.0, 0.0, 0.0};
    for (std::size_t i = 0; i < polygon.size(); ++i) {
        const Point3d& a = polygon[i];
        const Point3d& b = polygon[(i + 1U) % polygon.size()];
        n.x += (a.y - b.y) * (a.z + b.z);
        n.y += (a.z - b.z) * (a.x + b.x);
        n.z += (a.x - b.x) * (a.y + b.y);
    }
    const double nLen = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
    if (nLen <= 1e-12) {
        throw std::invalid_argument("Mesh3d::triangulate3d: degenerate or collinear polygon");
    }
    n.x /= nLen; n.y /= nLen; n.z /= nLen;

    const Point3d o = polygon[0];
    Point3d u{0.0, 0.0, 0.0};
    for (std::size_t i = 1; i < polygon.size(); ++i) {
        const Point3d d{polygon[i].x - o.x, polygon[i].y - o.y, polygon[i].z - o.z};
        const double proj = d.x * n.x + d.y * n.y + d.z * n.z;
        const Point3d tang{d.x - proj * n.x, d.y - proj * n.y, d.z - proj * n.z};
        const double tLen = std::sqrt(tang.x * tang.x + tang.y * tang.y + tang.z * tang.z);
        if (tLen > 1e-12) {
            u = {tang.x / tLen, tang.y / tLen, tang.z / tLen};
            break;
        }
    }
    const Point3d v{n.y * u.z - n.z * u.y, n.z * u.x - n.x * u.z, n.x * u.y - n.y * u.x};
    std::vector<std::vector<Point2d>> rings(1);
    rings[0].reserve(polygon.size());
    for (const auto& p : polygon) {
        const Point3d d{p.x - o.x, p.y - o.y, p.z - o.z};
        rings[0].push_back({d.x * u.x + d.y * u.y + d.z * u.z, d.x * v.x + d.y * v.y + d.z * v.z});
    }
    Mesh3d out = triangulate2d(rings);
    for (std::size_t i = 0; i + 2 < out.mutableData().positions.size(); i += 3) {
        const double px = out.mutableData().positions[i];
        const double py = out.mutableData().positions[i + 1];
        out.mutableData().positions[i] = o.x + px * u.x + py * v.x;
        out.mutableData().positions[i + 1] = o.y + px * u.y + py * v.y;
        out.mutableData().positions[i + 2] = o.z + px * u.z + py * v.z;
    }
    return out;
}

Mesh3d Mesh3d::merge(std::span<const Mesh3d> meshes) {
    Mesh3d out;
    auto& dst=out.mutableData();
    const auto channels=[](MeshAttributeKind kind)->std::size_t {
        return kind==MeshAttributeKind::Float ? 1 : kind==MeshAttributeKind::Float3 ? 3 : 4;
    };
    std::size_t totalV=0,totalIndices=0;
    bool anyUvs = false;
    bool anyColors = false;
    for (const auto& m : meshes) {
        if (m.empty()) continue;
        const std::size_t vCount = m.readData().positions.size() / 3U;
        if (vCount>std::numeric_limits<std::uint32_t>::max()-totalV)
            throw std::length_error("Mesh3d::merge: vertex index overflow");
        totalV+=vCount;
        totalIndices+=m.readData().indices.size();
        for (const auto& attr:m.attributes()) {
            if (attr.data.size()!=vCount*channels(attr.kind))
                throw std::invalid_argument("Mesh3d::merge: inconsistent vertex attribute length");
            auto it=std::ranges::find(dst.attributes,attr.name,&MeshNamedAttribute::name);
            if (it==dst.attributes.end())
                dst.attributes.push_back({.name=attr.name,.kind=attr.kind});
            else if (it->kind!=attr.kind)
                throw std::invalid_argument("Mesh3d::merge: conflicting attribute types for "+attr.name);
        }
        if (m.readData().uvs.size() == vCount * 2U) anyUvs = true;
        if (m.readData().vertexColors.size() == vCount * 4U) anyColors = true;
    }
    dst.positions.reserve(totalV*3);
    dst.indices.reserve(totalIndices);
    if (anyUvs) dst.uvs.reserve(totalV*2);
    if (anyColors) dst.vertexColors.reserve(totalV*4);
    for (auto& attr:dst.attributes) attr.data.reserve(totalV*channels(attr.kind));
    for (const auto& m : meshes) {
        if (m.empty()) continue;
        const auto& src=m.readData();
        const auto& pos = src.positions;
        const std::size_t vCount = pos.size() / 3U;
        const std::uint32_t baseVertex = static_cast<std::uint32_t>(dst.positions.size() / 3U);
        if (m.pendingTransform().isIdentity()) {
            dst.positions.insert(dst.positions.end(),pos.begin(),pos.end());
        } else {
            for (std::size_t i=0;i<pos.size();i+=3) {
                const auto p=m.pendingTransform().transformPoint({pos[i],pos[i+1],pos[i+2]});
                dst.positions.insert(dst.positions.end(),{p.x,p.y,p.z});
            }
        }
        for (auto& attr:dst.attributes) {
            const auto it=std::ranges::find(src.attributes,attr.name,&MeshNamedAttribute::name);
            if (it==src.attributes.end())
                attr.data.insert(attr.data.end(),vCount*channels(attr.kind),attr.kind==MeshAttributeKind::ColorRgba ? 1.f : 0.f);
            else
                attr.data.insert(attr.data.end(),it->data.begin(),it->data.end());
        }
        if (anyUvs) {
            if (m.readData().uvs.size() == vCount * 2U) {
                dst.uvs.insert(dst.uvs.end(), m.readData().uvs.begin(), m.readData().uvs.end());
            } else {
                dst.uvs.insert(dst.uvs.end(), vCount * 2U, 0.0f);
            }
        }
        if (anyColors) {
            if (m.readData().vertexColors.size() == vCount * 4U) {
                dst.vertexColors.insert(dst.vertexColors.end(), m.readData().vertexColors.begin(), m.readData().vertexColors.end());
            } else {
                dst.vertexColors.insert(dst.vertexColors.end(), vCount * 4U, 1.0f);
            }
        }
        for (const std::uint32_t idx : m.readData().indices) {
            dst.indices.push_back(baseVertex + idx);
        }
    }
    return out;
}

// ============================================================================
// Mesh3d Chained Operators & Pending Transform
// ============================================================================

template <typename PayloadT>
void assignFromBufferAndSyncAttrs(const ScMeshBuffer& buf, PayloadT& data) {
    if (buf.triangle_count==0 && buf.vertex_count==0) {
        data=PayloadT{};
        return;
    }
    const std::size_t oldV = data.positions.size() / 3U;
    const std::size_t oldT = data.indices.size() / 3U;
    assignFromBuffer(buf, data.positions, data.indices);
    if (buf.vertex_count != oldV || buf.triangle_count != oldT) {
        data.uvs.clear();
        data.vertexColors.clear();
        data.attributes.clear();
    }
}

void Mesh3d::flushTransform() {
    if (pendingTransformRowMajor_.isIdentity()) {
        return;
    }
    auto& data = mutableData();
    auto& pos = data.positions;
    for (std::size_t i = 0; i + 2 < pos.size(); i += 3) {
        const Point3d tp = pendingTransformRowMajor_.transformPoint({pos[i], pos[i + 1], pos[i + 2]});
        pos[i] = tp.x;
        pos[i + 1] = tp.y;
        pos[i + 2] = tp.z;
    }
    const auto& r = pendingTransformRowMajor_.rows;
    const double det3 =
        r[0] * (r[5] * r[10] - r[6] * r[9]) -
        r[1] * (r[4] * r[10] - r[6] * r[8]) +
        r[2] * (r[4] * r[9] - r[5] * r[8]);
    if (det3 < 0.0) {
        auto& idx = data.indices;
        for (std::size_t t = 0; t + 2 < idx.size(); t += 3) {
            std::swap(idx[t + 1], idx[t + 2]);
        }
    }
    pendingTransformRowMajor_ = Mat4d::identity();
}

std::vector<double> Mesh3d::positions() const {
    if (pendingTransformRowMajor_.isIdentity()) {
        return readData().positions;
    }
    std::vector<double> out = readData().positions;
    for (std::size_t i = 0; i + 2 < out.size(); i += 3) {
        const Point3d tp = pendingTransformRowMajor_.transformPoint({out[i], out[i + 1], out[i + 2]});
        out[i] = tp.x;
        out[i + 1] = tp.y;
        out[i + 2] = tp.z;
    }
    return out;
}

void Mesh3d::applyTranslateImpl(Point3d delta) {
    if (!std::isfinite(delta.x) || !std::isfinite(delta.y) || !std::isfinite(delta.z)) {
        throw std::invalid_argument("Mesh3d::translate: delta must be finite");
    }
    pendingTransformRowMajor_ = makeTranslationMat(delta) * pendingTransformRowMajor_;
}

Mat4d makeAxisToWorld(const Line3d& axis) noexcept {
    const double len = std::sqrt(axis.direction.x * axis.direction.x +
                                 axis.direction.y * axis.direction.y +
                                 axis.direction.z * axis.direction.z);
    const Point3d w = len > 1e-15
        ? Point3d{axis.direction.x / len, axis.direction.y / len, axis.direction.z / len}
        : Point3d{0.0, 0.0, 1.0};
    const Point3d ref = (std::abs(w.z) < 0.9) ? Point3d{0.0, 0.0, 1.0} : Point3d{1.0, 0.0, 0.0};
    Point3d u{
        ref.y * w.z - ref.z * w.y,
        ref.z * w.x - ref.x * w.z,
        ref.x * w.y - ref.y * w.x,
    };
    const double uLen = std::sqrt(u.x * u.x + u.y * u.y + u.z * u.z);
    u = {u.x / uLen, u.y / uLen, u.z / uLen};
    const Point3d v{
        w.y * u.z - w.z * u.y,
        w.z * u.x - w.x * u.z,
        w.x * u.y - w.y * u.x,
    };
    Mat4d axisToWorldRowMajor{};
    axisToWorldRowMajor.rows = {
        u.x, v.x, w.x, axis.origin.x,
        u.y, v.y, w.y, axis.origin.y,
        u.z, v.z, w.z, axis.origin.z,
        0.0, 0.0, 0.0, 1.0,
    };
    return axisToWorldRowMajor;
}

Mat4d makeWorldToAxis(const Line3d& axis) noexcept {
    const Mat4d axisToWorldRowMajor = makeAxisToWorld(axis);
    Mat4d worldToAxisRowMajor{};
    const double ox = axisToWorldRowMajor.rows[3], oy = axisToWorldRowMajor.rows[7], oz = axisToWorldRowMajor.rows[11];
    worldToAxisRowMajor.rows = {
        axisToWorldRowMajor.rows[0], axisToWorldRowMajor.rows[4], axisToWorldRowMajor.rows[8],  -(axisToWorldRowMajor.rows[0] * ox + axisToWorldRowMajor.rows[4] * oy + axisToWorldRowMajor.rows[8]  * oz),
        axisToWorldRowMajor.rows[1], axisToWorldRowMajor.rows[5], axisToWorldRowMajor.rows[9],  -(axisToWorldRowMajor.rows[1] * ox + axisToWorldRowMajor.rows[5] * oy + axisToWorldRowMajor.rows[9]  * oz),
        axisToWorldRowMajor.rows[2], axisToWorldRowMajor.rows[6], axisToWorldRowMajor.rows[10], -(axisToWorldRowMajor.rows[2] * ox + axisToWorldRowMajor.rows[6] * oy + axisToWorldRowMajor.rows[10] * oz),
        0.0,                         0.0,                         0.0,                          1.0,
    };
    return worldToAxisRowMajor;
}

Mat4d makeAxisRotationMat(const Line3d& axis, double angleRad) noexcept {
    const double len = std::sqrt(axis.direction.x * axis.direction.x +
                                 axis.direction.y * axis.direction.y +
                                 axis.direction.z * axis.direction.z);
    if (len <= 1e-15) return Mat4d::identity();
    const double kx = axis.direction.x / len;
    const double ky = axis.direction.y / len;
    const double kz = axis.direction.z / len;
    const double c = std::cos(angleRad);
    const double s = std::sin(angleRad);
    const double t = 1.0 - c;
    Mat4d rotRowMajor{};
    rotRowMajor.rows = {
        t * kx * kx + c,      t * kx * ky - kz * s, t * kx * kz + ky * s, 0.0,
        t * kx * ky + kz * s, t * ky * ky + c,      t * ky * kz - kx * s, 0.0,
        t * kx * kz - ky * s, t * ky * kz + kx * s, t * kz * kz + c,      0.0,
        0.0,                  0.0,                  0.0,                  1.0,
    };
    return makeTranslationMat(axis.origin) * rotRowMajor *
           makeTranslationMat({-axis.origin.x, -axis.origin.y, -axis.origin.z});
}

void transformPositions(std::vector<double>& pos, const Mat4d& matrixRowMajor) noexcept {
    for (std::size_t i = 0; i + 2 < pos.size(); i += 3) {
        const Point3d tp = matrixRowMajor.transformPoint({pos[i], pos[i + 1], pos[i + 2]});
        pos[i] = tp.x;
        pos[i + 1] = tp.y;
        pos[i + 2] = tp.z;
    }
}

void Mesh3d::applyRotateImpl(Point3d eulerDeg) {
    if (!std::isfinite(eulerDeg.x) || !std::isfinite(eulerDeg.y) || !std::isfinite(eulerDeg.z)) {
        throw std::invalid_argument("Mesh3d::rotate: euler angles must be finite");
    }
    pendingTransformRowMajor_ = makeEulerDegMat(eulerDeg) * pendingTransformRowMajor_;
}

void Mesh3d::applyRotateAroundImpl(const Line3d& axis, double angleDeg) {
    if (!std::isfinite(axis.origin.x) || !std::isfinite(axis.origin.y) || !std::isfinite(axis.origin.z) ||
        !std::isfinite(axis.direction.x) || !std::isfinite(axis.direction.y) || !std::isfinite(axis.direction.z) ||
        !std::isfinite(angleDeg)) {
        throw std::invalid_argument("Mesh3d::rotateAround: axis and angle must be finite");
    }
    const double d2 = axis.direction.x * axis.direction.x +
                      axis.direction.y * axis.direction.y +
                      axis.direction.z * axis.direction.z;
    if (d2 <= 1e-24) {
        throw std::invalid_argument("Mesh3d::rotateAround: axis direction must be non-zero");
    }
    pendingTransformRowMajor_ = makeAxisRotationMat(axis, angleDeg * (kPi / 180.0)) * pendingTransformRowMajor_;
}

void Mesh3d::applyScaleImpl(Point3d factors) {
    if (!std::isfinite(factors.x) || !std::isfinite(factors.y) || !std::isfinite(factors.z) ||
        std::abs(factors.x) <= 1e-12 || std::abs(factors.y) <= 1e-12 || std::abs(factors.z) <= 1e-12) {
        throw std::invalid_argument("Mesh3d::scale: scale factors must be finite and non-zero");
    }
    pendingTransformRowMajor_ = makeScaleMat(factors) * pendingTransformRowMajor_;
    if (factors.x * factors.y * factors.z < 0.0) {
        flushTransform();
    }
}

void Mesh3d::applyMirrorImpl(const Plane3d& plane) {
    if (!std::isfinite(plane.origin.x) || !std::isfinite(plane.origin.y) || !std::isfinite(plane.origin.z) ||
        !std::isfinite(plane.normal.x) || !std::isfinite(plane.normal.y) || !std::isfinite(plane.normal.z)) {
        throw std::invalid_argument("Mesh3d::mirror: plane origin and normal must be finite");
    }
    if (std::hypot(plane.normal.x,plane.normal.y,plane.normal.z)<=1e-12)
        throw std::invalid_argument("Mesh3d::mirror: plane normal must be non-zero");
    // Keep the vertex order, including UV seams and open surface boundaries.
    pendingTransformRowMajor_=makePlaneMirrorMat(plane)*pendingTransformRowMajor_;
    flushTransform();
}

void Mesh3d::applyTrimImpl(Plane3d plane) {
    flushTransform();
    if (!std::isfinite(plane.origin.x) || !std::isfinite(plane.origin.y) || !std::isfinite(plane.origin.z) ||
        !std::isfinite(plane.normal.x) || !std::isfinite(plane.normal.y) || !std::isfinite(plane.normal.z)) {
        throw std::invalid_argument("Mesh3d::trim: plane origin and normal must be finite");
    }
    const double nLen = std::sqrt(plane.normal.x * plane.normal.x + plane.normal.y * plane.normal.y + plane.normal.z * plane.normal.z);
    if (nLen <= 1e-12) {
        throw std::invalid_argument("Mesh3d::trim: plane normal must be non-zero");
    }
    const double nx = plane.normal.x / nLen;
    const double ny = plane.normal.y / nLen;
    const double nz = plane.normal.z / nLen;
    const double originOffset = plane.origin.x * nx + plane.origin.y * ny + plane.origin.z * nz;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_trim_mesh3(
        mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(),
        nx, ny, nz, originOffset, &g.buf), "Mesh3d::trim");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applySliceImpl(Plane3d plane) {
    applyTrimImpl(plane);
}

void Mesh3d::applyHullImpl() {
    flushTransform();
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_hull_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), &g.buf), "Mesh3d::hull");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyOffsetImpl(double dist, double voxelEdge) {
    if (dist==0 || empty()) return;
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_offset_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), dist, voxelEdge, &g.buf), "Mesh3d::offset");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyShellImpl(double thickness, double voxelEdge) {
    if (empty()) return;
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_shell_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), thickness, voxelEdge, &g.buf), "Mesh3d::shell");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applySolidifyImpl(double thickness) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_solidify_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), thickness, 0.0, &g.buf), "Mesh3d::solidify");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyRefineImpl(double maxEdgeLength) {
    flushTransform();
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_refine_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), maxEdgeLength, &g.buf), "Mesh3d::refine");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applySmoothRefineImpl(double minSharpDeg, double minSmoothness, int subdivisions) {
    flushTransform();
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_smooth_refine_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), minSharpDeg, minSmoothness, subdivisions, &g.buf), "Mesh3d::smoothRefine");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyRemeshImpl(double targetEdgeLength, int iters) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_remesh_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), targetEdgeLength, static_cast<std::uint32_t>(std::max(1, iters)), &g.buf), "Mesh3d::remesh");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applySmoothImpl(int iters, double timeStep, MeshVertexSelector sel) {
    flushTransform();
    const std::vector<double> origPos = sel ? mutableData().positions : std::vector<double>{};
    const std::vector<double> weights = sel ? computeVertexWeights(sel, mutableData().positions, mutableData().indices) : std::vector<double>{};
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_smooth_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), timeStep, static_cast<std::uint32_t>(std::max(1, iters)), &g.buf), "Mesh3d::smooth");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
    if (sel && mutableData().positions.size() == origPos.size()) {
        for (std::size_t i = 0; i < weights.size(); ++i) {
            const double w = weights[i];
            for (std::size_t c = 0; c < 3; ++c) {
                mutableData().positions[i * 3 + c] = origPos[i * 3 + c] * (1.0 - w) + mutableData().positions[i * 3 + c] * w;
            }
        }
    }
}

void Mesh3d::applyRepairImpl() {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_repair_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), &g.buf), "Mesh3d::repair");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applySimplifyImpl(double targetEdgeRatio) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_simplify_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), targetEdgeRatio, &g.buf), "Mesh3d::simplify");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyFillHolesImpl() {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_fill_holes_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), &g.buf), "Mesh3d::fillHoles");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyKeepLargestImpl() {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_keep_largest_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), &g.buf), "Mesh3d::keepLargest");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applySubdivideLoopImpl(int iters) {
    if (iters < 1 || iters > 4) {
        throw std::invalid_argument("Mesh3d::subdivideLoop: iterations must be in [1, 4]");
    }
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_subdivide_loop_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), static_cast<std::uint32_t>(iters), &g.buf), "Mesh3d::subdivideLoop");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applySubdivideCatmullClarkImpl(int iters) {
    if (iters < 1) {
        throw std::invalid_argument("Mesh3d::subdivideCatmullClark: iterations must be >= 1");
    }
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_subdivide_catmull_clark_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), static_cast<std::uint32_t>(iters), &g.buf), "Mesh3d::subdivideCatmullClark");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applySubdivideDooSabinImpl(int iters) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_subdivide_doo_sabin_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), static_cast<std::uint32_t>(std::max(1, iters)), &g.buf), "Mesh3d::subdivideDooSabin");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applySubdivideSqrt3Impl(int iters) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_subdivide_sqrt3_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), static_cast<std::uint32_t>(std::max(1, iters)), &g.buf), "Mesh3d::subdivideSqrt3");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyDualImpl() {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_dual_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), &g.buf), "Mesh3d::dual");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyPokeFacesImpl(double offsetMeters) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_poke_faces_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), offsetMeters, &g.buf), "Mesh3d::pokeFaces");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyBevelEdgesImpl(double width, int segments, MeshEdgeSelector sel) {
    if (!(width>0) || !std::isfinite(width) || segments<1)
        throw std::invalid_argument("Mesh3d::bevelEdges: expected positive width and segment count");
    if (empty()) return;
    flushTransform();
    auto& data=mutableData();
    std::vector<std::uint32_t> pairs;
    if (sel) {
        std::set<std::pair<std::uint32_t,std::uint32_t>> visited;
        const auto point=[&](std::uint32_t v) {
            const auto* p=data.positions.data()+3ULL*v;
            return Point3d{p[0],p[1],p[2]};
        };
        for (std::size_t i=0;i<data.indices.size();i+=3) {
            for (std::size_t k=0;k<3;++k) {
                const auto [a,b]=std::minmax(data.indices[i+k],data.indices[i+(k+1)%3]);
                if (!visited.emplace(a,b).second) continue;
                const auto p=point(a), q=point(b);
                if (sel.test({.v0=a,.v1=b,.p0=p,.p1=q,
                              .midpoint={std::midpoint(p.x,q.x),std::midpoint(p.y,q.y),std::midpoint(p.z,q.z)},
                              .length=std::hypot(p.x-q.x,p.y-q.y,p.z-q.z)}))
                    pairs.insert(pairs.end(),{a,b});
            }
        }
        if (pairs.empty()) return;
    }
    detail::OcctShapeHolder input{}, output{};
    checkStatus(sc_occt_from_mesh(data.positions.data(),vertexCount(),data.indices.data(),triangleCount(),
                                  1e-7,&input.id),"Mesh3d::bevelEdges(sew)");
    checkStatus(sc_occt_bevel_mesh_edges(input.id,data.positions.data(),sel ? pairs.data() : nullptr,
                                        pairs.size()/2,width,segments,&output.id),"Mesh3d::bevelEdges");
    if (!output.id) return;
    // For a quarter-circle profile use the requested angular subdivision
    // and chord error. OCCT may refine further at multi-edge junctions.
    const double halfAngle=kPi/(4.0*segments);
    ScOcctMeshGuard g{};
    checkStatus(sc_occt_tessellate(output.id,2*width*(1-std::cos(halfAngle)),4*halfAngle,&g.buf),
                "Mesh3d::bevelEdges(tessellate)");
    if (!g.buf.triangle_count) throw std::runtime_error("Mesh3d::bevelEdges: empty tessellation");
    MeshPayload result{};
    assignFromOcctBuffer(g.buf,result.positions,result.indices);
    data=std::move(result);
}

void Mesh3d::applyExtrudeFacesImpl(double distance, MeshFaceSelector sel) {
    flushTransform();
    const auto mask = computeFaceMask(sel, mutableData().positions, mutableData().indices);
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_extrude_faces_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), distance, 1.0, &g.buf, mask.empty() ? nullptr : mask.data()), "Mesh3d::extrudeFaces");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyInsetFacesImpl(double thickness, double depth, MeshFaceSelector sel) {
    flushTransform();
    const auto mask = computeFaceMask(sel, mutableData().positions, mutableData().indices);
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_inset_faces_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), thickness, depth, &g.buf, mask.empty() ? nullptr : mask.data()), "Mesh3d::insetFaces");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyShrinkwrapImpl(const Mesh3d& target) {
    flushTransform();
    const auto tgtPos = target.positions();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_shrinkwrap_mesh3(
        mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(),
        tgtPos.data(), tgtPos.size() / 3U, target.readData().indices.data(), target.triangleCount(),
        0.0, 1.0, &g.buf), "Mesh3d::shrinkwrap");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyFairImpl() {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_fair_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), 1e6, 0.0, 0.0, 0.0, &g.buf), "Mesh3d::fair");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyVoxelizeRemeshImpl(double voxelSize) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_voxelize_remesh_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), voxelSize, &g.buf), "Mesh3d::voxelizeRemesh");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyFlipNormalsImpl() {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_flip_normals_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), &g.buf), "Mesh3d::flipNormals");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyOrientOutwardImpl() {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_orient_outward_mesh3(
        mutableData().positions.data(), vertexCount(),
        mutableData().indices.data(), triangleCount(), &g.buf), "Mesh3d::orientOutward");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyParameterizeUvImpl(UvParameterizationMethod method, double chartAngleDeg, double islandMargin) {
    flushTransform();
    ScUvMeshBuffer buf{};
    struct Guard {
        ScUvMeshBuffer& b;
        ~Guard() { sc_cgal_uv_ops_release_uv_mesh(&b); }
    } guard{buf};
    checkStatus(sc_cgal_parameterize_uv_mesh3(
        mutableData().positions.data(), vertexCount(),
        mutableData().indices.data(), triangleCount(),
        static_cast<std::uint8_t>(method), chartAngleDeg, islandMargin, &buf), "Mesh3d::parameterizeUv");
    auto& d = mutableData();
    d.positions.assign(buf.positions_xyz, buf.positions_xyz + buf.vertex_count * 3U);
    d.indices.assign(buf.triangle_indices, buf.triangle_indices + buf.triangle_count * 3U);
    d.uvs.resize(buf.vertex_count * 2U);
    for (std::size_t i = 0; i < buf.vertex_count * 2U; ++i) {
        d.uvs[i] = static_cast<float>(buf.uvs_uv[i]);
    }
    d.vertexColors.clear();
    d.attributes.clear();
}

void Mesh3d::applyThickenImpl(double offsetMeters) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_uv_ops_release_mesh};
    checkStatus(sc_cgal_extrude_mesh3(
        mutableData().positions.data(), vertexCount(),
        mutableData().indices.data(), triangleCount(),
        0U, offsetMeters, 0.0, 0.0, &g.buf), "Mesh3d::thicken");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyExtrudeAlongImpl(Point3d delta) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_uv_ops_release_mesh};
    checkStatus(sc_cgal_extrude_mesh3(
        mutableData().positions.data(), vertexCount(),
        mutableData().indices.data(), triangleCount(),
        1U, delta.x, delta.y, delta.z, &g.buf), "Mesh3d::extrudeAlong");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyRemeshPlanarPatchesImpl(double maxAngleDeg, double maxOffset) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_uv_ops_release_mesh};
    checkStatus(sc_cgal_remesh_planar_patches_mesh3(
        mutableData().positions.data(), vertexCount(),
        mutableData().indices.data(), triangleCount(),
        maxAngleDeg, maxOffset, &g.buf), "Mesh3d::remeshPlanarPatches");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyRemoveSelfIntersectionsImpl() {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_uv_ops_release_mesh};
    checkStatus(sc_cgal_repair_or_autorefine_mesh3(
        mutableData().positions.data(), vertexCount(),
        mutableData().indices.data(), triangleCount(),
        0U, &g.buf), "Mesh3d::removeSelfIntersections");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyAutorefineImpl() {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_uv_ops_release_mesh};
    checkStatus(sc_cgal_repair_or_autorefine_mesh3(
        mutableData().positions.data(), vertexCount(),
        mutableData().indices.data(), triangleCount(),
        1U, &g.buf), "Mesh3d::autorefine");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyApproximateVsaImpl(std::uint32_t maxProxies, double minErrorDrop) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_uv_ops_release_mesh};
    checkStatus(sc_cgal_approximate_vsa_mesh3(
        mutableData().positions.data(), vertexCount(),
        mutableData().indices.data(), triangleCount(),
        maxProxies, minErrorDrop, &g.buf), "Mesh3d::approximateVsa");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

Polyline3d Mesh3d::geodesicPath(Point3d startPt, Point3d endPt) const {
    const auto pos = positions();
    ScCgalPolylineBuffer buf{};
    struct Guard {
        ScCgalPolylineBuffer& b;
        ~Guard() { sc_cgal_uv_ops_release_polylines(&b); }
    } guard{buf};
    checkStatus(sc_cgal_geodesic_path_mesh3(
        pos.data(), pos.size() / 3U,
        readData().indices.data(), triangleCount(),
        startPt.x, startPt.y, startPt.z,
        endPt.x, endPt.y, endPt.z, &buf), "Mesh3d::geodesicPath");
    std::vector<Point3d> pts;
    if (buf.polyline_count > 0U && buf.polyline_sizes[0] > 0U) {
        const std::size_t n = buf.polyline_sizes[0];
        pts.reserve(n);
        for (std::size_t i = 0; i < n; ++i) {
            pts.push_back({buf.points_xyz[i * 3U + 0U], buf.points_xyz[i * 3U + 1U], buf.points_xyz[i * 3U + 2U]});
        }
    }
    return Polyline3d::fromPoints(pts);
}

std::vector<double> Mesh3d::meanCurvature(double ballRadius) const {
    const auto pos = positions();
    ScCurvatureBuffer buf{};
    struct Guard {
        ScCurvatureBuffer& b;
        ~Guard() { sc_cgal_uv_ops_release_curvatures(&b); }
    } guard{buf};
    checkStatus(sc_cgal_curvatures_mesh3(
        pos.data(), pos.size() / 3U,
        readData().indices.data(), triangleCount(),
        ballRadius, &buf), "Mesh3d::meanCurvature");
    return std::vector<double>(buf.mean_curvature, buf.mean_curvature + buf.vertex_count);
}

std::vector<double> Mesh3d::gaussianCurvature(double ballRadius) const {
    const auto pos = positions();
    ScCurvatureBuffer buf{};
    struct Guard {
        ScCurvatureBuffer& b;
        ~Guard() { sc_cgal_uv_ops_release_curvatures(&b); }
    } guard{buf};
    checkStatus(sc_cgal_curvatures_mesh3(
        pos.data(), pos.size() / 3U,
        readData().indices.data(), triangleCount(),
        ballRadius, &buf), "Mesh3d::gaussianCurvature");
    return std::vector<double>(buf.gaussian_curvature, buf.gaussian_curvature + buf.vertex_count);
}

std::vector<PrincipalCurvature3d> Mesh3d::principalCurvatures(double ballRadius) const {
    const auto pos = positions();
    ScCurvatureBuffer buf{};
    struct Guard {
        ScCurvatureBuffer& b;
        ~Guard() { sc_cgal_uv_ops_release_curvatures(&b); }
    } guard{buf};
    checkStatus(sc_cgal_curvatures_mesh3(
        pos.data(), pos.size() / 3U,
        readData().indices.data(), triangleCount(),
        ballRadius, &buf), "Mesh3d::principalCurvatures");
    std::vector<PrincipalCurvature3d> out;
    out.reserve(buf.vertex_count);
    for (std::size_t i = 0; i < buf.vertex_count; ++i) {
        out.push_back(PrincipalCurvature3d{
            .kMin = buf.k_min[i],
            .kMax = buf.k_max[i],
            .dirMin = {buf.dir_min_xyz[i * 3U + 0U], buf.dir_min_xyz[i * 3U + 1U], buf.dir_min_xyz[i * 3U + 2U]},
            .dirMax = {buf.dir_max_xyz[i * 3U + 0U], buf.dir_max_xyz[i * 3U + 1U], buf.dir_max_xyz[i * 3U + 2U]}
        });
    }
    return out;
}

std::vector<Polyline3d> Mesh3d::slicePlane(const Plane3d& plane) const {
    const double nx = plane.normal.x, ny = plane.normal.y, nz = plane.normal.z;
    if (!std::isfinite(nx) || !std::isfinite(ny) || !std::isfinite(nz) ||
        !std::isfinite(plane.origin.x) || !std::isfinite(plane.origin.y) || !std::isfinite(plane.origin.z) ||
        (nx * nx + ny * ny + nz * nz) <= 1e-24) {
        throw std::invalid_argument("Mesh3d::slicePlane: plane origin and non-zero normal must be finite");
    }
    const double d = -(nx * plane.origin.x + ny * plane.origin.y + nz * plane.origin.z);
    const std::array<double, 4> abcd{nx, ny, nz, d};
    const auto pos = positions();
    ScCgalPolylineBuffer buf{};
    struct Guard {
        ScCgalPolylineBuffer& b;
        ~Guard() { sc_cgal_uv_ops_release_polylines(&b); }
    } guard{buf};
    checkStatus(sc_cgal_slice_planes_mesh3(
        pos.data(), pos.size() / 3U,
        readData().indices.data(), triangleCount(),
        abcd.data(), 1U, &buf), "Mesh3d::slicePlane");
    std::vector<Polyline3d> out;
    out.reserve(buf.polyline_count);
    std::size_t offset = 0;
    for (std::uint64_t i = 0; i < buf.polyline_count; ++i) {
        const std::size_t sz = buf.polyline_sizes[i];
        std::vector<Point3d> pts;
        pts.reserve(sz);
        for (std::size_t j = 0; j < sz; ++j) {
            const std::size_t idx = offset + j;
            pts.push_back({buf.points_xyz[idx * 3U + 0U], buf.points_xyz[idx * 3U + 1U], buf.points_xyz[idx * 3U + 2U]});
        }
        offset += sz;
        if (!pts.empty()) out.push_back(Polyline3d::fromPoints(pts));
    }
    return out;
}

std::vector<Polyline3d> Mesh3d::sliceContours(std::span<const double> zValues) const {
    if (zValues.empty()) return {};
    std::vector<double> planes;
    planes.reserve(zValues.size() * 4U);
    for (const double z : zValues) {
        if (!std::isfinite(z)) throw std::invalid_argument("Mesh3d::sliceContours: z values must be finite");
        planes.push_back(0.0);
        planes.push_back(0.0);
        planes.push_back(1.0);
        planes.push_back(-z);
    }
    const auto pos = positions();
    ScCgalPolylineBuffer buf{};
    struct Guard {
        ScCgalPolylineBuffer& b;
        ~Guard() { sc_cgal_uv_ops_release_polylines(&b); }
    } guard{buf};
    checkStatus(sc_cgal_slice_planes_mesh3(
        pos.data(), pos.size() / 3U,
        readData().indices.data(), triangleCount(),
        planes.data(), zValues.size(), &buf), "Mesh3d::sliceContours");
    std::vector<Polyline3d> out;
    out.reserve(buf.polyline_count);
    std::size_t offset = 0;
    for (std::uint64_t i = 0; i < buf.polyline_count; ++i) {
        const std::size_t sz = buf.polyline_sizes[i];
        std::vector<Point3d> pts;
        pts.reserve(sz);
        for (std::size_t j = 0; j < sz; ++j) {
            const std::size_t idx = offset + j;
            pts.push_back({buf.points_xyz[idx * 3U + 0U], buf.points_xyz[idx * 3U + 1U], buf.points_xyz[idx * 3U + 2U]});
        }
        offset += sz;
        if (!pts.empty()) out.push_back(Polyline3d::fromPoints(pts));
    }
    return out;
}

void Mesh3d::applyWeldVerticesImpl(double eps) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_weld_vertices_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), eps, &g.buf), "Mesh3d::weldVertices");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

template <typename Fn>
void applyInLocalAxisFrame(std::vector<double>& pos, std::vector<std::uint32_t>& idx, const Line3d& axis, Fn&& fn) {
    const Mat4d worldToAxisRowMajor = makeWorldToAxis(axis);
    const Mat4d axisToWorldRowMajor = makeAxisToWorld(axis);
    transformPositions(pos, worldToAxisRowMajor);
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    fn(pos, idx, g.buf);
    if (!g.buf.triangle_count) { pos.clear(); idx.clear(); return; }
    pos.assign(g.buf.positions_xyz, g.buf.positions_xyz + g.buf.vertex_count * 3U);
    idx.assign(g.buf.triangle_indices, g.buf.triangle_indices + g.buf.triangle_count * 3U);
    transformPositions(pos, axisToWorldRowMajor);
}

void Mesh3d::applySymmetrizeImpl(const Plane3d& plane) {
    flushTransform();
    applyInLocalAxisFrame(mutableData().positions, mutableData().indices, Line3d{plane.origin, plane.normal}, [&](auto& pos, auto& idx, auto& buf) {
        checkStatus(sc_art_symmetrize_mesh3(pos.data(), pos.size() / 3U, idx.data(), idx.size() / 3U, 2U, 1U, &buf), "Mesh3d::symmetrize");
    });
    auto& data=mutableData();
    data.uvs.clear();
    data.vertexColors.clear();
    data.attributes.clear();
}

void Mesh3d::applySplitEdgesImpl() {
    // Both operations unshare all triangle corners. Reuse the attribute remap.
    *this=std::move(*this).flatShaded();
}

void Mesh3d::applyTriangulateSpikeImpl(double offsetMeters) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_triangulate_spike_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), offsetMeters, 0U, &g.buf), "Mesh3d::triangulateSpike");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyBendImpl(const Line3d& axis, double angleDeg) {
    flushTransform();
    applyInLocalAxisFrame(mutableData().positions, mutableData().indices, axis, [&](auto& pos, auto& idx, auto& buf) {
        checkStatus(sc_art_bend_mesh3(pos.data(), pos.size() / 3U, idx.data(), idx.size() / 3U, 2U, angleDeg * kDegToRad, &buf), "Mesh3d::bend");
    });
}

void Mesh3d::applyTwistImpl(const Line3d& axis, double angleDeg) {
    flushTransform();
    applyInLocalAxisFrame(mutableData().positions, mutableData().indices, axis, [&](auto& pos, auto& idx, auto& buf) {
        checkStatus(sc_art_twist_mesh3(pos.data(), pos.size() / 3U, idx.data(), idx.size() / 3U, 2U, angleDeg * kDegToRad, &buf), "Mesh3d::twist");
    });
}

void Mesh3d::applyTaperImpl(const Line3d& axis, double factor) {
    flushTransform();
    applyInLocalAxisFrame(mutableData().positions, mutableData().indices, axis, [&](auto& pos, auto& idx, auto& buf) {
        checkStatus(sc_art_taper_mesh3(pos.data(), pos.size() / 3U, idx.data(), idx.size() / 3U, 2U, factor, &buf), "Mesh3d::taper");
    });
}

void Mesh3d::applyShearImpl(const Line3d& axis, double fx, double fy) {
    flushTransform();
    applyInLocalAxisFrame(mutableData().positions, mutableData().indices, axis, [&](auto& pos, auto& idx, auto& buf) {
        checkStatus(sc_art_shear_mesh3(pos.data(), pos.size() / 3U, idx.data(), idx.size() / 3U, 2U, fx, fy, &buf), "Mesh3d::shear");
    });
}

void Mesh3d::applyWaveDeformImpl(double amp, double wavelength, double phase, bool radial) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_wave_deform_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), amp, wavelength, phase, radial ? 1U : 0U, &g.buf), "Mesh3d::waveDeform");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyDisplaceNoiseImpl(double amp, double freq, int octaves, std::uint32_t seed, MeshVertexSelector sel) {
    flushTransform();
    const std::vector<double> origPos = sel ? mutableData().positions : std::vector<double>{};
    const std::vector<double> weights = sel ? computeVertexWeights(sel, mutableData().positions, mutableData().indices) : std::vector<double>{};
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_displace_noise_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), amp, freq, static_cast<std::uint32_t>(std::max(1, octaves)), seed, &g.buf), "Mesh3d::displaceNoise");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
    if (sel && mutableData().positions.size() == origPos.size()) {
        for (std::size_t i = 0; i < weights.size(); ++i) {
            const double w = weights[i];
            for (std::size_t c = 0; c < 3; ++c) {
                mutableData().positions[i * 3 + c] = origPos[i * 3 + c] * (1.0 - w) + mutableData().positions[i * 3 + c] * w;
            }
        }
    }
}

void Mesh3d::applyDisplaceSinusoidalImpl(double amp, double fx, double fy, double fz, double phase) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_displace_sinusoidal_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), fx, fy, fz, amp, phase, &g.buf), "Mesh3d::displaceSinusoidal");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyWarpTwistRadialImpl(double twistRate, double radialAmp) {
    if (!std::isfinite(twistRate) || !std::isfinite(radialAmp) || !(radialAmp > 0.0)) {
        throw std::invalid_argument("Mesh3d::warpTwistRadial: twistRate must be finite and radialAmp (radius) must be positive and finite");
    }
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_warp_twist_radial_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), 2U, 0.0, 0.0, 0.0, radialAmp, twistRate, &g.buf), "Mesh3d::warpTwistRadial");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applySpherifyImpl(double radius, double factor, Point3d center) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_spherify_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), radius, factor, center.x, center.y, center.z, &g.buf), "Mesh3d::spherify");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyLatticeDeformImpl(Point3d bulge, double bendFactor) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_lattice_deform_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), bulge.x, bulge.y, bulge.z, bendFactor, &g.buf), "Mesh3d::latticeDeform");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applySculptGrabImpl(Point3d center, double radius, Point3d delta) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_sculpt_grab_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), center.x, center.y, center.z, radius, delta.x, delta.y, delta.z, &g.buf), "Mesh3d::sculptGrab");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applySculptPinchImpl(Point3d center, double radius, double strength) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_sculpt_pinch_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), center.x, center.y, center.z, radius, strength, &g.buf), "Mesh3d::sculptPinch");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyFlattenRegionImpl(MeshVertexSelector sel, Plane3d plane, double strength) {
    flushTransform();
    if (!std::isfinite(plane.origin.x) || !std::isfinite(plane.origin.y) || !std::isfinite(plane.origin.z) ||
        !std::isfinite(plane.normal.x) || !std::isfinite(plane.normal.y) || !std::isfinite(plane.normal.z) ||
        !std::isfinite(strength)) {
        throw std::invalid_argument("Mesh3d::flattenRegion: plane and strength must be finite");
    }
    const double nLen = std::sqrt(plane.normal.x * plane.normal.x + plane.normal.y * plane.normal.y + plane.normal.z * plane.normal.z);
    if (nLen <= 1e-12) {
        throw std::invalid_argument("Mesh3d::flattenRegion: plane normal must be non-zero");
    }
    const Point3d n{plane.normal.x / nLen, plane.normal.y / nLen, plane.normal.z / nLen};
    const auto w = computeVertexWeights(sel, mutableData().positions, mutableData().indices);
    for (std::size_t i = 0; i < w.size(); ++i) {
        const double factor = std::clamp(w[i] * strength, 0.0, 1.0);
        if (factor <= 0.0) continue;
        const double d = (mutableData().positions[i * 3] - plane.origin.x) * n.x +
                         (mutableData().positions[i * 3 + 1] - plane.origin.y) * n.y +
                         (mutableData().positions[i * 3 + 2] - plane.origin.z) * n.z;
        mutableData().positions[i * 3] -= d * factor * n.x;
        mutableData().positions[i * 3 + 1] -= d * factor * n.y;
        mutableData().positions[i * 3 + 2] -= d * factor * n.z;
    }
}

void Mesh3d::applyInflateImpl(double distance, MeshVertexSelector sel) {
    flushTransform();
    if (!sel) {
        ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
        checkStatus(sc_art_inflate_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), distance, &g.buf), "Mesh3d::inflate");
        assignFromBufferAndSyncAttrs(g.buf, mutableData());
        return;
    }
    const auto normals = computeVertexNormals(mutableData().positions, mutableData().indices);
    const auto w = computeVertexWeights(sel, mutableData().positions, mutableData().indices);
    for (std::size_t i = 0; i < w.size(); ++i) {
        const double d = distance * w[i];
        mutableData().positions[i * 3] += normals[i].x * d;
        mutableData().positions[i * 3 + 1] += normals[i].y * d;
        mutableData().positions[i * 3 + 2] += normals[i].z * d;
    }
}

void Mesh3d::applyDeformRegionImpl(MeshVertexSelector sel, std::function<Point3d(const MeshVertexSample&)> fn) {
    if (!fn) return;
    flushTransform();
    const std::size_t vCount = vertexCount();
    const auto normals = computeVertexNormals(mutableData().positions, mutableData().indices);
    for (std::size_t i = 0; i < vCount; ++i) {
        const MeshVertexSample sample{
            .index = static_cast<std::uint32_t>(i),
            .position = {mutableData().positions[i * 3], mutableData().positions[i * 3 + 1], mutableData().positions[i * 3 + 2]},
            .normal = normals[i],
        };
        const double w = sel.eval(sample);
        if (w <= 0.0) continue;
        const Point3d next = fn(sample);
        mutableData().positions[i * 3] = sample.position.x * (1.0 - w) + next.x * w;
        mutableData().positions[i * 3 + 1] = sample.position.y * (1.0 - w) + next.y * w;
        mutableData().positions[i * 3 + 2] = sample.position.z * (1.0 - w) + next.z * w;
    }
}

namespace {

ScSculptBrushParams toKernelBrushParams(const SculptBrushDesc& desc, Point3d direction) noexcept {
    ScSculptBrushParams p{};
    p.kind = static_cast<std::uint8_t>(desc.kind);
    p.falloff = static_cast<std::uint8_t>(desc.falloff);
    p.geodesic_falloff = desc.geodesicFalloff ? 1U : 0U;
    p.dyntopo_remesh = desc.dyntopoRemesh ? 1U : 0U;
    p.symmetry_flags = static_cast<std::uint8_t>(desc.symmetry);
    p.radial_count = std::max<std::uint32_t>(1U, desc.radialSymmetryCount);
    p.radius = desc.radius;
    p.strength = desc.strength;
    p.dyntopo_edge_length = desc.dyntopoEdgeLength;
    p.plane_offset = desc.planeOffset;
    p.pinch_factor = desc.pinchFactor;
    p.smooth_iterations = static_cast<std::uint32_t>(std::max(1, desc.smoothIterations));
    p.direction_xyz[0] = direction.x;
    p.direction_xyz[1] = direction.y;
    p.direction_xyz[2] = direction.z;
    return p;
}

} // namespace

void Mesh3d::applySculptDabImpl(Point3d center, const SculptBrushDesc& desc, Point3d direction) {
    flushTransform();
    const std::array<double, 3> pt{center.x, center.y, center.z};
    const std::vector<double> mask = desc.mask
        ? computeVertexWeights(desc.mask, mutableData().positions, mutableData().indices)
        : std::vector<double>{};
    const ScSculptBrushParams kp = toKernelBrushParams(desc, direction);
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_sculpt_brush_stroke_mesh3(
        mutableData().positions.data(), vertexCount(),
        mutableData().indices.data(), triangleCount(),
        pt.data(), 1U,
        mask.empty() ? nullptr : mask.data(),
        &kp, &g.buf), "Mesh3d::sculptDab");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applySculptStrokeImpl(const std::vector<Point3d>& path, const SculptBrushDesc& desc) {
    if (path.empty()) return;
    flushTransform();
    std::vector<double> pathCoords;
    pathCoords.reserve(path.size() * 3U);
    for (const auto& p : path) {
        pathCoords.push_back(p.x);
        pathCoords.push_back(p.y);
        pathCoords.push_back(p.z);
    }
    const std::vector<double> mask = desc.mask
        ? computeVertexWeights(desc.mask, mutableData().positions, mutableData().indices)
        : std::vector<double>{};
    const ScSculptBrushParams kp = toKernelBrushParams(desc, {});
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_sculpt_brush_stroke_mesh3(
        mutableData().positions.data(), vertexCount(),
        mutableData().indices.data(), triangleCount(),
        pathCoords.data(), path.size(),
        mask.empty() ? nullptr : mask.data(),
        &kp, &g.buf), "Mesh3d::sculptStroke");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applySculptRegionImpl(MeshVertexSelector sel, const SculptBrushDesc& desc, Point3d direction) {
    flushTransform();
    std::vector<double> weights = computeVertexWeights(sel, mutableData().positions, mutableData().indices);
    if (desc.mask) {
        const auto mask = computeVertexWeights(desc.mask, mutableData().positions, mutableData().indices);
        for (std::size_t i = 0; i < weights.size(); ++i) {
            weights[i] *= mask[i];
        }
    }
    const ScSculptBrushParams kp = toKernelBrushParams(desc, direction);
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_sculpt_region_brush_mesh3(
        mutableData().positions.data(), vertexCount(),
        mutableData().indices.data(), triangleCount(),
        weights.data(), &kp, &g.buf), "Mesh3d::sculptRegion");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applySculptArapImpl(const SculptArapDesc& desc) {
    if (desc.handles.empty()) return;
    flushTransform();
    const std::size_t vCount = vertexCount();
    const auto& pos = mutableData().positions;
    const auto& idx = mutableData().indices;

    std::vector<std::uint8_t> roiMask(vCount, 1U);
    if (desc.roi) {
        const auto rw = computeVertexWeights(desc.roi, pos, idx);
        for (std::size_t i = 0; i < vCount; ++i) roiMask[i] = (rw[i] > 0.5) ? 1U : 0U;
    }

    std::vector<std::uint8_t> handleMask(vCount, 0U);
    std::vector<double> handleTargets(pos.begin(), pos.end());

    // Optional explicit anchor vertices (fixed at current positions)
    if (desc.anchor) {
        const auto aw = computeVertexWeights(desc.anchor, pos, idx);
        for (std::size_t i = 0; i < vCount; ++i) {
            if (aw[i] > 0.5) {
                handleMask[i] = 1U;
                handleTargets[i * 3U + 0U] = pos[i * 3U + 0U];
                handleTargets[i * 3U + 1U] = pos[i * 3U + 1U];
                handleTargets[i * 3U + 2U] = pos[i * 3U + 2U];
            }
        }
    }

    for (const auto& h : desc.handles) {
        if (!std::isfinite(h.translate.x) || !std::isfinite(h.translate.y) || !std::isfinite(h.translate.z) ||
            !std::isfinite(h.scale.x) || !std::isfinite(h.scale.y) || !std::isfinite(h.scale.z) ||
            !std::isfinite(h.pivot.x) || !std::isfinite(h.pivot.y) || !std::isfinite(h.pivot.z) ||
            !std::isfinite(h.rotateAxis.x) || !std::isfinite(h.rotateAxis.y) || !std::isfinite(h.rotateAxis.z) ||
            !std::isfinite(h.rotateDeg)) {
            throw std::invalid_argument("Mesh3d::sculptArap: handle transform parameters must be finite");
        }
        const auto hw = computeVertexWeights(h.region, pos, idx);
        Point3d pivot = h.pivot;
        if (h.useRegionCentroid) {
            double cx = 0.0, cy = 0.0, cz = 0.0;
            std::size_t cnt = 0;
            for (std::size_t i = 0; i < vCount; ++i) {
                if (hw[i] > 0.5) {
                    cx += pos[i * 3U + 0U];
                    cy += pos[i * 3U + 1U];
                    cz += pos[i * 3U + 2U];
                    ++cnt;
                }
            }
            if (cnt > 0U) {
                pivot = {cx / static_cast<double>(cnt), cy / static_cast<double>(cnt), cz / static_cast<double>(cnt)};
            }
        }
        const double axLen = std::sqrt(h.rotateAxis.x * h.rotateAxis.x + h.rotateAxis.y * h.rotateAxis.y + h.rotateAxis.z * h.rotateAxis.z);
        if (std::abs(h.rotateDeg) > 1e-12 && axLen <= 1e-12) {
            throw std::invalid_argument("Mesh3d::sculptArap: rotateAxis must be non-zero when rotateDeg != 0");
        }
        const Point3d axis = (axLen > 1e-12)
            ? Point3d{h.rotateAxis.x / axLen, h.rotateAxis.y / axLen, h.rotateAxis.z / axLen}
            : Point3d{0.0, 1.0, 0.0};
        const double rad = h.rotateDeg * (std::numbers::pi / 180.0);
        const double c = std::cos(rad);
        const double s = std::sin(rad);

        for (std::size_t i = 0; i < vCount; ++i) {
            if (hw[i] <= 0.5) continue;
            const double rx = (pos[i * 3U + 0U] - pivot.x) * h.scale.x;
            const double ry = (pos[i * 3U + 1U] - pivot.y) * h.scale.y;
            const double rz = (pos[i * 3U + 2U] - pivot.z) * h.scale.z;
            // Rodrigues rotation around axis
            const double dot = axis.x * rx + axis.y * ry + axis.z * rz;
            const double cxp = axis.y * rz - axis.z * ry;
            const double cyp = axis.z * rx - axis.x * rz;
            const double czp = axis.x * ry - axis.y * rx;
            const double tx = pivot.x + rx * c + cxp * s + axis.x * dot * (1.0 - c) + h.translate.x;
            const double ty = pivot.y + ry * c + cyp * s + axis.y * dot * (1.0 - c) + h.translate.y;
            const double tz = pivot.z + rz * c + czp * s + axis.z * dot * (1.0 - c) + h.translate.z;
            handleMask[i] = 1U;
            handleTargets[i * 3U + 0U] = tx;
            handleTargets[i * 3U + 1U] = ty;
            handleTargets[i * 3U + 2U] = tz;
        }
    }

    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_sculpt_arap_mesh3(
        pos.data(), vCount, idx.data(), triangleCount(),
        roiMask.data(), handleMask.data(), handleTargets.data(),
        static_cast<std::uint8_t>(desc.energy),
        desc.maxIterations, desc.tolerance, desc.sreAlpha,
        &g.buf), "Mesh3d::sculptArap");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyRemeshRegionImpl(MeshFaceSelector sel, double targetEdgeLength, int iterations, bool protectBoundary) {
    flushTransform();
    const auto fmask = sel ? computeFaceMask(sel, mutableData().positions, mutableData().indices) : std::vector<std::uint8_t>{};
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_sculpt_remesh_region_mesh3(
        mutableData().positions.data(), vertexCount(),
        mutableData().indices.data(), triangleCount(),
        fmask.empty() ? nullptr : fmask.data(),
        targetEdgeLength,
        static_cast<std::uint32_t>(std::max(1, iterations)),
        protectBoundary ? 1U : 0U,
        &g.buf), "Mesh3d::remeshRegion");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyFairRegionImpl(MeshVertexSelector sel, std::uint32_t continuity) {
    flushTransform();
    const auto w = computeVertexWeights(sel, mutableData().positions, mutableData().indices);
    std::vector<std::uint8_t> vmask(w.size(), 0U);
    for (std::size_t i = 0; i < w.size(); ++i) vmask[i] = (w[i] > 0.5) ? 1U : 0U;
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_sculpt_fair_region_mesh3(
        mutableData().positions.data(), vertexCount(),
        mutableData().indices.data(), triangleCount(),
        vmask.data(), continuity, &g.buf), "Mesh3d::fairRegion");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyRelaxRegionImpl(MeshVertexSelector sel, int iterations, bool preserveShape) {
    flushTransform();
    std::vector<std::uint8_t> vmask;
    if (sel) {
        const auto w = computeVertexWeights(sel, mutableData().positions, mutableData().indices);
        vmask.resize(w.size(), 0U);
        for (std::size_t i = 0; i < w.size(); ++i) vmask[i] = (w[i] > 0.5) ? 1U : 0U;
    }
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_sculpt_relax_region_mesh3(
        mutableData().positions.data(), vertexCount(),
        mutableData().indices.data(), triangleCount(),
        vmask.empty() ? nullptr : vmask.data(),
        static_cast<std::uint32_t>(std::max(1, iterations)),
        preserveShape ? 1U : 0U,
        &g.buf), "Mesh3d::relaxRegion");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyManifoldSmoothImpl(double minSharpAngleDeg, double minSmoothness, double targetEdgeLength) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_sculpt_manifold_smooth_mesh3(
        mutableData().positions.data(), vertexCount(),
        mutableData().indices.data(), triangleCount(),
        minSharpAngleDeg, minSmoothness, targetEdgeLength, &g.buf), "Mesh3d::manifoldSmooth");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applySculptTrimImpl(const Mesh3d& cutter, BooleanOperation op, double bevelSmoothRadius) {
    flushTransform();
    const auto bPos = cutter.positions();
    const auto& bIdx = cutter.indices();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_sculpt_trim_manifold_mesh3(
        mutableData().positions.data(), vertexCount(),
        mutableData().indices.data(), triangleCount(),
        bPos.data(), bPos.size() / 3U,
        bIdx.data(), bIdx.size() / 3U,
        static_cast<std::uint8_t>(op),
        bevelSmoothRadius, &g.buf), "Mesh3d::sculptTrim");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applySculptShrinkwrapImpl(const Mesh3d& target, MeshVertexSelector sel, double offset, double blend) {
    flushTransform();
    const auto tPos = target.positions();
    const auto& tIdx = target.indices();
    const std::vector<double> w = sel
        ? computeVertexWeights(sel, mutableData().positions, mutableData().indices)
        : std::vector<double>{};
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_sculpt_shrinkwrap_region_mesh3(
        mutableData().positions.data(), vertexCount(),
        mutableData().indices.data(), triangleCount(),
        tPos.data(), tPos.size() / 3U,
        tIdx.data(), tIdx.size() / 3U,
        w.empty() ? nullptr : w.data(),
        offset, blend, &g.buf), "Mesh3d::sculptShrinkwrap");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

namespace {
void checkArraySize(std::size_t vertices,std::uint32_t count) {
    if (count && vertices>std::numeric_limits<std::uint32_t>::max()/count)
        throw std::length_error("Mesh3d: array exceeds 32-bit vertex index range");
}

// All instance kernels retain source vertex order within each copy.
void repeatChannels(auto& data,std::uint32_t count) {
    const auto repeat=[count](std::vector<float>& values) {
        if (values.empty() || count<2) return;
        const auto length=values.size();
        values.resize(length*count);
        for (std::uint32_t i=1;i<count;++i)
            std::copy_n(values.data(),length,values.data()+length*i);
    };
    repeat(data.uvs);
    repeat(data.vertexColors);
    for (auto& attr:data.attributes) repeat(attr.data);
}
}

void Mesh3d::applyArrayLinearImpl(std::uint32_t count, Point3d step, double stepScale) {
    checkArraySize(vertexCount(),count);
    flushTransform();
    auto& data=mutableData();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_array_linear_mesh3(data.positions.data(), vertexCount(), data.indices.data(),
        triangleCount(), count, step.x, step.y, step.z, stepScale, &g.buf), "Mesh3d::arrayLinear");
    assignFromBuffer(g.buf,data.positions,data.indices);
    repeatChannels(data,count);
}

void Mesh3d::applyArrayRadialImpl(std::uint32_t count, const Line3d& axis, double totalAngleDeg) {
    if (count == 0U) return;
    flushTransform();
    const double totalAngleRad = totalAngleDeg * kDegToRad;
    const std::size_t vCount = vertexCount();
    checkArraySize(vCount,count);
    auto& data=mutableData();
    const auto srcPos=std::move(data.positions);
    const auto srcIdx=std::move(data.indices);
    data.positions.clear();
    data.indices.clear();
    data.positions.reserve(srcPos.size()*count);
    data.indices.reserve(srcIdx.size()*count);
    repeatChannels(data,count);
    for (std::uint32_t k = 0; k < count; ++k) {
        const double ang = totalAngleRad * static_cast<double>(k) / static_cast<double>(count);
        const Mat4d rot = makeAxisRotationMat(axis, ang);
        const std::uint32_t baseV = static_cast<std::uint32_t>(data.positions.size() / 3U);
        for (std::size_t v = 0; v < vCount; ++v) {
            const Point3d tp = rot.transformPoint({srcPos[v * 3], srcPos[v * 3 + 1], srcPos[v * 3 + 2]});
            data.positions.push_back(tp.x);
            data.positions.push_back(tp.y);
            data.positions.push_back(tp.z);
        }
        for (const std::uint32_t id : srcIdx) {
            data.indices.push_back(baseV + id);
        }
    }
}

void Mesh3d::applyArrayCurveSpiralImpl(std::uint32_t count, const Line3d& axis, double radius, double pitch, double turns) {
    checkArraySize(vertexCount(),count);
    flushTransform();
    auto& data=mutableData();
    applyInLocalAxisFrame(data.positions, data.indices, axis, [&](auto& pos, auto& idx, auto& buf) {
        checkStatus(sc_art_array_curve_spiral_mesh3(pos.data(), pos.size() / 3U, idx.data(), idx.size() / 3U, count, radius, pitch * turns, turns, 1.0, &buf), "Mesh3d::arrayCurveSpiral");
    });
    repeatChannels(data,count);
}

void Mesh3d::applyScatterOnImpl(const Mesh3d& target, std::uint32_t count, std::uint32_t seed, double scale) {
    checkArraySize(vertexCount(),count);
    flushTransform();
    auto& data=mutableData();
    const auto tgtPos = target.positions();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_scatter_on_mesh3(
        tgtPos.data(), tgtPos.size() / 3U, target.readData().indices.data(), target.triangleCount(),
        data.positions.data(), vertexCount(), data.indices.data(), triangleCount(),
        count, scale, scale, seed, &g.buf), "Mesh3d::scatterOn");
    assignFromBuffer(g.buf,data.positions,data.indices);
    repeatChannels(data,count);
}

void Mesh3d::applyWireframeImpl(double radius, int segments) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_wireframe_mesh3(mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), radius * 2.0, static_cast<std::uint32_t>(std::max(3, segments)), &g.buf), "Mesh3d::wireframe");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyBooleanImpl(const Mesh3d& other, BooleanOperation op, MeshBooleanMode mode) {
    flushTransform();
    const auto bPos = other.positions();
    const std::uint8_t opCode = static_cast<std::uint8_t>(op);
    if (mode == MeshBooleanMode::FastManifold) {
        ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
        checkStatus(sc_manifold_fast_boolean_mesh3(
            mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(),
            bPos.data(), bPos.size() / 3U, other.readData().indices.data(), other.triangleCount(),
            opCode, &g.buf), "Mesh3d::boolean(FastManifold)");
        assignFromBuffer(g.buf,mutableData().positions,mutableData().indices);
    } else {
        ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
        checkStatus(sc_cgal_epeck_boolean_mesh3(
            mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(),
            bPos.data(), bPos.size() / 3U, other.readData().indices.data(), other.triangleCount(),
            opCode, &g.buf), "Mesh3d::boolean(RobustCGAL)");
        assignFromBuffer(g.buf,mutableData().positions,mutableData().indices);
    }
    // Boolean kernels rebuild vertex IDs even when output counts happen
    // to match the source (e.g. intersecting two nested boxes).
    auto& data=mutableData();
    data.uvs.clear();
    data.vertexColors.clear();
    data.attributes.clear();
}

void Mesh3d::applyMorphImpl(const Mesh3d& target, double t, double voxelEdge) {
    // Endpoints are exact even for unrelated topology and sub-voxel features.
    if (std::isfinite(t) && std::isfinite(voxelEdge) && voxelEdge>=0) {
        if (t<=0) return;
        if (t>=1) {
            data_=target.data_;
            pendingTransformRowMajor_=target.pendingTransformRowMajor_;
            return;
        }
    }
    flushTransform();
    const auto bPos = target.positions();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_morph_mesh3(
        mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(),
        bPos.data(), bPos.size() / 3U, target.readData().indices.data(), target.triangleCount(),
        t, voxelEdge, &g.buf), "Mesh3d::morphTo");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::setAttributeImpl(MeshNamedAttribute attr) {
    for (auto& existing : mutableData().attributes) {
        if (existing.name == attr.name) {
            existing = std::move(attr);
            return;
        }
    }
    mutableData().attributes.push_back(std::move(attr));
}

void Mesh3d::applyPaintRegionImpl(MeshVertexSelector sel, std::array<float, 4> rgba, bool blend) {
    flushTransform();
    const std::size_t vCount = vertexCount();
    if (mutableData().vertexColors.size() != vCount * 4U) {
        mutableData().vertexColors.assign(vCount * 4U, 1.0F);
    }
    const auto weights = computeVertexWeights(sel, mutableData().positions, mutableData().indices);
    for (std::size_t i = 0; i < vCount; ++i) {
        const float w = static_cast<float>(std::clamp(weights[i], 0.0, 1.0));
        if (w <= 0.0F) continue;
        for (std::size_t c = 0; c < 4; ++c) {
            if (blend) {
                mutableData().vertexColors[i * 4 + c] = mutableData().vertexColors[i * 4 + c] * (1.0F - w) + rgba[c] * w;
            } else {
                mutableData().vertexColors[i * 4 + c] = rgba[c];
            }
        }
    }
}

MeshValidation3d Mesh3d::validate() const {
    const auto pos = positions();
    std::uint8_t closed = 0;
    std::uint8_t selfInt = 0;
    const int rc = sc_cgal_epeck_validate_mesh3(pos.data(), pos.size() / 3U, readData().indices.data(), triangleCount(), &closed, &selfInt);
    return MeshValidation3d{rc == 0, closed != 0, selfInt != 0};
}

GeometryMetrics3d Mesh3d::measure() const {
    const auto pos = positions();
    GeometryMetrics3d m{};
    checkStatus(sc_cgal_measure_mesh3(pos.data(), pos.size() / 3U, readData().indices.data(), triangleCount(), &m.volume, &m.surfaceArea), "Mesh3d::measure");
    return m;
}

Mesh3d Mesh3d::fromPointCloud(std::span<const Point3d> points, double relativeAlpha, double relativeOffset) {
    if (points.size() < 4U) return {};
    std::vector<double> flat;
    flat.reserve(points.size() * 3U);
    for (const auto& p : points) {
        flat.push_back(p.x);
        flat.push_back(p.y);
        flat.push_back(p.z);
    }
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_alpha_wrap_points3(flat.data(), points.size(), relativeAlpha, relativeOffset, &g.buf), "Mesh3d::fromPointCloud");
    Mesh3d out{};
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::fromPointCloud(const PointCloud3d& cloud, double relativeAlpha, double relativeOffset) {
    return fromPointCloud(cloud.points(), relativeAlpha, relativeOffset);
}

Mesh3d Mesh3d::fromAdvancingFront(std::span<const Point3d> points, double radiusRatioBound, double beta) {
    if (points.size() < 3U) return {};
    std::vector<double> flat;
    flat.reserve(points.size() * 3U);
    for (const auto& p : points) {
        flat.push_back(p.x);
        flat.push_back(p.y);
        flat.push_back(p.z);
    }
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_advancing_front_points3(flat.data(), points.size(), radiusRatioBound, beta, &g.buf), "Mesh3d::fromAdvancingFront");
    Mesh3d out{};
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::fromAdvancingFront(const PointCloud3d& cloud, double radiusRatioBound, double beta) {
    return fromAdvancingFront(cloud.points(), radiusRatioBound, beta);
}

namespace {
std::vector<double> flattenPoint3dSpan(std::span<const Point3d> points, const char* caller) {
    std::vector<double> flat;
    flat.reserve(points.size() * 3U);
    for (const auto& p : points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
            throw std::invalid_argument(std::string(caller) + ": point coordinates must be finite");
        }
        flat.push_back(p.x);
        flat.push_back(p.y);
        flat.push_back(p.z);
    }
    return flat;
}
} // namespace

Mesh3d Mesh3d::convexHull(std::span<const Point3d> points) {
    if (points.size() < 4U) {
        throw std::invalid_argument("Mesh3d::convexHull: requires at least 4 points");
    }
    const auto flat = flattenPoint3dSpan(points, "Mesh3d::convexHull");
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_convex_hull_points3(flat.data(), points.size(), &g.buf), "Mesh3d::convexHull");
    Mesh3d out{};
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::convexHull(const PointCloud3d& cloud) {
    return convexHull(cloud.points());
}

Mesh3d Mesh3d::fromAlphaShape(std::span<const Point3d> points, double alpha, bool solidOnly) {
    if (points.size() < 4U) {
        throw std::invalid_argument("Mesh3d::fromAlphaShape: requires at least 4 points");
    }
    if (!std::isfinite(alpha)) {
        throw std::invalid_argument("Mesh3d::fromAlphaShape: alpha must be finite");
    }
    const auto flat = flattenPoint3dSpan(points, "Mesh3d::fromAlphaShape");
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_alpha_shape_points3(
        flat.data(), points.size(), alpha, solidOnly ? 1U : 0U, &g.buf), "Mesh3d::fromAlphaShape");
    Mesh3d out{};
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::fromAlphaShape(const PointCloud3d& cloud, double alpha, bool solidOnly) {
    return fromAlphaShape(cloud.points(), alpha, solidOnly);
}

Mesh3d Mesh3d::fromPoisson(std::span<const Point3d> points,
                           std::span<const Point3d> normals,
                           double smAngleDeg,
                           double smRadiusFactor,
                           double smDistanceFactor,
                           int normalNeighbors) {
    if (points.size() < 6U) {
        throw std::invalid_argument("Mesh3d::fromPoisson: requires at least 6 points");
    }
    if (!normals.empty() && normals.size() != points.size()) {
        throw std::invalid_argument("Mesh3d::fromPoisson: normals size must match points size");
    }
    if (normalNeighbors < 3) {
        throw std::invalid_argument("Mesh3d::fromPoisson: normalNeighbors must be >= 3");
    }
    const auto flatPts = flattenPoint3dSpan(points, "Mesh3d::fromPoisson");
    const auto flatNrm = normals.empty()
        ? std::vector<double>{}
        : flattenPoint3dSpan(normals, "Mesh3d::fromPoisson(normals)");
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_poisson_points3(
        flatPts.data(),
        flatNrm.empty() ? nullptr : flatNrm.data(),
        points.size(),
        smAngleDeg,
        smRadiusFactor,
        smDistanceFactor,
        static_cast<std::uint32_t>(normalNeighbors),
        &g.buf), "Mesh3d::fromPoisson");
    Mesh3d out{};
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::fromPoisson(const PointCloud3d& cloud,
                           double smAngleDeg,
                           double smRadiusFactor,
                           double smDistanceFactor,
                           int normalNeighbors) {
    const std::span<const Point3d> nrms = cloud.hasNormals()
        ? std::span<const Point3d>(cloud.normals())
        : std::span<const Point3d>{};
    return fromPoisson(cloud.points(), nrms, smAngleDeg, smRadiusFactor, smDistanceFactor, normalNeighbors);
}

Mesh3d Mesh3d::fromScaleSpace(std::span<const Point3d> points,
                              int smoothingIterations,
                              int neighbors,
                              bool useAdvancingFront) {
    if (points.size() < 4U) {
        throw std::invalid_argument("Mesh3d::fromScaleSpace: requires at least 4 points");
    }
    if (smoothingIterations < 0 || neighbors < 3) {
        throw std::invalid_argument("Mesh3d::fromScaleSpace: smoothingIterations >= 0 and neighbors >= 3 required");
    }
    const auto flat = flattenPoint3dSpan(points, "Mesh3d::fromScaleSpace");
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_scale_space_points3(
        flat.data(),
        points.size(),
        static_cast<std::uint32_t>(smoothingIterations),
        static_cast<std::uint32_t>(neighbors),
        useAdvancingFront ? 1U : 0U,
        &g.buf), "Mesh3d::fromScaleSpace");
    Mesh3d out{};
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::fromScaleSpace(const PointCloud3d& cloud,
                              int smoothingIterations,
                              int neighbors,
                              bool useAdvancingFront) {
    return fromScaleSpace(cloud.points(), smoothingIterations, neighbors, useAdvancingFront);
}

Mesh3d Mesh3d::fromDelaunay2d(std::span<const Point3d> points) {
    if (points.size() < 3U) {
        throw std::invalid_argument("Mesh3d::fromDelaunay2d: requires at least 3 points");
    }
    const auto flat = flattenPoint3dSpan(points, "Mesh3d::fromDelaunay2d");
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_delaunay_xy_points3(flat.data(), points.size(), &g.buf), "Mesh3d::fromDelaunay2d");
    Mesh3d out{};
    assignFromBuffer(g.buf, out.mutableData().positions, out.mutableData().indices);
    return out;
}

Mesh3d Mesh3d::fromDelaunay2d(const PointCloud3d& cloud) {
    return fromDelaunay2d(cloud.points());
}



void Mesh3d::applyClipImpl(Plane3d plane, bool closeClip) {
    if (empty()) return;
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_clip_plane_mesh3(
        mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(),
        plane.origin.x, plane.origin.y, plane.origin.z,
        plane.normal.x, plane.normal.y, plane.normal.z,
        closeClip ? 1U : 0U, &g.buf), "Mesh3d::clip");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyCorefineClipImpl(const Mesh3d& clipper, bool closeClip) {
    if (empty()) return;
    if (clipper.empty()) {
        mutableData()=MeshPayload{};
        pendingTransformRowMajor_=Mat4d::identity();
        return;
    }
    flushTransform();
    const auto bPos = clipper.positions();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_clip_mesh_by_mesh3(
        mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(),
        bPos.data(), bPos.size() / 3U, clipper.indices().data(), clipper.triangleCount(),
        closeClip ? 1U : 0U, &g.buf), "Mesh3d::corefineClip");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyAlphaWrapImpl(double relativeAlpha, double relativeOffset) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_alpha_wrap_mesh3(
        mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(),
        relativeAlpha, relativeOffset, &g.buf), "Mesh3d::alphaWrap");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyOptimalBoundingBoxImpl() {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_optimal_bounding_box_mesh3(
        mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(), &g.buf), "Mesh3d::optimalBoundingBox");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyTangentialRelaxImpl(int iterations) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_tangential_relax_mesh3(
        mutableData().positions.data(), vertexCount(), mutableData().indices.data(), triangleCount(),
        static_cast<std::uint32_t>(std::max(1, iterations)), &g.buf), "Mesh3d::tangentialRelax");
    assignFromBufferAndSyncAttrs(g.buf, mutableData());
}

void Mesh3d::applyGeodesicDistanceAttributeImpl(Point3d sourcePoint, std::string attrName) {
    flushTransform();
    const std::size_t n = vertexCount();
    if (n == 0U || triangleCount() == 0U) return;
    std::vector<float> dists(n, 0.0f);
    checkStatus(sc_cgal_geodesic_distances_mesh3(
        mutableData().positions.data(), n, mutableData().indices.data(), triangleCount(),
        sourcePoint.x, sourcePoint.y, sourcePoint.z, dists.data()), "Mesh3d::geodesicDistanceAttribute");
    setAttributeImpl(MeshNamedAttribute{
        .name = std::move(attrName),
        .kind = MeshAttributeKind::Float,
        .data = std::move(dists),
    });
}

void Mesh3d::applySdfSegmentationImpl(std::uint32_t clusters, double smoothingLambda, std::string attrName) {
    flushTransform();
    const std::size_t n = vertexCount();
    if (n == 0U || triangleCount() == 0U) return;
    std::vector<float> segs(n, 0.0f);
    std::uint32_t nSegs = 0U;
    checkStatus(sc_cgal_sdf_segmentation_mesh3(
        mutableData().positions.data(), n, mutableData().indices.data(), triangleCount(),
        clusters, smoothingLambda, segs.data(), &nSegs), "Mesh3d::sdfSegmentation");
    setAttributeImpl(MeshNamedAttribute{
        .name = std::move(attrName),
        .kind = MeshAttributeKind::Float,
        .data = std::move(segs),
    });
}

bool Mesh3d::contains(Point3d pt) const {
    const auto pos = positions();
    std::uint8_t inside = 0U;
    double sd = 0.0;
    checkStatus(sc_cgal_signed_distance_mesh3(
        pos.data(), pos.size() / 3U, readData().indices.data(), triangleCount(),
        pt.x, pt.y, pt.z, &inside, &sd), "Mesh3d::contains");
    return inside != 0U;
}

double Mesh3d::signedDistance(Point3d pt) const {
    const auto pos = positions();
    std::uint8_t inside = 0U;
    double sd = 0.0;
    checkStatus(sc_cgal_signed_distance_mesh3(
        pos.data(), pos.size() / 3U, readData().indices.data(), triangleCount(),
        pt.x, pt.y, pt.z, &inside, &sd), "Mesh3d::signedDistance");
    return sd;
}

double Mesh3d::hausdorffDistance(const Mesh3d& other) const {
    const auto posA = positions();
    const auto posB = other.positions();
    double dist = 0.0;
    checkStatus(sc_cgal_hausdorff_distance_mesh3(
        posA.data(), posA.size() / 3U, readData().indices.data(), triangleCount(),
        posB.data(), posB.size() / 3U, other.indices().data(), other.triangleCount(),
        &dist), "Mesh3d::hausdorffDistance");
    return dist;
}

std::vector<Mesh3d> Mesh3d::extractComponents() const {
    const auto pos = positions();
    ScMeshListBuffer list{};
    struct ListGuard {
        ScMeshListBuffer* p;
        ~ListGuard() { sc_cgal_release_mesh_list(p); }
    } guard{&list};
    checkStatus(sc_cgal_split_components_mesh3(
        pos.data(), pos.size() / 3U, readData().indices.data(), triangleCount(), &list), "Mesh3d::extractComponents");
    std::vector<Mesh3d> out;
    out.reserve(static_cast<std::size_t>(list.count));
    for (std::uint64_t i = 0; i < list.count; ++i) {
        Mesh3d part{};
        assignFromBuffer(list.meshes[i], part.mutableData().positions, part.mutableData().indices);
        part.art_ = art_;
        out.push_back(std::move(part));
    }
    return out;
}

std::vector<Polyline3d> Mesh3d::extractSkeleton() const {
    const auto pos = positions();
    ScPolylineListBuffer list{};
    struct PolyGuard {
        ScPolylineListBuffer* p;
        ~PolyGuard() { sc_cgal_release_polyline_list(p); }
    } guard{&list};
    checkStatus(sc_cgal_extract_skeleton_mesh3(
        pos.data(), pos.size() / 3U, readData().indices.data(), triangleCount(), &list), "Mesh3d::extractSkeleton");
    std::vector<Polyline3d> out;
    out.reserve(static_cast<std::size_t>(list.polyline_count));
    for (std::uint64_t i = 0; i < list.polyline_count; ++i) {
        const std::uint64_t beg = list.polyline_offsets[i];
        const std::uint64_t end = list.polyline_offsets[i + 1U];
        std::vector<Point3d> pts;
        pts.reserve(static_cast<std::size_t>(end - beg));
        for (std::uint64_t k = beg; k < end; ++k) {
            pts.push_back({
                list.points_xyz[k * 3U + 0U],
                list.points_xyz[k * 3U + 1U],
                list.points_xyz[k * 3U + 2U],
            });
        }
        out.push_back(Polyline3d::fromPoints(std::move(pts)));
    }
    return out;
}

Brep3d Mesh3d::toBrep(double tolerance) const {
    return Brep3d::fromMesh(*this, tolerance);
}

Volume3d Mesh3d::toVolume(double voxelSize, VolumeFieldKind kind, double exteriorBand, double interiorBand) const {
    return Volume3d::fromMesh(*this, voxelSize, kind, exteriorBand, interiorBand);
}

void Mesh3d::exportTo(std::string_view filePath, GeometryExportFormat fmt) const {
    if (fmt == GeometryExportFormat::Step || fmt == GeometryExportFormat::Brep) {
        toBrep().exportTo(filePath, fmt);
        return;
    }
    std::uint8_t cgalFmt = 3; // OBJ
    if (fmt == GeometryExportFormat::Stl) cgalFmt = 2;
    else if (fmt == GeometryExportFormat::Ply) cgalFmt = 4;
    const auto pos = positions();
    const std::string path(filePath);
    checkStatus(sc_cgal_export_mesh3(pos.data(), pos.size() / 3U, readData().indices.data(), triangleCount(), path.c_str(), cgalFmt), "Mesh3d::exportTo");
}


// ============================================================================
// Generic Procedural Mesh3d UVs, Structural Primitives, Arrays, MeshBuilder & Noise
// ============================================================================

Mesh3d Mesh3d::beam(Point3d startMeters, Point3d endMeters, double radiusMeters, int segments, bool squareSection) {
    const double dx = endMeters.x - startMeters.x;
    const double dy = endMeters.y - startMeters.y;
    const double dz = endMeters.z - startMeters.z;
    const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (len < 1e-9) {
        return Mesh3d{};
    }
    const int segs = squareSection ? 4 : std::max(3, segments);
    const double r = std::max(1e-5, radiusMeters);
    const Point3d dir{dx / len, dy / len, dz / len};
    const Point3d ref = (std::abs(dir.y) < 0.95) ? Point3d{0.0, 1.0, 0.0} : Point3d{1.0, 0.0, 0.0};
    double ux = ref.y * dir.z - ref.z * dir.y;
    double uy = ref.z * dir.x - ref.x * dir.z;
    double uz = ref.x * dir.y - ref.y * dir.x;
    const double uLen = std::sqrt(ux * ux + uy * uy + uz * uz);
    ux /= uLen; uy /= uLen; uz /= uLen;
    const double vx = dir.y * uz - dir.z * uy;
    const double vy = dir.z * ux - dir.x * uz;
    const double vz = dir.x * uy - dir.y * ux;

    MeshBuilder b;
    const double angleOffset = squareSection ? (kPi * 0.25) : 0.0;
    const double radEff = squareSection ? (r * 1.4142135623730951) : r;
    const std::uint32_t c0 = b.addVertex(startMeters, {0.5, 0.5});
    const std::uint32_t c1 = b.addVertex(endMeters, {0.5, 0.5});
    std::vector<std::uint32_t> ring0(static_cast<std::size_t>(segs));
    std::vector<std::uint32_t> ring1(static_cast<std::size_t>(segs));
    for (int i = 0; i < segs; ++i) {
        const double u = static_cast<double>(i) / static_cast<double>(segs);
        const double a = angleOffset + 2.0 * kPi * u;
        const double ca = std::cos(a);
        const double sa = std::sin(a);
        const double rx = (ux * ca + vx * sa) * radEff;
        const double ry = (uy * ca + vy * sa) * radEff;
        const double rz = (uz * ca + vz * sa) * radEff;
        ring0[static_cast<std::size_t>(i)] = b.addVertex({startMeters.x + rx, startMeters.y + ry, startMeters.z + rz}, {u, 0.0});
        ring1[static_cast<std::size_t>(i)] = b.addVertex({endMeters.x + rx, endMeters.y + ry, endMeters.z + rz}, {u, len});
    }
    for (int i = 0; i < segs; ++i) {
        const std::size_t a = static_cast<std::size_t>(i);
        const std::size_t next = static_cast<std::size_t>((i + 1) % segs);
        b.addTriangle(c0, ring0[next], ring0[a]);
        b.addTriangle(c1, ring1[a], ring1[next]);
        b.addQuad(ring0[a], ring0[next], ring1[next], ring1[a]);
    }
    return b.build();
}

Mesh3d Mesh3d::loftProfiles(std::span<const std::vector<Point3d>> rings, bool closed) {
    if (rings.size() < 2U) {
        return Mesh3d{};
    }
    const std::size_t ringN = rings[0].size();
    if (ringN < 3U) {
        return Mesh3d{};
    }
    for (const auto& r : rings) {
        if (r.size() != ringN) {
            throw std::invalid_argument("Mesh3d::loftProfiles: all profile rings must have identical point counts");
        }
    }
    MeshBuilder b;
    std::vector<std::vector<std::uint32_t>> ids(rings.size(), std::vector<std::uint32_t>(ringN));
    for (std::size_t ri = 0; ri < rings.size(); ++ri) {
        const double v = static_cast<double>(ri) / static_cast<double>(rings.size() - 1U);
        for (std::size_t pi = 0; pi < ringN; ++pi) {
            const double u = static_cast<double>(pi) / static_cast<double>(ringN);
            ids[ri][pi] = b.addVertex(rings[ri][pi], {u, v});
        }
    }
    for (std::size_t ri = 0; ri + 1U < rings.size(); ++ri) {
        for (std::size_t pi = 0; pi < ringN; ++pi) {
            const std::size_t pn = (pi + 1U) % ringN;
            b.addQuad(ids[ri][pi], ids[ri][pn], ids[ri + 1U][pn], ids[ri + 1U][pi]);
        }
    }
    auto mesh=b.build();
    if (!closed) return mesh;

    // Concave profiles need constrained triangulation. A centroid fan can
    // leave the polygon, overlap the side walls and bridge a recess.
    auto& data=mesh.mutableData();
    const auto cap=[&](const std::vector<std::uint32_t>& ring) {
        const auto first=data.indices.size();
        data.indices.resize(first+3*(ring.size()-2));
        if (sc_art_triangulate_face3(data.positions.data(),ring.data(),ring.size(),
                                     data.indices.data()+first))
            throw std::invalid_argument("Mesh3d::loftProfiles: failed to triangulate end profile");
    };
    std::reverse(ids.front().begin(),ids.front().end());
    cap(ids.front());
    cap(ids.back());
    if (!mesh.isManifold())
        throw std::invalid_argument("Mesh3d::loftProfiles: profiles produce an invalid or intersecting shell");
    return std::move(mesh).orientOutward();
}

Mesh3d Mesh3d::arrayX(this Mesh3d self, std::uint32_t count, double stepMeters) {
    return std::move(self).arrayLinear(count, {stepMeters, 0.0, 0.0}, 1.0);
}

Mesh3d Mesh3d::arrayY(this Mesh3d self, std::uint32_t count, double stepMeters) {
    return std::move(self).arrayLinear(count, {0.0, stepMeters, 0.0}, 1.0);
}

Mesh3d Mesh3d::arrayZ(this Mesh3d self, std::uint32_t count, double stepMeters) {
    return std::move(self).arrayLinear(count, {0.0, 0.0, stepMeters}, 1.0);
}

Mesh3d Mesh3d::arrayGrid(this Mesh3d self, std::uint32_t nx, std::uint32_t ny, std::uint32_t nz, Point3d stepMeters) {
    if (nx > 1U) self = std::move(self).arrayX(nx, stepMeters.x);
    if (ny > 1U) self = std::move(self).arrayY(ny, stepMeters.y);
    if (nz > 1U) self = std::move(self).arrayZ(nz, stepMeters.z);
    return self;
}

Mesh3d Mesh3d::withUvs(this Mesh3d self, std::vector<float> uvs) {
    if (!uvs.empty() && uvs.size() != self.vertexCount() * 2U) {
        throw std::invalid_argument("Mesh3d::withUvs: uvs length must equal 2 * vertexCount");
    }
    self.mutableData().uvs = std::move(uvs);
    return self;
}

Mesh3d Mesh3d::flatShaded(this Mesh3d self) {
    self.flushTransform();
    const auto& src = self.readData();
    const std::size_t triCount = src.indices.size() / 3U;
    if (triCount == 0U) {
        return self;
    }
    const std::size_t srcVertCount = src.positions.size() / 3U;
    const bool hasColors = (src.vertexColors.size() >= srcVertCount * 4U);
    const bool hasUvs = (src.uvs.size() >= srcVertCount * 2U);

    MeshPayload next{};
    next.positions.reserve(triCount * 9U);
    next.indices.reserve(triCount * 3U);
    if (hasColors) next.vertexColors.reserve(triCount * 12U);
    if (hasUvs) next.uvs.reserve(triCount * 6U);

    // Preserve per-vertex MeshNamedAttribute channels across vertex unsharing
    struct AttrExpansion {
        std::size_t stride{1U};
        const MeshNamedAttribute* srcAttr{nullptr};
        MeshNamedAttribute dstAttr{};
    };
    std::vector<AttrExpansion> expandedAttrs;
    for (const auto& attr : src.attributes) {
        const std::size_t stride = (attr.kind == MeshAttributeKind::Float) ? 1U
                                 : (attr.kind == MeshAttributeKind::Float3) ? 3U : 4U;
        if (attr.data.size() == srcVertCount * stride) {
            AttrExpansion ex{};
            ex.stride = stride;
            ex.srcAttr = &attr;
            ex.dstAttr.name = attr.name;
            ex.dstAttr.kind = attr.kind;
            ex.dstAttr.data.reserve(src.indices.size() * stride);
            expandedAttrs.push_back(std::move(ex));
        }
    }

    for (std::size_t i = 0; i < src.indices.size(); ++i) {
        const std::uint32_t vi = src.indices[i];
        next.positions.push_back(src.positions[static_cast<std::size_t>(vi) * 3U + 0U]);
        next.positions.push_back(src.positions[static_cast<std::size_t>(vi) * 3U + 1U]);
        next.positions.push_back(src.positions[static_cast<std::size_t>(vi) * 3U + 2U]);
        if (hasColors) {
            const std::size_t ck = static_cast<std::size_t>(vi) * 4U;
            next.vertexColors.insert(next.vertexColors.end(), {src.vertexColors[ck], src.vertexColors[ck + 1U], src.vertexColors[ck + 2U], src.vertexColors[ck + 3U]});
        }
        if (hasUvs) {
            const std::size_t uk = static_cast<std::size_t>(vi) * 2U;
            next.uvs.insert(next.uvs.end(), {src.uvs[uk], src.uvs[uk + 1U]});
        }
        for (auto& ex : expandedAttrs) {
            const std::size_t ak = static_cast<std::size_t>(vi) * ex.stride;
            for (std::size_t s = 0; s < ex.stride; ++s) {
                ex.dstAttr.data.push_back(ex.srcAttr->data[ak + s]);
            }
        }
        next.indices.push_back(static_cast<std::uint32_t>(i));
    }
    for (auto& ex : expandedAttrs) {
        next.attributes.push_back(std::move(ex.dstAttr));
    }
    self.data_ = std::make_shared<MeshPayload>(std::move(next));
    return self;
}

Mesh3d Mesh3d::withPlanarUV(this Mesh3d self, double scaleU, double scaleV) {
    self.flushTransform();
    const auto& pos = self.readData().positions;
    const std::size_t vCount = pos.size() / 3U;
    std::vector<float> uvs(vCount * 2U, 0.0f);
    for (std::size_t i = 0; i < vCount; ++i) {
        uvs[i * 2U + 0U] = static_cast<float>(pos[i * 3U + 0U] * scaleU);
        uvs[i * 2U + 1U] = static_cast<float>(pos[i * 3U + 2U] * scaleV);
    }
    self.mutableData().uvs = std::move(uvs);
    return self;
}

Mesh3d Mesh3d::withBoxUV(this Mesh3d self, double scale) {
    self = std::move(self).flatShaded();
    const auto& pos = self.readData().positions;
    const auto& idx = self.readData().indices;
    const std::size_t vCount = pos.size() / 3U;
    std::vector<float> uvs(vCount * 2U, 0.0f);
    for (std::size_t t = 0; t + 2U < idx.size(); t += 3U) {
        const std::uint32_t i0 = idx[t], i1 = idx[t + 1U], i2 = idx[t + 2U];
        const double ax = pos[i0 * 3U], ay = pos[i0 * 3U + 1U], az = pos[i0 * 3U + 2U];
        const double bx = pos[i1 * 3U] - ax, by = pos[i1 * 3U + 1U] - ay, bz = pos[i1 * 3U + 2U] - az;
        const double cx = pos[i2 * 3U] - ax, cy = pos[i2 * 3U + 1U] - ay, cz = pos[i2 * 3U + 2U] - az;
        const double nx = std::abs(by * cz - bz * cy);
        const double ny = std::abs(bz * cx - bx * cz);
        const double nz = std::abs(bx * cy - by * cx);
        for (const std::uint32_t vi : {i0, i1, i2}) {
            const double px = pos[vi * 3U], py = pos[vi * 3U + 1U], pz = pos[vi * 3U + 2U];
            if (nx >= ny && nx >= nz) {
                uvs[vi * 2U + 0U] = static_cast<float>(pz * scale);
                uvs[vi * 2U + 1U] = static_cast<float>(py * scale);
            } else if (ny >= nx && ny >= nz) {
                uvs[vi * 2U + 0U] = static_cast<float>(px * scale);
                uvs[vi * 2U + 1U] = static_cast<float>(pz * scale);
            } else {
                uvs[vi * 2U + 0U] = static_cast<float>(px * scale);
                uvs[vi * 2U + 1U] = static_cast<float>(py * scale);
            }
        }
    }
    self.mutableData().uvs = std::move(uvs);
    return self;
}

Mesh3d Mesh3d::withSphericalUV(this Mesh3d self) {
    self.flushTransform();
    const auto b = self.bounds();
    const Point3d c = b.center();
    const auto& pos = self.readData().positions;
    const std::size_t vCount = pos.size() / 3U;
    std::vector<float> uvs(vCount * 2U, 0.0f);
    for (std::size_t i = 0; i < vCount; ++i) {
        const double dx = pos[i * 3U + 0U] - c.x;
        const double dy = pos[i * 3U + 1U] - c.y;
        const double dz = pos[i * 3U + 2U] - c.z;
        const double r = std::max(1e-9, std::sqrt(dx * dx + dy * dy + dz * dz));
        const double u = 0.5 + std::atan2(dz, dx) / (2.0 * kPi);
        const double v = 0.5 - std::asin(std::clamp(dy / r, -1.0, 1.0)) / kPi;
        uvs[i * 2U + 0U] = static_cast<float>(u);
        uvs[i * 2U + 1U] = static_cast<float>(v);
    }
    self.mutableData().uvs = std::move(uvs);
    return self;
}

Mesh3d Mesh3d::withCylindricalUV(this Mesh3d self, double heightScale) {
    self.flushTransform();
    const auto b = self.bounds();
    const Point3d c = b.center();
    const auto& pos = self.readData().positions;
    const std::size_t vCount = pos.size() / 3U;
    std::vector<float> uvs(vCount * 2U, 0.0f);
    for (std::size_t i = 0; i < vCount; ++i) {
        const double dx = pos[i * 3U + 0U] - c.x;
        const double dy = pos[i * 3U + 1U] - b.minimum.y;
        const double dz = pos[i * 3U + 2U] - c.z;
        const double u = 0.5 + std::atan2(dz, dx) / (2.0 * kPi);
        uvs[i * 2U + 0U] = static_cast<float>(u);
        uvs[i * 2U + 1U] = static_cast<float>(dy * heightScale);
    }
    self.mutableData().uvs = std::move(uvs);
    return self;
}

Volume3d Volume3d::fromField(std::uint32_t nx,
                             std::uint32_t ny,
                             std::uint32_t nz,
                             Point3d minMeters,
                             Point3d maxMeters,
                             std::function<float(Point3d)> densityFn,
                             VolumeFieldKind kind) {
    if (nx == 0U || ny == 0U || nz == 0U) {
        throw std::invalid_argument("Volume3d::fromField: dimensions must be positive");
    }
    const std::uint32_t w = nx;
    const std::uint32_t h = ny;
    const std::uint32_t d = nz;
    std::vector<float> field(static_cast<std::size_t>(w) * h * d, 0.0f);
    if (densityFn) {
        for (std::uint32_t z = 0; z < d; ++z) {
            const double fz = (static_cast<double>(z) + 0.5) / static_cast<double>(d);
            const double pz = minMeters.z + (maxMeters.z - minMeters.z) * fz;
            for (std::uint32_t y = 0; y < h; ++y) {
                const double fy = (static_cast<double>(y) + 0.5) / static_cast<double>(h);
                const double py = minMeters.y + (maxMeters.y - minMeters.y) * fy;
                for (std::uint32_t x = 0; x < w; ++x) {
                    const double fx = (static_cast<double>(x) + 0.5) / static_cast<double>(w);
                    const double px = minMeters.x + (maxMeters.x - minMeters.x) * fx;
                    const float val = densityFn({px, py, pz});
                    field[(static_cast<std::size_t>(z) * h + y) * w + x] = std::isfinite(val) ? val : 0.0f;
                }
            }
        }
    }
    return Volume3d::grid(w, h, d, minMeters, maxMeters, kind, std::move(field));
}

std::uint32_t MeshBuilder::addVertex(Point3d pos, Point2d uv, std::array<float, 4> rgba) {
    const std::uint32_t idx = static_cast<std::uint32_t>(positions_.size() / 3U);
    positions_.insert(positions_.end(), {pos.x, pos.y, pos.z});
    uvs_.insert(uvs_.end(), {static_cast<float>(uv.x), static_cast<float>(uv.y)});
    colors_.insert(colors_.end(), {rgba[0], rgba[1], rgba[2], rgba[3]});
    if (rgba[0] != 1.0f || rgba[1] != 1.0f || rgba[2] != 1.0f || rgba[3] != 1.0f) {
        hasCustomColors_ = true;
    }
    return idx;
}

void MeshBuilder::addTriangle(std::uint32_t a, std::uint32_t b, std::uint32_t c) {
    indices_.insert(indices_.end(), {a, b, c});
}

void MeshBuilder::addQuad(std::uint32_t a, std::uint32_t b, std::uint32_t c, std::uint32_t d) {
    indices_.insert(indices_.end(), {a, b, c, a, c, d});
}

void MeshBuilder::addBox(Point3d mnIn, Point3d mxIn, std::array<float, 4> rgba) {
    if (!std::isfinite(mnIn.x) || !std::isfinite(mnIn.y) || !std::isfinite(mnIn.z) ||
        !std::isfinite(mxIn.x) || !std::isfinite(mxIn.y) || !std::isfinite(mxIn.z)) {
        throw std::invalid_argument("MeshBuilder::addBox: bounds must be finite");
    }
    const Point3d mn{std::min(mnIn.x, mxIn.x), std::min(mnIn.y, mxIn.y), std::min(mnIn.z, mxIn.z)};
    const Point3d mx{std::max(mnIn.x, mxIn.x), std::max(mnIn.y, mxIn.y), std::max(mnIn.z, mxIn.z)};
    if (!(mx.x > mn.x && mx.y > mn.y && mx.z > mn.z)) {
        throw std::invalid_argument("MeshBuilder::addBox: box must have positive extent on all axes");
    }
    const std::array<Point3d, 8> c{{
        {mn.x, mn.y, mn.z}, {mx.x, mn.y, mn.z}, {mx.x, mx.y, mn.z}, {mn.x, mx.y, mn.z},
        {mn.x, mn.y, mx.z}, {mx.x, mn.y, mx.z}, {mx.x, mx.y, mx.z}, {mn.x, mx.y, mx.z},
    }};
    const std::array<std::array<std::size_t, 4>, 6> faces{{
        {0, 3, 2, 1}, {4, 5, 6, 7}, {0, 4, 7, 3},
        {1, 2, 6, 5}, {0, 1, 5, 4}, {3, 7, 6, 2},
    }};
    for (const auto& f : faces) {
        const std::uint32_t v0 = addVertex(c[f[0]], {0.0, 0.0}, rgba);
        const std::uint32_t v1 = addVertex(c[f[1]], {1.0, 0.0}, rgba);
        const std::uint32_t v2 = addVertex(c[f[2]], {1.0, 1.0}, rgba);
        const std::uint32_t v3 = addVertex(c[f[3]], {0.0, 1.0}, rgba);
        addQuad(v0, v1, v2, v3);
    }
}

void MeshBuilder::addBeam(Point3d startMeters, Point3d endMeters, double radiusMeters, int segments, std::array<float, 4> rgba) {
    const Mesh3d b = Mesh3d::beam(startMeters, endMeters, radiusMeters, segments, false);
    const auto bp = b.positions();
    const auto& bi = b.indices();
    const auto& buv = b.uvs();
    const std::uint32_t base = static_cast<std::uint32_t>(positions_.size() / 3U);
    const std::size_t vc = bp.size() / 3U;
    for (std::size_t i = 0; i < vc; ++i) {
        const Point2d uv = (buv.size() >= (i + 1U) * 2U) ? Point2d{buv[i * 2U], buv[i * 2U + 1U]} : Point2d{};
        (void)addVertex({bp[i * 3U], bp[i * 3U + 1U], bp[i * 3U + 2U]}, uv, rgba);
    }
    for (const std::uint32_t idx : bi) {
        indices_.push_back(base + idx);
    }
}

Mesh3d MeshBuilder::build() const {
    Mesh3d out = Mesh3d::fromRaw(positions_, indices_).withUvs(uvs_);
    if (hasCustomColors_) {
        out = std::move(out).withVertexColors(colors_);
    }
    return out;
}

double valueNoise3d(Point3d p) noexcept {
    auto hash3 = [](int ix, int iy, int iz) noexcept -> double {
        std::uint32_t h = static_cast<std::uint32_t>(ix) * 374761393U
                        + static_cast<std::uint32_t>(iy) * 668265263U
                        + static_cast<std::uint32_t>(iz) * 2147483647U;
        h = (h ^ (h >> 13U)) * 1274126177U;
        h ^= (h >> 16U);
        return static_cast<double>(h & 0x00FFFFFFU) / static_cast<double>(0x01000000U);
    };
    const int ix = static_cast<int>(std::floor(p.x));
    const int iy = static_cast<int>(std::floor(p.y));
    const int iz = static_cast<int>(std::floor(p.z));
    const double fx = p.x - static_cast<double>(ix);
    const double fy = p.y - static_cast<double>(iy);
    const double fz = p.z - static_cast<double>(iz);
    const double ux = fx * fx * (3.0 - 2.0 * fx);
    const double uy = fy * fy * (3.0 - 2.0 * fy);
    const double uz = fz * fz * (3.0 - 2.0 * fz);
    auto lerp = [](double a, double b, double t) noexcept { return a + (b - a) * t; };
    const double c000 = hash3(ix, iy, iz);
    const double c100 = hash3(ix + 1, iy, iz);
    const double c010 = hash3(ix, iy + 1, iz);
    const double c110 = hash3(ix + 1, iy + 1, iz);
    const double c001 = hash3(ix, iy, iz + 1);
    const double c101 = hash3(ix + 1, iy, iz + 1);
    const double c011 = hash3(ix, iy + 1, iz + 1);
    const double c111 = hash3(ix + 1, iy + 1, iz + 1);
    const double x00 = lerp(c000, c100, ux);
    const double x10 = lerp(c010, c110, ux);
    const double x01 = lerp(c001, c101, ux);
    const double x11 = lerp(c011, c111, ux);
    return lerp(lerp(x00, x10, uy), lerp(x01, x11, uy), uz);
}

double fbm3d(Point3d p, int octaves, double lacunarity, double gain) noexcept {
    double sum = 0.0;
    double amp = 0.5;
    double norm = 0.0;
    Point3d q = p;
    const int n = std::clamp(octaves, 1, 10);
    for (int i = 0; i < n; ++i) {
        sum += amp * valueNoise3d(q);
        norm += amp;
        q = {q.x * lacunarity, q.y * lacunarity, q.z * lacunarity};
        amp *= gain;
    }
    return (norm > 1e-9) ? (sum / norm) : 0.0;
}

} // namespace stucanvas::modeling
