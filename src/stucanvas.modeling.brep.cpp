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
// Brep3d Factories, Operators & Queries
// ============================================================================

std::uint32_t Brep3d::backendShapeId() const noexcept {
    return shape_ ? shape_->id : 0U;
}

Brep3d Brep3d::box(Point3d size, bool centered) {
    const double hx = 0.5 * size.x;
    const double hy = 0.5 * size.y;
    const double hz = 0.5 * size.z;
    return centered
        ? boxBounds({-hx, -hy, -hz}, {hx, hy, hz})
        : boxBounds({0.0, 0.0, 0.0}, size);
}

Brep3d Brep3d::boxBounds(Point3d minPt, Point3d maxPt) {
    std::uint32_t id = 0;
    checkStatus(sc_occt_shape_box(minPt.x, minPt.y, minPt.z, maxPt.x, maxPt.y, maxPt.z, &id), "Brep3d::boxBounds");
    return Brep3d(wrapOcctShape(id));
}

Brep3d Brep3d::sphere(double radius) {
    std::uint32_t id = 0;
    checkStatus(sc_occt_shape_sphere(0.0, 0.0, 0.0, radius, &id), "Brep3d::sphere");
    return Brep3d(wrapOcctShape(id));
}

Brep3d Brep3d::cylinder(double radius, double height, bool centered) {
    std::uint32_t id = 0;
    const double z0 = centered ? (-0.5 * height) : 0.0;
    checkStatus(sc_occt_shape_cylinder(0.0, 0.0, z0, radius, height, &id), "Brep3d::cylinder");
    return Brep3d(wrapOcctShape(id));
}

Brep3d Brep3d::cone(double radiusA, double radiusB, double height, bool centered) {
    std::uint32_t id = 0;
    const double z0 = centered ? (-0.5 * height) : 0.0;
    checkStatus(sc_occt_shape_cone(0.0, 0.0, z0, radiusA, radiusB, height, &id), "Brep3d::cone");
    return Brep3d(wrapOcctShape(id));
}

Brep3d Brep3d::torus(double majorRadius, double minorRadius) {
    std::uint32_t id = 0;
    checkStatus(sc_occt_shape_torus(0.0, 0.0, 0.0, majorRadius, minorRadius, &id), "Brep3d::torus");
    return Brep3d(wrapOcctShape(id));
}

Brep3d Brep3d::wedge(Point3d size, double ltx) {
    std::uint32_t id = 0;
    checkStatus(sc_occt_shape_wedge(size.x, size.y, size.z, ltx, &id), "Brep3d::wedge");
    return Brep3d(wrapOcctShape(id));
}

Brep3d Brep3d::screw(double length, double majorRadius, double minorRadius, double pitch, bool centered) {
    std::uint32_t id = 0;
    checkStatus(sc_occt_shape_screw(length, majorRadius, minorRadius, pitch, centered ? 1U : 0U, &id), "Brep3d::screw");
    return Brep3d(wrapOcctShape(id));
}

Brep3d Brep3d::platonic(PlatonicKind kind, double radius) {
    return Mesh3d::platonic(kind, radius).toBrep();
}

Brep3d Brep3d::patch(const Patch3d& p) {
    return Mesh3d::patch(p, 4, 4).toBrep();
}

Brep3d Brep3d::extrudeCircle(double radius, double height) {
    std::uint32_t id = 0;
    checkStatus(sc_occt_extrude_circle(0.0, 0.0, radius, height, &id), "Brep3d::extrudeCircle");
    return Brep3d(wrapOcctShape(id));
}

Brep3d Brep3d::extrudeRectangle(Rectangle2d rect, double height) {
    std::uint32_t id = 0;
    checkStatus(sc_occt_extrude_rectangle(rect.minimum.x, rect.minimum.y, rect.maximum.x, rect.maximum.y, height, &id), "Brep3d::extrudeRectangle");
    return Brep3d(wrapOcctShape(id));
}

Brep3d Brep3d::extrudePolygon(std::span<const Point2d> polygon, double height, bool centered) {
    std::vector<double> xy;
    xy.reserve(polygon.size() * 2U);
    for (const auto& p : polygon) {
        xy.push_back(p.x);
        xy.push_back(p.y);
    }
    std::uint32_t id = 0;
    checkStatus(sc_occt_extrude_polygon2(xy.data(), polygon.size(), height, centered ? 1U : 0U, &id), "Brep3d::extrudePolygon");
    return Brep3d(wrapOcctShape(id));
}

Brep3d Brep3d::revolveCircle(Point2d center, double radius, double angleDeg) {
    std::uint32_t id = 0;
    checkStatus(sc_occt_revolve_circle(center.x, center.y, radius, angleDeg * kDegToRad, &id), "Brep3d::revolveCircle");
    return Brep3d(wrapOcctShape(id));
}

Brep3d Brep3d::revolveRectangle(Rectangle2d rect, double angleDeg) {
    std::uint32_t id = 0;
    checkStatus(sc_occt_revolve_rectangle(rect.minimum.x, rect.minimum.y, rect.maximum.x, rect.maximum.y, angleDeg * kDegToRad, &id), "Brep3d::revolveRectangle");
    return Brep3d(wrapOcctShape(id));
}

Brep3d Brep3d::loftCircles(Point3d c0, double r0, Point3d c1, double r1) {
    std::uint32_t id = 0;
    checkStatus(sc_occt_loft_circles(c0.x, c0.y, c0.z, r0, c1.x, c1.y, c1.z, r1, &id), "Brep3d::loftCircles");
    return Brep3d(wrapOcctShape(id));
}

Brep3d Brep3d::loftRectangles(Rectangle2d r0, double z0, Rectangle2d r1, double z1) {
    std::uint32_t id = 0;
    checkStatus(sc_occt_loft_rectangles(r0.minimum.x, r0.minimum.y, r0.maximum.x, r0.maximum.y, z0,
                                        r1.minimum.x, r1.minimum.y, r1.maximum.x, r1.maximum.y, z1, &id), "Brep3d::loftRectangles");
    return Brep3d(wrapOcctShape(id));
}

Brep3d Brep3d::sweepCircle(Point3d p0, Point3d p1, double radius) {
    std::uint32_t id = 0;
    checkStatus(sc_occt_sweep_circle(p0.x, p0.y, p0.z, p1.x, p1.y, p1.z, radius, &id), "Brep3d::sweepCircle");
    return Brep3d(wrapOcctShape(id));
}

Brep3d Brep3d::pipe(std::span<const Point3d> spine, double radius) {
    std::vector<double> xyz;
    xyz.reserve(spine.size() * 3U);
    for (const auto& p : spine) {
        xyz.push_back(p.x);
        xyz.push_back(p.y);
        xyz.push_back(p.z);
    }
    std::uint32_t id = 0;
    checkStatus(sc_occt_pipe_bspline(xyz.data(), spine.size(), radius, &id), "Brep3d::pipe");
    return Brep3d(wrapOcctShape(id));
}

Brep3d Brep3d::helicalSweep(const Line3d& axis, std::span<const Point2d> profileRz, double pitch, double length) {
    std::vector<double> rz;
    rz.reserve(profileRz.size() * 2U);
    for (const auto& p : profileRz) {
        rz.push_back(p.x);
        rz.push_back(p.y);
    }
    std::uint32_t id = 0;
    checkStatus(sc_occt_helical_sweep(
        axis.origin.x, axis.origin.y, axis.origin.z,
        axis.direction.x, axis.direction.y, axis.direction.z,
        rz.data(), profileRz.size(), pitch, length, &id), "Brep3d::helicalSweep");
    return Brep3d(wrapOcctShape(id));
}

Brep3d Brep3d::compound(std::span<const Brep3d> parts) {
    std::vector<std::uint32_t> ids;
    ids.reserve(parts.size());
    for (const auto& p : parts) {
        if (!p.empty()) ids.push_back(p.backendShapeId());
    }
    std::uint32_t id = 0;
    if (ids.empty()) return {};
    checkStatus(sc_occt_compound(ids.data(), ids.size(), &id), "Brep3d::compound");
    return Brep3d(wrapOcctShape(id));
}

Brep3d Brep3d::hull(std::span<const Point3d> points) {
    std::vector<double> xyz;
    xyz.reserve(points.size() * 3U);
    for (const auto& p : points) {
        xyz.push_back(p.x);
        xyz.push_back(p.y);
        xyz.push_back(p.z);
    }
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_hull_mesh3(xyz.data(), points.size(), nullptr, 0, &g.buf), "Brep3d::hull");
    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    assignFromBuffer(g.buf, pos, idx);
    return Mesh3d::fromRaw(std::move(pos), std::move(idx)).toBrep();
}

Brep3d Brep3d::fromRaw(const RawBrep3dDesc& desc) {
    if (!desc.rawBrepAscii.empty()) {
        std::uint32_t id = 0;
        checkStatus(sc_occt_from_brep_string(desc.rawBrepAscii.data(), desc.rawBrepAscii.size(), &id),
                    "Brep3d::fromRaw(rawBrepAscii)");
        return Brep3d(wrapOcctShape(id));
    }

    std::vector<std::shared_ptr<const detail::OcctShapeHolder>> faceHolders;
    std::vector<std::uint32_t> faceIds;

    // Option 1: Indexed polyhedral N-gon faces
    if (!desc.faces.empty()) {
        if (desc.vertices.size() < 3U) {
            throw std::invalid_argument("Brep3d::fromRaw: vertices must contain at least 3 points for indexed faces");
        }
        for (const auto& face : desc.faces) {
            if (face.size() < 3U) {
                throw std::invalid_argument("Brep3d::fromRaw: each indexed face must have at least 3 vertex indices");
            }
            std::vector<double> loopXyz;
            loopXyz.reserve(face.size() * 3U);
            for (const std::uint32_t vi : face) {
                if (vi >= desc.vertices.size()) {
                    throw std::invalid_argument("Brep3d::fromRaw: face vertex index out of bounds");
                }
                const auto& p = desc.vertices[vi];
                loopXyz.push_back(p.x);
                loopXyz.push_back(p.y);
                loopXyz.push_back(p.z);
            }
            std::uint32_t fid = 0;
            checkStatus(sc_occt_make_planar_face(loopXyz.data(), face.size(), nullptr, nullptr, 0, &fid),
                        "Brep3d::fromRaw(indexed face)");
            faceHolders.push_back(wrapOcctShape(fid));
            faceIds.push_back(fid);
        }
    }

    // Option 2: Explicit planar-with-holes or raw NURBS surface faces
    for (const auto& sf : desc.surfaceFaces) {
        if (!sf.controlPoints.empty() && sf.uCount >= 2U && sf.vCount >= 2U) {
            const std::size_t expected = static_cast<std::size_t>(sf.uCount) * static_cast<std::size_t>(sf.vCount);
            if (sf.controlPoints.size() != expected) {
                throw std::invalid_argument("Brep3d::fromRaw: NURBS controlPoints count must equal uCount * vCount");
            }
            if (!sf.weights.empty() && sf.weights.size() != expected) {
                throw std::invalid_argument("Brep3d::fromRaw: NURBS weights count must equal uCount * vCount");
            }
            std::vector<double> ctrlXyz;
            ctrlXyz.reserve(expected * 3U);
            for (const auto& p : sf.controlPoints) {
                ctrlXyz.push_back(p.x);
                ctrlXyz.push_back(p.y);
                ctrlXyz.push_back(p.z);
            }
            std::uint32_t fid = 0;
            checkStatus(sc_occt_make_nurbs_face(
                            sf.uCount, sf.vCount, sf.uDegree, sf.vDegree,
                            ctrlXyz.data(), sf.weights.empty() ? nullptr : sf.weights.data(), &fid),
                        "Brep3d::fromRaw(NURBS face)");
            faceHolders.push_back(wrapOcctShape(fid));
            faceIds.push_back(fid);
        } else if (sf.outerLoop.size() >= 3U) {
            std::vector<double> outerXyz;
            outerXyz.reserve(sf.outerLoop.size() * 3U);
            for (const auto& p : sf.outerLoop) {
                outerXyz.push_back(p.x);
                outerXyz.push_back(p.y);
                outerXyz.push_back(p.z);
            }
            std::vector<double> holesXyz;
            std::vector<std::uint32_t> holeCounts;
            for (const auto& hole : sf.innerHoles) {
                if (hole.size() < 3U) {
                    throw std::invalid_argument("Brep3d::fromRaw: each inner hole loop must have at least 3 points");
                }
                holeCounts.push_back(static_cast<std::uint32_t>(hole.size()));
                for (const auto& p : hole) {
                    holesXyz.push_back(p.x);
                    holesXyz.push_back(p.y);
                    holesXyz.push_back(p.z);
                }
            }
            std::uint32_t fid = 0;
            checkStatus(sc_occt_make_planar_face(
                            outerXyz.data(), sf.outerLoop.size(),
                            holesXyz.empty() ? nullptr : holesXyz.data(),
                            holeCounts.empty() ? nullptr : holeCounts.data(),
                            holeCounts.size(), &fid),
                        "Brep3d::fromRaw(planar face)");
            faceHolders.push_back(wrapOcctShape(fid));
            faceIds.push_back(fid);
        } else {
            throw std::invalid_argument("Brep3d::fromRaw: surfaceFace must provide outerLoop (>=3 pts) or NURBS controlPoints");
        }
    }

    if (faceIds.empty()) {
        throw std::invalid_argument("Brep3d::fromRaw: provide indexed faces, surfaceFaces, or rawBrepAscii");
    }

    std::uint32_t outId = 0;
    checkStatus(sc_occt_sew_shapes(faceIds.data(), faceIds.size(), desc.sewTolerance,
                                   desc.makeSolid ? 1U : 0U, &outId),
                "Brep3d::fromRaw(sew)");
    return Brep3d(wrapOcctShape(outId));
}

Brep3d Brep3d::fromMesh(const Mesh3d& mesh, double tolerance) {
    const auto pos = mesh.positions();
    std::uint32_t id = 0;
    checkStatus(sc_occt_from_mesh(pos.data(), pos.size() / 3U, mesh.indices().data(), mesh.triangleCount(), tolerance, &id), "Brep3d::fromMesh");
    auto brep = Brep3d(wrapOcctShape(id));
    brep.art_ = mesh.art();
    return brep;
}

void Brep3d::applyTransformImpl(Point3d delta, Point3d eulerDeg, double uniformScale) {
    if (!shape_) return;
    std::uint32_t id = 0;
    checkStatus(sc_occt_transform(shape_->id, delta.x, delta.y, delta.z, eulerDeg.x, eulerDeg.y, eulerDeg.z, uniformScale, &id), "Brep3d::transform");
    shape_ = wrapOcctShape(id);
}

void Brep3d::applyRotateAroundImpl(const Line3d& axis, double angleDeg) {
    if (!shape_) return;
    std::uint32_t id = 0;
    checkStatus(sc_occt_rotate_around_axis(
        shape_->id,
        axis.origin.x, axis.origin.y, axis.origin.z,
        axis.direction.x, axis.direction.y, axis.direction.z,
        angleDeg, &id), "Brep3d::rotateAround");
    shape_ = wrapOcctShape(id);
}

void Brep3d::applyMirrorImpl(Point3d origin, Point3d normal) {
    if (!shape_) return;
    std::uint32_t id = 0;
    checkStatus(sc_occt_mirror(shape_->id, origin.x, origin.y, origin.z, normal.x, normal.y, normal.z, &id), "Brep3d::mirror");
    shape_ = wrapOcctShape(id);
}

void Brep3d::applyFilletImpl(double radius, BrepEdgeSelector sel) {
    if (!shape_) return;
    std::uint32_t id = 0;
    if (!sel) {
        checkStatus(sc_occt_fillet_all(shape_->id, radius, &id), "Brep3d::fillet");
    } else {
        checkStatus(sc_occt_fillet_selected(shape_->id, radius, occtEdgePredicateTrampoline, &sel, &id), "Brep3d::fillet");
    }
    shape_ = wrapOcctShape(id);
}

void Brep3d::applyChamferImpl(double distance, BrepEdgeSelector sel) {
    if (!shape_) return;
    std::uint32_t id = 0;
    if (!sel) {
        checkStatus(sc_occt_chamfer_all(shape_->id, distance, &id), "Brep3d::chamfer");
    } else {
        checkStatus(sc_occt_chamfer_selected(shape_->id, distance, occtEdgePredicateTrampoline, &sel, &id), "Brep3d::chamfer");
    }
    shape_ = wrapOcctShape(id);
}

void Brep3d::applyDraftImpl(BrepFaceSelector sel, const Line3d& pullAxis, double angleDeg) {
    if (!shape_) return;
    std::uint32_t id = 0;
    checkStatus(sc_occt_draft_selected(
        shape_->id,
        pullAxis.origin.x, pullAxis.origin.y, pullAxis.origin.z,
        pullAxis.direction.x, pullAxis.direction.y, pullAxis.direction.z,
        angleDeg * kDegToRad, sel ? occtFacePredicateTrampoline : nullptr, &sel, &id), "Brep3d::draft");
    shape_ = wrapOcctShape(id);
}

void Brep3d::applyShellImpl(BrepFaceSelector sel, double thickness) {
    if (!shape_) return;
    std::uint32_t id = 0;
    checkStatus(sc_occt_shell_selected(shape_->id, thickness, sel ? occtFacePredicateTrampoline : nullptr, &sel, &id), "Brep3d::shell");
    shape_ = wrapOcctShape(id);
}

void Brep3d::applyOffsetImpl(double offsetDist) {
    if (!shape_) return;
    std::uint32_t id = 0;
    checkStatus(sc_occt_offset_shape(shape_->id, offsetDist, &id), "Brep3d::offset");
    shape_ = wrapOcctShape(id);
}

void Brep3d::applySliceImpl(Plane3d plane) {
    if (!shape_) return;
    std::uint32_t id = 0;
    checkStatus(sc_occt_slice_plane(shape_->id, plane.origin.x, plane.origin.y, plane.origin.z,
                                    plane.normal.x, plane.normal.y, plane.normal.z, &id), "Brep3d::slice");
    shape_ = id ? wrapOcctShape(id) : nullptr;
}

void Brep3d::applyBooleanImpl(const Brep3d& other, BooleanOperation op, double fuzzyTol) {
    std::uint32_t id = 0;
    checkStatus(sc_occt_boolean(shape_->id, other.shape_->id, static_cast<std::uint8_t>(op), fuzzyTol, &id), "Brep3d::boolean");
    shape_ = id ? wrapOcctShape(id) : nullptr;
}

void Brep3d::applyArrayLinearImpl(std::uint32_t count, Point3d step) {
    if (!shape_) return;
    std::uint32_t id = 0;
    checkStatus(sc_occt_array_linear(shape_->id, count, step.x, step.y, step.z, &id), "Brep3d::arrayLinear");
    shape_ = wrapOcctShape(id);
}

void Brep3d::applyArrayRadialImpl(std::uint32_t count, const Line3d& axis, double totalAngleDeg) {
    if (!shape_) return;
    std::uint32_t id = 0;
    checkStatus(sc_occt_array_radial(
        shape_->id, count,
        axis.origin.x, axis.origin.y, axis.origin.z,
        axis.direction.x, axis.direction.y, axis.direction.z,
        totalAngleDeg * kDegToRad, &id), "Brep3d::arrayRadial");
    shape_ = wrapOcctShape(id);
}

Mesh3d Brep3d::tessellate(double linearTolerance, double angularTolerance) const {
    if (!shape_) return {};
    ScOcctMeshGuard g{};
    checkStatus(sc_occt_tessellate(shape_->id, linearTolerance, angularTolerance, &g.buf), "Brep3d::tessellate");
    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    assignFromOcctBuffer(g.buf, pos, idx);
    auto m = Mesh3d::fromRaw(std::move(pos), std::move(idx));
    if (art_.materialId != 0) m = std::move(m).withMaterial(art_.materialId);
    if (art_.vectorArtId != 0) m = std::move(m).withVectorArt(art_.vectorArtId);
    if (art_.customShaderArtId != 0) m = std::move(m).withCustomShader(art_.customShaderArtId);
    return m;
}

Volume3d Brep3d::toVolume(double voxelSize, VolumeFieldKind kind, double exteriorBand, double interiorBand) const {
    return tessellate().toVolume(voxelSize, kind, exteriorBand, interiorBand);
}

BrepShapeStats Brep3d::stats() const {
    if (!shape_) return {};
    BrepShapeStats s{};
    checkStatus(sc_occt_shape_stats(shape_->id, &s.solids, &s.shells, &s.faces, &s.edges), "Brep3d::stats");
    return s;
}

GeometryMetrics3d Brep3d::measure() const {
    if (!shape_) return {};
    GeometryMetrics3d m{};
    checkStatus(sc_occt_measure_shape(shape_->id, &m.volume, &m.surfaceArea), "Brep3d::measure");
    return m;
}

Plane3d Brep3d::tangentPlaneAt(Point3d pt) const {
    if (!shape_) return {};
    Plane3d out{};
    checkStatus(sc_occt_tangent_plane_at_point(
        shape_->id, pt.x, pt.y, pt.z,
        &out.origin.x, &out.origin.y, &out.origin.z,
        &out.normal.x, &out.normal.y, &out.normal.z), "Brep3d::tangentPlaneAt");
    return out;
}

Brep3d Brep3d::fromStep(std::string_view filePath) {
    const std::string path(filePath);
    std::uint32_t id = 0;
    checkStatus(sc_occt_import_step(path.c_str(), &id), "Brep3d::fromStep");
    return Brep3d(wrapOcctShape(id));
}

Brep3d Brep3d::fromBrep(std::string_view filePath) {
    const std::string path(filePath);
    std::uint32_t id = 0;
    checkStatus(sc_occt_import_brep(path.c_str(), &id), "Brep3d::fromBrep");
    return Brep3d(wrapOcctShape(id));
}

namespace {

std::string lowercaseExtension(std::string_view filePath) {
    const std::size_t slash = filePath.find_last_of("/\\");
    const std::size_t dot = filePath.find_last_of('.');
    if (dot == std::string_view::npos || (slash != std::string_view::npos && dot < slash)) {
        return {};
    }
    std::string ext(filePath.substr(dot));
    for (char& ch : ext) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return ext;
}

} // namespace

Brep3d Brep3d::importFrom(std::string_view filePath) {
    const std::string ext = lowercaseExtension(filePath);
    if (ext == ".brep" || ext == ".brp") {
        return fromBrep(filePath);
    }
    if (ext == ".step" || ext == ".stp") {
        return fromStep(filePath);
    }
    throw std::invalid_argument("Brep3d::importFrom: unsupported file extension (expected .step/.stp/.brep/.brp)");
}

void Brep3d::exportStep(std::string_view filePath) const {
    if (!shape_) return;
    const std::string path(filePath);
    checkStatus(sc_occt_export_step(shape_->id, path.c_str()), "Brep3d::exportStep");
}

void Brep3d::exportBrep(std::string_view filePath) const {
    if (!shape_) return;
    const std::string path(filePath);
    checkStatus(sc_occt_export_brep(shape_->id, path.c_str()), "Brep3d::exportBrep");
}

void Brep3d::exportTo(std::string_view filePath) const {
    const std::string ext = lowercaseExtension(filePath);
    if (ext == ".brep" || ext == ".brp") {
        exportBrep(filePath);
    } else if (ext == ".step" || ext == ".stp") {
        exportStep(filePath);
    } else if (ext == ".obj") {
        exportTo(filePath, GeometryExportFormat::Obj);
    } else if (ext == ".stl") {
        exportTo(filePath, GeometryExportFormat::Stl);
    } else if (ext == ".ply") {
        exportTo(filePath, GeometryExportFormat::Ply);
    } else {
        throw std::invalid_argument("Brep3d::exportTo: unsupported file extension (expected .step/.stp/.brep/.brp/.obj/.stl/.ply)");
    }
}

void Brep3d::exportTo(std::string_view filePath, GeometryExportFormat fmt) const {
    if (!shape_) return;
    switch (fmt) {
    case GeometryExportFormat::Step:
        exportStep(filePath);
        break;
    case GeometryExportFormat::Brep:
        exportBrep(filePath);
        break;
    case GeometryExportFormat::Obj:
    case GeometryExportFormat::Stl:
    case GeometryExportFormat::Ply:
        tessellate().exportTo(filePath, fmt);
        break;
    }
}


} // namespace stucanvas::modeling
