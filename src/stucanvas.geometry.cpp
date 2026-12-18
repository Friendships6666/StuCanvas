module;

#include "geometry_artistic_mesh_ops.h"
#include "geometry_backends.h"
#include "geometry_cgal_ops.h"
#include "geometry_manifold_ops.h"
#include "geometry_occt.h"
#include "geometry_openvdb_ops.h"

#include <stuplot/utils/interval.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

module stucanvas.geometry;

#include "geometry_svgx_ops.h"
#include "geometry_vector_path_ops.h"

namespace stucanvas::geometry {

namespace detail {
struct OcctShapeHolder {
    std::uint32_t id{0};
    ~OcctShapeHolder() {
        if (id != 0) {
            sc_occt_release_shape(id);
        }
    }
};
} // namespace detail

namespace {

constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kDegToRad = kPi / 180.0;

[[noreturn]] void throwBackendError(const char* op) {
    const char* err = sc_geometry_last_error();
    throw std::runtime_error(std::string(op) + ": " + (err && *err ? err : "backend error"));
}

void checkStatus(int rc, const char* op) {
    if (rc != 0) {
        throwBackendError(op);
    }
}

struct ScMeshGuard {
    ScMeshBuffer buf{};
    void (*releaser)(ScMeshBuffer*){nullptr};
    ~ScMeshGuard() {
        if (releaser) {
            releaser(&buf);
        }
    }
};

struct ScOcctMeshGuard {
    ScOcctMeshBuffer buf{};
    ~ScOcctMeshGuard() {
        sc_occt_release_mesh(&buf);
    }
};

struct ScPointListGuard {
    ScPointListBuffer buf{};
    void (*releaser)(ScPointListBuffer*){nullptr};
    ~ScPointListGuard() {
        if (releaser) {
            releaser(&buf);
        }
    }
};

void assignFromBuffer(const ScMeshBuffer& buf, std::vector<double>& positions, std::vector<std::uint32_t>& indices) {
    positions.assign(buf.positions_xyz, buf.positions_xyz + buf.vertex_count * 3U);
    indices.assign(buf.triangle_indices, buf.triangle_indices + buf.triangle_count * 3U);
}

void assignFromOcctBuffer(const ScOcctMeshBuffer& buf, std::vector<double>& positions, std::vector<std::uint32_t>& indices) {
    positions.assign(buf.positions_xyz, buf.positions_xyz + buf.vertex_count * 3U);
    indices.assign(buf.triangle_indices, buf.triangle_indices + buf.triangle_count * 3U);
}

Mat4d makeTranslationMat(Point3d d) noexcept {
    Mat4d r = Mat4d::identity();
    r.m[3] = d.x;
    r.m[7] = d.y;
    r.m[11] = d.z;
    return r;
}

Mat4d makeScaleMat(Point3d s) noexcept {
    Mat4d r = Mat4d::identity();
    r.m[0] = s.x;
    r.m[5] = s.y;
    r.m[10] = s.z;
    return r;
}

Mat4d makeEulerDegMat(Point3d eulerDeg) noexcept {
    const double rx = eulerDeg.x * kDegToRad;
    const double ry = eulerDeg.y * kDegToRad;
    const double rz = eulerDeg.z * kDegToRad;
    const double cx = std::cos(rx), sx = std::sin(rx);
    const double cy = std::cos(ry), sy = std::sin(ry);
    const double cz = std::cos(rz), sz = std::sin(rz);

    // Rz * Ry * Rx
    Mat4d r = Mat4d::identity();
    r.m[0] = cz * cy;
    r.m[1] = cz * sy * sx - sz * cx;
    r.m[2] = cz * sy * cx + sz * sx;
    r.m[4] = sz * cy;
    r.m[5] = sz * sy * sx + cz * cx;
    r.m[6] = sz * sy * cx - cz * sx;
    r.m[8] = -sy;
    r.m[9] = cy * sx;
    r.m[10] = cy * cx;
    return r;
}

std::shared_ptr<const detail::OcctShapeHolder> wrapOcctShape(std::uint32_t id) {
    if (id == 0) {
        throw std::runtime_error("OCCT returned null shape id");
    }
    auto holder = std::make_shared<detail::OcctShapeHolder>();
    holder->id = id;
    return holder;
}

std::vector<Point3d> computeVertexNormals(const std::vector<double>& pos, const std::vector<std::uint32_t>& idx) {
    const std::size_t vCount = pos.size() / 3U;
    std::vector<Point3d> normals(vCount, {0.0, 0.0, 0.0});
    for (std::size_t i = 0; i + 2 < idx.size(); i += 3) {
        const std::uint32_t i0 = idx[i];
        const std::uint32_t i1 = idx[i + 1];
        const std::uint32_t i2 = idx[i + 2];
        if (i0 >= vCount || i1 >= vCount || i2 >= vCount) continue;
        const Point3d p0{pos[i0 * 3], pos[i0 * 3 + 1], pos[i0 * 3 + 2]};
        const Point3d p1{pos[i1 * 3], pos[i1 * 3 + 1], pos[i1 * 3 + 2]};
        const Point3d p2{pos[i2 * 3], pos[i2 * 3 + 1], pos[i2 * 3 + 2]};
        const Point3d e1{p1.x - p0.x, p1.y - p0.y, p1.z - p0.z};
        const Point3d e2{p2.x - p0.x, p2.y - p0.y, p2.z - p0.z};
        const Point3d fn{
            e1.y * e2.z - e1.z * e2.y,
            e1.z * e2.x - e1.x * e2.z,
            e1.x * e2.y - e1.y * e2.x
        };
        for (const std::uint32_t vi : {i0, i1, i2}) {
            normals[vi].x += fn.x;
            normals[vi].y += fn.y;
            normals[vi].z += fn.z;
        }
    }
    for (auto& n : normals) {
        const double l = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
        if (l > 1e-15) {
            n.x /= l;
            n.y /= l;
            n.z /= l;
        } else {
            n = {0.0, 1.0, 0.0};
        }
    }
    return normals;
}

std::vector<double> computeVertexWeights(const MeshVertexSelector& sel,
                                         const std::vector<double>& pos,
                                         const std::vector<std::uint32_t>& idx) {
    const std::size_t vCount = pos.size() / 3U;
    if (!sel) {
        return std::vector<double>(vCount, 1.0);
    }
    const auto normals = computeVertexNormals(pos, idx);
    std::vector<double> weights(vCount, 0.0);
    for (std::size_t i = 0; i < vCount; ++i) {
        const MeshVertexSample sample{
            .index = static_cast<std::uint32_t>(i),
            .position = {pos[i * 3], pos[i * 3 + 1], pos[i * 3 + 2]},
            .normal = normals[i],
        };
        weights[i] = sel.eval(sample);
    }
    return weights;
}

std::vector<std::uint8_t> computeFaceMask(const MeshFaceSelector& sel,
                                          const std::vector<double>& pos,
                                          const std::vector<std::uint32_t>& idx) {
    if (!sel) return {};
    const std::size_t fCount = idx.size() / 3U;
    const std::size_t vCount = pos.size() / 3U;
    std::vector<std::uint8_t> mask(fCount, 0);
    for (std::size_t f = 0; f < fCount; ++f) {
        const std::uint32_t i0 = idx[f * 3], i1 = idx[f * 3 + 1], i2 = idx[f * 3 + 2];
        if (i0 >= vCount || i1 >= vCount || i2 >= vCount) continue;
        const Point3d p0{pos[i0 * 3], pos[i0 * 3 + 1], pos[i0 * 3 + 2]};
        const Point3d p1{pos[i1 * 3], pos[i1 * 3 + 1], pos[i1 * 3 + 2]};
        const Point3d p2{pos[i2 * 3], pos[i2 * 3 + 1], pos[i2 * 3 + 2]};
        const Point3d e1{p1.x - p0.x, p1.y - p0.y, p1.z - p0.z};
        const Point3d e2{p2.x - p0.x, p2.y - p0.y, p2.z - p0.z};
        Point3d fn{
            e1.y * e2.z - e1.z * e2.y,
            e1.z * e2.x - e1.x * e2.z,
            e1.x * e2.y - e1.y * e2.x
        };
        const double dblArea = std::sqrt(fn.x * fn.x + fn.y * fn.y + fn.z * fn.z);
        if (dblArea > 1e-15) {
            fn.x /= dblArea;
            fn.y /= dblArea;
            fn.z /= dblArea;
        }
        const MeshFaceSample sample{
            .index = static_cast<std::uint32_t>(f),
            .center = {(p0.x + p1.x + p2.x) / 3.0, (p0.y + p1.y + p2.y) / 3.0, (p0.z + p1.z + p2.z) / 3.0},
            .normal = fn,
            .area = 0.5 * dblArea,
        };
        if (sel.test(sample)) mask[f] = 1;
    }
    return mask;
}

std::vector<std::uint8_t> computeEdgeFaceMask(const MeshEdgeSelector& sel,
                                              const std::vector<double>& pos,
                                              const std::vector<std::uint32_t>& idx) {
    if (!sel) return {};
    const std::size_t fCount = idx.size() / 3U;
    const std::size_t vCount = pos.size() / 3U;
    std::vector<std::uint8_t> mask(fCount, 0);
    for (std::size_t f = 0; f < fCount; ++f) {
        for (int e = 0; e < 3; ++e) {
            const std::uint32_t a = idx[f * 3 + static_cast<std::size_t>(e)];
            const std::uint32_t b = idx[f * 3 + static_cast<std::size_t>((e + 1) % 3)];
            if (a >= vCount || b >= vCount) continue;
            const Point3d p0{pos[a * 3], pos[a * 3 + 1], pos[a * 3 + 2]};
            const Point3d p1{pos[b * 3], pos[b * 3 + 1], pos[b * 3 + 2]};
            const double dx = p1.x - p0.x, dy = p1.y - p0.y, dz = p1.z - p0.z;
            const MeshEdgeSample sample{
                .v0 = a,
                .v1 = b,
                .p0 = p0,
                .p1 = p1,
                .midpoint = {0.5 * (p0.x + p1.x), 0.5 * (p0.y + p1.y), 0.5 * (p0.z + p1.z)},
                .length = std::sqrt(dx * dx + dy * dy + dz * dz),
            };
            if (sel.test(sample)) {
                mask[f] = 1;
                break;
            }
        }
    }
    return mask;
}

bool occtEdgePredicateTrampoline(std::uint32_t index,
                                 double x0, double y0, double z0,
                                 double xm, double ym, double zm,
                                 double x1, double y1, double z1,
                                 double length, void* userData) {
    const auto* sel = static_cast<const BrepEdgeSelector*>(userData);
    return sel->test(BrepEdgeSample{
        .index = index,
        .start = {x0, y0, z0},
        .midpoint = {xm, ym, zm},
        .end = {x1, y1, z1},
        .length = length,
    });
}

bool occtFacePredicateTrampoline(std::uint32_t index,
                                 double cx, double cy, double cz,
                                 double nx, double ny, double nz,
                                 double area, void* userData) {
    const auto* sel = static_cast<const BrepFaceSelector*>(userData);
    return sel->test(BrepFaceSample{
        .index = index,
        .center = {cx, cy, cz},
        .normal = {nx, ny, nz},
        .area = area,
    });
}

detail::VdbDenseVolume toVdbDense(const Volume3d& v) {
    detail::VdbDenseVolume out;
    out.width = v.width();
    out.height = v.height();
    out.depth = v.depth();
    out.boundsMin[0] = v.boundsMin().x;
    out.boundsMin[1] = v.boundsMin().y;
    out.boundsMin[2] = v.boundsMin().z;
    out.boundsMax[0] = v.boundsMax().x;
    out.boundsMax[1] = v.boundsMax().y;
    out.boundsMax[2] = v.boundsMax().z;
    out.voxelSize = v.voxelSize();
    out.kind = v.fieldKind() == VolumeFieldKind::LevelSet
                   ? detail::VdbFieldKind::LevelSet
                   : detail::VdbFieldKind::Fog;
    out.density = v.density();
    out.temperature = v.temperature();
    out.flame = v.flame();
    return out;
}

Volume3d fromVdbDense(const detail::VdbDenseVolume& in, ArtBinding art = {}) {
    auto kind = in.kind == detail::VdbFieldKind::LevelSet
                    ? VolumeFieldKind::LevelSet
                    : VolumeFieldKind::Fog;
    auto v = Volume3d::grid(
        in.width, in.height, in.depth,
        {in.boundsMin[0], in.boundsMin[1], in.boundsMin[2]},
        {in.boundsMax[0], in.boundsMax[1], in.boundsMax[2]},
        kind,
        in.density,
        in.temperature,
        in.flame);
    if (art.materialId != 0) {
        v = std::move(v).withMaterial(art.materialId);
    }
    if (art.customShaderArtId != 0) {
        v = std::move(v).withCustomShader(art.customShaderArtId);
    }
    return v;
}

} // namespace

// ============================================================================
// Mat4d
// ============================================================================

bool Mat4d::isIdentity() const noexcept {
    constexpr std::array<double, 16> kIdent{
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0
    };
    for (std::size_t i = 0; i < 16; ++i) {
        if (std::abs(m[i] - kIdent[i]) > 1e-12) {
            return false;
        }
    }
    return true;
}

Point3d Mat4d::transformPoint(Point3d p) const noexcept {
    const double x = m[0] * p.x + m[1] * p.y + m[2] * p.z + m[3];
    const double y = m[4] * p.x + m[5] * p.y + m[6] * p.z + m[7];
    const double z = m[8] * p.x + m[9] * p.y + m[10] * p.z + m[11];
    const double w = m[12] * p.x + m[13] * p.y + m[14] * p.z + m[15];
    if (std::abs(w - 1.0) > 1e-12 && std::abs(w) > 1e-15) {
        return {x / w, y / w, z / w};
    }
    return {x, y, z};
}

Point3d Mat4d::transformVector(Point3d v) const noexcept {
    return {
        m[0] * v.x + m[1] * v.y + m[2] * v.z,
        m[4] * v.x + m[5] * v.y + m[6] * v.z,
        m[8] * v.x + m[9] * v.y + m[10] * v.z
    };
}

Mat4d Mat4d::operator*(const Mat4d& rhs) const noexcept {
    Mat4d out{};
    for (std::size_t r = 0; r < 4; ++r) {
        for (std::size_t c = 0; c < 4; ++c) {
            double sum = 0.0;
            for (std::size_t k = 0; k < 4; ++k) {
                sum += m[r * 4 + k] * rhs.m[k * 4 + c];
            }
            out.m[r * 4 + c] = sum;
        }
    }
    return out;
}

// ============================================================================
// Mesh3d Factories
// ============================================================================

Mesh3d Mesh3d::box(Point3d size, bool centered) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_primitive_cube(size.x, size.y, size.z, centered ? 1 : 0, &g.buf), "Mesh3d::box");
    assignFromBuffer(g.buf, out.positions_, out.indices_);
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
    assignFromBuffer(g.buf, out.positions_, out.indices_);
    return out;
}

Mesh3d Mesh3d::cylinder(double radius, double height, int segments, bool centered) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_primitive_cylinder(height, radius, radius, segments, centered ? 1 : 0, &g.buf), "Mesh3d::cylinder");
    assignFromBuffer(g.buf, out.positions_, out.indices_);
    return out;
}

Mesh3d Mesh3d::cone(double radiusA, double radiusB, double height, int segments, bool centered) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_primitive_cylinder(height, radiusA, radiusB, segments, centered ? 1 : 0, &g.buf), "Mesh3d::cone");
    assignFromBuffer(g.buf, out.positions_, out.indices_);
    return out;
}

Mesh3d Mesh3d::torus(double majorRadius, double minorRadius, int segments) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_primitive_torus(majorRadius, minorRadius, segments, &g.buf), "Mesh3d::torus");
    assignFromBuffer(g.buf, out.positions_, out.indices_);
    return out;
}

Mesh3d Mesh3d::wedge(Point3d size, double ltx) {
    return Brep3d::wedge(size, ltx).tessellate();
}

Mesh3d Mesh3d::screw(double length, double majorRadius, double minorRadius, double pitch, int segments, bool centered) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_primitive_screw(length, majorRadius, minorRadius, pitch, segments, centered ? 1 : 0, &g.buf), "Mesh3d::screw");
    assignFromBuffer(g.buf, out.positions_, out.indices_);
    return out;
}

Mesh3d Mesh3d::icosphere(double radius, int subdivisions) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_icosphere_mesh3(radius, static_cast<std::uint32_t>(std::max(0, subdivisions)), 0.0, 0.0, 0.0, &g.buf), "Mesh3d::icosphere");
    assignFromBuffer(g.buf, out.positions_, out.indices_);
    return out;
}

Mesh3d Mesh3d::grid(double sizeX, double sizeY, int segX, int segY) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_grid_mesh3(sizeX, sizeY, static_cast<std::uint32_t>(std::max(1, segX)), static_cast<std::uint32_t>(std::max(1, segY)), &g.buf), "Mesh3d::grid");
    assignFromBuffer(g.buf, out.positions_, out.indices_);
    return out;
}

Mesh3d Mesh3d::capsule(double radius, double height, int segments) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_capsule_mesh3(radius, height, static_cast<std::uint32_t>(std::max(4, segments)), 2U, &g.buf), "Mesh3d::capsule");
    assignFromBuffer(g.buf, out.positions_, out.indices_);
    return out;
}

Mesh3d Mesh3d::platonic(PlatonicKind kind, double radius) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_platonic_mesh3(static_cast<std::uint8_t>(kind), radius, 0.0, 0.0, 0.0, &g.buf), "Mesh3d::platonic");
    assignFromBuffer(g.buf, out.positions_, out.indices_);
    return out;
}

Mesh3d Mesh3d::patch(const Patch3d& p, int uSeg, int vSeg) {
    const int nu = std::max(1, uSeg);
    const int nv = std::max(1, vSeg);
    Mesh3d out;
    out.positions_.reserve(static_cast<std::size_t>((nu + 1) * (nv + 1)) * 3U);
    out.indices_.reserve(static_cast<std::size_t>(nu * nv) * 6U);
    for (int iv = 0; iv <= nv; ++iv) {
        const double v = static_cast<double>(iv) / static_cast<double>(nv);
        for (int iu = 0; iu <= nu; ++iu) {
            const double u = static_cast<double>(iu) / static_cast<double>(nu);
            const double w0 = (1.0 - u) * (1.0 - v);
            const double w1 = u * (1.0 - v);
            const double w2 = u * v;
            const double w3 = (1.0 - u) * v;
            out.positions_.push_back(w0 * p.p0.x + w1 * p.p1.x + w2 * p.p2.x + w3 * p.p3.x);
            out.positions_.push_back(w0 * p.p0.y + w1 * p.p1.y + w2 * p.p2.y + w3 * p.p3.y);
            out.positions_.push_back(w0 * p.p0.z + w1 * p.p1.z + w2 * p.p2.z + w3 * p.p3.z);
        }
    }
    const std::uint32_t stride = static_cast<std::uint32_t>(nu + 1);
    for (int iv = 0; iv < nv; ++iv) {
        for (int iu = 0; iu < nu; ++iu) {
            const std::uint32_t a = static_cast<std::uint32_t>(iv) * stride + static_cast<std::uint32_t>(iu);
            const std::uint32_t b = a + 1;
            const std::uint32_t c = a + stride;
            const std::uint32_t d = c + 1;
            out.indices_.push_back(a); out.indices_.push_back(b); out.indices_.push_back(d);
            out.indices_.push_back(a); out.indices_.push_back(d); out.indices_.push_back(c);
        }
    }
    return out;
}

Mesh3d Mesh3d::fromRaw(std::vector<double> positionsXyz, std::vector<std::uint32_t> triangleIndices) {
    Mesh3d out;
    out.positions_ = std::move(positionsXyz);
    out.indices_ = std::move(triangleIndices);
    return out;
}

Mesh3d Mesh3d::fromRaw(std::span<const Point3d> positions, std::span<const std::uint32_t> triangleIndices) {
    Mesh3d out;
    out.positions_.reserve(positions.size() * 3U);
    for (const auto& p : positions) {
        out.positions_.push_back(p.x);
        out.positions_.push_back(p.y);
        out.positions_.push_back(p.z);
    }
    out.indices_.assign(triangleIndices.begin(), triangleIndices.end());
    return out;
}

Mesh3d Mesh3d::fromImplicit(const ScalarImplicit3DFunc& fn, Point3d boundsMin, Point3d boundsMax, int resolution) {
    struct Ctx { const ScalarImplicit3DFunc* fn; };
    Ctx ctx{&fn};
    auto eval = [](double x, double y, double z, void* u) -> double {
        return (*static_cast<Ctx*>(u)->fn)(x, y, z);
    };
    const double span = std::max({boundsMax.x - boundsMin.x, boundsMax.y - boundsMin.y, boundsMax.z - boundsMin.z});
    const double edgeLen = std::max(1e-4, span / static_cast<double>(std::max(4, resolution)));
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_implicit_surface_mesh3(
        eval, &ctx,
        boundsMin.x, boundsMax.x, boundsMin.y, boundsMax.y, boundsMin.z, boundsMax.z,
        edgeLen, 0.0, 1e-4, &g.buf), "Mesh3d::fromImplicit(scalar)");
    assignFromBuffer(g.buf, out.positions_, out.indices_);
    return out;
}

Mesh3d Mesh3d::fromImplicit(const ImplicitPlot3DFunc& fn, Point3d boundsMin, Point3d boundsMax, int resolution) {
    ScalarImplicit3DFunc scalarFn = [fn](double x, double y, double z) -> double {
        const auto iv = fn(
            PlotInterval{StuPlot::Interval<double>{x, x}},
            PlotInterval{StuPlot::Interval<double>{y, y}},
            PlotInterval{StuPlot::Interval<double>{z, z}});
        if (iv.intervals.empty()) return 1.0;
        const auto& b = iv.intervals.front();
        return 0.5 * (b.lower + b.upper);
    };
    return fromImplicit(scalarFn, boundsMin, boundsMax, resolution);
}

Mesh3d Mesh3d::fromParametric(const ScalarParametric3DFunc& fn, double uMin, double uMax, double vMin, double vMax, int uSeg, int vSeg) {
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
    assignFromOcctBuffer(g.buf, out.positions_, out.indices_);
    return out;
}

Mesh3d Mesh3d::extrudeCircle(double radius, double height, int segments) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_extrude_circle(radius, height, segments, &g.buf), "Mesh3d::extrudeCircle");
    assignFromBuffer(g.buf, out.positions_, out.indices_);
    return out;
}

Mesh3d Mesh3d::extrudeRectangle(double sizeX, double sizeY, double height, bool centered) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_extrude_square(sizeX, sizeY, height, centered ? 1 : 0, &g.buf), "Mesh3d::extrudeRectangle");
    assignFromBuffer(g.buf, out.positions_, out.indices_);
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
    assignFromBuffer(g.buf, out.positions_, out.indices_);
    return out;
}

Mesh3d Mesh3d::revolveCircle(Point2d center, double radius, double angleDeg, int segments) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_revolve_circle(center.x, center.y, radius, segments, angleDeg, &g.buf), "Mesh3d::revolveCircle");
    assignFromBuffer(g.buf, out.positions_, out.indices_);
    return out;
}

Mesh3d Mesh3d::revolveRectangle(Rectangle2d rect, double angleDeg, int segments) {
    Mesh3d out;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_revolve_rectangle(rect.minimum.x, rect.minimum.y, rect.maximum.x, rect.maximum.y, segments, angleDeg, &g.buf), "Mesh3d::revolveRectangle");
    assignFromBuffer(g.buf, out.positions_, out.indices_);
    return out;
}

Mesh3d Mesh3d::loftCircles(Point3d c0, double r0, Point3d c1, double r1, int segments) {
    return Brep3d::loftCircles(c0, r0, c1, r1).tessellate(0.01, std::max(0.05, 6.28318530718 / std::max(8, segments)));
}

Mesh3d Mesh3d::loftRectangles(Rectangle2d r0, double z0, Rectangle2d r1, double z1) {
    return Brep3d::loftRectangles(r0, z0, r1, z1).tessellate();
}

Mesh3d Mesh3d::sweepCircle(Point3d p0, Point3d p1, double radius, int segments) {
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
    Mat4d mat{
        xAxis.x, yAxis.x, dir.x, p0.x,
        xAxis.y, yAxis.y, dir.y, p0.y,
        xAxis.z, yAxis.z, dir.z, p0.z,
        0.0, 0.0, 0.0, 1.0
    };
    return cylinder(radius, len, segments, false).transform(mat);
}

Mesh3d Mesh3d::pipe(std::span<const Point3d> spine, double radius, int segments) {
    return Brep3d::pipe(spine, radius).tessellate(0.01, std::max(0.05, 6.28318530718 / std::max(8, segments)));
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
    assignFromBuffer(g.buf, out.positions_, out.indices_);
    return out;
}

Mesh3d Mesh3d::triangulate3d(std::span<const Point3d> polygon) {
    if (polygon.size() < 3) return {};
    const Point3d o = polygon[0];
    Point3d u{polygon[1].x - o.x, polygon[1].y - o.y, polygon[1].z - o.z};
    const double uLen = std::sqrt(u.x * u.x + u.y * u.y + u.z * u.z);
    if (uLen <= 1e-12) return {};
    u.x /= uLen; u.y /= uLen; u.z /= uLen;
    Point3d n{0.0, 0.0, 1.0};
    for (std::size_t i = 2; i < polygon.size(); ++i) {
        const Point3d d{polygon[i].x - o.x, polygon[i].y - o.y, polygon[i].z - o.z};
        const Point3d c{u.y * d.z - u.z * d.y, u.z * d.x - u.x * d.z, u.x * d.y - u.y * d.x};
        const double cLen = std::sqrt(c.x * c.x + c.y * c.y + c.z * c.z);
        if (cLen > 1e-12) {
            n = {c.x / cLen, c.y / cLen, c.z / cLen};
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
    for (std::size_t i = 0; i + 2 < out.positions_.size(); i += 3) {
        const double px = out.positions_[i];
        const double py = out.positions_[i + 1];
        out.positions_[i] = o.x + px * u.x + py * v.x;
        out.positions_[i + 1] = o.y + px * u.y + py * v.y;
        out.positions_[i + 2] = o.z + px * u.z + py * v.z;
    }
    return out;
}

Mesh3d Mesh3d::merge(std::span<const Mesh3d> meshes) {
    Mesh3d out;
    for (const auto& m : meshes) {
        if (m.empty()) continue;
        const auto pos = m.positions();
        const std::uint32_t baseVertex = static_cast<std::uint32_t>(out.positions_.size() / 3U);
        out.positions_.insert(out.positions_.end(), pos.begin(), pos.end());
        out.indices_.reserve(out.indices_.size() + m.indices_.size());
        for (const std::uint32_t idx : m.indices_) {
            out.indices_.push_back(baseVertex + idx);
        }
    }
    return out;
}

// ============================================================================
// Mesh3d Chained Operators & Pending Transform
// ============================================================================

void Mesh3d::flushTransform() {
    if (pendingTransform_.isIdentity()) {
        return;
    }
    for (std::size_t i = 0; i + 2 < positions_.size(); i += 3) {
        const Point3d tp = pendingTransform_.transformPoint({positions_[i], positions_[i + 1], positions_[i + 2]});
        positions_[i] = tp.x;
        positions_[i + 1] = tp.y;
        positions_[i + 2] = tp.z;
    }
    pendingTransform_ = Mat4d::identity();
}

std::vector<double> Mesh3d::positions() const {
    if (pendingTransform_.isIdentity()) {
        return positions_;
    }
    std::vector<double> out = positions_;
    for (std::size_t i = 0; i + 2 < out.size(); i += 3) {
        const Point3d tp = pendingTransform_.transformPoint({out[i], out[i + 1], out[i + 2]});
        out[i] = tp.x;
        out[i + 1] = tp.y;
        out[i + 2] = tp.z;
    }
    return out;
}

void Mesh3d::applyTranslateImpl(Point3d delta) {
    pendingTransform_ = makeTranslationMat(delta) * pendingTransform_;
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
    Mat4d m{};
    m.m = {
        u.x, v.x, w.x, axis.origin.x,
        u.y, v.y, w.y, axis.origin.y,
        u.z, v.z, w.z, axis.origin.z,
        0.0, 0.0, 0.0, 1.0,
    };
    return m;
}

Mat4d makeWorldToAxis(const Line3d& axis) noexcept {
    const Mat4d a2w = makeAxisToWorld(axis);
    Mat4d inv{};
    const double ox = a2w.m[3], oy = a2w.m[7], oz = a2w.m[11];
    inv.m = {
        a2w.m[0], a2w.m[4], a2w.m[8],  -(a2w.m[0] * ox + a2w.m[4] * oy + a2w.m[8]  * oz),
        a2w.m[1], a2w.m[5], a2w.m[9],  -(a2w.m[1] * ox + a2w.m[5] * oy + a2w.m[9]  * oz),
        a2w.m[2], a2w.m[6], a2w.m[10], -(a2w.m[2] * ox + a2w.m[6] * oy + a2w.m[10] * oz),
        0.0,      0.0,      0.0,       1.0,
    };
    return inv;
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
    Mat4d rot{};
    rot.m = {
        t * kx * kx + c,      t * kx * ky - kz * s, t * kx * kz + ky * s, 0.0,
        t * kx * ky + kz * s, t * ky * ky + c,      t * ky * kz - kx * s, 0.0,
        t * kx * kz - ky * s, t * ky * kz + kx * s, t * kz * kz + c,      0.0,
        0.0,                  0.0,                  0.0,                  1.0,
    };
    return makeTranslationMat(axis.origin) * rot *
           makeTranslationMat({-axis.origin.x, -axis.origin.y, -axis.origin.z});
}

void transformPositions(std::vector<double>& pos, const Mat4d& m) noexcept {
    for (std::size_t i = 0; i + 2 < pos.size(); i += 3) {
        const Point3d tp = m.transformPoint({pos[i], pos[i + 1], pos[i + 2]});
        pos[i] = tp.x;
        pos[i + 1] = tp.y;
        pos[i + 2] = tp.z;
    }
}

void Mesh3d::applyRotateImpl(Point3d eulerDeg) {
    pendingTransform_ = makeEulerDegMat(eulerDeg) * pendingTransform_;
}

void Mesh3d::applyRotateAroundImpl(const Line3d& axis, double angleDeg) {
    pendingTransform_ = makeAxisRotationMat(axis, angleDeg * (kPi / 180.0)) * pendingTransform_;
}

void Mesh3d::applyScaleImpl(Point3d factors) {
    pendingTransform_ = makeScaleMat(factors) * pendingTransform_;
}

void Mesh3d::applyMirrorImpl(const Plane3d& plane) {
    flushTransform();
    const double nLen = std::sqrt(plane.normal.x * plane.normal.x +
                                  plane.normal.y * plane.normal.y +
                                  plane.normal.z * plane.normal.z);
    if (nLen <= 1e-15) return;
    const Point3d n{plane.normal.x / nLen, plane.normal.y / nLen, plane.normal.z / nLen};
    transformPositions(positions_, makeTranslationMat({-plane.origin.x, -plane.origin.y, -plane.origin.z}));
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_mirror_mesh3(
        positions_.data(), vertexCount(), indices_.data(), triangleCount(),
        n.x, n.y, n.z, &g.buf), "Mesh3d::mirror");
    assignFromBuffer(g.buf, positions_, indices_);
    transformPositions(positions_, makeTranslationMat(plane.origin));
}

void Mesh3d::applyTrimImpl(Plane3d plane) {
    flushTransform();
    const double nLen = std::sqrt(plane.normal.x * plane.normal.x + plane.normal.y * plane.normal.y + plane.normal.z * plane.normal.z);
    const double nx = nLen > 1e-15 ? plane.normal.x / nLen : 0.0;
    const double ny = nLen > 1e-15 ? plane.normal.y / nLen : 0.0;
    const double nz = nLen > 1e-15 ? plane.normal.z / nLen : 1.0;
    const double originOffset = plane.origin.x * nx + plane.origin.y * ny + plane.origin.z * nz;
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_trim_mesh3(
        positions_.data(), vertexCount(), indices_.data(), triangleCount(),
        nx, ny, nz, originOffset, &g.buf), "Mesh3d::trim");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applySliceImpl(Plane3d plane) {
    applyTrimImpl(plane);
}

void Mesh3d::applyHullImpl() {
    flushTransform();
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_hull_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), &g.buf), "Mesh3d::hull");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyOffsetImpl(double dist, double voxelEdge) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_offset_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), dist, voxelEdge, &g.buf), "Mesh3d::offset");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyShellImpl(double thickness, double voxelEdge) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_shell_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), thickness, voxelEdge, &g.buf), "Mesh3d::shell");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applySolidifyImpl(double thickness) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_solidify_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), thickness, 0.0, &g.buf), "Mesh3d::solidify");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyRefineImpl(double maxEdgeLength) {
    flushTransform();
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_refine_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), maxEdgeLength, &g.buf), "Mesh3d::refine");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applySmoothRefineImpl(double minSharpDeg, double minSmoothness, int subdivisions) {
    flushTransform();
    ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
    checkStatus(sc_manifold_smooth_refine_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), minSharpDeg, minSmoothness, subdivisions, &g.buf), "Mesh3d::smoothRefine");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyRemeshImpl(double targetEdgeLength, int iters) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_remesh_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), targetEdgeLength, static_cast<std::uint32_t>(std::max(1, iters)), &g.buf), "Mesh3d::remesh");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applySmoothImpl(int iters, double timeStep, MeshVertexSelector sel) {
    flushTransform();
    const std::vector<double> origPos = sel ? positions_ : std::vector<double>{};
    const std::vector<double> weights = sel ? computeVertexWeights(sel, positions_, indices_) : std::vector<double>{};
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_smooth_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), timeStep, static_cast<std::uint32_t>(std::max(1, iters)), &g.buf), "Mesh3d::smooth");
    assignFromBuffer(g.buf, positions_, indices_);
    if (sel && positions_.size() == origPos.size()) {
        for (std::size_t i = 0; i < weights.size(); ++i) {
            const double w = weights[i];
            for (std::size_t c = 0; c < 3; ++c) {
                positions_[i * 3 + c] = origPos[i * 3 + c] * (1.0 - w) + positions_[i * 3 + c] * w;
            }
        }
    }
}

void Mesh3d::applyRepairImpl() {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_repair_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), &g.buf), "Mesh3d::repair");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applySimplifyImpl(double targetEdgeRatio) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_simplify_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), targetEdgeRatio, &g.buf), "Mesh3d::simplify");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyFillHolesImpl() {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_fill_holes_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), &g.buf), "Mesh3d::fillHoles");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyKeepLargestImpl() {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_keep_largest_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), &g.buf), "Mesh3d::keepLargest");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applySubdivideLoopImpl(int iters) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_subdivide_loop_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), static_cast<std::uint32_t>(std::max(1, iters)), &g.buf), "Mesh3d::subdivideLoop");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applySubdivideCatmullClarkImpl(int iters) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_subdivide_catmull_clark_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), static_cast<std::uint32_t>(std::max(1, iters)), &g.buf), "Mesh3d::subdivideCatmullClark");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applySubdivideDooSabinImpl(int iters) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_subdivide_doo_sabin_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), static_cast<std::uint32_t>(std::max(1, iters)), &g.buf), "Mesh3d::subdivideDooSabin");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applySubdivideSqrt3Impl(int iters) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_subdivide_sqrt3_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), static_cast<std::uint32_t>(std::max(1, iters)), &g.buf), "Mesh3d::subdivideSqrt3");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyDualImpl() {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_dual_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), &g.buf), "Mesh3d::dual");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyPokeFacesImpl(double offsetMeters) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_poke_faces_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), offsetMeters, &g.buf), "Mesh3d::pokeFaces");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyBevelEdgesImpl(double width, int /*segments*/, MeshEdgeSelector sel) {
    flushTransform();
    const auto mask = computeEdgeFaceMask(sel, positions_, indices_);
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_bevel_edges_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), width, 0.5, &g.buf, mask.empty() ? nullptr : mask.data()), "Mesh3d::bevelEdges");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyExtrudeFacesImpl(double distance, MeshFaceSelector sel) {
    flushTransform();
    const auto mask = computeFaceMask(sel, positions_, indices_);
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_extrude_faces_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), distance, 1.0, &g.buf, mask.empty() ? nullptr : mask.data()), "Mesh3d::extrudeFaces");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyInsetFacesImpl(double thickness, double depth, MeshFaceSelector sel) {
    flushTransform();
    const auto mask = computeFaceMask(sel, positions_, indices_);
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_inset_faces_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), thickness, depth, &g.buf, mask.empty() ? nullptr : mask.data()), "Mesh3d::insetFaces");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyShrinkwrapImpl(const Mesh3d& target) {
    flushTransform();
    const auto tgtPos = target.positions();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_shrinkwrap_mesh3(
        positions_.data(), vertexCount(), indices_.data(), triangleCount(),
        tgtPos.data(), tgtPos.size() / 3U, target.indices_.data(), target.triangleCount(),
        0.0, 1.0, &g.buf), "Mesh3d::shrinkwrap");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyFairImpl() {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_fair_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), 1e6, 0.0, 0.0, 0.0, &g.buf), "Mesh3d::fair");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyVoxelizeRemeshImpl(double voxelSize) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_voxelize_remesh_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), voxelSize, &g.buf), "Mesh3d::voxelizeRemesh");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyFlipNormalsImpl() {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_flip_normals_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), &g.buf), "Mesh3d::flipNormals");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyWeldVerticesImpl(double eps) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_weld_vertices_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), eps, &g.buf), "Mesh3d::weldVertices");
    assignFromBuffer(g.buf, positions_, indices_);
}

template <typename Fn>
void applyInLocalAxisFrame(std::vector<double>& pos, std::vector<std::uint32_t>& idx, const Line3d& axis, Fn&& fn) {
    const Mat4d w2a = makeWorldToAxis(axis);
    const Mat4d a2w = makeAxisToWorld(axis);
    transformPositions(pos, w2a);
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    fn(pos, idx, g.buf);
    pos.assign(g.buf.positions_xyz, g.buf.positions_xyz + g.buf.vertex_count * 3U);
    idx.assign(g.buf.triangle_indices, g.buf.triangle_indices + g.buf.triangle_count * 3U);
    transformPositions(pos, a2w);
}

void Mesh3d::applySymmetrizeImpl(const Plane3d& plane) {
    flushTransform();
    applyInLocalAxisFrame(positions_, indices_, Line3d{plane.origin, plane.normal}, [&](auto& pos, auto& idx, auto& buf) {
        checkStatus(sc_art_symmetrize_mesh3(pos.data(), pos.size() / 3U, idx.data(), idx.size() / 3U, 2U, 1U, &buf), "Mesh3d::symmetrize");
    });
}

void Mesh3d::applySplitEdgesImpl() {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_split_edges_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), &g.buf), "Mesh3d::splitEdges");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyTriangulateSpikeImpl(double offsetMeters) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_triangulate_spike_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), offsetMeters, 0U, &g.buf), "Mesh3d::triangulateSpike");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyBendImpl(const Line3d& axis, double angleDeg) {
    flushTransform();
    applyInLocalAxisFrame(positions_, indices_, axis, [&](auto& pos, auto& idx, auto& buf) {
        checkStatus(sc_art_bend_mesh3(pos.data(), pos.size() / 3U, idx.data(), idx.size() / 3U, 2U, angleDeg * kDegToRad, &buf), "Mesh3d::bend");
    });
}

void Mesh3d::applyTwistImpl(const Line3d& axis, double angleDeg) {
    flushTransform();
    applyInLocalAxisFrame(positions_, indices_, axis, [&](auto& pos, auto& idx, auto& buf) {
        checkStatus(sc_art_twist_mesh3(pos.data(), pos.size() / 3U, idx.data(), idx.size() / 3U, 2U, angleDeg * kDegToRad, &buf), "Mesh3d::twist");
    });
}

void Mesh3d::applyTaperImpl(const Line3d& axis, double factor) {
    flushTransform();
    applyInLocalAxisFrame(positions_, indices_, axis, [&](auto& pos, auto& idx, auto& buf) {
        checkStatus(sc_art_taper_mesh3(pos.data(), pos.size() / 3U, idx.data(), idx.size() / 3U, 2U, factor, &buf), "Mesh3d::taper");
    });
}

void Mesh3d::applyShearImpl(const Line3d& axis, double fx, double fy) {
    flushTransform();
    applyInLocalAxisFrame(positions_, indices_, axis, [&](auto& pos, auto& idx, auto& buf) {
        checkStatus(sc_art_shear_mesh3(pos.data(), pos.size() / 3U, idx.data(), idx.size() / 3U, 2U, fx, fy, &buf), "Mesh3d::shear");
    });
}

void Mesh3d::applyWaveDeformImpl(double amp, double wavelength, double phase, bool radial) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_wave_deform_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), amp, wavelength, phase, radial ? 1U : 0U, &g.buf), "Mesh3d::waveDeform");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyDisplaceNoiseImpl(double amp, double freq, int octaves, std::uint32_t seed, MeshVertexSelector sel) {
    flushTransform();
    const std::vector<double> origPos = sel ? positions_ : std::vector<double>{};
    const std::vector<double> weights = sel ? computeVertexWeights(sel, positions_, indices_) : std::vector<double>{};
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_displace_noise_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), amp, freq, static_cast<std::uint32_t>(std::max(1, octaves)), seed, &g.buf), "Mesh3d::displaceNoise");
    assignFromBuffer(g.buf, positions_, indices_);
    if (sel && positions_.size() == origPos.size()) {
        for (std::size_t i = 0; i < weights.size(); ++i) {
            const double w = weights[i];
            for (std::size_t c = 0; c < 3; ++c) {
                positions_[i * 3 + c] = origPos[i * 3 + c] * (1.0 - w) + positions_[i * 3 + c] * w;
            }
        }
    }
}

void Mesh3d::applyDisplaceSinusoidalImpl(double amp, double fx, double fy, double fz, double /*phase*/) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_displace_sinusoidal_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), fx, fy, fz, amp, &g.buf), "Mesh3d::displaceSinusoidal");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyWarpTwistRadialImpl(double twistRate, double radialAmp) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_warp_twist_radial_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), 2U, 0.0, 0.0, 0.0, std::max(0.01, radialAmp), twistRate, &g.buf), "Mesh3d::warpTwistRadial");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applySpherifyImpl(double radius, double factor, Point3d center) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_spherify_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), radius, factor, center.x, center.y, center.z, &g.buf), "Mesh3d::spherify");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyLatticeDeformImpl(Point3d bulge, double bendFactor) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_lattice_deform_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), bulge.x, bulge.y, bulge.z, bendFactor, &g.buf), "Mesh3d::latticeDeform");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applySculptGrabImpl(Point3d center, double radius, Point3d delta) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_sculpt_grab_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), center.x, center.y, center.z, radius, delta.x, delta.y, delta.z, &g.buf), "Mesh3d::sculptGrab");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applySculptPinchImpl(Point3d center, double radius, double strength) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_sculpt_pinch_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), center.x, center.y, center.z, radius, strength, &g.buf), "Mesh3d::sculptPinch");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyFlattenRegionImpl(MeshVertexSelector sel, Plane3d plane, double strength) {
    flushTransform();
    const double nLen = std::sqrt(plane.normal.x * plane.normal.x + plane.normal.y * plane.normal.y + plane.normal.z * plane.normal.z);
    if (nLen <= 1e-15) return;
    const Point3d n{plane.normal.x / nLen, plane.normal.y / nLen, plane.normal.z / nLen};
    const auto w = computeVertexWeights(sel, positions_, indices_);
    for (std::size_t i = 0; i < w.size(); ++i) {
        const double factor = std::clamp(w[i] * strength, 0.0, 1.0);
        if (factor <= 0.0) continue;
        const double d = (positions_[i * 3] - plane.origin.x) * n.x +
                         (positions_[i * 3 + 1] - plane.origin.y) * n.y +
                         (positions_[i * 3 + 2] - plane.origin.z) * n.z;
        positions_[i * 3] -= d * factor * n.x;
        positions_[i * 3 + 1] -= d * factor * n.y;
        positions_[i * 3 + 2] -= d * factor * n.z;
    }
}

void Mesh3d::applyInflateImpl(double distance, MeshVertexSelector sel) {
    flushTransform();
    if (!sel) {
        ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
        checkStatus(sc_art_inflate_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), distance, &g.buf), "Mesh3d::inflate");
        assignFromBuffer(g.buf, positions_, indices_);
        return;
    }
    const auto normals = computeVertexNormals(positions_, indices_);
    const auto w = computeVertexWeights(sel, positions_, indices_);
    for (std::size_t i = 0; i < w.size(); ++i) {
        const double d = distance * w[i];
        positions_[i * 3] += normals[i].x * d;
        positions_[i * 3 + 1] += normals[i].y * d;
        positions_[i * 3 + 2] += normals[i].z * d;
    }
}

void Mesh3d::applyDeformRegionImpl(MeshVertexSelector sel, std::function<Point3d(const MeshVertexSample&)> fn) {
    if (!fn) return;
    flushTransform();
    const std::size_t vCount = vertexCount();
    const auto normals = computeVertexNormals(positions_, indices_);
    for (std::size_t i = 0; i < vCount; ++i) {
        const MeshVertexSample sample{
            .index = static_cast<std::uint32_t>(i),
            .position = {positions_[i * 3], positions_[i * 3 + 1], positions_[i * 3 + 2]},
            .normal = normals[i],
        };
        const double w = sel.eval(sample);
        if (w <= 0.0) continue;
        const Point3d next = fn(sample);
        positions_[i * 3] = sample.position.x * (1.0 - w) + next.x * w;
        positions_[i * 3 + 1] = sample.position.y * (1.0 - w) + next.y * w;
        positions_[i * 3 + 2] = sample.position.z * (1.0 - w) + next.z * w;
    }
}

void Mesh3d::applyArrayLinearImpl(std::uint32_t count, Point3d step, double stepScale) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_array_linear_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), count, step.x, step.y, step.z, stepScale, &g.buf), "Mesh3d::arrayLinear");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyArrayRadialImpl(std::uint32_t count, const Line3d& axis, double totalAngleDeg) {
    if (count == 0U) return;
    flushTransform();
    const double totalAngleRad = totalAngleDeg * kDegToRad;
    const std::size_t vCount = vertexCount();
    const std::vector<double> srcPos = positions_;
    const std::vector<std::uint32_t> srcIdx = indices_;
    positions_.clear();
    indices_.clear();
    positions_.reserve(srcPos.size() * count);
    indices_.reserve(srcIdx.size() * count);
    for (std::uint32_t k = 0; k < count; ++k) {
        const double ang = totalAngleRad * static_cast<double>(k) / static_cast<double>(count);
        const Mat4d rot = makeAxisRotationMat(axis, ang);
        const std::uint32_t baseV = static_cast<std::uint32_t>(positions_.size() / 3U);
        for (std::size_t v = 0; v < vCount; ++v) {
            const Point3d tp = rot.transformPoint({srcPos[v * 3], srcPos[v * 3 + 1], srcPos[v * 3 + 2]});
            positions_.push_back(tp.x);
            positions_.push_back(tp.y);
            positions_.push_back(tp.z);
        }
        for (const std::uint32_t id : srcIdx) {
            indices_.push_back(baseV + id);
        }
    }
}

void Mesh3d::applyArrayCurveSpiralImpl(std::uint32_t count, const Line3d& axis, double radius, double pitch, double turns) {
    flushTransform();
    applyInLocalAxisFrame(positions_, indices_, axis, [&](auto& pos, auto& idx, auto& buf) {
        checkStatus(sc_art_array_curve_spiral_mesh3(pos.data(), pos.size() / 3U, idx.data(), idx.size() / 3U, count, radius, pitch * turns, turns, 1.0, &buf), "Mesh3d::arrayCurveSpiral");
    });
}

void Mesh3d::applyScatterOnImpl(const Mesh3d& target, std::uint32_t count, std::uint32_t seed, double scale) {
    flushTransform();
    const auto tgtPos = target.positions();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_scatter_on_mesh3(
        tgtPos.data(), tgtPos.size() / 3U, target.indices_.data(), target.triangleCount(),
        positions_.data(), vertexCount(), indices_.data(), triangleCount(),
        count, scale, scale, seed, &g.buf), "Mesh3d::scatterOn");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyWireframeImpl(double radius, int segments) {
    flushTransform();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_art_wireframe_mesh3(positions_.data(), vertexCount(), indices_.data(), triangleCount(), radius * 2.0, static_cast<std::uint32_t>(std::max(3, segments)), &g.buf), "Mesh3d::wireframe");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::applyBooleanImpl(const Mesh3d& other, BooleanOperation op, MeshBooleanMode mode) {
    flushTransform();
    const auto bPos = other.positions();
    const std::uint8_t opCode = static_cast<std::uint8_t>(op);
    if (mode == MeshBooleanMode::FastManifold) {
        ScMeshGuard g{{}, sc_manifold_ops_release_mesh};
        checkStatus(sc_manifold_fast_boolean_mesh3(
            positions_.data(), vertexCount(), indices_.data(), triangleCount(),
            bPos.data(), bPos.size() / 3U, other.indices_.data(), other.triangleCount(),
            opCode, &g.buf), "Mesh3d::boolean(FastManifold)");
        assignFromBuffer(g.buf, positions_, indices_);
    } else {
        ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
        checkStatus(sc_cgal_epeck_boolean_mesh3(
            positions_.data(), vertexCount(), indices_.data(), triangleCount(),
            bPos.data(), bPos.size() / 3U, other.indices_.data(), other.triangleCount(),
            opCode, &g.buf), "Mesh3d::boolean(RobustCGAL)");
        assignFromBuffer(g.buf, positions_, indices_);
    }
}

void Mesh3d::applyMorphImpl(const Mesh3d& target, double t, double voxelEdge) {
    flushTransform();
    const auto bPos = target.positions();
    ScMeshGuard g{{}, sc_cgal_epeck_release_mesh};
    checkStatus(sc_cgal_morph_mesh3(
        positions_.data(), vertexCount(), indices_.data(), triangleCount(),
        bPos.data(), bPos.size() / 3U, target.indices_.data(), target.triangleCount(),
        t, voxelEdge, &g.buf), "Mesh3d::morphTo");
    assignFromBuffer(g.buf, positions_, indices_);
}

void Mesh3d::setAttributeImpl(MeshNamedAttribute attr) {
    for (auto& existing : attributes_) {
        if (existing.name == attr.name) {
            existing = std::move(attr);
            return;
        }
    }
    attributes_.push_back(std::move(attr));
}

void Mesh3d::applyPaintRegionImpl(MeshVertexSelector sel, std::array<float, 4> rgba, bool blend) {
    flushTransform();
    const std::size_t vCount = vertexCount();
    if (vertexColors_.size() != vCount * 4U) {
        vertexColors_.assign(vCount * 4U, 1.0F);
    }
    const auto weights = computeVertexWeights(sel, positions_, indices_);
    for (std::size_t i = 0; i < vCount; ++i) {
        const float w = static_cast<float>(std::clamp(weights[i], 0.0, 1.0));
        if (w <= 0.0F) continue;
        for (std::size_t c = 0; c < 4; ++c) {
            if (blend) {
                vertexColors_[i * 4 + c] = vertexColors_[i * 4 + c] * (1.0F - w) + rgba[c] * w;
            } else {
                vertexColors_[i * 4 + c] = rgba[c];
            }
        }
    }
}

MeshValidation3d Mesh3d::validate() const {
    const auto pos = positions();
    std::uint8_t closed = 0;
    std::uint8_t selfInt = 0;
    const int rc = sc_cgal_epeck_validate_mesh3(pos.data(), pos.size() / 3U, indices_.data(), triangleCount(), &closed, &selfInt);
    return MeshValidation3d{rc == 0, closed != 0, selfInt != 0};
}

GeometryMetrics3d Mesh3d::measure() const {
    const auto pos = positions();
    GeometryMetrics3d m{};
    checkStatus(sc_cgal_measure_mesh3(pos.data(), pos.size() / 3U, indices_.data(), triangleCount(), &m.volume, &m.surfaceArea), "Mesh3d::measure");
    return m;
}

Brep3d Mesh3d::toBrep(double tolerance) const {
    return Brep3d::fromMesh(*this, tolerance);
}

Volume3d Mesh3d::toVolume(double voxelSize, VolumeFieldKind kind, double exteriorBand, double interiorBand) const {
    return Volume3d::fromMesh(*this, voxelSize, kind, exteriorBand, interiorBand);
}

void Mesh3d::exportTo(std::string_view filePath, GeometryExportFormat fmt) const {
    if (fmt == GeometryExportFormat::Step || fmt == GeometryExportFormat::Brep) {
        toBrep().exportTo(filePath);
        return;
    }
    std::uint8_t cgalFmt = 3; // OBJ
    if (fmt == GeometryExportFormat::Stl) cgalFmt = 2;
    else if (fmt == GeometryExportFormat::Ply) cgalFmt = 4;
    const auto pos = positions();
    const std::string path(filePath);
    checkStatus(sc_cgal_export_mesh3(pos.data(), pos.size() / 3U, indices_.data(), triangleCount(), path.c_str(), cgalFmt), "Mesh3d::exportTo");
}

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
    shape_ = wrapOcctShape(id);
}

void Brep3d::applyBooleanImpl(const Brep3d& other, BooleanOperation op, double fuzzyTol) {
    if (!shape_ || !other.shape_) return;
    std::uint32_t id = 0;
    checkStatus(sc_occt_boolean(shape_->id, other.shape_->id, static_cast<std::uint8_t>(op), fuzzyTol, &id), "Brep3d::boolean");
    shape_ = wrapOcctShape(id);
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
    } else {
        exportBrep(filePath);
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

// ============================================================================
// Volume3d Factories, Operators & Conversions
// ============================================================================

Volume3d Volume3d::sphere(Point3d center, double radius, double voxelSize, double halfWidth) {
    const double c[3]{center.x, center.y, center.z};
    return fromVdbDense(detail::createSphereVolumeVdb(c, radius, voxelSize, halfWidth));
}

Volume3d Volume3d::box(Point3d minPt, Point3d maxPt, double voxelSize, double halfWidth) {
    const double bMin[3]{minPt.x, minPt.y, minPt.z};
    const double bMax[3]{maxPt.x, maxPt.y, maxPt.z};
    return fromVdbDense(detail::createBoxVolumeVdb(bMin, bMax, voxelSize, halfWidth));
}

Volume3d Volume3d::grid(std::uint32_t w, std::uint32_t h, std::uint32_t d,
                        Point3d minPt, Point3d maxPt, VolumeFieldKind kind,
                        std::vector<float> density, std::vector<float> temperature, std::vector<float> flame) {
    Volume3d out;
    out.width_ = w;
    out.height_ = h;
    out.depth_ = d;
    out.boundsMin_ = minPt;
    out.boundsMax_ = maxPt;
    out.voxelSize_ = w > 0 ? (maxPt.x - minPt.x) / static_cast<double>(w) : 0.05;
    out.fieldKind_ = kind;
    out.density_ = std::move(density);
    out.temperature_ = std::move(temperature);
    out.flame_ = std::move(flame);
    return out;
}

Volume3d Volume3d::fromMesh(const Mesh3d& mesh, double voxelSize, VolumeFieldKind kind, double exteriorBand, double interiorBand) {
    const auto pos = mesh.positions();
    const auto vdbKind = kind == VolumeFieldKind::LevelSet ? detail::VdbFieldKind::LevelSet : detail::VdbFieldKind::Fog;
    auto v = fromVdbDense(detail::meshToVolumeVdb(
        pos.data(), pos.size() / 3U, mesh.indices().data(), mesh.triangleCount(),
        voxelSize, vdbKind, exteriorBand, interiorBand), mesh.art());
    return v;
}

Volume3d Volume3d::fromBrep(const Brep3d& brep, double voxelSize, VolumeFieldKind kind, double exteriorBand, double interiorBand) {
    return brep.toVolume(voxelSize, kind, exteriorBand, interiorBand);
}

namespace {

template <typename Fn>
void applyVolumeSelectorBlend(Volume3d& dst, const Volume3d& orig, const VolumeRegionSelector& sel, Fn&& /*unused*/) {
    if (!sel || dst.width() != orig.width() || dst.height() != orig.height() || dst.depth() != orig.depth()) {
        return;
    }
    const std::uint32_t w = dst.width();
    const std::uint32_t h = dst.height();
    const std::uint32_t d = dst.depth();
    const Point3d bMin = dst.boundsMin();
    const Point3d bMax = dst.boundsMax();
    const double dx = w > 1 ? (bMax.x - bMin.x) / static_cast<double>(w - 1U) : 0.0;
    const double dy = h > 1 ? (bMax.y - bMin.y) / static_cast<double>(h - 1U) : 0.0;
    const double dz = d > 1 ? (bMax.z - bMin.z) / static_cast<double>(d - 1U) : 0.0;
    std::vector<float> blended = dst.density();
    const auto& srcDen = orig.density();
    const auto& temp = orig.temperature();
    const auto& fl = orig.flame();
    for (std::uint32_t iz = 0; iz < d; ++iz) {
        for (std::uint32_t iy = 0; iy < h; ++iy) {
            for (std::uint32_t ix = 0; ix < w; ++ix) {
                const std::size_t idx = (static_cast<std::size_t>(iz) * h + iy) * w + ix;
                const VolumeVoxelSample sample{
                    .ix = ix, .iy = iy, .iz = iz,
                    .worldPos = {bMin.x + ix * dx, bMin.y + iy * dy, bMin.z + iz * dz},
                    .density = srcDen[idx],
                    .temperature = idx < temp.size() ? temp[idx] : 0.0F,
                    .flame = idx < fl.size() ? fl[idx] : 0.0F,
                };
                const float wt = static_cast<float>(sel.eval(sample));
                blended[idx] = srcDen[idx] * (1.0F - wt) + blended[idx] * wt;
            }
        }
    }
    dst = Volume3d::grid(w, h, d, bMin, bMax, dst.fieldKind(), std::move(blended), temp, fl);
}

} // namespace

void Volume3d::applyOffsetImpl(double offsetWorld, VolumeRegionSelector sel) {
    Volume3d next = fromVdbDense(detail::offsetVolumeVdb(toVdbDense(*this), offsetWorld), art_);
    if (sel) {
        applyVolumeSelectorBlend(next, *this, sel, 0);
        next.art_ = art_;
    }
    *this = std::move(next);
}

void Volume3d::applySmoothImpl(int iterations, int filterWidth, VolumeRegionSelector sel) {
    Volume3d next = fromVdbDense(detail::smoothVolumeVdb(toVdbDense(*this), iterations, filterWidth), art_);
    if (sel) {
        applyVolumeSelectorBlend(next, *this, sel, 0);
        next.art_ = art_;
    }
    *this = std::move(next);
}

void Volume3d::applySculptFieldImpl(VolumeRegionSelector sel, std::function<float(const VolumeVoxelSample&)> fn) {
    if (!fn || empty()) return;
    const double dx = width_ > 1 ? (boundsMax_.x - boundsMin_.x) / static_cast<double>(width_ - 1U) : 0.0;
    const double dy = height_ > 1 ? (boundsMax_.y - boundsMin_.y) / static_cast<double>(height_ - 1U) : 0.0;
    const double dz = depth_ > 1 ? (boundsMax_.z - boundsMin_.z) / static_cast<double>(depth_ - 1U) : 0.0;
    for (std::uint32_t iz = 0; iz < depth_; ++iz) {
        for (std::uint32_t iy = 0; iy < height_; ++iy) {
            for (std::uint32_t ix = 0; ix < width_; ++ix) {
                const std::size_t idx = (static_cast<std::size_t>(iz) * height_ + iy) * width_ + ix;
                const VolumeVoxelSample sample{
                    .ix = ix, .iy = iy, .iz = iz,
                    .worldPos = {boundsMin_.x + ix * dx, boundsMin_.y + iy * dy, boundsMin_.z + iz * dz},
                    .density = density_[idx],
                    .temperature = idx < temperature_.size() ? temperature_[idx] : 0.0F,
                    .flame = idx < flame_.size() ? flame_[idx] : 0.0F,
                };
                const float wt = static_cast<float>(sel.eval(sample));
                if (wt <= 0.0F) continue;
                const float target = fn(sample);
                density_[idx] = density_[idx] * (1.0F - wt) + target * wt;
            }
        }
    }
}

void Volume3d::applyResampleImpl(double newVoxelSize) {
    *this = fromVdbDense(detail::resampleVolumeVdb(toVdbDense(*this), newVoxelSize), art_);
}

void Volume3d::applySdfToFogImpl(double cutoffDistance) {
    *this = fromVdbDense(detail::sdfToFogVolumeVdb(toVdbDense(*this), cutoffDistance), art_);
}

void Volume3d::applyBooleanImpl(const Volume3d& other, BooleanOperation op) {
    const int opCode = static_cast<int>(op);
    *this = fromVdbDense(detail::booleanVolumeVdb(toVdbDense(*this), toVdbDense(other), opCode), art_);
}

Mesh3d Volume3d::toMesh(double isovalue, double adaptivity) const {
    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    detail::volumeToMeshVdb(toVdbDense(*this), isovalue, adaptivity, pos, idx);
    auto m = Mesh3d::fromRaw(std::move(pos), std::move(idx));
    if (art_.materialId != 0) m = std::move(m).withMaterial(art_.materialId);
    if (art_.vectorArtId != 0) m = std::move(m).withVectorArt(art_.vectorArtId);
    if (art_.customShaderArtId != 0) m = std::move(m).withCustomShader(art_.customShaderArtId);
    return m;
}

// ============================================================================
// SCanvas & SvgX2d
// ============================================================================

SCanvas SCanvas::fromVectorPath(const VectorPath3dDesc& desc) {
    return SCanvas(detail::buildVectorPaths(desc));
}

SCanvas SCanvas::fromSvgX(const SvgX2d& svgx, const SvgXToSCanvasDesc& desc) {
    return SCanvas(detail::buildVectorPathsFromSvgX(svgx.document(), desc));
}

void SCanvas::applyWriteImpl(double progress, const SvgXWriteAnimationConfig& config) {
    asset_ = detail::applySCanvasWriteAnimation(asset_, progress, config);
}

void SCanvas::applyMorphImpl(const SCanvas& target, double progress) {
    const double t = std::clamp(progress, 0.0, 1.0);
    const std::size_t n = std::min(asset_.draws.size(), target.asset_.draws.size());
    for (std::size_t i = 0; i < n; ++i) {
        auto& aSegs = asset_.draws[i].segments;
        const auto& bSegs = target.asset_.draws[i].segments;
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
    LineSegments2d segs{};
    segs.segments.push_back(s);
    return fromLineSegments(segs, stroke, strokeWidth);
}

SvgX2d SvgX2d::fromLineSegments(const LineSegments2d& segs, stucanvas::svgx::SvgXColor stroke, double strokeWidth) {
    SvgXFlattenedContours fc{};
    double maxX = 1.0, maxY = 1.0;
    for (const auto& s : segs.segments) {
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

void SvgX2d::applyTransformImpl(const stucanvas::svgx::SvgXTransform& tx, std::string_view targetId, bool replaceExisting) {
    doc_ = detail::applySvgXTransform(doc_, tx, targetId, replaceExisting);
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

Rectangle2d SvgX2d::bounds() const {
    const auto fc = flatten(8U, false);
    double minX = 1e30, minY = 1e30, maxX = -1e30, maxY = -1e30;
    bool any = false;
    for (const auto& c : fc.contours) {
        for (const auto& pt : c) {
            minX = std::min(minX, pt[0]);
            minY = std::min(minY, pt[1]);
            maxX = std::max(maxX, pt[0]);
            maxY = std::max(maxY, pt[1]);
            any = true;
        }
    }
    if (!any) {
        return {{0.0, 0.0}, {doc_.width, doc_.height}};
    }
    return {{minX, minY}, {maxX, maxY}};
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
    out.doc_.width = std::max(maxW, b.maximum.x);
    out.doc_.height = std::max(maxH, b.maximum.y);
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
    doc_ = detail::applySvgXWriteAnimation(doc_, progress, cfg);
}

void SvgX2d::applyWarpImpl(const SvgXWarpConfig& cfg) {
    doc_ = detail::applySvgXWarp(doc_, cfg);
}

void SvgX2d::applyLocalWarpImpl(const SvgXLocalWarpConfig& cfg) {
    doc_ = detail::applySvgXLocalWarp(doc_, cfg);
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
    doc_ = detail::createSvgXFromContours(fc);
}

void SvgX2d::applyBooleanImpl(const SvgX2d& other, SvgXBooleanOp op) {
    doc_ = detail::applySvgXBoolean(doc_, other.doc_, op);
}

void SvgX2d::applyCutImpl(const SvgXCutConfig& cfg) {
    doc_ = detail::applySvgXCut(doc_, cfg);
}

void SvgX2d::applyCutByImpl(const SvgX2d& cutter, SvgXCutSide side) {
    doc_ = detail::applySvgXCutByDocument(doc_, cutter.doc_, side);
}

void SvgX2d::applyMorphImpl(const SvgX2d& target, const SvgXMorphConfig& cfg) {
    doc_ = detail::applySvgXMorph(doc_, target.doc_, cfg);
}

void SvgX2d::applyFeatureMorphImpl(const SvgX2d& target, const SvgXFeatureMorphConfig& cfg) {
    doc_ = detail::applySvgXFeatureMorph(doc_, target.doc_, cfg);
}

SvgXFlattenedContours SvgX2d::flatten(std::uint32_t curveSubdivisions, bool expandStrokes) const {
    return detail::extractSvgXContours(doc_, curveSubdivisions, expandStrokes);
}

LineSegments2d SvgX2d::toLineSegments(std::uint32_t curveSubdivisions) const {
    const auto fc = flatten(curveSubdivisions, false);
    LineSegments2d out{};
    for (std::size_t i = 0; i < fc.contours.size(); ++i) {
        const auto& c = fc.contours[i];
        if (c.size() < 2) continue;
        for (std::size_t j = 0; j + 1 < c.size(); ++j) {
            out.segments.push_back({{c[j][0], c[j][1]}, {c[j + 1][0], c[j + 1][1]}});
        }
        if (i < fc.closed.size() && fc.closed[i] && c.size() >= 3) {
            out.segments.push_back({{c.back()[0], c.back()[1]}, {c.front()[0], c.front()[1]}});
        }
    }
    return out;
}

PointCloud2d SvgX2d::toPointCloud(std::uint32_t curveSubdivisions) const {
    const auto fc = flatten(curveSubdivisions, false);
    PointCloud2d out{};
    for (const auto& c : fc.contours) {
        for (const auto& pt : c) {
            out.points.push_back({pt[0], pt[1]});
        }
    }
    return out;
}

Mesh2d SvgX2d::toMesh2d(std::uint32_t curveSubdivisions) const {
    const auto fc = flatten(curveSubdivisions, false);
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
    Mesh2d out{};
    out.positions.reserve(g.buf.vertex_count);
    for (std::uint64_t i = 0; i < g.buf.vertex_count; ++i) {
        out.positions.push_back({g.buf.positions_xyz[i * 3], g.buf.positions_xyz[i * 3 + 1]});
    }
    out.indices.assign(g.buf.triangle_indices, g.buf.triangle_indices + g.buf.triangle_count * 3U);
    return out;
}

Mesh3d SvgX2d::toMesh3d(double height, std::uint32_t curveSubdivisions) const {
    const auto fc = flatten(curveSubdivisions, false);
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
    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    assignFromBuffer(g.buf, pos, idx);
    return Mesh3d::fromRaw(std::move(pos), std::move(idx));
}

SCanvas SvgX2d::toSCanvas(const SvgXToSCanvasDesc& desc) const {
    return SCanvas::fromSvgX(*this, desc);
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
    const double l = std::hypot(line.direction.x, line.direction.y);
    if (l <= 1e-15) return {through, {0.0, 1.0}};
    return {through, {-line.direction.y / l, line.direction.x / l}};
}

Line2d parallelLine(const Line2d& line, Point2d through) {
    const double l = std::hypot(line.direction.x, line.direction.y);
    if (l <= 1e-15) return {through, {1.0, 0.0}};
    return {through, {line.direction.x / l, line.direction.y / l}};
}

std::vector<Line2d> tangentLines(const Circle2d& circle, Point2d through) {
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
    const double a = std::acos(circle.radius / d);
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
    const double n2 = plane.normal.x * plane.normal.x + plane.normal.y * plane.normal.y + plane.normal.z * plane.normal.z;
    if (n2 <= 1e-15) return pt;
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

PointCloud2d implicitPlot2(const ImplicitPlot2DFunc& fn, Rectangle2d domain, int resolution) {
    const int res = std::max(4, resolution);
    const double dx = (domain.maximum.x - domain.minimum.x) / static_cast<double>(res);
    const double dy = (domain.maximum.y - domain.minimum.y) / static_cast<double>(res);
    PointCloud2d out{};
    for (int iy = 0; iy < res; ++iy) {
        const double y0 = domain.minimum.y + static_cast<double>(iy) * dy;
        const double y1 = y0 + dy;
        const PlotInterval py{StuPlot::Interval<double>{y0, y1}};
        for (int ix = 0; ix < res; ++ix) {
            const double x0 = domain.minimum.x + static_cast<double>(ix) * dx;
            const double x1 = x0 + dx;
            const PlotInterval px{StuPlot::Interval<double>{x0, x1}};
            const auto iv = fn(px, py);
            const bool hasZero = std::any_of(iv.intervals.begin(), iv.intervals.end(),
                [](const auto& b) { return b.lower <= 0.0 && b.upper >= 0.0; });
            if (hasZero) {
                out.points.push_back({0.5 * (x0 + x1), 0.5 * (y0 + y1)});
            }
        }
    }
    return out;
}

PointCloud2d parametricPlot2(const ParametricPlot2DFunc& fn, double tMin, double tMax, int samples) {
    const int n = std::max(2, samples);
    PointCloud2d out{};
    out.points.reserve(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) {
        const double t0 = tMin + (tMax - tMin) * static_cast<double>(i) / static_cast<double>(n);
        const double t1 = tMin + (tMax - tMin) * static_cast<double>(i + 1) / static_cast<double>(n);
        const auto res = fn(PlotInterval{StuPlot::Interval<double>{t0, t1}});
        if (!res[0].intervals.empty() && !res[1].intervals.empty()) {
            const auto& bx = res[0].intervals.front();
            const auto& by = res[1].intervals.front();
            out.points.push_back({0.5 * (bx.lower + bx.upper), 0.5 * (by.lower + by.upper)});
        }
    }
    return out;
}

LineSegments2d implicitContour2(const ScalarImplicit2DFunc& fn, Rectangle2d domain, int resolution) {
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
        edgeLen, 0.0, &g.buf), "implicitContour2");
    LineSegments2d out{};
    out.segments.reserve(g.buf.count);
    for (std::uint64_t i = 0; i < g.buf.count; ++i) {
        const std::uint64_t base = i * 4U;
        out.segments.push_back({{g.buf.coords[base], g.buf.coords[base + 1]}, {g.buf.coords[base + 2], g.buf.coords[base + 3]}});
    }
    return out;
}

LineSegments2d parametricCurve2(const ScalarParametric2DFunc& fn, double tMin, double tMax, int samples) {
    struct Ctx { const ScalarParametric2DFunc* fn; };
    Ctx ctx{&fn};
    auto evalX = [](double t, void* u) -> double { return (*static_cast<Ctx*>(u)->fn)(t)[0]; };
    auto evalY = [](double t, void* u) -> double { return (*static_cast<Ctx*>(u)->fn)(t)[1]; };
    ScPointListGuard g{{}, sc_occt_release_points};
    checkStatus(sc_occt_parametric_curve_2d(evalX, evalY, &ctx, tMin, tMax, static_cast<std::uint32_t>(std::max(2, samples)), 0.005, &g.buf), "parametricCurve2");
    LineSegments2d out{};
    const std::uint64_t ptCount = g.buf.count;
    if (ptCount >= 2U) {
        out.segments.reserve(ptCount - 1U);
        for (std::uint64_t i = 0; i + 1 < ptCount; ++i) {
            out.segments.push_back({
                {g.buf.coords[i * 3], g.buf.coords[i * 3 + 1]},
                {g.buf.coords[(i + 1) * 3], g.buf.coords[(i + 1) * 3 + 1]}
            });
        }
    }
    return out;
}

PointCloud3d implicitPlot3(const ImplicitPlot3DFunc& fn, Point3d boundsMin, Point3d boundsMax, int resolution) {
    const int res = std::max(4, resolution);
    const double dx = (boundsMax.x - boundsMin.x) / static_cast<double>(res);
    const double dy = (boundsMax.y - boundsMin.y) / static_cast<double>(res);
    const double dz = (boundsMax.z - boundsMin.z) / static_cast<double>(res);
    PointCloud3d out{};
    for (int iz = 0; iz < res; ++iz) {
        const double z0 = boundsMin.z + static_cast<double>(iz) * dz;
        const PlotInterval pz{StuPlot::Interval<double>{z0, z0 + dz}};
        for (int iy = 0; iy < res; ++iy) {
            const double y0 = boundsMin.y + static_cast<double>(iy) * dy;
            const PlotInterval py{StuPlot::Interval<double>{y0, y0 + dy}};
            for (int ix = 0; ix < res; ++ix) {
                const double x0 = boundsMin.x + static_cast<double>(ix) * dx;
                const PlotInterval px{StuPlot::Interval<double>{x0, x0 + dx}};
                const auto iv = fn(px, py, pz);
                const bool hasZero = std::any_of(iv.intervals.begin(), iv.intervals.end(),
                    [](const auto& b) { return b.lower <= 0.0 && b.upper >= 0.0; });
                if (hasZero) {
                    out.points.push_back({x0 + 0.5 * dx, y0 + 0.5 * dy, z0 + 0.5 * dz});
                }
            }
        }
    }
    return out;
}

PointCloud3d parametricPlot3(const ParametricPlot3DFunc& fn, double uMin, double uMax, double vMin, double vMax, int uSamples, int vSamples) {
    const int nu = std::max(2, uSamples);
    const int nv = std::max(2, vSamples);
    PointCloud3d out{};
    out.points.reserve(static_cast<std::size_t>(nu * nv));
    for (int iv = 0; iv < nv; ++iv) {
        const double v0 = vMin + (vMax - vMin) * static_cast<double>(iv) / static_cast<double>(nv);
        const double v1 = vMin + (vMax - vMin) * static_cast<double>(iv + 1) / static_cast<double>(nv);
        const PlotInterval pv{StuPlot::Interval<double>{v0, v1}};
        for (int iu = 0; iu < nu; ++iu) {
            const double u0 = uMin + (uMax - uMin) * static_cast<double>(iu) / static_cast<double>(nu);
            const double u1 = uMin + (uMax - uMin) * static_cast<double>(iu + 1) / static_cast<double>(nu);
            const auto res = fn(PlotInterval{StuPlot::Interval<double>{u0, u1}}, pv);
            if (!res[0].intervals.empty() && !res[1].intervals.empty() && !res[2].intervals.empty()) {
                const auto& bx = res[0].intervals.front();
                const auto& by = res[1].intervals.front();
                const auto& bz = res[2].intervals.front();
                out.points.push_back({
                    0.5 * (bx.lower + bx.upper),
                    0.5 * (by.lower + by.upper),
                    0.5 * (bz.lower + bz.upper)
                });
            }
        }
    }
    return out;
}

} // namespace stucanvas::geometry
