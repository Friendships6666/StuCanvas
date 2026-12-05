module;

#include "geometry_cgal_ops.h"
#include "geometry_manifold_ops.h"
#include "geometry_occt.h"
#include "geometry_openvdb_ops.h"
#include "geometry_artistic_mesh_ops.h"
#include "utils/cow_pool.hpp"
#include "utils/flex_vector.hpp"
#include "utils/pinned_vector.hpp"
#include <oneapi/tbb/parallel_for.h>
#include <stuplot/stuplot.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

module stucanvas.geometry;

import stucanvas.backend;

namespace stucanvas::geometry {

namespace {

std::vector<double> computeMeshVertexRegionWeights(
    const double* xyz,
    std::uint32_t vertCount,
    const std::uint32_t* idx,
    std::uint32_t triCount,
    const MeshRegionSelector& region) {
    std::vector<double> w(vertCount, 1.0);
    if (vertCount == 0U || xyz == nullptr) return w;
    if (region.kind == MeshRegionKind::All) {
        if (region.invert) std::fill(w.begin(), w.end(), 0.0);
        return w;
    }

    std::vector<double> vnorm;
    if (region.kind == MeshRegionKind::NormalCone) {
        vnorm.assign(static_cast<std::size_t>(vertCount) * 3U, 0.0);
        if (idx != nullptr) {
            for (std::uint32_t t = 0; t < triCount; ++t) {
                const auto i0 = idx[t * 3U + 0U];
                const auto i1 = idx[t * 3U + 1U];
                const auto i2 = idx[t * 3U + 2U];
                if (i0 >= vertCount || i1 >= vertCount || i2 >= vertCount) continue;
                const double ux = xyz[i1 * 3U + 0U] - xyz[i0 * 3U + 0U];
                const double uy = xyz[i1 * 3U + 1U] - xyz[i0 * 3U + 1U];
                const double uz = xyz[i1 * 3U + 2U] - xyz[i0 * 3U + 2U];
                const double vx = xyz[i2 * 3U + 0U] - xyz[i0 * 3U + 0U];
                const double vy = xyz[i2 * 3U + 1U] - xyz[i0 * 3U + 1U];
                const double vz = xyz[i2 * 3U + 2U] - xyz[i0 * 3U + 2U];
                const double nx = uy * vz - uz * vy;
                const double ny = uz * vx - ux * vz;
                const double nz = ux * vy - uy * vx;
                for (const auto vi : {i0, i1, i2}) {
                    vnorm[vi * 3U + 0U] += nx;
                    vnorm[vi * 3U + 1U] += ny;
                    vnorm[vi * 3U + 2U] += nz;
                }
            }
        }
        for (std::uint32_t v = 0; v < vertCount; ++v) {
            const double len = std::sqrt(
                vnorm[v * 3U + 0U] * vnorm[v * 3U + 0U] +
                vnorm[v * 3U + 1U] * vnorm[v * 3U + 1U] +
                vnorm[v * 3U + 2U] * vnorm[v * 3U + 2U]);
            if (len > 1e-12) {
                vnorm[v * 3U + 0U] /= len;
                vnorm[v * 3U + 1U] /= len;
                vnorm[v * 3U + 2U] /= len;
            }
        }
    }

    double pnx = region.planeNormal.x;
    double pny = region.planeNormal.y;
    double pnz = region.planeNormal.z;
    const double pnLen = std::sqrt(pnx * pnx + pny * pny + pnz * pnz);
    if (pnLen > 1e-12) {
        pnx /= pnLen; pny /= pnLen; pnz /= pnLen;
    } else {
        pnx = 0.0; pny = 1.0; pnz = 0.0;
    }

    const double falloff = std::max(0.0, region.falloffMeters);
    const auto smoothWeight = [falloff](double signedOutside) -> double {
        if (signedOutside <= 0.0) return 1.0;
        if (falloff <= 1e-12 || signedOutside >= falloff) return 0.0;
        const double t = signedOutside / falloff;
        return 0.5 + 0.5 * std::cos(3.14159265358979323846 * t);
    };

    if (region.kind == MeshRegionKind::VertexIndices) {
        std::fill(w.begin(), w.end(), 0.0);
        for (const auto vi : region.vertexIndices) {
            if (vi < vertCount) w[vi] = 1.0;
        }
    } else {
        for (std::uint32_t v = 0; v < vertCount; ++v) {
            const double x = xyz[v * 3U + 0U];
            const double y = xyz[v * 3U + 1U];
            const double z = xyz[v * 3U + 2U];
            double val = 0.0;
            if (region.kind == MeshRegionKind::Sphere) {
                const double dx = x - region.center.x;
                const double dy = y - region.center.y;
                const double dz = z - region.center.z;
                const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
                val = smoothWeight(dist - region.radiusMeters);
            } else if (region.kind == MeshRegionKind::Box) {
                const double dx = std::max({region.boxMin.x - x, x - region.boxMax.x, 0.0});
                const double dy = std::max({region.boxMin.y - y, y - region.boxMax.y, 0.0});
                const double dz = std::max({region.boxMin.z - z, z - region.boxMax.z, 0.0});
                const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
                val = smoothWeight(dist);
            } else if (region.kind == MeshRegionKind::HalfSpace) {
                const double signedDist =
                    (x - region.center.x) * pnx +
                    (y - region.center.y) * pny +
                    (z - region.center.z) * pnz;
                val = smoothWeight(-signedDist);
            } else if (region.kind == MeshRegionKind::NormalCone) {
                const double dotVal =
                    vnorm[v * 3U + 0U] * pnx +
                    vnorm[v * 3U + 1U] * pny +
                    vnorm[v * 3U + 2U] * pnz;
                val = smoothWeight(region.minNormalDot - dotVal);
            }
            w[v] = val;
        }
    }
    if (region.invert) {
        for (double& val : w) val = 1.0 - val;
    }
    return w;
}

std::vector<std::uint8_t> computeMeshFaceRegionMask(
    const double* xyz,
    std::uint32_t vertCount,
    const std::uint32_t* idx,
    std::uint32_t triCount,
    const MeshRegionSelector& region) {
    std::vector<std::uint8_t> mask(triCount, 1U);
    if (triCount == 0U || xyz == nullptr || idx == nullptr) return mask;
    if (region.kind == MeshRegionKind::All) {
        if (region.invert) std::fill(mask.begin(), mask.end(), 0U);
        return mask;
    }
    if (region.kind == MeshRegionKind::NormalCone) {
        double pnx = region.planeNormal.x;
        double pny = region.planeNormal.y;
        double pnz = region.planeNormal.z;
        const double pnLen = std::sqrt(pnx * pnx + pny * pny + pnz * pnz);
        if (pnLen > 1e-12) { pnx /= pnLen; pny /= pnLen; pnz /= pnLen; }
        else { pnx = 0.0; pny = 1.0; pnz = 0.0; }
        for (std::uint32_t t = 0; t < triCount; ++t) {
            const auto i0 = idx[t * 3U + 0U];
            const auto i1 = idx[t * 3U + 1U];
            const auto i2 = idx[t * 3U + 2U];
            const double ux = xyz[i1 * 3U + 0U] - xyz[i0 * 3U + 0U];
            const double uy = xyz[i1 * 3U + 1U] - xyz[i0 * 3U + 1U];
            const double uz = xyz[i1 * 3U + 2U] - xyz[i0 * 3U + 2U];
            const double vx = xyz[i2 * 3U + 0U] - xyz[i0 * 3U + 0U];
            const double vy = xyz[i2 * 3U + 1U] - xyz[i0 * 3U + 1U];
            const double vz = xyz[i2 * 3U + 2U] - xyz[i0 * 3U + 2U];
            double nx = uy * vz - uz * vy;
            double ny = uz * vx - ux * vz;
            double nz = ux * vy - uy * vx;
            const double nl = std::sqrt(nx * nx + ny * ny + nz * nz);
            if (nl > 1e-12) { nx /= nl; ny /= nl; nz /= nl; }
            const bool inside = (nx * pnx + ny * pny + nz * pnz) >= region.minNormalDot;
            mask[t] = (inside != region.invert) ? 1U : 0U;
        }
        return mask;
    }
    const auto vw = computeMeshVertexRegionWeights(xyz, vertCount, idx, triCount, region);
    for (std::uint32_t t = 0; t < triCount; ++t) {
        const auto i0 = idx[t * 3U + 0U];
        const auto i1 = idx[t * 3U + 1U];
        const auto i2 = idx[t * 3U + 2U];
        const double avg = (vw[i0] + vw[i1] + vw[i2]) / 3.0;
        mask[t] = (avg >= 0.5) ? 1U : 0U;
    }
    return mask;
}

void blendMeshBufferByRegion(
    const double* inXyz,
    std::uint32_t inVertCount,
    const std::uint32_t* inIdx,
    std::uint32_t inTriCount,
    const MeshRegionSelector& region,
    ScMeshBuffer& buffer) {
    if (region.kind == MeshRegionKind::All && !region.invert) return;
    if (buffer.positions_xyz == nullptr || buffer.vertex_count != inVertCount || inXyz == nullptr) return;
    const auto w = computeMeshVertexRegionWeights(inXyz, inVertCount, inIdx, inTriCount, region);
    for (std::uint32_t v = 0; v < inVertCount; ++v) {
        const double alpha = w[v];
        const double inv = 1.0 - alpha;
        buffer.positions_xyz[v * 3U + 0U] = inXyz[v * 3U + 0U] * inv + buffer.positions_xyz[v * 3U + 0U] * alpha;
        buffer.positions_xyz[v * 3U + 1U] = inXyz[v * 3U + 1U] * inv + buffer.positions_xyz[v * 3U + 1U] * alpha;
        buffer.positions_xyz[v * 3U + 2U] = inXyz[v * 3U + 2U] * inv + buffer.positions_xyz[v * 3U + 2U] * alpha;
    }
}

[[noreturn]] void throwGeometryError(
    std::string_view enTitle,
    std::string_view zhTitle,
    int statusCode,
    std::string_view enHint = {},
    std::string_view zhHint = {}) {
    const char* rawErr = sc_geometry_last_error();
    const std::string detail = (rawErr && rawErr[0] != '\0')
        ? ("status=" + std::to_string(statusCode) + ", backend=" + std::string(rawErr))
        : ("status=" + std::to_string(statusCode));
    sc_geometry_set_last_error("", "");
    stucanvas::backend::throwTracedError(
        "Geometry",
        enTitle,
        zhTitle,
        detail,
        detail,
        enHint,
        zhHint,
        2);
}

constexpr std::string_view assetKindName(AssetKind k) noexcept {
    switch (k) {
    case AssetKind::Empty: return "Empty";
    case AssetKind::Scalar: return "Scalar";
    case AssetKind::Point2d: return "Point2d";
    case AssetKind::Point3d: return "Point3d";
    case AssetKind::Segment2d: return "Segment2d";
    case AssetKind::Segment3d: return "Segment3d";
    case AssetKind::Triangle2d: return "Triangle2d";
    case AssetKind::Triangle3d: return "Triangle3d";
    case AssetKind::Circle2d: return "Circle2d";
    case AssetKind::Rectangle2d: return "Rectangle2d";
    case AssetKind::Line2d: return "Line2d";
    case AssetKind::Ray2d: return "Ray2d";
    case AssetKind::Arc2d: return "Arc2d";
    case AssetKind::Line3d: return "Line3d";
    case AssetKind::Ray3d: return "Ray3d";
    case AssetKind::Circle3d: return "Circle3d";
    case AssetKind::Arc3d: return "Arc3d";
    case AssetKind::Plane3d: return "Plane3d";
    case AssetKind::Patch3d: return "Patch3d";
    case AssetKind::PointCloud2d: return "PointCloud2d";
    case AssetKind::PointCloud3d: return "PointCloud3d";
    case AssetKind::LineSegments2d: return "LineSegments2d";
    case AssetKind::Polyline3d: return "Polyline3d";
    case AssetKind::Mesh2d: return "Mesh2d";
    case AssetKind::Mesh3d: return "Mesh3d";
    case AssetKind::Brep3d: return "Brep3d";
    case AssetKind::Volume3d: return "Volume3d";
    case AssetKind::SvgX2d: return "SvgX2d";
    case AssetKind::MeshValidation3d: return "MeshValidation3d";
    case AssetKind::GeometryMetrics3d: return "GeometryMetrics3d";
    }
    return "Unknown";
}

[[noreturn]] void throwGeometryTypeError(
    std::string_view opName,
    std::string_view expectedDesc,
    AssetKind actualKind,
    std::uint32_t nodeId) {
    const std::string enDetail = std::string(opName) + ": node #" + std::to_string(nodeId) +
        " has tag [" + std::string(assetKindName(actualKind)) + "], expected [" +
        std::string(expectedDesc) + "]";
    const std::string zhDetail = std::string(opName) + "：节点 #" + std::to_string(nodeId) +
        " 的类型标签为 [" + std::string(assetKindName(actualKind)) + "]，期望 [" +
        std::string(expectedDesc) + "]";
    stucanvas::backend::throwTracedError(
        "Geometry",
        "Geometry node type tag mismatch",
        "几何节点类型标签不匹配",
        enDetail,
        zhDetail,
        "Verify upstream node outputTag matches the required input port type.",
        "请检查上游节点的输出类型标签是否与当前输入端口要求一致。",
        2);
}

[[noreturn]] void throwGeometryUnsupportedError(
    std::string_view opName,
    std::string_view enDetail,
    std::string_view zhDetail,
    std::string_view enHint = {},
    std::string_view zhHint = {}) {
    stucanvas::backend::throwTracedError(
        "Geometry",
        std::string(opName) + " unsupported operation",
        std::string(opName) + " 不支持的操作",
        enDetail,
        zhDetail,
        enHint,
        zhHint,
        2);
}

struct ManifoldBufferGuard { ScMeshBuffer* value; ~ManifoldBufferGuard() { sc_manifold_ops_release_mesh(value); } };
struct CgalBufferGuard { ScMeshBuffer* value; ~CgalBufferGuard() { sc_cgal_epeck_release_mesh(value); } };
struct OcctBufferGuard { ScOcctMeshBuffer* value; ~OcctBufferGuard() { sc_occt_release_mesh(value); } };
struct ManifoldPointsGuard { ScPointListBuffer* value; ~ManifoldPointsGuard() { sc_manifold_ops_release_points(value); } };
struct OcctPointsGuard { ScPointListBuffer* value; ~OcctPointsGuard() { sc_occt_release_points(value); } };

[[nodiscard]] std::size_t checkedVolumeVoxelCount(std::uint32_t width, std::uint32_t height, std::uint32_t depth) {
    if (width == 0U || height == 0U || depth == 0U) {
        throw std::invalid_argument("volume dimensions must be positive");
    }
    const auto planeSize = static_cast<std::uint64_t>(width) * height;
    if (planeSize > std::numeric_limits<std::uint32_t>::max() / depth) {
        throw std::length_error("volume voxel count exceeds 32-bit range");
    }
    return static_cast<std::size_t>(planeSize * depth);
}

struct ShapeGuard { std::uint32_t value; ~ShapeGuard() { if (value) sc_occt_release_shape(value); } };

} // namespace

struct AssetStoreAccess {
    static AssetId addMesh3(AssetStore& assets, const double* xyz, std::uint64_t vertexCount,
                            const std::uint32_t* indices, std::uint64_t triangleCount,
                            std::uint32_t node) {
        return assets.addMesh3(xyz, vertexCount, indices, triangleCount, node);
    }
};

namespace {

void publishManifoldMesh(AssetStore& assets, GeometryNode& current, ScMeshBuffer& buffer,
                         double offsetX = 0.0, double offsetY = 0.0, double offsetZ = 0.0) {
    ManifoldBufferGuard guard{&buffer};
    if (buffer.positions_xyz && (offsetX != 0.0 || offsetY != 0.0 || offsetZ != 0.0)) {
        for (std::uint64_t i = 0; i < buffer.vertex_count; ++i) {
            buffer.positions_xyz[i * 3 + 0] += offsetX;
            buffer.positions_xyz[i * 3 + 1] += offsetY;
            buffer.positions_xyz[i * 3 + 2] += offsetZ;
        }
    }
    current.output = AssetStoreAccess::addMesh3(
        assets, buffer.positions_xyz, buffer.vertex_count,
        buffer.triangle_indices, buffer.triangle_count, current.id);
}

void publishCgalMesh(AssetStore& assets, GeometryNode& current, ScMeshBuffer& buffer) {
    CgalBufferGuard guard{&buffer};
    current.output = AssetStoreAccess::addMesh3(
        assets, buffer.positions_xyz, buffer.vertex_count,
        buffer.triangle_indices, buffer.triangle_count, current.id);
}

std::uint8_t requireValidAxis3(Axis3 axis, const char* context) {
    const auto raw = static_cast<std::uint8_t>(axis);
    if (raw > 2U) {
        throw std::invalid_argument(std::string(context) + ": axis must be Axis3::X, Axis3::Y, or Axis3::Z");
    }
    return raw;
}

void reorientZAxisBuffer(ScMeshBuffer& buffer, std::uint8_t axis) noexcept {
    if (!buffer.positions_xyz) return;
    if (axis == 0U) { // +Z -> +X via R_y(+90 deg): (x, y, z) -> (z, y, -x), det = +1
        for (std::uint64_t i = 0; i < buffer.vertex_count; ++i) {
            const double x = buffer.positions_xyz[i * 3 + 0];
            const double z = buffer.positions_xyz[i * 3 + 2];
            buffer.positions_xyz[i * 3 + 0] = z;
            buffer.positions_xyz[i * 3 + 2] = -x;
        }
    } else if (axis == 1U) { // +Z -> +Y via R_x(-90 deg): (x, y, z) -> (x, z, -y), det = +1
        for (std::uint64_t i = 0; i < buffer.vertex_count; ++i) {
            const double y = buffer.positions_xyz[i * 3 + 1];
            const double z = buffer.positions_xyz[i * 3 + 2];
            buffer.positions_xyz[i * 3 + 1] = z;
            buffer.positions_xyz[i * 3 + 2] = -y;
        }
    }
}

void reorientYNormalBuffer(ScMeshBuffer& buffer, std::uint8_t normalAxis) noexcept {
    if (!buffer.positions_xyz) return;
    if (normalAxis == 0U) { // +Y -> +X via R_z(-90 deg): (x, y, z) -> (y, -x, z), det = +1
        for (std::uint64_t i = 0; i < buffer.vertex_count; ++i) {
            const double x = buffer.positions_xyz[i * 3 + 0];
            const double y = buffer.positions_xyz[i * 3 + 1];
            buffer.positions_xyz[i * 3 + 0] = y;
            buffer.positions_xyz[i * 3 + 1] = -x;
        }
    } else if (normalAxis == 2U) { // +Y -> +Z via R_x(+90 deg): (x, y, z) -> (x, -z, y), det = +1
        for (std::uint64_t i = 0; i < buffer.vertex_count; ++i) {
            const double y = buffer.positions_xyz[i * 3 + 1];
            const double z = buffer.positions_xyz[i * 3 + 2];
            buffer.positions_xyz[i * 3 + 1] = -z;
            buffer.positions_xyz[i * 3 + 2] = y;
        }
    }
}

void orientStrutBuffer(ScMeshBuffer& buffer, Point3d start, Point3d end) noexcept {
    if (!buffer.positions_xyz) return;
    const double dx = end.x - start.x;
    const double dy = end.y - start.y;
    const double dz = end.z - start.z;
    const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (len <= 1e-12) return;
    const double dirX = dx / len, dirY = dy / len, dirZ = dz / len;
    const double refX = (std::abs(dirY) < 0.99) ? 0.0 : 1.0;
    const double refY = (std::abs(dirY) < 0.99) ? 1.0 : 0.0;
    const double refZ = 0.0;
    double ux = refY * dirZ - refZ * dirY;
    double uy = refZ * dirX - refX * dirZ;
    double uz = refX * dirY - refY * dirX;
    const double uLen = std::sqrt(ux * ux + uy * uy + uz * uz);
    if (uLen <= 1e-12) return;
    ux /= uLen; uy /= uLen; uz /= uLen;
    const double vx = dirY * uz - dirZ * uy;
    const double vy = dirZ * ux - dirX * uz;
    const double vz = dirX * uy - dirY * ux;
    for (std::uint64_t i = 0; i < buffer.vertex_count; ++i) {
        const double lx = buffer.positions_xyz[i * 3 + 0];
        const double ly = buffer.positions_xyz[i * 3 + 1];
        const double lz = buffer.positions_xyz[i * 3 + 2];
        buffer.positions_xyz[i * 3 + 0] = start.x + ux * lx + vx * ly + dirX * lz;
        buffer.positions_xyz[i * 3 + 1] = start.y + uy * lx + vy * ly + dirY * lz;
        buffer.positions_xyz[i * 3 + 2] = start.z + uz * lx + vz * ly + dirZ * lz;
    }
}

} // namespace

// =========================================================================
// AssetStore (Pimpl - keeps FlexVector/DynamicBuffer out of module BMI)
// =========================================================================

struct AssetStore::Impl {
    struct Mesh2dStorage {
        Mesh2dRecord record{};
        StuCanvas::utils::CowArc<StuCanvas::utils::DynamicBuffer<Point2d>> positions{};
        StuCanvas::utils::CowArc<StuCanvas::utils::DynamicBuffer<std::uint32_t>> indices{};
    };
    struct Mesh3dStorage {
        Mesh3dRecord record{};
        StuCanvas::utils::CowArc<StuCanvas::utils::DynamicBuffer<double>> positions{};
        StuCanvas::utils::CowArc<StuCanvas::utils::DynamicBuffer<std::uint32_t>> indices{};
    };
    struct Volume3dStorage {
        Volume3dRecord record{};
        StuCanvas::utils::DynamicBuffer<float> density{};
        StuCanvas::utils::DynamicBuffer<float> temperature{};
        StuCanvas::utils::DynamicBuffer<float> flame{};
        std::shared_ptr<const void> sparseVdbGrid{};
    };
    struct PointCloud2dStorage {
        PointCloud2dRecord record{};
        StuCanvas::utils::DynamicBuffer<Point2d> points{};
    };
    struct PointCloud3dStorage {
        PointCloud3dRecord record{};
        StuCanvas::utils::DynamicBuffer<Point3d> points{};
    };
    struct LineSegments2dStorage {
        LineSegments2dRecord record{};
        StuCanvas::utils::DynamicBuffer<Segment2d> segments{};
    };
    struct Polyline3dStorage {
        Polyline3dRecord record{};
        StuCanvas::utils::DynamicBuffer<Point3d> points{};
    };

    StuCanvas::utils::PinnedVector<AssetRecord, 1> records_;
    StuCanvas::utils::PinnedVector<StuCanvas::utils::FlexVector<>, 1> nodeSlots_;

    struct SvgXDocHash {
        static std::uint64_t hashTransform(const stucanvas::svgx::SvgXTransform& t, std::uint64_t h) noexcept {
            h = StuCanvas::utils::xxh3HashPod(t.sx, h);
            h = StuCanvas::utils::xxh3HashPod(t.ky, h);
            h = StuCanvas::utils::xxh3HashPod(t.kx, h);
            h = StuCanvas::utils::xxh3HashPod(t.sy, h);
            h = StuCanvas::utils::xxh3HashPod(t.tx, h);
            return StuCanvas::utils::xxh3HashPod(t.ty, h);
        }
        static std::uint64_t hashColor(const stucanvas::svgx::SvgXColor& c, std::uint64_t h) noexcept {
            static_assert(std::has_unique_object_representations_v<stucanvas::svgx::SvgXColor>);
            return StuCanvas::utils::xxh3HashPod(c, h);
        }
        static std::uint64_t hashPaint(const stucanvas::svgx::SvgXPaint& p, std::uint64_t h) noexcept {
            h = StuCanvas::utils::xxh3HashPod(p.kind, h);
            h = hashColor(p.color, h);
            h = StuCanvas::utils::xxh3HashPod(p.opacity, h);
            if (!p.id.empty()) h = StuCanvas::utils::xxh3HashBytes(p.id.data(), p.id.size(), h);
            h = StuCanvas::utils::xxh3HashPod(p.x1, h);
            h = StuCanvas::utils::xxh3HashPod(p.y1, h);
            h = StuCanvas::utils::xxh3HashPod(p.x2, h);
            h = StuCanvas::utils::xxh3HashPod(p.y2, h);
            h = StuCanvas::utils::xxh3HashPod(p.cx, h);
            h = StuCanvas::utils::xxh3HashPod(p.cy, h);
            h = StuCanvas::utils::xxh3HashPod(p.r, h);
            h = StuCanvas::utils::xxh3HashPod(p.fx, h);
            h = StuCanvas::utils::xxh3HashPod(p.fy, h);
            h = StuCanvas::utils::xxh3HashPod(p.fr, h);
            h = StuCanvas::utils::xxh3HashPod(p.spread, h);
            h = hashTransform(p.transform, h);
            h = StuCanvas::utils::xxh3HashPod(p.stops.size(), h);
            for (const auto& s : p.stops) {
                h = StuCanvas::utils::xxh3HashPod(s.offset, h);
                h = hashColor(s.color, h);
            }
            return h;
        }
        static std::uint64_t hashRect(const stucanvas::svgx::SvgXRect& r, std::uint64_t h) noexcept {
            h = StuCanvas::utils::xxh3HashPod(r.minX, h);
            h = StuCanvas::utils::xxh3HashPod(r.minY, h);
            h = StuCanvas::utils::xxh3HashPod(r.maxX, h);
            return StuCanvas::utils::xxh3HashPod(r.maxY, h);
        }
        static std::uint64_t hashSkia(const stucanvas::svgx::SvgXSkiaAttrs& sk, std::uint64_t h) noexcept {
            h = StuCanvas::utils::xxh3HashPod(sk.antiAlias, h);
            h = StuCanvas::utils::xxh3HashPod(sk.dither, h);
            h = StuCanvas::utils::xxh3HashPod(sk.saveLayer, h);
            h = StuCanvas::utils::xxh3HashPod(sk.zIndex, h);
            h = StuCanvas::utils::xxh3HashPod(sk.alpha, h);
            h = StuCanvas::utils::xxh3HashPod(sk.blendMode, h);
            h = StuCanvas::utils::xxh3HashPod(sk.blurSigmaX, h);
            h = StuCanvas::utils::xxh3HashPod(sk.blurSigmaY, h);
            h = StuCanvas::utils::xxh3HashPod(sk.blurTileMode, h);
            h = StuCanvas::utils::xxh3HashPod(sk.backdropBlurSigmaX, h);
            h = StuCanvas::utils::xxh3HashPod(sk.backdropBlurSigmaY, h);
            h = StuCanvas::utils::xxh3HashPod(sk.offsetDx, h);
            h = StuCanvas::utils::xxh3HashPod(sk.offsetDy, h);
            h = StuCanvas::utils::xxh3HashPod(sk.cornerRadius, h);
            h = StuCanvas::utils::xxh3HashPod(sk.lumaToAlpha, h);
            h = StuCanvas::utils::xxh3HashPod(sk.srgbToLinearGamma, h);
            h = StuCanvas::utils::xxh3HashPod(sk.linearToSrgbGamma, h);
            h = StuCanvas::utils::xxh3HashPod(sk.dropShadow.enabled, h);
            if (sk.dropShadow.enabled) {
                h = StuCanvas::utils::xxh3HashPod(sk.dropShadow.shadowOnly, h);
                h = StuCanvas::utils::xxh3HashPod(sk.dropShadow.dx, h);
                h = StuCanvas::utils::xxh3HashPod(sk.dropShadow.dy, h);
                h = StuCanvas::utils::xxh3HashPod(sk.dropShadow.sigmaX, h);
                h = StuCanvas::utils::xxh3HashPod(sk.dropShadow.sigmaY, h);
                h = hashColor(sk.dropShadow.color, h);
            }
            h = StuCanvas::utils::xxh3HashPod(sk.morphology.enabled, h);
            if (sk.morphology.enabled) {
                h = StuCanvas::utils::xxh3HashPod(sk.morphology.dilate, h);
                h = StuCanvas::utils::xxh3HashPod(sk.morphology.radiusX, h);
                h = StuCanvas::utils::xxh3HashPod(sk.morphology.radiusY, h);
            }
            h = StuCanvas::utils::xxh3HashPod(sk.magnifier.enabled, h);
            if (sk.magnifier.enabled) {
                h = hashRect(sk.magnifier.lensBounds, h);
                h = StuCanvas::utils::xxh3HashPod(sk.magnifier.zoomAmount, h);
                h = StuCanvas::utils::xxh3HashPod(sk.magnifier.inset, h);
            }
            h = StuCanvas::utils::xxh3HashPod(sk.convolveMatrix.enabled, h);
            if (sk.convolveMatrix.enabled) {
                h = StuCanvas::utils::xxh3HashPod(sk.convolveMatrix.kernelWidth, h);
                h = StuCanvas::utils::xxh3HashPod(sk.convolveMatrix.kernelHeight, h);
                h = StuCanvas::utils::xxh3HashPod(sk.convolveMatrix.gain, h);
                h = StuCanvas::utils::xxh3HashPod(sk.convolveMatrix.bias, h);
                if (!sk.convolveMatrix.kernel.empty()) {
                    h = StuCanvas::utils::xxh3HashBytes(
                        sk.convolveMatrix.kernel.data(), sk.convolveMatrix.kernel.size() * sizeof(float), h);
                }
            }
            h = StuCanvas::utils::xxh3HashPod(sk.maskBlur.enabled, h);
            if (sk.maskBlur.enabled) {
                h = StuCanvas::utils::xxh3HashPod(sk.maskBlur.style, h);
                h = StuCanvas::utils::xxh3HashPod(sk.maskBlur.sigma, h);
                h = StuCanvas::utils::xxh3HashPod(sk.maskBlur.respectCTM, h);
            }
            h = StuCanvas::utils::xxh3HashPod(sk.colorMatrix.has_value(), h);
            if (sk.colorMatrix.has_value()) {
                h = StuCanvas::utils::xxh3HashBytes(sk.colorMatrix->data(), sizeof(float) * 20U, h);
            }
            h = StuCanvas::utils::xxh3HashPod(sk.colorBlend.enabled, h);
            if (sk.colorBlend.enabled) {
                h = hashColor(sk.colorBlend.color, h);
                h = StuCanvas::utils::xxh3HashPod(sk.colorBlend.mode, h);
            }
            h = StuCanvas::utils::xxh3HashPod(sk.highContrast.enabled, h);
            if (sk.highContrast.enabled) {
                h = StuCanvas::utils::xxh3HashPod(sk.highContrast.grayscale, h);
                h = StuCanvas::utils::xxh3HashPod(sk.highContrast.invertStyle, h);
                h = StuCanvas::utils::xxh3HashPod(sk.highContrast.contrast, h);
            }
            h = StuCanvas::utils::xxh3HashPod(sk.lightingColorFilter.enabled, h);
            if (sk.lightingColorFilter.enabled) {
                h = hashColor(sk.lightingColorFilter.mul, h);
                h = hashColor(sk.lightingColorFilter.add, h);
            }
            h = StuCanvas::utils::xxh3HashPod(sk.trimPath.enabled, h);
            if (sk.trimPath.enabled) {
                h = StuCanvas::utils::xxh3HashPod(sk.trimPath.startT, h);
                h = StuCanvas::utils::xxh3HashPod(sk.trimPath.stopT, h);
                h = StuCanvas::utils::xxh3HashPod(sk.trimPath.inverted, h);
                h = StuCanvas::utils::xxh3HashPod(sk.trimPath.strokeOnly, h);
            }
            h = StuCanvas::utils::xxh3HashPod(sk.discretePath.enabled, h);
            if (sk.discretePath.enabled) {
                h = StuCanvas::utils::xxh3HashPod(sk.discretePath.segLength, h);
                h = StuCanvas::utils::xxh3HashPod(sk.discretePath.deviation, h);
                h = StuCanvas::utils::xxh3HashPod(sk.discretePath.seedAssist, h);
            }
            h = StuCanvas::utils::xxh3HashPod(sk.customShader.index(), h);
            if (const auto* sg = std::get_if<stucanvas::svgx::SvgXSweepGradient>(&sk.customShader)) {
                h = StuCanvas::utils::xxh3HashPod(sg->enabled, h);
                h = StuCanvas::utils::xxh3HashPod(sg->cx, h);
                h = StuCanvas::utils::xxh3HashPod(sg->cy, h);
                h = StuCanvas::utils::xxh3HashPod(sg->startAngle, h);
                h = StuCanvas::utils::xxh3HashPod(sg->endAngle, h);
                for (const auto& st : sg->stops) {
                    h = StuCanvas::utils::xxh3HashPod(st.offset, h);
                    h = hashColor(st.color, h);
                }
            } else if (const auto* pn = std::get_if<stucanvas::svgx::SvgXPerlinNoise>(&sk.customShader)) {
                h = StuCanvas::utils::xxh3HashPod(pn->enabled, h);
                h = StuCanvas::utils::xxh3HashPod(pn->fractal, h);
                h = StuCanvas::utils::xxh3HashPod(pn->baseFreqX, h);
                h = StuCanvas::utils::xxh3HashPod(pn->baseFreqY, h);
                h = StuCanvas::utils::xxh3HashPod(pn->numOctaves, h);
                h = StuCanvas::utils::xxh3HashPod(pn->seed, h);
            } else if (const auto* sl = std::get_if<stucanvas::svgx::SvgXSkiaAttrs::SvgXSkSLShader>(&sk.customShader)) {
                if (!sl->source.empty()) {
                    h = StuCanvas::utils::xxh3HashBytes(sl->source.data(), sl->source.size(), h);
                }
                if (!sl->uniforms.empty()) {
                    h = StuCanvas::utils::xxh3HashBytes(sl->uniforms.data(), sl->uniforms.size() * sizeof(float), h);
                }
            }
            h = StuCanvas::utils::xxh3HashPod(sk.clipRRect.enabled, h);
            if (sk.clipRRect.enabled) {
                h = hashRect(sk.clipRRect.rect, h);
                h = StuCanvas::utils::xxh3HashPod(sk.clipRRect.rx, h);
                h = StuCanvas::utils::xxh3HashPod(sk.clipRRect.ry, h);
                h = StuCanvas::utils::xxh3HashPod(sk.clipRRect.antiAlias, h);
            }
            return h;
        }
        static std::uint64_t hashNode(const stucanvas::svgx::SvgXNode& n, std::uint64_t h) noexcept {
            if (!n.id.empty()) h = StuCanvas::utils::xxh3HashBytes(n.id.data(), n.id.size(), h);
            h = StuCanvas::utils::xxh3HashPod(n.kind(), h);
            h = hashTransform(n.absTransform, h);
            h = hashSkia(n.skia, h);
            if (const auto* g = n.tryGroup()) {
                h = hashTransform(g->transform, h);
                h = StuCanvas::utils::xxh3HashPod(g->opacity, h);
                h = StuCanvas::utils::xxh3HashPod(g->blendMode, h);
                h = StuCanvas::utils::xxh3HashPod(g->isolate, h);
                h = StuCanvas::utils::xxh3HashPod(g->shouldIsolate, h);
                h = StuCanvas::utils::xxh3HashPod(g->clipPath.present, h);
                h = StuCanvas::utils::xxh3HashPod(g->mask.present, h);
                h = StuCanvas::utils::xxh3HashPod(g->filters.size(), h);
                h = StuCanvas::utils::xxh3HashPod(g->children.size(), h);
                for (const auto& c : g->children) h = hashNode(c, h);
            } else if (const auto* p = n.tryPath()) {
                h = StuCanvas::utils::xxh3HashPod(p->visible, h);
                h = StuCanvas::utils::xxh3HashPod(p->paintOrder, h);
                h = StuCanvas::utils::xxh3HashPod(p->fill.present, h);
                if (p->fill.present) {
                    h = StuCanvas::utils::xxh3HashPod(p->fill.opacity, h);
                    h = StuCanvas::utils::xxh3HashPod(p->fill.rule, h);
                    h = hashPaint(p->fill.paint, h);
                }
                h = StuCanvas::utils::xxh3HashPod(p->stroke.present, h);
                if (p->stroke.present) {
                    h = StuCanvas::utils::xxh3HashPod(p->stroke.opacity, h);
                    h = StuCanvas::utils::xxh3HashPod(p->stroke.width, h);
                    h = StuCanvas::utils::xxh3HashPod(p->stroke.miterLimit, h);
                    h = StuCanvas::utils::xxh3HashPod(p->stroke.lineCap, h);
                    h = StuCanvas::utils::xxh3HashPod(p->stroke.lineJoin, h);
                    h = StuCanvas::utils::xxh3HashPod(p->stroke.dashOffset, h);
                    if (!p->stroke.dasharray.empty()) {
                        h = StuCanvas::utils::xxh3HashBytes(
                            p->stroke.dasharray.data(), p->stroke.dasharray.size() * sizeof(double), h);
                    }
                    h = hashPaint(p->stroke.paint, h);
                }
                h = StuCanvas::utils::xxh3HashPod(p->segments.size(), h);
                for (const auto& seg : p->segments) {
                    h = StuCanvas::utils::xxh3HashPod(seg.verb, h);
                    h = StuCanvas::utils::xxh3HashPod(seg.x0, h);
                    h = StuCanvas::utils::xxh3HashPod(seg.y0, h);
                    h = StuCanvas::utils::xxh3HashPod(seg.x1, h);
                    h = StuCanvas::utils::xxh3HashPod(seg.y1, h);
                    h = StuCanvas::utils::xxh3HashPod(seg.x2, h);
                    h = StuCanvas::utils::xxh3HashPod(seg.y2, h);
                    h = StuCanvas::utils::xxh3HashPod(seg.weight, h);
                }
            } else if (const auto* im = n.tryImage()) {
                h = StuCanvas::utils::xxh3HashPod(im->width, h);
                h = StuCanvas::utils::xxh3HashPod(im->height, h);
                if (!im->bytes.empty()) {
                    h = StuCanvas::utils::xxh3HashBytes(im->bytes.data(), im->bytes.size(), h);
                }
            } else if (const auto* tx = n.tryText()) {
                h = StuCanvas::utils::xxh3HashPod(tx->flattened.children.size(), h);
                for (const auto& c : tx->flattened.children) h = hashNode(c, h);
            }
            return h;
        }
        std::uint64_t operator()(const stucanvas::svgx::SvgXDocument& doc) const noexcept {
            std::uint64_t h = StuCanvas::utils::xxh3HashPod(doc.width, 0x517CC1B727220A95ULL);
            h = StuCanvas::utils::xxh3HashPod(doc.height, h);
            return hashNode(doc.root, h);
        }
    };

    StuCanvas::utils::ContentMergePool<
        stucanvas::svgx::SvgXDocument,
        SvgXDocHash,
        std::equal_to<stucanvas::svgx::SvgXDocument>> svgxPool;

    Impl() {
        records_.push_back(AssetRecord{});
        nodeSlots_.emplace_back();
    }

    ~Impl() {
        for (const auto& slot : nodeSlots_) {
            if (const auto* brep = slot.get<Brep3dRecord>(); brep != nullptr && brep->backendShape != 0) {
                sc_occt_release_shape(brep->backendShape);
            }
        }
    }

    static std::uint32_t checkedSize(std::size_t value) {
        if (value > UINT32_MAX) throw std::length_error("asset pool exceeds 32-bit index range");
        return static_cast<std::uint32_t>(value);
    }

    void ensureNodeSlot(std::uint32_t node) {
        if (node == 0) {
            throw std::out_of_range("AssetStore: node id 0 is reserved");
        }
        if (node >= records_.size()) {
            records_.resize(static_cast<std::size_t>(node) + 1U);
            nodeSlots_.resize(static_cast<std::size_t>(node) + 1U);
        }
    }

    AssetId setRecord(AssetKind kind, Representation representation, std::uint32_t node) {
        records_[node] = AssetRecord{kind, representation, node, node, 0};
        return AssetId{node};
    }

    void validate(AssetId id) const {
        if (id.slot == 0 || id.slot >= records_.size() || records_[id.slot].kind == AssetKind::Empty)
            throw std::out_of_range("invalid stateless node asset handle");
    }

    template <class T>
    const T& payload(AssetId id, AssetKind expected) const {
        validate(id);
        const auto& asset = records_[id.slot];
        if (asset.kind != expected || id.slot >= nodeSlots_.size())
            throw std::invalid_argument("asset representation mismatch");
        const T* ptr = nodeSlots_[id.slot].get<T>();
        if (ptr == nullptr) {
            throw std::invalid_argument("asset representation missing in node FlexVector");
        }
        return *ptr;
    }
};

AssetStore::AssetStore() : impl_(std::make_unique<Impl>()) {}
AssetStore::~AssetStore() = default;

void AssetStore::reserve(std::size_t assetCount) {
    impl_->records_.reserve(assetCount + 1);
    impl_->nodeSlots_.reserve(assetCount + 1);
}

std::size_t AssetStore::size() const noexcept {
    return impl_->records_.size() - 1;
}

AssetId AssetStore::addPoint2(Point2d value, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    impl_->nodeSlots_[node].set<Point2d>(value);
    return impl_->setRecord(AssetKind::Point2d, Representation::Analytic2d, node);
}
AssetId AssetStore::addCircle2(Circle2d value, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    impl_->nodeSlots_[node].set<Circle2d>(value);
    return impl_->setRecord(AssetKind::Circle2d, Representation::Analytic2d, node);
}
AssetId AssetStore::addRectangle2(Rectangle2d value, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    impl_->nodeSlots_[node].set<Rectangle2d>(value);
    return impl_->setRecord(AssetKind::Rectangle2d, Representation::Analytic2d, node);
}
AssetId AssetStore::addPoint3(Point3d value, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    impl_->nodeSlots_[node].set<Point3d>(value);
    return impl_->setRecord(AssetKind::Point3d, Representation::Analytic3d, node);
}
AssetId AssetStore::addSegment2(Segment2d value, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    impl_->nodeSlots_[node].set<Segment2d>(value);
    return impl_->setRecord(AssetKind::Segment2d, Representation::Analytic2d, node);
}
AssetId AssetStore::addSegment3(Segment3d value, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    impl_->nodeSlots_[node].set<Segment3d>(value);
    return impl_->setRecord(AssetKind::Segment3d, Representation::Analytic3d, node);
}
AssetId AssetStore::addTriangle2(Triangle2d value, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    impl_->nodeSlots_[node].set<Triangle2d>(value);
    return impl_->setRecord(AssetKind::Triangle2d, Representation::Analytic2d, node);
}
AssetId AssetStore::addTriangle3(Triangle3d value, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    impl_->nodeSlots_[node].set<Triangle3d>(value);
    return impl_->setRecord(AssetKind::Triangle3d, Representation::Analytic3d, node);
}
AssetId AssetStore::addMesh2Triangle(Triangle2d value, std::uint32_t node) {
    const Point2d pts[3] = {value.a, value.b, value.c};
    const std::uint32_t idx[3] = {0, 1, 2};
    return addMesh2(pts, 3, idx, 1, node);
}
AssetId AssetStore::addMesh2(const Point2d* positions, std::uint64_t vertexCount,
                             const std::uint32_t* indices, std::uint64_t triangleCount,
                             std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    auto* storage = impl_->nodeSlots_[node].get<Impl::Mesh2dStorage>();
    if (storage == nullptr) {
        impl_->nodeSlots_[node].set<Impl::Mesh2dStorage>(Impl::Mesh2dStorage{});
        storage = impl_->nodeSlots_[node].get<Impl::Mesh2dStorage>();
    }
    auto& posBuf = storage->positions.write();
    auto& idxBuf = storage->indices.write();
    posBuf.clear();
    idxBuf.clear();
    if (positions && vertexCount > 0) {
        posBuf.assign(positions, positions + vertexCount);
    }
    if (indices && triangleCount > 0) {
        idxBuf.assign(indices, indices + triangleCount * 3U);
    }
    storage->record = Mesh2dRecord{
        0,
        Impl::checkedSize(vertexCount),
        0,
        Impl::checkedSize(triangleCount),
        node,
    };
    return impl_->setRecord(AssetKind::Mesh2d, Representation::Discrete2d, node);
}
AssetId AssetStore::addScalar(double value, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    impl_->nodeSlots_[node].set<double>(value);
    return impl_->setRecord(AssetKind::Scalar, Representation::Analytic2d, node);
}
AssetId AssetStore::addLine2(Line2d value, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    impl_->nodeSlots_[node].set<Line2d>(value);
    return impl_->setRecord(AssetKind::Line2d, Representation::Analytic2d, node);
}
AssetId AssetStore::addRay2(Ray2d value, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    impl_->nodeSlots_[node].set<Ray2d>(value);
    return impl_->setRecord(AssetKind::Ray2d, Representation::Analytic2d, node);
}
AssetId AssetStore::addArc2(Arc2d value, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    impl_->nodeSlots_[node].set<Arc2d>(value);
    return impl_->setRecord(AssetKind::Arc2d, Representation::Analytic2d, node);
}
AssetId AssetStore::addLine3(Line3d value, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    impl_->nodeSlots_[node].set<Line3d>(value);
    return impl_->setRecord(AssetKind::Line3d, Representation::Analytic3d, node);
}
AssetId AssetStore::addRay3(Ray3d value, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    impl_->nodeSlots_[node].set<Ray3d>(value);
    return impl_->setRecord(AssetKind::Ray3d, Representation::Analytic3d, node);
}
AssetId AssetStore::addCircle3(Circle3d value, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    impl_->nodeSlots_[node].set<Circle3d>(value);
    return impl_->setRecord(AssetKind::Circle3d, Representation::Analytic3d, node);
}
AssetId AssetStore::addArc3(Arc3d value, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    impl_->nodeSlots_[node].set<Arc3d>(value);
    return impl_->setRecord(AssetKind::Arc3d, Representation::Analytic3d, node);
}
AssetId AssetStore::addPlane3(Plane3d value, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    impl_->nodeSlots_[node].set<Plane3d>(value);
    return impl_->setRecord(AssetKind::Plane3d, Representation::Analytic3d, node);
}
AssetId AssetStore::addPatch3(Patch3d value, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    impl_->nodeSlots_[node].set<Patch3d>(value);
    return impl_->setRecord(AssetKind::Patch3d, Representation::Analytic3d, node);
}
AssetId AssetStore::addBrep3(std::uint32_t backendShape, std::uint32_t node, double tolerance) {
    impl_->ensureNodeSlot(node);
    if (auto* existing = impl_->nodeSlots_[node].get<Brep3dRecord>(); existing != nullptr) {
        if (existing->backendShape != 0 && existing->backendShape != backendShape) {
            sc_occt_release_shape(existing->backendShape);
        }
    }
    impl_->nodeSlots_[node].set<Brep3dRecord>(Brep3dRecord{backendShape, tolerance});
    return impl_->setRecord(AssetKind::Brep3d, Representation::Brep, node);
}
AssetId AssetStore::addValidation3(MeshValidation3d value, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    impl_->nodeSlots_[node].set<MeshValidation3d>(value);
    return impl_->setRecord(AssetKind::MeshValidation3d, Representation::Discrete3d, node);
}
AssetId AssetStore::addMetrics3(GeometryMetrics3d value, Representation rep, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    impl_->nodeSlots_[node].set<GeometryMetrics3d>(value);
    return impl_->setRecord(AssetKind::GeometryMetrics3d, rep, node);
}
AssetId AssetStore::addMesh3(const double* xyz, std::uint64_t vertexCount,
                             const std::uint32_t* indices, std::uint64_t triangleCount,
                             std::uint32_t node) {
    if (vertexCount > UINT32_MAX || triangleCount > UINT32_MAX / 3)
        throw std::length_error("mesh exceeds supported 32-bit index range");
    if ((vertexCount != 0 && xyz == nullptr) || (triangleCount != 0 && indices == nullptr))
        throw std::invalid_argument("null mesh buffer");
    for (std::uint64_t i = 0; i < triangleCount * 3; ++i)
        if (indices[i] >= vertexCount) throw std::out_of_range("mesh index out of range");

    impl_->ensureNodeSlot(node);
    auto* storage = impl_->nodeSlots_[node].get<Impl::Mesh3dStorage>();
    if (storage == nullptr) {
        impl_->nodeSlots_[node].set<Impl::Mesh3dStorage>(Impl::Mesh3dStorage{});
        storage = impl_->nodeSlots_[node].get<Impl::Mesh3dStorage>();
    }
    auto& posBuf = storage->positions.write();
    auto& idxBuf = storage->indices.write();
    posBuf.clear();
    idxBuf.clear();
    if (vertexCount != 0) {
        posBuf.assign(xyz, xyz + vertexCount * 3U);
    }
    if (triangleCount != 0) {
        idxBuf.assign(indices, indices + triangleCount * 3U);
    }
    storage->record = Mesh3dRecord{
        0U,
        static_cast<std::uint32_t>(vertexCount),
        0U,
        static_cast<std::uint32_t>(triangleCount),
        node};
    return impl_->setRecord(AssetKind::Mesh3d, Representation::Discrete3d, node);
}
AssetId AssetStore::addVolume3(std::uint32_t width, std::uint32_t height, std::uint32_t depth,
                               Point3d boundsMin, Point3d boundsMax, double voxelSize,
                               VolumeFieldKind fieldKind,
                               const float* density, const float* temperature, const float* flame,
                               std::uint32_t node) {
    const std::size_t voxelCountSz = checkedVolumeVoxelCount(width, height, depth);
    if (density == nullptr) {
        throw std::invalid_argument("volume3 density buffer must not be null");
    }

    impl_->ensureNodeSlot(node);
    auto* storage = impl_->nodeSlots_[node].get<Impl::Volume3dStorage>();
    if (storage == nullptr) {
        impl_->nodeSlots_[node].set<Impl::Volume3dStorage>(Impl::Volume3dStorage{});
        storage = impl_->nodeSlots_[node].get<Impl::Volume3dStorage>();
    }
    storage->density.assign(density, density + voxelCountSz);

    const bool hasTemp = (temperature != nullptr);
    if (hasTemp) {
        storage->temperature.assign(temperature, temperature + voxelCountSz);
    } else {
        storage->temperature.clear();
    }

    const bool hasFlm = (flame != nullptr);
    if (hasFlm) {
        storage->flame.assign(flame, flame + voxelCountSz);
    } else {
        storage->flame.clear();
    }

    std::uint64_t hash = 0x9E3779B97F4A7C15ULL;
    hash = StuCanvas::utils::xxh3HashPod(width, hash);
    hash = StuCanvas::utils::xxh3HashPod(height, hash);
    hash = StuCanvas::utils::xxh3HashPod(depth, hash);
    hash = StuCanvas::utils::xxh3HashPod(boundsMin.x, hash);
    hash = StuCanvas::utils::xxh3HashPod(boundsMin.y, hash);
    hash = StuCanvas::utils::xxh3HashPod(boundsMin.z, hash);
    hash = StuCanvas::utils::xxh3HashPod(boundsMax.x, hash);
    hash = StuCanvas::utils::xxh3HashPod(boundsMax.y, hash);
    hash = StuCanvas::utils::xxh3HashPod(boundsMax.z, hash);
    hash = StuCanvas::utils::xxh3HashPod(voxelSize, hash);
    hash = StuCanvas::utils::xxh3HashPod(fieldKind, hash);
    hash = StuCanvas::utils::xxh3HashPod(hasTemp, hash);
    hash = StuCanvas::utils::xxh3HashPod(hasFlm, hash);
    hash = StuCanvas::utils::xxh3HashBytes(density, voxelCountSz * sizeof(float), hash);
    if (hasTemp) hash = StuCanvas::utils::xxh3HashBytes(temperature, voxelCountSz * sizeof(float), hash);
    if (hasFlm) hash = StuCanvas::utils::xxh3HashBytes(flame, voxelCountSz * sizeof(float), hash);

    storage->record = Volume3dRecord{
        width, height, depth,
        boundsMin, boundsMax,
        voxelSize, fieldKind,
        0U, 0U, 0U,
        static_cast<std::uint32_t>(voxelCountSz),
        node,
        hasTemp, hasFlm, hash};
    return impl_->setRecord(AssetKind::Volume3d, Representation::Volume, node);
}
AssetId AssetStore::addPointCloud2(const Point2d* points, std::uint64_t count, std::uint32_t node) {
    if (count > UINT32_MAX) throw std::length_error("point cloud exceeds 32-bit range");
    if (count != 0 && points == nullptr) throw std::invalid_argument("null point cloud buffer");
    impl_->ensureNodeSlot(node);
    auto* storage = impl_->nodeSlots_[node].get<Impl::PointCloud2dStorage>();
    if (storage == nullptr) {
        impl_->nodeSlots_[node].set<Impl::PointCloud2dStorage>(Impl::PointCloud2dStorage{});
        storage = impl_->nodeSlots_[node].get<Impl::PointCloud2dStorage>();
    }
    if (count != 0) storage->points.assign(points, points + count);
    else storage->points.clear();
    storage->record = PointCloud2dRecord{0U, static_cast<std::uint32_t>(count), node};
    return impl_->setRecord(AssetKind::PointCloud2d, Representation::Discrete2d, node);
}
AssetId AssetStore::addPointCloud3(const Point3d* points, std::uint64_t count, std::uint32_t node) {
    if (count > UINT32_MAX) throw std::length_error("point cloud exceeds 32-bit range");
    if (count != 0 && points == nullptr) throw std::invalid_argument("null point cloud buffer");
    impl_->ensureNodeSlot(node);
    auto* storage = impl_->nodeSlots_[node].get<Impl::PointCloud3dStorage>();
    if (storage == nullptr) {
        impl_->nodeSlots_[node].set<Impl::PointCloud3dStorage>(Impl::PointCloud3dStorage{});
        storage = impl_->nodeSlots_[node].get<Impl::PointCloud3dStorage>();
    }
    if (count != 0) storage->points.assign(points, points + count);
    else storage->points.clear();
    storage->record = PointCloud3dRecord{0U, static_cast<std::uint32_t>(count), node};
    return impl_->setRecord(AssetKind::PointCloud3d, Representation::Discrete3d, node);
}
AssetId AssetStore::addLineSegments2(const Segment2d* segments, std::uint64_t count, std::uint32_t node) {
    if (count > UINT32_MAX) throw std::length_error("lineSegments2 exceeds 32-bit range");
    if (count != 0 && segments == nullptr) throw std::invalid_argument("null lineSegments2 buffer");
    impl_->ensureNodeSlot(node);
    auto* storage = impl_->nodeSlots_[node].get<Impl::LineSegments2dStorage>();
    if (storage == nullptr) {
        impl_->nodeSlots_[node].set<Impl::LineSegments2dStorage>(Impl::LineSegments2dStorage{});
        storage = impl_->nodeSlots_[node].get<Impl::LineSegments2dStorage>();
    }
    if (count != 0) storage->segments.assign(segments, segments + count);
    else storage->segments.clear();
    storage->record = LineSegments2dRecord{0U, static_cast<std::uint32_t>(count), node};
    return impl_->setRecord(AssetKind::LineSegments2d, Representation::Discrete2d, node);
}
AssetId AssetStore::addPolyline3(const Point3d* points, std::uint64_t count, std::uint32_t node) {
    if (count > UINT32_MAX) throw std::length_error("polyline3 exceeds 32-bit range");
    if (count != 0 && points == nullptr) throw std::invalid_argument("null polyline3 buffer");
    impl_->ensureNodeSlot(node);
    auto* storage = impl_->nodeSlots_[node].get<Impl::Polyline3dStorage>();
    if (storage == nullptr) {
        impl_->nodeSlots_[node].set<Impl::Polyline3dStorage>(Impl::Polyline3dStorage{});
        storage = impl_->nodeSlots_[node].get<Impl::Polyline3dStorage>();
    }
    if (count != 0) storage->points.assign(points, points + count);
    else storage->points.clear();
    storage->record = Polyline3dRecord{0U, static_cast<std::uint32_t>(count), node};
    return impl_->setRecord(AssetKind::Polyline3d, Representation::Discrete3d, node);
}
AssetId AssetStore::addSvgX(stucanvas::svgx::SvgXDocument doc, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    impl_->nodeSlots_[node].set<StuCanvas::utils::CowArc<stucanvas::svgx::SvgXDocument>>(
        impl_->svgxPool.intern(std::move(doc)));
    return impl_->setRecord(AssetKind::SvgX2d, Representation::Discrete2d, node);
}
AssetId AssetStore::addSvgX(StuCanvas::utils::CowArc<stucanvas::svgx::SvgXDocument> doc, std::uint32_t node) {
    impl_->ensureNodeSlot(node);
    if (doc.valid() && doc.contentHash() == 0ULL) {
        doc = impl_->svgxPool.intern(doc.read());
    }
    impl_->nodeSlots_[node].set<StuCanvas::utils::CowArc<stucanvas::svgx::SvgXDocument>>(std::move(doc));
    return impl_->setRecord(AssetKind::SvgX2d, Representation::Discrete2d, node);
}

const AssetRecord& AssetStore::record(AssetId id) const {
    impl_->validate(id);
    return impl_->records_[id.slot];
}
double AssetStore::scalar(AssetId id) const { return impl_->payload<double>(id, AssetKind::Scalar); }
const Point2d& AssetStore::point2(AssetId id) const { return impl_->payload<Point2d>(id, AssetKind::Point2d); }
const Circle2d& AssetStore::circle2(AssetId id) const { return impl_->payload<Circle2d>(id, AssetKind::Circle2d); }
const Rectangle2d& AssetStore::rectangle2(AssetId id) const { return impl_->payload<Rectangle2d>(id, AssetKind::Rectangle2d); }
const Line2d& AssetStore::line2(AssetId id) const { return impl_->payload<Line2d>(id, AssetKind::Line2d); }
const Ray2d& AssetStore::ray2(AssetId id) const { return impl_->payload<Ray2d>(id, AssetKind::Ray2d); }
const Arc2d& AssetStore::arc2(AssetId id) const { return impl_->payload<Arc2d>(id, AssetKind::Arc2d); }
const Point3d& AssetStore::point3(AssetId id) const { return impl_->payload<Point3d>(id, AssetKind::Point3d); }
const Line3d& AssetStore::line3(AssetId id) const { return impl_->payload<Line3d>(id, AssetKind::Line3d); }
const Ray3d& AssetStore::ray3(AssetId id) const { return impl_->payload<Ray3d>(id, AssetKind::Ray3d); }
const Circle3d& AssetStore::circle3(AssetId id) const { return impl_->payload<Circle3d>(id, AssetKind::Circle3d); }
const Arc3d& AssetStore::arc3(AssetId id) const { return impl_->payload<Arc3d>(id, AssetKind::Arc3d); }
const Plane3d& AssetStore::plane3(AssetId id) const { return impl_->payload<Plane3d>(id, AssetKind::Plane3d); }
const Patch3d& AssetStore::patch3(AssetId id) const { return impl_->payload<Patch3d>(id, AssetKind::Patch3d); }
const Segment2d& AssetStore::segment2(AssetId id) const { return impl_->payload<Segment2d>(id, AssetKind::Segment2d); }
const Segment3d& AssetStore::segment3(AssetId id) const { return impl_->payload<Segment3d>(id, AssetKind::Segment3d); }
const Triangle2d& AssetStore::triangle2(AssetId id) const { return impl_->payload<Triangle2d>(id, AssetKind::Triangle2d); }
const Triangle3d& AssetStore::triangle3(AssetId id) const { return impl_->payload<Triangle3d>(id, AssetKind::Triangle3d); }
const Mesh3dRecord& AssetStore::mesh3(AssetId id) const { return impl_->payload<Impl::Mesh3dStorage>(id, AssetKind::Mesh3d).record; }
const Mesh2dRecord& AssetStore::mesh2(AssetId id) const {
    return impl_->payload<Impl::Mesh2dStorage>(id, AssetKind::Mesh2d).record;
}
const Point2d* AssetStore::mesh2Positions(const Mesh2dRecord& mesh) const noexcept {
    if (mesh.positionCount == 0 || mesh.ownerNode >= impl_->nodeSlots_.size()) return nullptr;
    const auto* st = impl_->nodeSlots_[mesh.ownerNode].get<Impl::Mesh2dStorage>();
    return (st && st->positions.valid()) ? st->positions.read().data() : nullptr;
}
const std::uint32_t* AssetStore::mesh2Indices(const Mesh2dRecord& mesh) const noexcept {
    if (mesh.triangleCount == 0 || mesh.ownerNode >= impl_->nodeSlots_.size()) return nullptr;
    const auto* st = impl_->nodeSlots_[mesh.ownerNode].get<Impl::Mesh2dStorage>();
    return (st && st->indices.valid()) ? st->indices.read().data() : nullptr;
}
const PointCloud2dRecord& AssetStore::pointCloud2(AssetId id) const {
    return impl_->payload<Impl::PointCloud2dStorage>(id, AssetKind::PointCloud2d).record;
}
const PointCloud3dRecord& AssetStore::pointCloud3(AssetId id) const {
    return impl_->payload<Impl::PointCloud3dStorage>(id, AssetKind::PointCloud3d).record;
}
const LineSegments2dRecord& AssetStore::lineSegments2(AssetId id) const {
    return impl_->payload<Impl::LineSegments2dStorage>(id, AssetKind::LineSegments2d).record;
}
const Polyline3dRecord& AssetStore::polyline3(AssetId id) const {
    return impl_->payload<Impl::Polyline3dStorage>(id, AssetKind::Polyline3d).record;
}
const Point2d* AssetStore::pointCloud2Points(const PointCloud2dRecord& cloud) const noexcept {
    if (cloud.count == 0 || cloud.ownerNode >= impl_->nodeSlots_.size()) return nullptr;
    const auto* st = impl_->nodeSlots_[cloud.ownerNode].get<Impl::PointCloud2dStorage>();
    return st ? st->points.data() : nullptr;
}
const Point3d* AssetStore::pointCloud3Points(const PointCloud3dRecord& cloud) const noexcept {
    if (cloud.count == 0 || cloud.ownerNode >= impl_->nodeSlots_.size()) return nullptr;
    const auto* st = impl_->nodeSlots_[cloud.ownerNode].get<Impl::PointCloud3dStorage>();
    return st ? st->points.data() : nullptr;
}
const Segment2d* AssetStore::lineSegments2Data(const LineSegments2dRecord& segs) const noexcept {
    if (segs.count == 0 || segs.ownerNode >= impl_->nodeSlots_.size()) return nullptr;
    const auto* st = impl_->nodeSlots_[segs.ownerNode].get<Impl::LineSegments2dStorage>();
    return st ? st->segments.data() : nullptr;
}
const Point3d* AssetStore::polyline3Points(const Polyline3dRecord& poly) const noexcept {
    if (poly.count == 0 || poly.ownerNode >= impl_->nodeSlots_.size()) return nullptr;
    const auto* st = impl_->nodeSlots_[poly.ownerNode].get<Impl::Polyline3dStorage>();
    return st ? st->points.data() : nullptr;
}
const Brep3dRecord& AssetStore::brep3(AssetId id) const { return impl_->payload<Brep3dRecord>(id, AssetKind::Brep3d); }
const Volume3dRecord& AssetStore::volume3(AssetId id) const { return impl_->payload<Impl::Volume3dStorage>(id, AssetKind::Volume3d).record; }
const stucanvas::svgx::SvgXDocument& AssetStore::svgx(AssetId id) const {
    return impl_->payload<StuCanvas::utils::CowArc<stucanvas::svgx::SvgXDocument>>(id, AssetKind::SvgX2d).read();
}
StuCanvas::utils::CowArc<stucanvas::svgx::SvgXDocument> AssetStore::svgxCow(AssetId id) const {
    return impl_->payload<StuCanvas::utils::CowArc<stucanvas::svgx::SvgXDocument>>(id, AssetKind::SvgX2d);
}
AssetMemoryStats AssetStore::memoryStats() const noexcept {
    return AssetMemoryStats{
        .svgxUniquePayloads = impl_->svgxPool.uniqueCount(),
        .svgxMergedHits = impl_->svgxPool.mergedHits(),
    };
}
const MeshValidation3d& AssetStore::validation3(AssetId id) const {
    return impl_->payload<MeshValidation3d>(id, AssetKind::MeshValidation3d);
}
const GeometryMetrics3d& AssetStore::metrics3(AssetId id) const {
    return impl_->payload<GeometryMetrics3d>(id, AssetKind::GeometryMetrics3d);
}
const double* AssetStore::mesh3Positions(const Mesh3dRecord& mesh) const noexcept {
    if (mesh.positionCount == 0 || mesh.ownerNode >= impl_->nodeSlots_.size()) return nullptr;
    const auto* st = impl_->nodeSlots_[mesh.ownerNode].get<Impl::Mesh3dStorage>();
    return (st && st->positions.valid()) ? st->positions.read().data() : nullptr;
}
const std::uint32_t* AssetStore::mesh3Indices(const Mesh3dRecord& mesh) const noexcept {
    if (mesh.triangleCount == 0 || mesh.ownerNode >= impl_->nodeSlots_.size()) return nullptr;
    const auto* st = impl_->nodeSlots_[mesh.ownerNode].get<Impl::Mesh3dStorage>();
    return (st && st->indices.valid()) ? st->indices.read().data() : nullptr;
}
const float* AssetStore::volume3Density(const Volume3dRecord& vol) const noexcept {
    if (vol.voxelCount == 0 || vol.ownerNode >= impl_->nodeSlots_.size()) return nullptr;
    const auto* st = impl_->nodeSlots_[vol.ownerNode].get<Impl::Volume3dStorage>();
    return st ? st->density.data() : nullptr;
}
const float* AssetStore::volume3Temperature(const Volume3dRecord& vol) const noexcept {
    if (!vol.hasTemperature || vol.voxelCount == 0 || vol.ownerNode >= impl_->nodeSlots_.size()) return nullptr;
    const auto* st = impl_->nodeSlots_[vol.ownerNode].get<Impl::Volume3dStorage>();
    return st ? st->temperature.data() : nullptr;
}
const float* AssetStore::volume3Flame(const Volume3dRecord& vol) const noexcept {
    if (!vol.hasFlame || vol.voxelCount == 0 || vol.ownerNode >= impl_->nodeSlots_.size()) return nullptr;
    const auto* st = impl_->nodeSlots_[vol.ownerNode].get<Impl::Volume3dStorage>();
    return st ? st->flame.data() : nullptr;
}

// =========================================================================
// GeoArtDag
// =========================================================================

GeoArtDag::GeoArtDag(std::size_t expectedNodes) {
    nodes_.reserve(expectedNodes + 1);
    nodes_.push_back(GeometryNode{});
    assets_.reserve(expectedNodes * 2);
}

const GeometryNode& GeoArtDag::node(std::uint32_t id) const { return requireNode(id); }

BrepShapeStats GeoArtDag::brepStats(AssetId id) const {
    const auto& brep = assets_.brep3(id);
    BrepShapeStats stats{};
    if (sc_occt_shape_stats(brep.backendShape, &stats.solids, &stats.shells,
                            &stats.faces, &stats.edges) != 0) {
        throw std::runtime_error("OCCT shape stats query failed");
    }
    return stats;
}

std::uint32_t GeoArtDag::createScalar(double value) {
    requireFinite(value, "scalar must be finite");
    auto item = makeNode(GeometryNodeKind::Scalar);
    item.scalar = value;
    const auto id = append(std::move(item));
    nodes_[id].output = assets_.addScalar(value, id);
    nodes_[id].dirty = false;
    return id;
}

void GeoArtDag::modifyScalar(std::uint32_t scalarNodeId, double value) {
    auto& target = mutableNode(scalarNodeId);
    if (target.kind != GeometryNodeKind::Scalar) {
        throw std::invalid_argument("node is not a free Scalar");
    }
    requireFinite(value, "scalar must be finite");
    target.scalar = value;
    markDirty(scalarNodeId);
}

std::uint32_t GeoArtDag::createDistanceScalar(const DistanceScalarDesc& desc) {
    auto pointA = desc.pointA;
    auto pointB = desc.pointB;

    const auto kA = outputKind(requireNode(pointA).kind);
    const auto kB = outputKind(requireNode(pointB).kind);
    if (!((kA == AssetKind::Point2d && kB == AssetKind::Point2d) ||
          (kA == AssetKind::Point3d && kB == AssetKind::Point3d))) {
        throw std::invalid_argument("DistanceScalar requires two Point2d or two Point3d inputs");
    }
    return createBinary(GeometryNodeKind::DistanceScalar, pointA, pointB);
}

std::uint32_t GeoArtDag::createPoint2(Point2d value) {
    requireFinite(value);
    auto item = makeNode(GeometryNodeKind::Point2);
    item.point2 = value;
    const auto id = append(std::move(item));
    nodes_[id].output = assets_.addPoint2(value, id);
    nodes_[id].dirty = false;
    return id;
}

void GeoArtDag::modifyPoint2(std::uint32_t pointNodeId, Point2d value) {
    auto& target = mutableNode(pointNodeId);
    if (target.kind != GeometryNodeKind::Point2) {
        throw std::invalid_argument("node is not a free Point2");
    }
    requireFinite(value);
    target.point2 = value;
    markDirty(pointNodeId);
}

std::uint32_t GeoArtDag::createCircle2(const Circle2CenterRadiusDesc& desc) {
    auto centerPointId = desc.centerPointId;
    auto radius = desc.radius;

    requireInput(centerPointId, AssetKind::Point2d);
    requirePositive(radius, "invalid circle radius");
    auto item = makeNode(GeometryNodeKind::Circle2);
    item.inputCount = 1;
    item.inputs[0] = centerPointId;
    item.scalar = radius;
    item.integerParameter = 0U; // mode 0: (centerPointId, double radius)
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createCircle2(const Circle2ThreePointsDesc& desc) {
    auto p0Id = desc.p0Id;
    auto p1Id = desc.p1Id;
    auto p2Id = desc.p2Id;

    requireInput(p0Id, AssetKind::Point2d);
    requireInput(p1Id, AssetKind::Point2d);
    requireInput(p2Id, AssetKind::Point2d);
    auto item = makeNode(GeometryNodeKind::Circle2);
    item.inputCount = 3;
    item.inputs[0] = p0Id;
    item.inputs[1] = p1Id;
    item.inputs[2] = p2Id;
    item.integerParameter = 1U; // mode 1: 3-point circle
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createCircle2FromScalar(const Circle2FromScalarDesc& desc) {
    auto centerPointId = desc.centerPointId;
    auto radiusScalarId = desc.radiusScalarId;

    requireInput(centerPointId, AssetKind::Point2d);
    requireInput(radiusScalarId, AssetKind::Scalar);
    auto item = makeNode(GeometryNodeKind::Circle2);
    item.inputCount = 2;
    item.inputs[0] = centerPointId;
    item.inputs[1] = radiusScalarId;
    item.integerParameter = 2U; // mode 2: (centerPointId, scalarId)
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createLine2(const Line2Desc& desc) {
    auto pointA = desc.pointA;
    auto pointB = desc.pointB;

    requireInput(pointA, AssetKind::Point2d);
    requireInput(pointB, AssetKind::Point2d);
    return createBinary(GeometryNodeKind::Line2, pointA, pointB);
}

std::uint32_t GeoArtDag::createPerpendicularLine2(const PerpendicularLine2Desc& desc) {
    auto pointId = desc.pointId;
    auto lineOrRayOrSegId = desc.lineOrRayOrSegId;

    requireInput(pointId, AssetKind::Point2d);
    const auto k = outputKind(requireNode(lineOrRayOrSegId).kind);
    if (k != AssetKind::Line2d && k != AssetKind::Ray2d && k != AssetKind::Segment2d) {
        throw std::invalid_argument("PerpendicularLine2 expects Line2d, Ray2d, or Segment2d");
    }
    return createBinary(GeometryNodeKind::PerpendicularLine2, pointId, lineOrRayOrSegId);
}

std::uint32_t GeoArtDag::createParallelLine2(const ParallelLine2Desc& desc) {
    auto pointId = desc.pointId;
    auto lineOrRayOrSegId = desc.lineOrRayOrSegId;

    requireInput(pointId, AssetKind::Point2d);
    const auto k = outputKind(requireNode(lineOrRayOrSegId).kind);
    if (k != AssetKind::Line2d && k != AssetKind::Ray2d && k != AssetKind::Segment2d) {
        throw std::invalid_argument("ParallelLine2 expects Line2d, Ray2d, or Segment2d");
    }
    return createBinary(GeometryNodeKind::ParallelLine2, pointId, lineOrRayOrSegId);
}

std::uint32_t GeoArtDag::createRay2(const Ray2Desc& desc) {
    auto originPointId = desc.originPointId;
    auto throughPointId = desc.throughPointId;

    requireInput(originPointId, AssetKind::Point2d);
    requireInput(throughPointId, AssetKind::Point2d);
    return createBinary(GeometryNodeKind::Ray2, originPointId, throughPointId);
}

std::uint32_t GeoArtDag::createArc2ByThreePoints(const Arc2ByThreePointsDesc& desc) {
    auto pStartId = desc.pStartId;
    auto pMidId = desc.pMidId;
    auto pEndId = desc.pEndId;

    requireInput(pStartId, AssetKind::Point2d);
    requireInput(pMidId, AssetKind::Point2d);
    requireInput(pEndId, AssetKind::Point2d);
    auto item = makeNode(GeometryNodeKind::Arc2);
    item.inputCount = 3;
    item.inputs[0] = pStartId;
    item.inputs[1] = pMidId;
    item.inputs[2] = pEndId;
    item.integerParameter = 0U; // 3-point arc
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createArc2ByCenterAndPoints(const Arc2ByCenterAndPointsDesc& desc) {
    auto centerPointId = desc.centerPointId;
    auto startPointId = desc.startPointId;
    auto endPointId = desc.endPointId;
    auto counterClockwise = desc.counterClockwise;

    requireInput(centerPointId, AssetKind::Point2d);
    requireInput(startPointId, AssetKind::Point2d);
    requireInput(endPointId, AssetKind::Point2d);
    auto item = makeNode(GeometryNodeKind::Arc2);
    item.inputCount = 3;
    item.inputs[0] = centerPointId;
    item.inputs[1] = startPointId;
    item.inputs[2] = endPointId;
    item.integerParameter = counterClockwise ? 1U : 2U; // 1=CCW, 2=CW
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createPointOnObject2(const PointOnObject2Desc& desc) {
    auto targetId = desc.targetId;
    auto parameterT = desc.parameterT;
    auto mode = desc.mode;

    const auto k = outputKind(requireNode(targetId).kind);
    if (k != AssetKind::Line2d && k != AssetKind::Ray2d && k != AssetKind::Segment2d &&
        k != AssetKind::Circle2d && k != AssetKind::Arc2d && k != AssetKind::PointCloud2d) {
        throwGeometryTypeError("PointOnObject2", "Line2d|Ray2d|Segment2d|Circle2d|Arc2d|PointCloud2d", k, targetId);
    }
    requireFinite(parameterT, "PointOnObject2 parameterT must be finite");
    auto item = makeNode(GeometryNodeKind::PointOnObject2);
    item.inputCount = 1;
    item.inputs[0] = targetId;
    item.scalar = parameterT;
    item.solveMode = mode;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createProjectPointOnObject2(const ProjectPointOnObject2Desc& desc) {
    auto pointId = desc.pointId;
    auto targetId = desc.targetId;
    auto mode = desc.mode;

    requireInput(pointId, AssetKind::Point2d);
    const auto k = outputKind(requireNode(targetId).kind);
    if (k != AssetKind::Line2d && k != AssetKind::Ray2d && k != AssetKind::Segment2d &&
        k != AssetKind::Circle2d && k != AssetKind::Arc2d && k != AssetKind::PointCloud2d) {
        throwGeometryTypeError("ProjectPointOnObject2", "Line2d|Ray2d|Segment2d|Circle2d|Arc2d|PointCloud2d", k, targetId);
    }
    auto item = makeNode(GeometryNodeKind::ProjectPointOnObject2);
    item.inputCount = 2;
    item.inputs[0] = pointId;
    item.inputs[1] = targetId;
    item.solveMode = mode;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createIntersectPoint2(const IntersectPoint2Desc& desc) {
    auto objA = desc.objA;
    auto objB = desc.objB;
    auto rootIndex = desc.rootIndex;
    auto mode = desc.mode;

    auto is2DIntersectable = [](AssetKind k) {
        return k == AssetKind::Line2d || k == AssetKind::Ray2d || k == AssetKind::Segment2d ||
               k == AssetKind::Circle2d || k == AssetKind::Arc2d || k == AssetKind::PointCloud2d;
    };
    const auto kA = outputKind(requireNode(objA).kind);
    const auto kB = outputKind(requireNode(objB).kind);
    if (!is2DIntersectable(kA)) {
        throwGeometryTypeError("IntersectPoint2", "Line2d|Ray2d|Segment2d|Circle2d|Arc2d|PointCloud2d", kA, objA);
    }
    if (!is2DIntersectable(kB)) {
        throwGeometryTypeError("IntersectPoint2", "Line2d|Ray2d|Segment2d|Circle2d|Arc2d|PointCloud2d", kB, objB);
    }
    auto item = makeNode(GeometryNodeKind::IntersectPoint2);
    item.inputCount = 2;
    item.inputs[0] = objA;
    item.inputs[1] = objB;
    item.integerParameter = rootIndex;
    item.solveMode = mode;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createTangentLine2(const TangentLine2Desc& desc) {
    auto pointId = desc.pointId;
    auto circleOrArcId = desc.circleOrArcId;
    auto branchIndex = desc.branchIndex;
    auto mode = desc.mode;

    requireInput(pointId, AssetKind::Point2d);
    const auto k = outputKind(requireNode(circleOrArcId).kind);
    if (k != AssetKind::Circle2d && k != AssetKind::Arc2d) {
        throw std::invalid_argument("TangentLine2 expects Circle2d or Arc2d");
    }
    auto item = makeNode(GeometryNodeKind::TangentLine2);
    item.inputCount = 2;
    item.inputs[0] = pointId;
    item.inputs[1] = circleOrArcId;
    item.integerParameter = branchIndex;
    item.solveMode = mode;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createCommonTangentLine2(const CommonTangentLine2Desc& desc) {
    auto circleA = desc.circleA;
    auto circleB = desc.circleB;
    auto branchIndex = desc.branchIndex;
    auto mode = desc.mode;

    requireInput(circleA, AssetKind::Circle2d);
    requireInput(circleB, AssetKind::Circle2d);
    auto item = makeNode(GeometryNodeKind::CommonTangentLine2);
    item.inputCount = 2;
    item.inputs[0] = circleA;
    item.inputs[1] = circleB;
    item.integerParameter = branchIndex;
    item.solveMode = mode;
    return append(std::move(item));
}

void GeoArtDag::modifyPoint3(std::uint32_t pointNodeId, Point3d value) {
    auto& target = mutableNode(pointNodeId);
    if (target.kind != GeometryNodeKind::Point3) {
        throw std::invalid_argument("node is not a free Point3");
    }
    requireFinite(value);
    target.point3 = value;
    markDirty(pointNodeId);
}

std::uint32_t GeoArtDag::createLine3(const Line3Desc& desc) {
    auto pointA = desc.pointA;
    auto pointB = desc.pointB;

    requireInput(pointA, AssetKind::Point3d);
    requireInput(pointB, AssetKind::Point3d);
    return createBinary(GeometryNodeKind::Line3, pointA, pointB);
}

std::uint32_t GeoArtDag::createRay3(const Ray3Desc& desc) {
    auto originPointId = desc.originPointId;
    auto throughPointId = desc.throughPointId;

    requireInput(originPointId, AssetKind::Point3d);
    requireInput(throughPointId, AssetKind::Point3d);
    return createBinary(GeometryNodeKind::Ray3, originPointId, throughPointId);
}

std::uint32_t GeoArtDag::createCircle3(const Circle3CenterRadiusDesc& desc) {
    auto centerPointId = desc.centerPointId;
    auto radius = desc.radius;
    auto normal = desc.normal;

    requireInput(centerPointId, AssetKind::Point3d);
    requirePositive(radius, "Circle3 radius must be positive");
    requireFinite(normal);
    const double len = std::sqrt(normal.x * normal.x + normal.y * normal.y + normal.z * normal.z);
    if (len <= 1e-12) throw std::invalid_argument("Circle3 normal must be non-zero");
    auto item = makeNode(GeometryNodeKind::Circle3);
    item.inputCount = 1;
    item.inputs[0] = centerPointId;
    item.scalar = radius;
    item.point3 = Point3d{normal.x / len, normal.y / len, normal.z / len};
    item.integerParameter = 0U;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createCircle3(const Circle3ThreePointsDesc& desc) {
    auto p0Id = desc.p0Id;
    auto p1Id = desc.p1Id;
    auto p2Id = desc.p2Id;

    requireInput(p0Id, AssetKind::Point3d);
    requireInput(p1Id, AssetKind::Point3d);
    requireInput(p2Id, AssetKind::Point3d);
    auto item = makeNode(GeometryNodeKind::Circle3);
    item.inputCount = 3;
    item.inputs[0] = p0Id;
    item.inputs[1] = p1Id;
    item.inputs[2] = p2Id;
    item.integerParameter = 1U;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createArc3ByThreePoints(const Arc3ByThreePointsDesc& desc) {
    auto pStartId = desc.pStartId;
    auto pMidId = desc.pMidId;
    auto pEndId = desc.pEndId;

    requireInput(pStartId, AssetKind::Point3d);
    requireInput(pMidId, AssetKind::Point3d);
    requireInput(pEndId, AssetKind::Point3d);
    return createTernary(GeometryNodeKind::Arc3, pStartId, pMidId, pEndId);
}

std::uint32_t GeoArtDag::createPlane3(const Plane3Desc& desc) {
    auto p0Id = desc.p0Id;
    auto p1Id = desc.p1Id;
    auto p2Id = desc.p2Id;

    requireInput(p0Id, AssetKind::Point3d);
    requireInput(p1Id, AssetKind::Point3d);
    requireInput(p2Id, AssetKind::Point3d);
    auto item = makeNode(GeometryNodeKind::Plane3);
    item.inputCount = 3;
    item.inputs[0] = p0Id;
    item.inputs[1] = p1Id;
    item.inputs[2] = p2Id;
    item.integerParameter = 0U;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createPlane3PointNormal(const Plane3PointNormalDesc& desc) {
    auto pointId = desc.pointId;
    auto normal = desc.normal;

    requireInput(pointId, AssetKind::Point3d);
    requireFinite(normal);
    const double len = std::sqrt(normal.x * normal.x + normal.y * normal.y + normal.z * normal.z);
    if (len <= 1e-12) throw std::invalid_argument("Plane3 normal must be non-zero");
    auto item = makeNode(GeometryNodeKind::Plane3);
    item.inputCount = 1;
    item.inputs[0] = pointId;
    item.point3 = Point3d{normal.x / len, normal.y / len, normal.z / len};
    item.integerParameter = 1U;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createPatch3(const Patch3Desc& desc) {
    auto p0Id = desc.p0Id;
    auto p1Id = desc.p1Id;
    auto p2Id = desc.p2Id;
    auto p3Id = desc.p3Id;

    requireInput(p0Id, AssetKind::Point3d);
    requireInput(p1Id, AssetKind::Point3d);
    requireInput(p2Id, AssetKind::Point3d);
    requireInput(p3Id, AssetKind::Point3d);
    auto item = makeNode(GeometryNodeKind::Patch3);
    item.inputCount = 4;
    item.inputs[0] = p0Id;
    item.inputs[1] = p1Id;
    item.inputs[2] = p2Id;
    item.inputs[3] = p3Id;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createPointOnObject3(const PointOnObject3Desc& desc) {
    auto targetId = desc.targetId;
    auto u = desc.u;
    auto v = desc.v;
    auto mode = desc.mode;

    const auto k = outputKind(requireNode(targetId).kind);
    if (k != AssetKind::Line3d && k != AssetKind::Ray3d && k != AssetKind::Segment3d &&
        k != AssetKind::Circle3d && k != AssetKind::Arc3d &&
        k != AssetKind::Plane3d && k != AssetKind::Patch3d && k != AssetKind::PointCloud3d) {
        throwGeometryTypeError("PointOnObject3", "Line3d|Ray3d|Segment3d|Circle3d|Arc3d|Plane3d|Patch3d|PointCloud3d", k, targetId);
    }
    requireFinite(u, "u must be finite");
    requireFinite(v, "v must be finite");
    auto item = makeNode(GeometryNodeKind::PointOnObject3);
    item.inputCount = 1;
    item.inputs[0] = targetId;
    item.scalar = u;
    item.scalar2 = v;
    item.solveMode = mode;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createProjectPointOnObject3(const ProjectPointOnObject3Desc& desc) {
    auto pointId = desc.pointId;
    auto targetId = desc.targetId;
    auto mode = desc.mode;

    requireInput(pointId, AssetKind::Point3d);
    const auto k = outputKind(requireNode(targetId).kind);
    if (k != AssetKind::Line3d && k != AssetKind::Ray3d && k != AssetKind::Segment3d &&
        k != AssetKind::Circle3d && k != AssetKind::Arc3d &&
        k != AssetKind::Plane3d && k != AssetKind::Patch3d &&
        k != AssetKind::PointCloud3d && k != AssetKind::Mesh3d && k != AssetKind::Brep3d) {
        throwGeometryTypeError("ProjectPointOnObject3", "3D curve|Plane3d|Patch3d|PointCloud3d|Mesh3d|Brep3d", k, targetId);
    }
    auto item = makeNode(GeometryNodeKind::ProjectPointOnObject3);
    item.inputCount = 2;
    item.inputs[0] = pointId;
    item.inputs[1] = targetId;
    item.solveMode = mode;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createIntersectPoint3(const IntersectPoint3Desc& desc) {
    auto objA = desc.objA;
    auto objB = desc.objB;
    auto rootIndex = desc.rootIndex;
    auto mode = desc.mode;

    auto is3DIntersectable = [](AssetKind k) {
        return k == AssetKind::Line3d || k == AssetKind::Ray3d || k == AssetKind::Segment3d ||
               k == AssetKind::Circle3d || k == AssetKind::Arc3d ||
               k == AssetKind::Plane3d || k == AssetKind::Patch3d ||
               k == AssetKind::PointCloud3d || k == AssetKind::Mesh3d || k == AssetKind::Brep3d;
    };
    const auto kA = outputKind(requireNode(objA).kind);
    const auto kB = outputKind(requireNode(objB).kind);
    if (!is3DIntersectable(kA)) {
        throwGeometryTypeError("IntersectPoint3", "3D curve|Plane3d|Patch3d|PointCloud3d|Mesh3d|Brep3d", kA, objA);
    }
    if (!is3DIntersectable(kB)) {
        throwGeometryTypeError("IntersectPoint3", "3D curve|Plane3d|Patch3d|PointCloud3d|Mesh3d|Brep3d", kB, objB);
    }
    auto item = makeNode(GeometryNodeKind::IntersectPoint3);
    item.inputCount = 2;
    item.inputs[0] = objA;
    item.inputs[1] = objB;
    item.integerParameter = rootIndex;
    item.solveMode = mode;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createTangentPlane3(const TangentPlane3Desc& desc) {
    auto pointId = desc.pointId;
    auto targetSurfaceId = desc.targetSurfaceId;
    auto mode = desc.mode;

    requireInput(pointId, AssetKind::Point3d);
    const auto k = outputKind(requireNode(targetSurfaceId).kind);
    if (k != AssetKind::Brep3d && k != AssetKind::Mesh3d &&
        k != AssetKind::Plane3d && k != AssetKind::Patch3d) {
        throwGeometryTypeError("TangentPlane3", "Brep3d|Mesh3d|Plane3d|Patch3d", k, targetSurfaceId);
    }
    auto item = makeNode(GeometryNodeKind::TangentPlane3);
    item.inputCount = 2;
    item.inputs[0] = pointId;
    item.inputs[1] = targetSurfaceId;
    item.solveMode = mode;
    return append(std::move(item));
}

namespace {

PlatonicKind platonicKindFromFaceCount(double faceCount) {
    if (!std::isfinite(faceCount)) {
        throw std::invalid_argument("Platonic face count must be finite");
    }
    const long long n = std::llround(faceCount);
    if (std::abs(faceCount - static_cast<double>(n)) > 1e-6) {
        throw std::invalid_argument("Platonic face count must be an integer in {4, 6, 8, 12, 20}");
    }
    switch (n) {
    case 4:  return PlatonicKind::Tetrahedron;
    case 6:  return PlatonicKind::Hexahedron;
    case 8:  return PlatonicKind::Octahedron;
    case 12: return PlatonicKind::Dodecahedron;
    case 20: return PlatonicKind::Icosahedron;
    default: throw std::invalid_argument("Platonic face count must be one of 4, 6, 8, 12, 20");
    }
}

} // namespace

std::uint32_t GeoArtDag::createPlatonicMesh3(const PlatonicMesh3FromNodesDesc& desc) {
    auto kind = desc.kind;
    auto centerPointId = desc.centerPointId;
    auto radiusScalarId = desc.radiusScalarId;

    requireInput(centerPointId, AssetKind::Point3d);
    requireInput(radiusScalarId, AssetKind::Scalar);
    auto item = makeNode(GeometryNodeKind::PlatonicMesh3);
    item.platonicKind = kind;
    item.inputCount = 2;
    item.inputs[0] = centerPointId;
    item.inputs[1] = radiusScalarId;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createPlatonicMesh3FromFaceCount(const PlatonicMesh3FromFaceCountDesc& desc) {
    auto faceCountScalarId = desc.faceCountScalarId;
    auto centerPointId = desc.centerPointId;
    auto radiusScalarId = desc.radiusScalarId;

    requireInput(faceCountScalarId, AssetKind::Scalar);
    requireInput(centerPointId, AssetKind::Point3d);
    requireInput(radiusScalarId, AssetKind::Scalar);
    auto item = makeNode(GeometryNodeKind::PlatonicMesh3);
    item.inputCount = 3;
    item.inputs[0] = centerPointId;
    item.inputs[1] = radiusScalarId;
    item.inputs[2] = faceCountScalarId;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createPlatonicMesh3(const PlatonicMesh3Desc& desc) {
    auto kind = desc.kind;
    auto radius = desc.radius;
    auto center = desc.center;

    requirePositive(radius, "PlatonicMesh3 radius must be positive");
    requireFinite(center);
    return createPlatonicMesh3({.kind = kind, .centerPointId = createPoint3(center), .radiusScalarId = createScalar(radius)});
}

std::uint32_t GeoArtDag::createPlatonicBrep3(const PlatonicBrep3FromNodesDesc& desc) {
    auto kind = desc.kind;
    auto centerPointId = desc.centerPointId;
    auto radiusScalarId = desc.radiusScalarId;

    requireInput(centerPointId, AssetKind::Point3d);
    requireInput(radiusScalarId, AssetKind::Scalar);
    auto item = makeNode(GeometryNodeKind::PlatonicBrep3);
    item.platonicKind = kind;
    item.inputCount = 2;
    item.inputs[0] = centerPointId;
    item.inputs[1] = radiusScalarId;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createPlatonicBrep3FromFaceCount(const PlatonicBrep3FromFaceCountDesc& desc) {
    auto faceCountScalarId = desc.faceCountScalarId;
    auto centerPointId = desc.centerPointId;
    auto radiusScalarId = desc.radiusScalarId;

    requireInput(faceCountScalarId, AssetKind::Scalar);
    requireInput(centerPointId, AssetKind::Point3d);
    requireInput(radiusScalarId, AssetKind::Scalar);
    auto item = makeNode(GeometryNodeKind::PlatonicBrep3);
    item.inputCount = 3;
    item.inputs[0] = centerPointId;
    item.inputs[1] = radiusScalarId;
    item.inputs[2] = faceCountScalarId;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createPlatonicBrep3(const PlatonicBrep3Desc& desc) {
    auto kind = desc.kind;
    auto radius = desc.radius;
    auto center = desc.center;

    requirePositive(radius, "PlatonicBrep3 radius must be positive");
    requireFinite(center);
    return createPlatonicBrep3({.kind = kind, .centerPointId = createPoint3(center), .radiusScalarId = createScalar(radius)});
}

std::uint32_t GeoArtDag::createPatchMesh3(std::uint32_t patchNodeId) {
    requireInput(patchNodeId, AssetKind::Patch3d);
    auto item = makeNode(GeometryNodeKind::PatchMesh3);
    item.inputCount = 1;
    item.inputs[0] = patchNodeId;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createPatchBrep3(const PatchBrep3Desc& desc) {
    auto patchNodeId = desc.patchNodeId;
    auto thickness = desc.thickness;

    requireInput(patchNodeId, AssetKind::Patch3d);
    requirePositive(thickness, "PatchBrep3 thickness must be positive");
    auto item = makeNode(GeometryNodeKind::PatchBrep3);
    item.inputCount = 1;
    item.inputs[0] = patchNodeId;
    item.scalar = thickness;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createImplicitPlot2(const ImplicitPlot2Desc& desc) {
    auto func = desc.func;
    auto xMin = desc.xMin;
    auto xMax = desc.xMax;
    auto yMin = desc.yMin;
    auto yMax = desc.yMax;
    auto samplingThreshold = desc.samplingThreshold;
    auto maxDepth = desc.maxDepth;

    if (!func) throw std::invalid_argument("ImplicitPlot2 function must be non-null");
    requireFinite(xMin, "xMin must be finite");
    requireFinite(xMax, "xMax must be finite");
    requireFinite(yMin, "yMin must be finite");
    requireFinite(yMax, "yMax must be finite");
    if (xMax <= xMin || yMax <= yMin) throw std::invalid_argument("ImplicitPlot2 bounds must be non-empty");
    requirePositive(samplingThreshold, "samplingThreshold must be positive");
    auto item = makeNode(GeometryNodeKind::ImplicitPlot2);
    item.implicit2Func = std::move(func);
    item.plotDomain.xMin = xMin;
    item.plotDomain.xMax = xMax;
    item.plotDomain.yMin = yMin;
    item.plotDomain.yMax = yMax;
    item.scalar = samplingThreshold;
    item.integerParameter = static_cast<std::uint32_t>(std::min<std::uint64_t>(maxDepth, UINT32_MAX));
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createImplicitPlot3(const ImplicitPlot3Desc& desc) {
    auto func = desc.func;
    auto xMin = desc.xMin;
    auto xMax = desc.xMax;
    auto yMin = desc.yMin;
    auto yMax = desc.yMax;
    auto zMin = desc.zMin;
    auto zMax = desc.zMax;
    auto samplingThreshold = desc.samplingThreshold;
    auto maxDepth = desc.maxDepth;

    if (!func) throw std::invalid_argument("ImplicitPlot3 function must be non-null");
    requireFinite(xMin, "xMin must be finite");
    requireFinite(xMax, "xMax must be finite");
    requireFinite(yMin, "yMin must be finite");
    requireFinite(yMax, "yMax must be finite");
    requireFinite(zMin, "zMin must be finite");
    requireFinite(zMax, "zMax must be finite");
    if (xMax <= xMin || yMax <= yMin || zMax <= zMin) {
        throw std::invalid_argument("ImplicitPlot3 bounds must be non-empty");
    }
    requirePositive(samplingThreshold, "samplingThreshold must be positive");
    auto item = makeNode(GeometryNodeKind::ImplicitPlot3);
    item.implicit3Func = std::move(func);
    item.plotDomain.xMin = xMin;
    item.plotDomain.xMax = xMax;
    item.plotDomain.yMin = yMin;
    item.plotDomain.yMax = yMax;
    item.plotDomain.zMin = zMin;
    item.plotDomain.zMax = zMax;
    item.scalar = samplingThreshold;
    item.integerParameter = static_cast<std::uint32_t>(std::min<std::uint64_t>(maxDepth, UINT32_MAX));
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createParametricPlot2(const ParametricPlot2Desc& desc) {
    auto xFunc = desc.xFunc;
    auto yFunc = desc.yFunc;
    auto tMin = desc.tMin;
    auto tMax = desc.tMax;
    auto xMin = desc.xMin;
    auto xMax = desc.xMax;
    auto yMin = desc.yMin;
    auto yMax = desc.yMax;
    auto pointSpacing = desc.pointSpacing;
    auto maxDepth = desc.maxDepth;

    if (!xFunc || !yFunc) throw std::invalid_argument("ParametricPlot2 functions must be non-null");
    requireFinite(tMin, "tMin must be finite");
    requireFinite(tMax, "tMax must be finite");
    if (tMax <= tMin || xMax <= xMin || yMax <= yMin) {
        throw std::invalid_argument("ParametricPlot2 bounds must be non-empty");
    }
    requirePositive(pointSpacing, "pointSpacing must be positive");
    auto item = makeNode(GeometryNodeKind::ParametricPlot2);
    item.param2XFunc = std::move(xFunc);
    item.param2YFunc = std::move(yFunc);
    item.plotDomain.uMin = tMin;
    item.plotDomain.uMax = tMax;
    item.plotDomain.xMin = xMin;
    item.plotDomain.xMax = xMax;
    item.plotDomain.yMin = yMin;
    item.plotDomain.yMax = yMax;
    item.scalar = pointSpacing;
    item.integerParameter = static_cast<std::uint32_t>(std::min<std::uint64_t>(maxDepth, UINT32_MAX));
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createParametricPlot3(const ParametricPlot3Desc& desc) {
    auto xFunc = desc.xFunc;
    auto yFunc = desc.yFunc;
    auto zFunc = desc.zFunc;
    auto uMin = desc.uMin;
    auto uMax = desc.uMax;
    auto vMin = desc.vMin;
    auto vMax = desc.vMax;
    auto xMin = desc.xMin;
    auto xMax = desc.xMax;
    auto yMin = desc.yMin;
    auto yMax = desc.yMax;
    auto zMin = desc.zMin;
    auto zMax = desc.zMax;
    auto pointSpacing = desc.pointSpacing;
    auto maxDepth = desc.maxDepth;

    if (!xFunc || !yFunc || !zFunc) {
        throw std::invalid_argument("ParametricPlot3 functions must be non-null");
    }
    if (uMax <= uMin || vMax <= vMin || xMax <= xMin || yMax <= yMin || zMax <= zMin) {
        throw std::invalid_argument("ParametricPlot3 bounds must be non-empty");
    }
    requirePositive(pointSpacing, "pointSpacing must be positive");
    auto item = makeNode(GeometryNodeKind::ParametricPlot3);
    item.param3XFunc = std::move(xFunc);
    item.param3YFunc = std::move(yFunc);
    item.param3ZFunc = std::move(zFunc);
    item.plotDomain.uMin = uMin;
    item.plotDomain.uMax = uMax;
    item.plotDomain.vMin = vMin;
    item.plotDomain.vMax = vMax;
    item.plotDomain.xMin = xMin;
    item.plotDomain.xMax = xMax;
    item.plotDomain.yMin = yMin;
    item.plotDomain.yMax = yMax;
    item.plotDomain.zMin = zMin;
    item.plotDomain.zMax = zMax;
    item.scalar = pointSpacing;
    item.integerParameter = static_cast<std::uint32_t>(std::min<std::uint64_t>(maxDepth, UINT32_MAX));
    return append(std::move(item));
}

namespace {

void assignImplicitContour2Node(GeometryNode& item, ScalarImplicit2DFunc func,
                                double xMin, double xMax, double yMin, double yMax,
                                double edgeLength, double isoLevel) {
    if (!func) throw std::invalid_argument("ImplicitContour2 function must be non-null");
    if (!std::isfinite(xMin) || !std::isfinite(xMax) || !std::isfinite(yMin) || !std::isfinite(yMax) ||
        !std::isfinite(isoLevel)) {
        throw std::invalid_argument("ImplicitContour2 bounds and isoLevel must be finite");
    }
    if (xMax <= xMin || yMax <= yMin) throw std::invalid_argument("ImplicitContour2 bounds must be non-empty");
    if (!std::isfinite(edgeLength) || edgeLength <= 0.0) {
        throw std::invalid_argument("ImplicitContour2 edgeLength must be positive");
    }
    item.scalarImplicit2Func = std::move(func);
    item.plotDomain.xMin = xMin;
    item.plotDomain.xMax = xMax;
    item.plotDomain.yMin = yMin;
    item.plotDomain.yMax = yMax;
    item.plotDomain.isoLevel = isoLevel;
    item.scalar = edgeLength;
}

void assignImplicitSurfaceMesh3Node(GeometryNode& item, ScalarImplicit3DFunc func,
                                    double xMin, double xMax, double yMin, double yMax, double zMin, double zMax,
                                    double edgeLength, double isoLevel, double tolerance) {
    if (!func) throw std::invalid_argument("ImplicitSurfaceMesh3 function must be non-null");
    if (!std::isfinite(xMin) || !std::isfinite(xMax) || !std::isfinite(yMin) || !std::isfinite(yMax) ||
        !std::isfinite(zMin) || !std::isfinite(zMax) || !std::isfinite(isoLevel) || !std::isfinite(tolerance)) {
        throw std::invalid_argument("ImplicitSurfaceMesh3 parameters must be finite");
    }
    if (xMax <= xMin || yMax <= yMin || zMax <= zMin) {
        throw std::invalid_argument("ImplicitSurfaceMesh3 bounds must be non-empty");
    }
    if (!std::isfinite(edgeLength) || edgeLength <= 0.0) {
        throw std::invalid_argument("ImplicitSurfaceMesh3 edgeLength must be positive");
    }
    item.scalarImplicit3Func = std::move(func);
    item.plotDomain.xMin = xMin;
    item.plotDomain.xMax = xMax;
    item.plotDomain.yMin = yMin;
    item.plotDomain.yMax = yMax;
    item.plotDomain.zMin = zMin;
    item.plotDomain.zMax = zMax;
    item.plotDomain.isoLevel = isoLevel;
    item.scalar = edgeLength;
    item.scalar2 = tolerance;
}

void assignParametricCurve2Node(GeometryNode& item, ScalarParametric2DFunc xFunc, ScalarParametric2DFunc yFunc,
                                double tMin, double tMax, std::uint32_t sampleCount, double deflection) {
    if (!xFunc || !yFunc) throw std::invalid_argument("ParametricCurve2 functions must be non-null");
    if (!std::isfinite(tMin) || !std::isfinite(tMax) || tMax <= tMin) {
        throw std::invalid_argument("ParametricCurve2 parameter range must be non-empty");
    }
    if (!std::isfinite(deflection) || deflection <= 0.0) {
        throw std::invalid_argument("ParametricCurve2 deflection must be positive");
    }
    item.scalarParam2XFunc = std::move(xFunc);
    item.scalarParam2YFunc = std::move(yFunc);
    item.plotDomain.uMin = tMin;
    item.plotDomain.uMax = tMax;
    item.plotDomain.uSamples = std::max<std::uint32_t>(8U, sampleCount);
    item.scalar = deflection;
}

void assignParametricSurfaceMesh3Node(GeometryNode& item,
                                      ScalarParametric3DFunc xFunc, ScalarParametric3DFunc yFunc, ScalarParametric3DFunc zFunc,
                                      double uMin, double uMax, double vMin, double vMax,
                                      std::uint32_t uSamples, std::uint32_t vSamples, double deflection) {
    if (!xFunc || !yFunc || !zFunc) {
        throw std::invalid_argument("ParametricSurfaceMesh3 functions must be non-null");
    }
    if (!std::isfinite(uMin) || !std::isfinite(uMax) || !std::isfinite(vMin) || !std::isfinite(vMax) ||
        uMax <= uMin || vMax <= vMin) {
        throw std::invalid_argument("ParametricSurfaceMesh3 parameter bounds must be non-empty");
    }
    if (!std::isfinite(deflection) || deflection <= 0.0) {
        throw std::invalid_argument("ParametricSurfaceMesh3 deflection must be positive");
    }
    item.scalarParam3XFunc = std::move(xFunc);
    item.scalarParam3YFunc = std::move(yFunc);
    item.scalarParam3ZFunc = std::move(zFunc);
    item.plotDomain.uMin = uMin;
    item.plotDomain.uMax = uMax;
    item.plotDomain.vMin = vMin;
    item.plotDomain.vMax = vMax;
    item.plotDomain.uSamples = std::max<std::uint32_t>(4U, uSamples);
    item.plotDomain.vSamples = std::max<std::uint32_t>(4U, vSamples);
    item.scalar = deflection;
}

} // namespace

std::uint32_t GeoArtDag::createImplicitContour2(const ImplicitContour2Desc& desc) {
    auto func = desc.func;
    auto xMin = desc.xMin;
    auto xMax = desc.xMax;
    auto yMin = desc.yMin;
    auto yMax = desc.yMax;
    auto edgeLength = desc.edgeLength;
    auto isoLevel = desc.isoLevel;

    auto item = makeNode(GeometryNodeKind::ImplicitContour2);
    assignImplicitContour2Node(item, std::move(func), xMin, xMax, yMin, yMax, edgeLength, isoLevel);
    return append(std::move(item));
}

void GeoArtDag::modifyImplicitContour2(const ModifyImplicitContour2Desc& desc) {
    auto nodeId = desc.nodeId;
    auto func = desc.func;
    auto xMin = desc.xMin;
    auto xMax = desc.xMax;
    auto yMin = desc.yMin;
    auto yMax = desc.yMax;
    auto edgeLength = desc.edgeLength;
    auto isoLevel = desc.isoLevel;

    (void)requireNode(nodeId);
    auto& item = nodes_[nodeId];
    if (item.kind != GeometryNodeKind::ImplicitContour2) {
        throw std::invalid_argument("modifyImplicitContour2: node is not ImplicitContour2");
    }
    assignImplicitContour2Node(item, std::move(func), xMin, xMax, yMin, yMax, edgeLength, isoLevel);
    markDirty(nodeId);
}

std::uint32_t GeoArtDag::createImplicitSurfaceMesh3(const ImplicitSurfaceMesh3Desc& desc) {
    auto func = desc.func;
    auto xMin = desc.xMin;
    auto xMax = desc.xMax;
    auto yMin = desc.yMin;
    auto yMax = desc.yMax;
    auto zMin = desc.zMin;
    auto zMax = desc.zMax;
    auto edgeLength = desc.edgeLength;
    auto isoLevel = desc.isoLevel;
    auto tolerance = desc.tolerance;

    auto item = makeNode(GeometryNodeKind::ImplicitSurfaceMesh3);
    assignImplicitSurfaceMesh3Node(item, std::move(func), xMin, xMax, yMin, yMax, zMin, zMax,
                                   edgeLength, isoLevel, tolerance);
    return append(std::move(item));
}

void GeoArtDag::modifyImplicitSurfaceMesh3(const ModifyImplicitSurfaceMesh3Desc& desc) {
    auto nodeId = desc.nodeId;
    auto func = desc.func;
    auto xMin = desc.xMin;
    auto xMax = desc.xMax;
    auto yMin = desc.yMin;
    auto yMax = desc.yMax;
    auto zMin = desc.zMin;
    auto zMax = desc.zMax;
    auto edgeLength = desc.edgeLength;
    auto isoLevel = desc.isoLevel;
    auto tolerance = desc.tolerance;

    (void)requireNode(nodeId);
    auto& item = nodes_[nodeId];
    if (item.kind != GeometryNodeKind::ImplicitSurfaceMesh3) {
        throw std::invalid_argument("modifyImplicitSurfaceMesh3: node is not ImplicitSurfaceMesh3");
    }
    assignImplicitSurfaceMesh3Node(item, std::move(func), xMin, xMax, yMin, yMax, zMin, zMax,
                                   edgeLength, isoLevel, tolerance);
    markDirty(nodeId);
}

std::uint32_t GeoArtDag::createParametricCurve2(const ParametricCurve2Desc& desc) {
    auto xFunc = desc.xFunc;
    auto yFunc = desc.yFunc;
    auto tMin = desc.tMin;
    auto tMax = desc.tMax;
    auto sampleCount = desc.sampleCount;
    auto deflection = desc.deflection;

    auto item = makeNode(GeometryNodeKind::ParametricCurve2);
    assignParametricCurve2Node(item, std::move(xFunc), std::move(yFunc), tMin, tMax, sampleCount, deflection);
    return append(std::move(item));
}

void GeoArtDag::modifyParametricCurve2(const ModifyParametricCurve2Desc& desc) {
    auto nodeId = desc.nodeId;
    auto xFunc = desc.xFunc;
    auto yFunc = desc.yFunc;
    auto tMin = desc.tMin;
    auto tMax = desc.tMax;
    auto sampleCount = desc.sampleCount;
    auto deflection = desc.deflection;

    (void)requireNode(nodeId);
    auto& item = nodes_[nodeId];
    if (item.kind != GeometryNodeKind::ParametricCurve2) {
        throw std::invalid_argument("modifyParametricCurve2: node is not ParametricCurve2");
    }
    assignParametricCurve2Node(item, std::move(xFunc), std::move(yFunc), tMin, tMax, sampleCount, deflection);
    markDirty(nodeId);
}

std::uint32_t GeoArtDag::createParametricSurfaceMesh3(const ParametricSurfaceMesh3Desc& desc) {
    auto xFunc = desc.xFunc;
    auto yFunc = desc.yFunc;
    auto zFunc = desc.zFunc;
    auto uMin = desc.uMin;
    auto uMax = desc.uMax;
    auto vMin = desc.vMin;
    auto vMax = desc.vMax;
    auto uSamples = desc.uSamples;
    auto vSamples = desc.vSamples;
    auto deflection = desc.deflection;

    auto item = makeNode(GeometryNodeKind::ParametricSurfaceMesh3);
    assignParametricSurfaceMesh3Node(item, std::move(xFunc), std::move(yFunc), std::move(zFunc),
                                     uMin, uMax, vMin, vMax, uSamples, vSamples, deflection);
    return append(std::move(item));
}

void GeoArtDag::modifyParametricSurfaceMesh3(const ModifyParametricSurfaceMesh3Desc& desc) {
    auto nodeId = desc.nodeId;
    auto xFunc = desc.xFunc;
    auto yFunc = desc.yFunc;
    auto zFunc = desc.zFunc;
    auto uMin = desc.uMin;
    auto uMax = desc.uMax;
    auto vMin = desc.vMin;
    auto vMax = desc.vMax;
    auto uSamples = desc.uSamples;
    auto vSamples = desc.vSamples;
    auto deflection = desc.deflection;

    (void)requireNode(nodeId);
    auto& item = nodes_[nodeId];
    if (item.kind != GeometryNodeKind::ParametricSurfaceMesh3) {
        throw std::invalid_argument("modifyParametricSurfaceMesh3: node is not ParametricSurfaceMesh3");
    }
    assignParametricSurfaceMesh3Node(item, std::move(xFunc), std::move(yFunc), std::move(zFunc),
                                     uMin, uMax, vMin, vMax, uSamples, vSamples, deflection);
    markDirty(nodeId);
}

std::uint32_t GeoArtDag::createRectangle2(const Rectangle2Desc& desc) {
    auto minimum = desc.minimum;
    auto maximum = desc.maximum;

    requireFinite(minimum);
    requireFinite(maximum);
    if (!(minimum.x < maximum.x && minimum.y < maximum.y))
        throw std::invalid_argument("invalid rectangle bounds");
    auto item = makeNode(GeometryNodeKind::Rectangle2);
    item.point2 = minimum;
    item.boxMaximum = Point3d{maximum.x, maximum.y, 0.0};
    const auto id = append(std::move(item));
    nodes_[id].output = assets_.addRectangle2(Rectangle2d{minimum, maximum}, id);
    nodes_[id].dirty = false;
    return id;
}

std::uint32_t GeoArtDag::createSquare2(const Square2Desc& desc) {
    auto center = desc.center;
    auto side = desc.side;

    requireFinite(center);
    requirePositive(side, "square side must be positive");
    const double half = side * 0.5;
    return createRectangle2({.minimum = Point2d{center.x - half, center.y - half}, .maximum = Point2d{center.x + half, center.y + half}});
}

std::uint32_t GeoArtDag::createBrepPrimitive(const BrepPrimitiveDesc& desc) {
    auto kind = desc.kind;
    auto origin = desc.origin;
    auto a = desc.a;
    auto b = desc.b;
    auto c = desc.c;

    if (kind != GeometryNodeKind::SphereBrep3 && kind != GeometryNodeKind::CylinderBrep3 &&
        kind != GeometryNodeKind::ConeBrep3) {
        throw std::invalid_argument("not a primitive node kind");
    }
    requireFinite(origin);
    requirePositive(a, "invalid primitive dimensions");
    if (kind == GeometryNodeKind::CylinderBrep3) {
        requirePositive(b, "invalid primitive dimensions");
    } else if (kind == GeometryNodeKind::ConeBrep3) {
        requireNonNegative(b, "invalid primitive dimensions");
        requirePositive(c, "invalid primitive dimensions");
    }
    auto item = makeNode(kind);
    item.point3 = origin;
    item.scalar = a;
    item.scalar2 = b;
    item.scalar3 = c;
    const auto id = append(std::move(item));
    nodes_[id].dirty = true;
    return id;
}

std::uint32_t GeoArtDag::createExtrudeCircleBrep3(const ExtrudeCircleBrep3Desc& desc) {
    auto circle = desc.circle;
    auto height = desc.height;

    requireInput(circle, AssetKind::Circle2d);
    requirePositive(height, "extrude height must be positive");
    auto item = makeNode(GeometryNodeKind::ExtrudeBrep3);
    item.inputCount = 1;
    item.inputs[0] = circle;
    item.scalar = height;
    item.integerParameter = 0;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createExtrudeRectangleBrep3(const ExtrudeRectangleBrep3Desc& desc) {
    auto rectangle = desc.rectangle;
    auto height = desc.height;

    requireInput(rectangle, AssetKind::Rectangle2d);
    requirePositive(height, "extrude height must be positive");
    auto item = makeNode(GeometryNodeKind::ExtrudeBrep3);
    item.inputCount = 1;
    item.inputs[0] = rectangle;
    item.scalar = height;
    item.integerParameter = 1;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createSweepCircleBrep3(const SweepCircleBrep3Desc& desc) {
    auto circle = desc.circle;
    auto start = desc.start;
    auto end = desc.end;

    requireInput(circle, AssetKind::Circle2d);
    requireFinite(start);
    requireFinite(end);
    if (start.x == end.x && start.y == end.y && start.z == end.z)
        throw std::invalid_argument("sweep spine must have non-zero length");
    const auto pathStart = createPoint3(start);
    const auto pathEnd = createPoint3(end);
    const auto path = createSegment3({.a = pathStart, .b = pathEnd});
    auto item = makeNode(GeometryNodeKind::SweepBrep3);
    item.inputCount = 2;
    item.inputs[0] = circle;
    item.inputs[1] = path;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createBrepEdgeFeature(const BrepEdgeFeatureDesc& desc) {
    auto brep = desc.brep;
    auto kind = desc.kind;
    auto amount = desc.amount;

    requireInput(brep, AssetKind::Brep3d);
    if (kind != GeometryNodeKind::ChamferBrep3 && kind != GeometryNodeKind::FilletBrep3)
        throw std::invalid_argument("not a B-rep edge feature");
    requirePositive(amount, "feature size must be positive");
    auto item = makeNode(kind);
    item.inputCount = 1;
    item.inputs[0] = brep;
    item.scalar = amount;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createDraftBrep3(const DraftBrep3Desc& desc) {
    auto brep = desc.brep;
    auto faceIndex = desc.faceIndex;
    auto angleRadians = desc.angleRadians;
    auto neutralZ = desc.neutralZ;

    requireInput(brep, AssetKind::Brep3d);
    requireFinite(angleRadians, "draft angle must be finite");
    if (angleRadians == 0.0) throw std::invalid_argument("draft angle must be non-zero");
    requireFinite(neutralZ, "draft neutral Z must be finite");
    auto item = makeNode(GeometryNodeKind::DraftBrep3);
    item.inputCount = 1;
    item.inputs[0] = brep;
    item.scalar = angleRadians;
    item.scalar2 = neutralZ;
    item.integerParameter = faceIndex;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createTorusBrep3(const TorusBrep3Desc& desc) {
    auto origin = desc.origin;
    auto majorRadius = desc.majorRadius;
    auto minorRadius = desc.minorRadius;

    requireFinite(origin);
    requirePositive(majorRadius, "torus major radius must be positive");
    requirePositive(minorRadius, "torus minor radius must be positive");
    if (!(majorRadius > minorRadius))
        throw std::invalid_argument("torus major radius must exceed minor radius");
    auto item = makeNode(GeometryNodeKind::TorusBrep3);
    item.point3 = origin;
    item.scalar = majorRadius;
    item.scalar2 = minorRadius;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createRevolveCircleBrep3(const RevolveCircleBrep3Desc& desc) {
    auto circle = desc.circle;
    auto angleRadians = desc.angleRadians;

    requireInput(circle, AssetKind::Circle2d);
    requirePositive(angleRadians, "revolve angle must be positive");
    const auto& cNode = node(circle);
    if (!cNode.dirty && cNode.output.slot != 0) {
        const auto profile = assets_.circle2(cNode.output);
        if (!(profile.center.x - profile.radius > 0.0))
            throw std::invalid_argument("revolve profile must lie strictly on positive X side of Y axis");
    }
    auto item = makeNode(GeometryNodeKind::RevolveBrep3);
    item.inputCount = 1;
    item.inputs[0] = circle;
    item.scalar = angleRadians;
    item.integerParameter = 0;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createRevolveRectangleBrep3(const RevolveRectangleBrep3Desc& desc) {
    auto rectangle = desc.rectangle;
    auto angleRadians = desc.angleRadians;

    requireInput(rectangle, AssetKind::Rectangle2d);
    requirePositive(angleRadians, "revolve angle must be positive");
    const auto& rNode = node(rectangle);
    if (!rNode.dirty && rNode.output.slot != 0) {
        const auto profile = assets_.rectangle2(rNode.output);
        if (!(profile.minimum.x > 0.0))
            throw std::invalid_argument("revolve profile must lie strictly on positive X side of Y axis");
    }
    auto item = makeNode(GeometryNodeKind::RevolveBrep3);
    item.inputCount = 1;
    item.inputs[0] = rectangle;
    item.scalar = angleRadians;
    item.integerParameter = 1;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createShellBrep3(const ShellBrep3Desc& desc) {
    auto brep = desc.brep;
    auto faceIndex = desc.faceIndex;
    auto thickness = desc.thickness;

    requireInput(brep, AssetKind::Brep3d);
    requirePositive(thickness, "shell thickness must be positive");
    auto item = makeNode(GeometryNodeKind::ShellBrep3);
    item.inputCount = 1;
    item.inputs[0] = brep;
    item.integerParameter = faceIndex;
    item.scalar = thickness;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createTransformBrep3(const TransformBrep3Desc& desc) {
    auto brep = desc.brep;
    auto translation = desc.translation;
    auto rotationDegrees = desc.rotationDegrees;
    auto uniformScale = desc.uniformScale;

    requireInput(brep, AssetKind::Brep3d);
    requireFinite(translation);
    requireFinite(rotationDegrees);
    requirePositive(uniformScale, "B-rep transform scale must be positive");
    auto item = makeNode(GeometryNodeKind::TransformBrep3);
    item.inputCount = 1;
    item.inputs[0] = brep;
    item.point3 = translation;
    item.boxMaximum = rotationDegrees;
    item.scalar = uniformScale;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createMirrorBrep3(const MirrorBrep3Desc& desc) {
    auto brep = desc.brep;
    auto planePoint = desc.planePoint;
    auto planeNormal = desc.planeNormal;

    requireInput(brep, AssetKind::Brep3d);
    requireFinite(planePoint);
    requireFinite(planeNormal);
    if (planeNormal.x == 0.0 && planeNormal.y == 0.0 && planeNormal.z == 0.0)
        throw std::invalid_argument("mirror plane normal must be non-zero");
    auto item = makeNode(GeometryNodeKind::MirrorBrep3);
    item.inputCount = 1;
    item.inputs[0] = brep;
    item.point3 = planePoint;
    item.boxMaximum = planeNormal;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createWedgeBrep3(const WedgeBrep3Desc& desc) {
    auto dx = desc.dx;
    auto dy = desc.dy;
    auto dz = desc.dz;
    auto ltx = desc.ltx;

    requirePositive(dx, "wedge dx must be positive");
    requirePositive(dy, "wedge dy must be positive");
    requirePositive(dz, "wedge dz must be positive");
    requireNonNegative(ltx, "wedge ltx must be non-negative");
    if (!(ltx < dx)) throw std::invalid_argument("wedge ltx must be less than dx");
    auto item = makeNode(GeometryNodeKind::WedgeBrep3);
    item.point3 = Point3d{dx, dy, dz};
    item.scalar = ltx;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createLoftCirclesBrep3(const LoftCirclesBrep3Desc& desc) {
    auto circle0 = desc.circle0;
    auto z0 = desc.z0;
    auto circle1 = desc.circle1;
    auto z1 = desc.z1;

    requireInput(circle0, AssetKind::Circle2d);
    requireInput(circle1, AssetKind::Circle2d);
    requireFinite(z0, "loft z0 must be finite");
    requireFinite(z1, "loft z1 must be finite");
    if (std::abs(z1 - z0) <= 1e-12) throw std::invalid_argument("loft profiles must have distinct Z");
    auto item = makeNode(GeometryNodeKind::LoftBrep3);
    item.inputCount = 2;
    item.inputs = {circle0, circle1, 0};
    item.scalar = z0;
    item.scalar2 = z1;
    item.integerParameter = 0;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createLoftRectanglesBrep3(const LoftRectanglesBrep3Desc& desc) {
    auto rect0 = desc.rect0;
    auto z0 = desc.z0;
    auto rect1 = desc.rect1;
    auto z1 = desc.z1;

    requireInput(rect0, AssetKind::Rectangle2d);
    requireInput(rect1, AssetKind::Rectangle2d);
    requireFinite(z0, "loft z0 must be finite");
    requireFinite(z1, "loft z1 must be finite");
    if (std::abs(z1 - z0) <= 1e-12) throw std::invalid_argument("loft profiles must have distinct Z");
    auto item = makeNode(GeometryNodeKind::LoftBrep3);
    item.inputCount = 2;
    item.inputs = {rect0, rect1, 0};
    item.scalar = z0;
    item.scalar2 = z1;
    item.integerParameter = 1;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createMeasureBrep3(std::uint32_t brep) {
    requireInput(brep, AssetKind::Brep3d);
    auto item = makeNode(GeometryNodeKind::MeasureBrep3);
    item.inputCount = 1;
    item.inputs[0] = brep;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createPoint3(Point3d value) {
    requireFinite(value);
    auto item = makeNode(GeometryNodeKind::Point3);
    item.point3 = value;
    const auto id = append(std::move(item));
    nodes_[id].output = assets_.addPoint3(value, id);
    nodes_[id].dirty = false;
    return id;
}

std::uint32_t GeoArtDag::createMesh3(const Mesh3Desc& desc) {
    auto positions = desc.positions;
    auto vertexCount = desc.vertexCount;
    auto indices = desc.indices;
    auto triangleCount = desc.triangleCount;

    validateMeshInput(positions, vertexCount, indices, triangleCount);
    auto item = makeNode(GeometryNodeKind::RawMesh3);
    const auto id = append(std::move(item));
    nodes_[id].output = assets_.addMesh3(positions, vertexCount, indices, triangleCount, id);
    nodes_[id].dirty = false;
    return id;
}

std::uint32_t GeoArtDag::createSegment2(const Segment2Desc& desc) {
    auto a = desc.a;
    auto b = desc.b;

    requireInput(a, AssetKind::Point2d);
    requireInput(b, AssetKind::Point2d);
    return createBinary(GeometryNodeKind::Segment2, a, b);
}

std::uint32_t GeoArtDag::createSegment3(const Segment3Desc& desc) {
    auto a = desc.a;
    auto b = desc.b;

    requireInput(a, AssetKind::Point3d);
    requireInput(b, AssetKind::Point3d);
    return createBinary(GeometryNodeKind::Segment3, a, b);
}

std::uint32_t GeoArtDag::createTriangle2(const Triangle2Desc& desc) {
    auto a = desc.a;
    auto b = desc.b;
    auto c = desc.c;

    requireInput(a, AssetKind::Point2d);
    requireInput(b, AssetKind::Point2d);
    requireInput(c, AssetKind::Point2d);
    return createTernary(GeometryNodeKind::Triangle2, a, b, c);
}

std::uint32_t GeoArtDag::createTriangle3(const Triangle3Desc& desc) {
    auto a = desc.a;
    auto b = desc.b;
    auto c = desc.c;

    requireInput(a, AssetKind::Point3d);
    requireInput(b, AssetKind::Point3d);
    requireInput(c, AssetKind::Point3d);
    return createTernary(GeometryNodeKind::Triangle3, a, b, c);
}

std::uint32_t GeoArtDag::createTriangulate2(std::uint32_t triangle) {
    requireInput(triangle, AssetKind::Triangle2d);
    auto item = makeNode(GeometryNodeKind::Triangulate2);
    item.inputCount = 1;
    item.inputs[0] = triangle;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createTriangulate3(std::uint32_t triangle) {
    requireInput(triangle, AssetKind::Triangle3d);
    auto item = makeNode(GeometryNodeKind::Triangulate3);
    item.inputCount = 1;
    item.inputs[0] = triangle;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createBoxBrep3(const BoxBrep3Desc& desc) {
    auto minimum = desc.minimum;
    auto maximum = desc.maximum;
    auto tolerance = desc.tolerance;

    requireFinite(minimum);
    requireFinite(maximum);
    requirePositive(tolerance, "box tolerance must be positive");
    if (!(minimum.x < maximum.x && minimum.y < maximum.y && minimum.z < maximum.z))
        throw std::invalid_argument("invalid B-rep box");
    std::uint32_t shape{};
    if (sc_occt_shape_box(minimum.x, minimum.y, minimum.z, maximum.x, maximum.y, maximum.z, &shape) != 0)
        throw std::runtime_error("OCCT box construction failed");
    ShapeGuard guard{shape};
    auto item = makeNode(GeometryNodeKind::BoxBrep3);
    item.point3 = minimum;
    item.boxMaximum = maximum;
    item.scalar = tolerance;
    const auto id = append(std::move(item));
    nodes_[id].output = assets_.addBrep3(shape, id, tolerance);
    guard.value = 0;
    nodes_[id].dirty = false;
    return id;
}

std::uint32_t GeoArtDag::createBrepBoolean3(const BrepBoolean3Desc& desc) {
    auto a = desc.a;
    auto b = desc.b;
    auto operation = desc.operation;
    auto fuzzyTolerance = desc.fuzzyTolerance;

    requireInput(a, AssetKind::Brep3d);
    requireInput(b, AssetKind::Brep3d);
    if (static_cast<std::uint8_t>(operation) > 2 || !std::isfinite(fuzzyTolerance) || fuzzyTolerance < 0.0)
        throw std::invalid_argument("invalid B-rep Boolean options");
    auto item = makeNode(GeometryNodeKind::BooleanBrep3);
    item.inputCount = 2;
    item.inputs = {a, b, 0};
    item.booleanOperation = operation;
    item.scalar = fuzzyTolerance;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createTessellateBrep3(const TessellateBrep3Desc& desc) {
    auto brep = desc.brep;
    auto linearTolerance = desc.linearTolerance;
    auto angularTolerance = desc.angularTolerance;

    requireInput(brep, AssetKind::Brep3d);
    requirePositive(linearTolerance, "tessellation tolerances must be positive");
    requirePositive(angularTolerance, "tessellation tolerances must be positive");
    auto item = makeNode(GeometryNodeKind::TessellateBrep3);
    item.inputCount = 1;
    item.inputs[0] = brep;
    item.scalar = linearTolerance;
    item.point2.x = angularTolerance;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createBoxMesh3(const BoxMesh3Desc& desc) {
    auto size = desc.size;
    auto centered = desc.centered;

    requirePositive(size.x, "mesh box dimensions must be positive");
    requirePositive(size.y, "mesh box dimensions must be positive");
    requirePositive(size.z, "mesh box dimensions must be positive");
    auto item = makeNode(GeometryNodeKind::BoxMesh3);
    item.point3 = size;
    item.integerParameter = centered ? 1u : 0u;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createSphereMesh3(const SphereMesh3Desc& desc) {
    auto radius = desc.radius;
    auto circularSegments = desc.circularSegments;

    requirePositive(radius, "mesh sphere radius must be positive");
    if (circularSegments < 0) throw std::invalid_argument("segments must be non-negative");
    auto item = makeNode(GeometryNodeKind::SphereMesh3);
    item.scalar = radius;
    item.integerParameter = static_cast<std::uint32_t>(circularSegments);
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createCylinderMesh3(const CylinderMesh3Desc& desc) {
    auto height = desc.height;
    auto radiusLow = desc.radiusLow;
    auto radiusHigh = desc.radiusHigh;
    auto circularSegments = desc.circularSegments;
    auto centered = desc.centered;

    requirePositive(height, "mesh cylinder height must be positive");
    requirePositive(radiusLow, "mesh cylinder lower radius must be positive");
    requireNonNegative(radiusHigh, "mesh cylinder upper radius must be non-negative");
    if (circularSegments < 0) throw std::invalid_argument("segments must be non-negative");
    const auto axisParam = requireValidAxis3(desc.axis, "CylinderMesh3");
    auto item = makeNode(GeometryNodeKind::CylinderMesh3);
    item.scalar = height;
    item.scalar2 = radiusLow;
    item.scalar3 = radiusHigh;
    item.integerParameter = static_cast<std::uint32_t>(circularSegments);
    item.axisParameter = axisParam;
    item.boxMaximum.x = centered ? 1.0 : 0.0;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createStrutMesh3(const StrutMesh3Desc& desc) {
    requireFinite(desc.startMeters);
    requireFinite(desc.endMeters);
    requirePositive(desc.radiusStartMeters, "StrutMesh3 radiusStartMeters must be positive");
    requireNonNegative(desc.radiusEndMeters, "StrutMesh3 radiusEndMeters must be non-negative");
    if (desc.circularSegments < 0) throw std::invalid_argument("StrutMesh3 circularSegments must be non-negative");
    const double dx = desc.endMeters.x - desc.startMeters.x;
    const double dy = desc.endMeters.y - desc.startMeters.y;
    const double dz = desc.endMeters.z - desc.startMeters.z;
    if (std::sqrt(dx * dx + dy * dy + dz * dz) <= 1e-9) {
        throw std::invalid_argument("StrutMesh3 startMeters and endMeters must be distinct");
    }
    auto item = makeNode(GeometryNodeKind::StrutMesh3);
    item.point3 = desc.startMeters;
    item.boxMaximum = desc.endMeters;
    item.scalar = desc.radiusStartMeters;
    item.scalar2 = desc.radiusEndMeters;
    item.integerParameter = static_cast<std::uint32_t>(desc.circularSegments);
    return append(std::move(item));
}

void GeoArtDag::modifyStrutMesh3(const ModifyStrutMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::StrutMesh3) throw std::invalid_argument("node is not StrutMesh3");
    requireFinite(desc.startMeters);
    requireFinite(desc.endMeters);
    requirePositive(desc.radiusStartMeters, "StrutMesh3 radiusStartMeters must be positive");
    requireNonNegative(desc.radiusEndMeters, "StrutMesh3 radiusEndMeters must be non-negative");
    if (desc.circularSegments < 0) throw std::invalid_argument("StrutMesh3 circularSegments must be non-negative");
    const double dx = desc.endMeters.x - desc.startMeters.x;
    const double dy = desc.endMeters.y - desc.startMeters.y;
    const double dz = desc.endMeters.z - desc.startMeters.z;
    if (std::sqrt(dx * dx + dy * dy + dz * dz) <= 1e-9) {
        throw std::invalid_argument("StrutMesh3 startMeters and endMeters must be distinct");
    }
    n.point3 = desc.startMeters;
    n.boxMaximum = desc.endMeters;
    n.scalar = desc.radiusStartMeters;
    n.scalar2 = desc.radiusEndMeters;
    n.integerParameter = static_cast<std::uint32_t>(desc.circularSegments);
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createExtrudeCircleMesh3(const ExtrudeCircleMesh3Desc& desc) {
    auto circle = desc.circle;
    auto height = desc.height;
    auto circularSegments = desc.circularSegments;

    requireInput(circle, AssetKind::Circle2d);
    requirePositive(height, "mesh extrude height must be positive");
    if (circularSegments < 0) throw std::invalid_argument("segments must be non-negative");
    auto item = makeNode(GeometryNodeKind::ExtrudeMesh3);
    item.inputCount = 1;
    item.inputs[0] = circle;
    item.scalar = height;
    item.integerParameter = 0;
    item.boxMaximum.x = static_cast<double>(circularSegments);
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createExtrudeRectangleMesh3(const ExtrudeRectangleMesh3Desc& desc) {
    auto rectangle = desc.rectangle;
    auto height = desc.height;

    requireInput(rectangle, AssetKind::Rectangle2d);
    requirePositive(height, "mesh extrude height must be positive");
    auto item = makeNode(GeometryNodeKind::ExtrudeMesh3);
    item.inputCount = 1;
    item.inputs[0] = rectangle;
    item.scalar = height;
    item.integerParameter = 1;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createRevolveCircleMesh3(const RevolveCircleMesh3Desc& desc) {
    auto circle = desc.circle;
    auto revolveDegrees = desc.revolveDegrees;
    auto circularSegments = desc.circularSegments;

    requireInput(circle, AssetKind::Circle2d);
    requirePositive(revolveDegrees, "revolve angle must be positive");
    if (circularSegments < 0) throw std::invalid_argument("segments must be non-negative");
    auto item = makeNode(GeometryNodeKind::RevolveMesh3);
    item.inputCount = 1;
    item.inputs[0] = circle;
    item.scalar = revolveDegrees;
    item.integerParameter = static_cast<std::uint32_t>(circularSegments);
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createTransformMesh3(const TransformMesh3Desc& desc) {
    auto meshNode = desc.meshNode;
    auto translation = desc.translation;
    auto rotationDegrees = desc.rotationDegrees;
    auto scale = desc.scale;

    requireInput(meshNode, AssetKind::Mesh3d);
    requireFinite(translation);
    requireFinite(rotationDegrees);
    requirePositive(scale.x, "mesh transform scale must be positive");
    requirePositive(scale.y, "mesh transform scale must be positive");
    requirePositive(scale.z, "mesh transform scale must be positive");
    auto item = makeNode(GeometryNodeKind::TransformMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    item.point3 = translation;
    item.boxMaximum = rotationDegrees;
    item.scalar = scale.x;
    item.scalar2 = scale.y;
    item.scalar3 = scale.z;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createMirrorMesh3(const MirrorMesh3Desc& desc) {
    auto meshNode = desc.meshNode;
    auto normal = desc.normal;

    requireInput(meshNode, AssetKind::Mesh3d);
    requireFinite(normal);
    if (normal.x == 0.0 && normal.y == 0.0 && normal.z == 0.0)
        throw std::invalid_argument("mirror plane normal must be non-zero");
    auto item = makeNode(GeometryNodeKind::MirrorMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    item.point3 = normal;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createTrimMesh3(const TrimMesh3Desc& desc) {
    auto meshNode = desc.meshNode;
    auto normal = desc.normal;
    auto originOffset = desc.originOffset;

    requireInput(meshNode, AssetKind::Mesh3d);
    requireFinite(normal);
    if (normal.x == 0.0 && normal.y == 0.0 && normal.z == 0.0)
        throw std::invalid_argument("trim plane normal must be non-zero");
    requireFinite(originOffset, "trim origin offset must be finite");
    auto item = makeNode(GeometryNodeKind::TrimMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    item.point3 = normal;
    item.scalar = originOffset;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createHullMesh3(std::uint32_t meshNode) {
    requireInput(meshNode, AssetKind::Mesh3d);
    auto item = makeNode(GeometryNodeKind::HullMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createRefineMesh3(const RefineMesh3Desc& desc) {
    auto meshNode = desc.meshNode;
    auto maxEdgeLength = desc.maxEdgeLength;

    requireInput(meshNode, AssetKind::Mesh3d);
    requirePositive(maxEdgeLength, "refine max edge length must be positive");
    auto item = makeNode(GeometryNodeKind::RefineMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    item.scalar = maxEdgeLength;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createRemesh3(const Remesh3Desc& desc) {
    auto meshNode = desc.meshNode;
    auto targetEdgeLength = desc.targetEdgeLength;
    auto iterations = desc.iterations;

    requireInput(meshNode, AssetKind::Mesh3d);
    requirePositive(targetEdgeLength, "remesh target edge length must be positive");
    if (iterations == 0) throw std::invalid_argument("remesh iterations must be positive");
    auto item = makeNode(GeometryNodeKind::Remesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    item.scalar = targetEdgeLength;
    item.integerParameter = iterations;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createSmoothMesh3(const SmoothMesh3Desc& desc) {
    auto meshNode = desc.meshNode;
    auto timeStep = desc.timeStep;
    auto iterations = desc.iterations;

    requireInput(meshNode, AssetKind::Mesh3d);
    requirePositive(timeStep, "smooth time step must be positive");
    if (iterations == 0) throw std::invalid_argument("smooth iterations must be positive");
    auto item = makeNode(GeometryNodeKind::SmoothMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    item.scalar = timeStep;
    item.integerParameter = iterations;
    item.regionSelector = desc.region;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createRepairMesh3(std::uint32_t meshNode) {
    requireInput(meshNode, AssetKind::Mesh3d);
    auto item = makeNode(GeometryNodeKind::RepairMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createTorusMesh3(const TorusMesh3Desc& desc) {
    auto majorRadius = desc.majorRadius;
    auto minorRadius = desc.minorRadius;
    auto circularSegments = desc.circularSegments;

    requirePositive(majorRadius, "mesh torus major radius must be positive");
    requirePositive(minorRadius, "mesh torus minor radius must be positive");
    if (!(majorRadius > minorRadius))
        throw std::invalid_argument("mesh torus major radius must exceed minor radius");
    if (circularSegments < 0) throw std::invalid_argument("segments must be non-negative");
    const auto axisParam = requireValidAxis3(desc.axis, "TorusMesh3");
    auto item = makeNode(GeometryNodeKind::TorusMesh3);
    item.scalar = majorRadius;
    item.scalar2 = minorRadius;
    item.integerParameter = static_cast<std::uint32_t>(circularSegments);
    item.axisParameter = axisParam;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createScrewMesh3(const ScrewMesh3Desc& desc) {
    auto length = desc.length;
    auto majorRadius = desc.majorRadius;
    auto minorRadius = desc.minorRadius;
    auto pitch = desc.pitch;
    auto circularSegments = desc.circularSegments;
    auto centered = desc.centered;

    requirePositive(length, "mesh screw length must be positive");
    requirePositive(majorRadius, "mesh screw major radius must be positive");
    requirePositive(minorRadius, "mesh screw minor radius must be positive");
    requirePositive(pitch, "mesh screw pitch must be positive");
    if (!(majorRadius > minorRadius))
        throw std::invalid_argument("mesh screw major radius must exceed minor radius");
    if (circularSegments < 0) throw std::invalid_argument("segments must be non-negative");
    const auto axisParam = requireValidAxis3(desc.axis, "ScrewMesh3");
    auto item = makeNode(GeometryNodeKind::ScrewMesh3);
    item.scalar = length;
    item.scalar2 = majorRadius;
    item.scalar3 = minorRadius;
    item.point3.x = pitch;
    item.boxMaximum.x = centered ? 1.0 : 0.0;
    item.integerParameter = static_cast<std::uint32_t>(circularSegments);
    item.axisParameter = axisParam;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createSimplifyMesh3(const SimplifyMesh3Desc& desc) {
    auto meshNode = desc.meshNode;
    auto targetRatio = desc.targetRatio;

    requireInput(meshNode, AssetKind::Mesh3d);
    requirePositive(targetRatio, "simplify target ratio must be in (0, 1)");
    if (!(targetRatio < 1.0))
        throw std::invalid_argument("simplify target ratio must be in (0, 1)");
    auto item = makeNode(GeometryNodeKind::SimplifyMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    item.scalar = targetRatio;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createSmoothRefineMesh3(const SmoothRefineMesh3Desc& desc) {
    auto meshNode = desc.meshNode;
    auto minSharpAngleDeg = desc.minSharpAngleDeg;
    auto minSmoothness = desc.minSmoothness;
    auto subdivisions = desc.subdivisions;

    requireInput(meshNode, AssetKind::Mesh3d);
    requireNonNegative(minSharpAngleDeg, "sharp angle must be in [0, 180]");
    if (minSharpAngleDeg > 180.0) throw std::invalid_argument("sharp angle must be in [0, 180]");
    requireNonNegative(minSmoothness, "smoothness must be in [0, 1]");
    if (minSmoothness > 1.0) throw std::invalid_argument("smoothness must be in [0, 1]");
    if (subdivisions < 2) throw std::invalid_argument("subdivisions must be >= 2");
    auto item = makeNode(GeometryNodeKind::SmoothRefineMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    item.scalar = minSharpAngleDeg;
    item.scalar2 = minSmoothness;
    item.integerParameter = static_cast<std::uint32_t>(subdivisions);
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createFillHolesMesh3(std::uint32_t meshNode) {
    requireInput(meshNode, AssetKind::Mesh3d);
    auto item = makeNode(GeometryNodeKind::FillHolesMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createKeepLargestMesh3(std::uint32_t meshNode) {
    requireInput(meshNode, AssetKind::Mesh3d);
    auto item = makeNode(GeometryNodeKind::KeepLargestMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createMeasureMesh3(std::uint32_t meshNode) {
    requireInput(meshNode, AssetKind::Mesh3d);
    auto item = makeNode(GeometryNodeKind::MeasureMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createMeshBoolean3(const MeshBoolean3Desc& desc) {
    auto a = desc.a;
    auto b = desc.b;
    auto operation = desc.operation;
    auto mode = desc.mode;

    requireInput(a, AssetKind::Mesh3d);
    requireInput(b, AssetKind::Mesh3d);
    if (static_cast<std::uint8_t>(operation) > 2 || static_cast<std::uint8_t>(mode) > 1)
        throw std::invalid_argument("invalid mesh Boolean options");
    auto item = makeNode(GeometryNodeKind::BooleanMesh3);
    item.inputCount = 2;
    item.inputs = {a, b, 0};
    item.booleanOperation = operation;
    item.meshBooleanMode = mode;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createValidateMesh3(std::uint32_t meshNode) {
    requireInput(meshNode, AssetKind::Mesh3d);
    auto item = makeNode(GeometryNodeKind::ValidateMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createPipePathBrep3(const PipePathBrep3Desc& desc) {
    auto spinePoints = desc.spinePoints;
    auto radius = desc.radius;

    if (spinePoints.size() < 2) throw std::invalid_argument("PipePathBrep3 requires at least 2 spine points");
    for (const auto& p : spinePoints) requireFinite(p);
    requirePositive(radius, "PipePathBrep3 radius must be positive");
    auto item = makeNode(GeometryNodeKind::PipePathBrep3);
    item.spinePoints = std::move(spinePoints);
    item.scalar = radius;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createOffsetBrep3(const OffsetBrep3Desc& desc) {
    auto brep = desc.brep;
    auto offset = desc.offset;

    requireInput(brep, AssetKind::Brep3d);
    requireFinite(offset, "OffsetBrep3 offset must be finite");
    auto item = makeNode(GeometryNodeKind::OffsetBrep3);
    item.inputCount = 1;
    item.inputs[0] = brep;
    item.scalar = offset;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createSliceBrepPlane3(const SliceBrepPlane3Desc& desc) {
    auto brep = desc.brep;
    auto planePoint = desc.planePoint;
    auto planeNormal = desc.planeNormal;

    requireInput(brep, AssetKind::Brep3d);
    requireFinite(planePoint);
    requireFinite(planeNormal);
    if (planeNormal.x == 0.0 && planeNormal.y == 0.0 && planeNormal.z == 0.0) {
        throw std::invalid_argument("SliceBrepPlane3 planeNormal must be non-zero");
    }
    auto item = makeNode(GeometryNodeKind::SliceBrepPlane3);
    item.inputCount = 1;
    item.inputs[0] = brep;
    item.point3 = planePoint;
    item.boxMaximum = planeNormal;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createSubdivideLoopMesh3(const SubdivideLoopMesh3Desc& desc) {
    auto meshNode = desc.meshNode;
    auto iterations = desc.iterations;

    requireInput(meshNode, AssetKind::Mesh3d);
    auto item = makeNode(GeometryNodeKind::SubdivideLoopMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    item.integerParameter = std::clamp(iterations, 1U, 4U);
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createExtrudePolygon2Mesh3(const ExtrudePolygon2Mesh3Desc& desc) {
    auto polygon = desc.polygon;
    auto height = desc.height;
    auto centered = desc.centered;

    if (polygon.size() < 3) throw std::invalid_argument("ExtrudePolygon2Mesh3 requires at least 3 points");
    for (const auto& p : polygon) requireFinite(p);
    requirePositive(height, "ExtrudePolygon2Mesh3 height must be positive");
    auto item = makeNode(GeometryNodeKind::ExtrudePolygon2Mesh3);
    item.polygonA = std::move(polygon);
    item.scalar = height;
    item.integerParameter = centered ? 1U : 0U;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createMorphPolygon2Mesh3(const MorphPolygon2Mesh3Desc& desc) {
    auto polyA = desc.polyA;
    auto polyB = desc.polyB;
    auto t = desc.t;
    auto extrudeHeight = desc.extrudeHeight;
    auto resampleCount = desc.resampleCount;
    auto centered = desc.centered;

    if (polyA.size() < 3 || polyB.size() < 3) {
        throw std::invalid_argument("MorphPolygon2Mesh3 requires polygons with at least 3 points");
    }
    for (const auto& p : polyA) requireFinite(p);
    for (const auto& p : polyB) requireFinite(p);
    requireFinite(t, "MorphPolygon2Mesh3 progress t must be finite");
    requirePositive(extrudeHeight, "MorphPolygon2Mesh3 extrudeHeight must be positive");
    auto item = makeNode(GeometryNodeKind::MorphPolygon2Mesh3);
    item.polygonA = std::move(polyA);
    item.polygonB = std::move(polyB);
    item.scalar = t;
    item.scalar2 = extrudeHeight;
    item.integerParameter = (std::clamp(resampleCount, 16U, 1024U) << 1U) | (centered ? 1U : 0U);
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createMorphMesh3(const MorphMesh3Desc& desc) {
    auto meshA = desc.meshA;
    auto meshB = desc.meshB;
    auto t = desc.t;
    auto voxelEdgeLength = desc.voxelEdgeLength;

    requireInput(meshA, AssetKind::Mesh3d);
    requireInput(meshB, AssetKind::Mesh3d);
    return createMorph3({.nodeA = meshA, .nodeB = meshB, .t = t, .voxelEdgeLength = voxelEdgeLength, .brepTolerance = 0.02});
}

std::uint32_t GeoArtDag::createMorphBrep3(const MorphBrep3Desc& desc) {
    auto brepA = desc.brepA;
    auto brepB = desc.brepB;
    auto t = desc.t;
    auto voxelEdgeLength = desc.voxelEdgeLength;
    auto brepTolerance = desc.brepTolerance;

    requireInput(brepA, AssetKind::Brep3d);
    requireInput(brepB, AssetKind::Brep3d);
    return createMorph3({.nodeA = brepA, .nodeB = brepB, .t = t, .voxelEdgeLength = voxelEdgeLength, .brepTolerance = brepTolerance});
}

std::uint32_t GeoArtDag::createMorph3(const Morph3Desc& desc) {
    auto nodeA = desc.nodeA;
    auto nodeB = desc.nodeB;
    auto t = desc.t;
    auto voxelEdgeLength = desc.voxelEdgeLength;
    auto brepTolerance = desc.brepTolerance;

    auto requireMeshOrBrep = [&](std::uint32_t id) {
        const AssetKind k = outputKind(requireNode(id).kind);
        if (k != AssetKind::Mesh3d && k != AssetKind::Brep3d) {
            throw std::invalid_argument("Morph3 inputs must be Mesh3d or Brep3d");
        }
    };
    requireMeshOrBrep(nodeA);
    requireMeshOrBrep(nodeB);
    requireFinite(t, "Morph3 progress t must be finite");
    requireNonNegative(voxelEdgeLength, "Morph3 voxelEdgeLength must be non-negative");
    requirePositive(brepTolerance, "Morph3 brepTolerance must be positive");
    auto item = makeNode(GeometryNodeKind::MorphMesh3);
    item.inputCount = 2;
    item.inputs[0] = nodeA;
    item.inputs[1] = nodeB;
    item.scalar = t;
    item.scalar2 = voxelEdgeLength;
    item.scalar3 = brepTolerance;
    return append(std::move(item));
}

void GeoArtDag::modifyMorphProgress(const ModifyMorphProgressDesc& desc) {
    auto morphNodeId = desc.morphNodeId;
    auto t = desc.t;

    auto& target = mutableNode(morphNodeId);
    if (target.kind != GeometryNodeKind::MorphPolygon2Mesh3 &&
        target.kind != GeometryNodeKind::MorphPolygon2Brep3 &&
        target.kind != GeometryNodeKind::MorphMesh3) {
        throw std::invalid_argument("node is not a Morph node");
    }
    requireFinite(t, "morph progress t must be finite");
    target.scalar = t;
    markDirty(morphNodeId);
}

std::uint32_t GeoArtDag::createScrewBrep3(const ScrewBrep3Desc& desc) {
    auto length = desc.length;
    auto majorRadius = desc.majorRadius;
    auto minorRadius = desc.minorRadius;
    auto pitch = desc.pitch;
    auto centered = desc.centered;

    requirePositive(length, "ScrewBrep3 length must be positive");
    requirePositive(majorRadius, "ScrewBrep3 majorRadius must be positive");
    requirePositive(minorRadius, "ScrewBrep3 minorRadius must be positive");
    requirePositive(pitch, "ScrewBrep3 pitch must be positive");
    if (minorRadius >= majorRadius) throw std::invalid_argument("ScrewBrep3 minorRadius must be < majorRadius");
    auto item = makeNode(GeometryNodeKind::ScrewBrep3);
    item.point3 = Point3d{length, majorRadius, minorRadius};
    item.scalar = pitch;
    item.integerParameter = centered ? 1U : 0U;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createExtrudePolygon2Brep3(const ExtrudePolygon2Brep3Desc& desc) {
    auto polygon = desc.polygon;
    auto height = desc.height;
    auto centered = desc.centered;

    if (polygon.size() < 3) throw std::invalid_argument("ExtrudePolygon2Brep3 requires at least 3 vertices");
    for (const auto& p : polygon) requireFinite(p);
    requirePositive(height, "ExtrudePolygon2Brep3 height must be positive");
    auto item = makeNode(GeometryNodeKind::ExtrudePolygon2Brep3);
    item.polygonA = std::move(polygon);
    item.scalar = height;
    item.integerParameter = centered ? 1U : 0U;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createMorphPolygon2Brep3(const MorphPolygon2Brep3Desc& desc) {
    auto polyA = desc.polyA;
    auto polyB = desc.polyB;
    auto t = desc.t;
    auto extrudeHeight = desc.extrudeHeight;
    auto resampleCount = desc.resampleCount;
    auto centered = desc.centered;

    if (polyA.size() < 3 || polyB.size() < 3) {
        throw std::invalid_argument("MorphPolygon2Brep3 requires at least 3 vertices in both polygons");
    }
    for (const auto& p : polyA) requireFinite(p);
    for (const auto& p : polyB) requireFinite(p);
    requireFinite(t, "MorphPolygon2Brep3 t must be finite");
    requirePositive(extrudeHeight, "MorphPolygon2Brep3 extrudeHeight must be positive");
    if (resampleCount < 8U) throw std::invalid_argument("MorphPolygon2Brep3 resampleCount must be >= 8");
    auto item = makeNode(GeometryNodeKind::MorphPolygon2Brep3);
    item.polygonA = std::move(polyA);
    item.polygonB = std::move(polyB);
    item.scalar = t;
    item.scalar2 = extrudeHeight;
    item.integerParameter = (resampleCount << 1U) | (centered ? 1U : 0U);
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createHullBrep3(std::uint32_t brep) {
    requireInput(brep, AssetKind::Brep3d);
    auto item = makeNode(GeometryNodeKind::HullBrep3);
    item.inputCount = 1;
    item.inputs[0] = brep;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createMeshToBrep3(const MeshToBrep3Desc& desc) {
    auto meshNode = desc.meshNode;
    auto tolerance = desc.tolerance;

    requireInput(meshNode, AssetKind::Mesh3d);
    requirePositive(tolerance, "MeshToBrep3 tolerance must be positive");
    auto item = makeNode(GeometryNodeKind::MeshToBrep3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    item.scalar = tolerance;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createConeMesh3(const ConeMesh3Desc& desc) {
    auto radiusLow = desc.radiusLow;
    auto radiusHigh = desc.radiusHigh;
    auto height = desc.height;
    auto circularSegments = desc.circularSegments;
    auto centered = desc.centered;

    requireNonNegative(radiusLow, "ConeMesh3 radiusLow must be non-negative");
    requireNonNegative(radiusHigh, "ConeMesh3 radiusHigh must be non-negative");
    if (radiusLow <= 0.0 && radiusHigh <= 0.0) throw std::invalid_argument("ConeMesh3 radii cannot both be zero");
    requirePositive(height, "ConeMesh3 height must be positive");
    if (circularSegments < 0) throw std::invalid_argument("circularSegments must be non-negative");
    const auto axisParam = requireValidAxis3(desc.axis, "ConeMesh3");
    auto item = makeNode(GeometryNodeKind::ConeMesh3);
    item.scalar = height;
    item.scalar2 = radiusLow;
    item.scalar3 = radiusHigh;
    item.integerParameter = (static_cast<std::uint32_t>(circularSegments) << 1U) | (centered ? 1U : 0U);
    item.axisParameter = axisParam;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createWedgeMesh3(const WedgeMesh3Desc& desc) {
    auto dx = desc.dx;
    auto dy = desc.dy;
    auto dz = desc.dz;
    auto ltx = desc.ltx;

    requirePositive(dx, "WedgeMesh3 dx must be positive");
    requirePositive(dy, "WedgeMesh3 dy must be positive");
    requirePositive(dz, "WedgeMesh3 dz must be positive");
    requireNonNegative(ltx, "WedgeMesh3 ltx must be non-negative");
    auto item = makeNode(GeometryNodeKind::WedgeMesh3);
    item.point3 = Point3d{dx, dy, dz};
    item.scalar = ltx;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createRevolveRectangleMesh3(const RevolveRectangleMesh3Desc& desc) {
    auto rectangle = desc.rectangle;
    auto revolveDegrees = desc.revolveDegrees;
    auto circularSegments = desc.circularSegments;

    requireInput(rectangle, AssetKind::Rectangle2d);
    requirePositive(revolveDegrees, "revolve degrees must be positive");
    if (circularSegments < 0) throw std::invalid_argument("circularSegments must be non-negative");
    auto item = makeNode(GeometryNodeKind::RevolveMesh3);
    item.inputCount = 1;
    item.inputs[0] = rectangle;
    item.scalar = revolveDegrees;
    item.integerParameter = static_cast<std::uint32_t>(circularSegments);
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createLoftCirclesMesh3(const LoftCirclesMesh3Desc& desc) {
    auto circle0 = desc.circle0;
    auto z0 = desc.z0;
    auto circle1 = desc.circle1;
    auto z1 = desc.z1;

    requireInput(circle0, AssetKind::Circle2d);
    requireInput(circle1, AssetKind::Circle2d);
    requireFinite(z0, "loft z0 must be finite");
    requireFinite(z1, "loft z1 must be finite");
    auto item = makeNode(GeometryNodeKind::LoftMesh3);
    item.inputCount = 2;
    item.inputs[0] = circle0;
    item.inputs[1] = circle1;
    item.scalar = z0;
    item.scalar2 = z1;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createLoftRectanglesMesh3(const LoftRectanglesMesh3Desc& desc) {
    auto rect0 = desc.rect0;
    auto z0 = desc.z0;
    auto rect1 = desc.rect1;
    auto z1 = desc.z1;

    requireInput(rect0, AssetKind::Rectangle2d);
    requireInput(rect1, AssetKind::Rectangle2d);
    requireFinite(z0, "loft z0 must be finite");
    requireFinite(z1, "loft z1 must be finite");
    auto item = makeNode(GeometryNodeKind::LoftMesh3);
    item.inputCount = 2;
    item.inputs[0] = rect0;
    item.inputs[1] = rect1;
    item.scalar = z0;
    item.scalar2 = z1;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createSweepCircleMesh3(const SweepCircleMesh3Desc& desc) {
    auto circle = desc.circle;
    auto start = desc.start;
    auto end = desc.end;

    requireInput(circle, AssetKind::Circle2d);
    requireFinite(start);
    requireFinite(end);
    auto item = makeNode(GeometryNodeKind::SweepMesh3);
    item.inputCount = 1;
    item.inputs[0] = circle;
    item.point3 = start;
    item.boxMaximum = end;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createPipePathMesh3(const PipePathMesh3Desc& desc) {
    auto spinePoints = desc.spinePoints;
    auto radius = desc.radius;

    if (spinePoints.size() < 2) throw std::invalid_argument("PipePathMesh3 requires at least 2 spine points");
    for (const auto& p : spinePoints) requireFinite(p);
    requirePositive(radius, "PipePathMesh3 radius must be positive");
    auto item = makeNode(GeometryNodeKind::PipePathMesh3);
    item.spinePoints = std::move(spinePoints);
    item.scalar = radius;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createOffsetMesh3(const OffsetMesh3Desc& desc) {
    auto meshNode = desc.meshNode;
    auto offset = desc.offset;
    auto voxelEdgeLength = desc.voxelEdgeLength;

    requireInput(meshNode, AssetKind::Mesh3d);
    requireFinite(offset, "OffsetMesh3 offset must be finite");
    requireNonNegative(voxelEdgeLength, "OffsetMesh3 voxelEdgeLength must be non-negative");
    auto item = makeNode(GeometryNodeKind::OffsetMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    item.scalar = offset;
    item.scalar2 = voxelEdgeLength;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createShellMesh3(const ShellMesh3Desc& desc) {
    auto meshNode = desc.meshNode;
    auto thickness = desc.thickness;
    auto voxelEdgeLength = desc.voxelEdgeLength;

    requireInput(meshNode, AssetKind::Mesh3d);
    requirePositive(thickness, "ShellMesh3 thickness must be positive");
    requireNonNegative(voxelEdgeLength, "ShellMesh3 voxelEdgeLength must be non-negative");
    auto item = makeNode(GeometryNodeKind::ShellMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    item.scalar = thickness;
    item.scalar2 = voxelEdgeLength;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createSliceMeshPlane3(const SliceMeshPlane3Desc& desc) {
    auto meshNode = desc.meshNode;
    auto planePoint = desc.planePoint;
    auto planeNormal = desc.planeNormal;

    requireInput(meshNode, AssetKind::Mesh3d);
    requireFinite(planePoint);
    requireFinite(planeNormal);
    const double len = std::sqrt(planeNormal.x * planeNormal.x +
                                 planeNormal.y * planeNormal.y +
                                 planeNormal.z * planeNormal.z);
    if (len <= 1e-12) throw std::invalid_argument("SliceMeshPlane3 planeNormal must be non-zero");
    auto item = makeNode(GeometryNodeKind::SliceMeshPlane3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    item.point3 = planePoint;
    item.boxMaximum = Point3d{planeNormal.x / len, planeNormal.y / len, planeNormal.z / len};
    return append(std::move(item));
}

void GeoArtDag::modifyTransformMesh3(const ModifyTransformMesh3Desc& desc) {
    auto nodeId = desc.nodeId;
    auto translation = desc.translation;
    auto rotationDegrees = desc.rotationDegrees;
    auto scale = desc.scale;

    auto& target = mutableNode(nodeId);
    if (target.kind != GeometryNodeKind::TransformMesh3)
        throw std::invalid_argument("node is not TransformMesh3");
    requireFinite(translation);
    requireFinite(rotationDegrees);
    requirePositive(scale.x, "mesh transform scale must be positive");
    requirePositive(scale.y, "mesh transform scale must be positive");
    requirePositive(scale.z, "mesh transform scale must be positive");
    target.point3 = translation;
    target.boxMaximum = rotationDegrees;
    target.scalar = scale.x;
    target.scalar2 = scale.y;
    target.scalar3 = scale.z;
    markDirty(nodeId);
}

// ============================================================================
// Extended Blender-style Artistic Mesh3 create/modify DAG nodes (30 nodes)
// ============================================================================

std::uint32_t GeoArtDag::createSubdivideCatmullClarkMesh3(const SubdivideCatmullClarkMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    auto item = makeNode(GeometryNodeKind::SubdivideCatmullClarkMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.integerParameter = std::max(1U, desc.iterations);
    return append(std::move(item));
}
void GeoArtDag::modifySubdivideCatmullClarkMesh3(const ModifySubdivideCatmullClarkMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::SubdivideCatmullClarkMesh3) throw std::invalid_argument("node is not SubdivideCatmullClarkMesh3");
    n.integerParameter = std::max(1U, desc.iterations);
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createSubdivideDooSabinMesh3(const SubdivideDooSabinMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    auto item = makeNode(GeometryNodeKind::SubdivideDooSabinMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.integerParameter = std::max(1U, desc.iterations);
    return append(std::move(item));
}
void GeoArtDag::modifySubdivideDooSabinMesh3(const ModifySubdivideDooSabinMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::SubdivideDooSabinMesh3) throw std::invalid_argument("node is not SubdivideDooSabinMesh3");
    n.integerParameter = std::max(1U, desc.iterations);
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createSubdivideSqrt3Mesh3(const SubdivideSqrt3Mesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    auto item = makeNode(GeometryNodeKind::SubdivideSqrt3Mesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.integerParameter = std::max(1U, desc.iterations);
    return append(std::move(item));
}
void GeoArtDag::modifySubdivideSqrt3Mesh3(const ModifySubdivideSqrt3Mesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::SubdivideSqrt3Mesh3) throw std::invalid_argument("node is not SubdivideSqrt3Mesh3");
    n.integerParameter = std::max(1U, desc.iterations);
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createDualMesh3(const DualMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    auto item = makeNode(GeometryNodeKind::DualMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    return append(std::move(item));
}
void GeoArtDag::modifyDualMesh3(const ModifyDualMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::DualMesh3) throw std::invalid_argument("node is not DualMesh3");
    static_cast<void>(requireNode(desc.meshNode));
    n.inputs[0] = desc.meshNode;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createPokeFacesMesh3(const PokeFacesMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    if (!std::isfinite(desc.pokeOffsetMeters)) throw std::invalid_argument("poke offset must be finite");
    auto item = makeNode(GeometryNodeKind::PokeFacesMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.scalar = desc.pokeOffsetMeters;
    return append(std::move(item));
}
void GeoArtDag::modifyPokeFacesMesh3(const ModifyPokeFacesMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::PokeFacesMesh3) throw std::invalid_argument("node is not PokeFacesMesh3");
    if (!std::isfinite(desc.pokeOffsetMeters)) throw std::invalid_argument("poke offset must be finite");
    n.scalar = desc.pokeOffsetMeters;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createBendMesh3(const BendMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    if (!std::isfinite(desc.angleRadians)) throw std::invalid_argument("bend angle must be finite");
    const auto axisParam = requireValidAxis3(desc.axis, "BendMesh3");
    auto item = makeNode(GeometryNodeKind::BendMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.axisParameter = axisParam; item.scalar = desc.angleRadians;
    item.regionSelector = desc.region;
    return append(std::move(item));
}
void GeoArtDag::modifyBendMesh3(const ModifyBendMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::BendMesh3) throw std::invalid_argument("node is not BendMesh3");
    if (!std::isfinite(desc.angleRadians)) throw std::invalid_argument("bend angle must be finite");
    n.axisParameter = requireValidAxis3(desc.axis, "ModifyBendMesh3"); n.scalar = desc.angleRadians;
    n.regionSelector = desc.region;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createTwistMesh3(const TwistMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    if (!std::isfinite(desc.angleRadians)) throw std::invalid_argument("twist angle must be finite");
    const auto axisParam = requireValidAxis3(desc.axis, "TwistMesh3");
    auto item = makeNode(GeometryNodeKind::TwistMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.axisParameter = axisParam; item.scalar = desc.angleRadians;
    item.regionSelector = desc.region;
    return append(std::move(item));
}
void GeoArtDag::modifyTwistMesh3(const ModifyTwistMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::TwistMesh3) throw std::invalid_argument("node is not TwistMesh3");
    if (!std::isfinite(desc.angleRadians)) throw std::invalid_argument("twist angle must be finite");
    n.axisParameter = requireValidAxis3(desc.axis, "ModifyTwistMesh3"); n.scalar = desc.angleRadians;
    n.regionSelector = desc.region;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createTaperMesh3(const TaperMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    if (!std::isfinite(desc.factor)) throw std::invalid_argument("taper factor must be finite");
    const auto axisParam = requireValidAxis3(desc.axis, "TaperMesh3");
    auto item = makeNode(GeometryNodeKind::TaperMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.axisParameter = axisParam; item.scalar = desc.factor;
    item.regionSelector = desc.region;
    return append(std::move(item));
}
void GeoArtDag::modifyTaperMesh3(const ModifyTaperMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::TaperMesh3) throw std::invalid_argument("node is not TaperMesh3");
    if (!std::isfinite(desc.factor)) throw std::invalid_argument("taper factor must be finite");
    n.axisParameter = requireValidAxis3(desc.axis, "ModifyTaperMesh3"); n.scalar = desc.factor;
    n.regionSelector = desc.region;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createShearMesh3(const ShearMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    if (!std::isfinite(desc.factorX) || !std::isfinite(desc.factorY)) throw std::invalid_argument("shear factors must be finite");
    const auto axisParam = requireValidAxis3(desc.axis, "ShearMesh3");
    auto item = makeNode(GeometryNodeKind::ShearMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.axisParameter = axisParam; item.scalar = desc.factorX; item.scalar2 = desc.factorY;
    item.regionSelector = desc.region;
    return append(std::move(item));
}
void GeoArtDag::modifyShearMesh3(const ModifyShearMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::ShearMesh3) throw std::invalid_argument("node is not ShearMesh3");
    if (!std::isfinite(desc.factorX) || !std::isfinite(desc.factorY)) throw std::invalid_argument("shear factors must be finite");
    n.axisParameter = requireValidAxis3(desc.axis, "ModifyShearMesh3"); n.scalar = desc.factorX; n.scalar2 = desc.factorY;
    n.regionSelector = desc.region;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createWaveDeformMesh3(const WaveDeformMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    requirePositive(desc.wavelengthMeters, "wave wavelength must be positive");
    auto item = makeNode(GeometryNodeKind::WaveDeformMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.scalar = desc.amplitudeMeters; item.scalar2 = desc.wavelengthMeters; item.scalar3 = desc.phaseRadians;
    item.integerParameter = desc.radial ? 1U : 0U;
    item.regionSelector = desc.region;
    return append(std::move(item));
}
void GeoArtDag::modifyWaveDeformMesh3(const ModifyWaveDeformMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::WaveDeformMesh3) throw std::invalid_argument("node is not WaveDeformMesh3");
    requirePositive(desc.wavelengthMeters, "wave wavelength must be positive");
    n.scalar = desc.amplitudeMeters; n.scalar2 = desc.wavelengthMeters; n.scalar3 = desc.phaseRadians;
    n.integerParameter = desc.radial ? 1U : 0U;
    n.regionSelector = desc.region;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createDisplaceNoiseMesh3(const DisplaceNoiseMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    auto item = makeNode(GeometryNodeKind::DisplaceNoiseMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.scalar = desc.amplitudeMeters; item.scalar2 = desc.frequency;
    item.integerParameter = std::max(1U, desc.octaves); item.integerParameter2 = desc.seed;
    item.regionSelector = desc.region;
    return append(std::move(item));
}
void GeoArtDag::modifyDisplaceNoiseMesh3(const ModifyDisplaceNoiseMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::DisplaceNoiseMesh3) throw std::invalid_argument("node is not DisplaceNoiseMesh3");
    n.scalar = desc.amplitudeMeters; n.scalar2 = desc.frequency;
    n.integerParameter = std::max(1U, desc.octaves); n.integerParameter2 = desc.seed;
    n.regionSelector = desc.region;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createSpherifyMesh3(const SpherifyMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    requirePositive(desc.radiusMeters, "spherify radius must be positive");
    requireFinite(desc.centerMeters);
    auto item = makeNode(GeometryNodeKind::SpherifyMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.scalar = desc.radiusMeters; item.scalar2 = desc.factor; item.point3 = desc.centerMeters;
    item.regionSelector = desc.region;
    return append(std::move(item));
}
void GeoArtDag::modifySpherifyMesh3(const ModifySpherifyMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::SpherifyMesh3) throw std::invalid_argument("node is not SpherifyMesh3");
    requirePositive(desc.radiusMeters, "spherify radius must be positive");
    requireFinite(desc.centerMeters);
    n.scalar = desc.radiusMeters; n.scalar2 = desc.factor; n.point3 = desc.centerMeters;
    n.regionSelector = desc.region;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createLatticeDeformMesh3(const LatticeDeformMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    auto item = makeNode(GeometryNodeKind::LatticeDeformMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.scalar = desc.bulgeX; item.scalar2 = desc.bulgeY; item.scalar3 = desc.bulgeZ; item.scalar4 = desc.bendFactor;
    return append(std::move(item));
}
void GeoArtDag::modifyLatticeDeformMesh3(const ModifyLatticeDeformMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::LatticeDeformMesh3) throw std::invalid_argument("node is not LatticeDeformMesh3");
    n.scalar = desc.bulgeX; n.scalar2 = desc.bulgeY; n.scalar3 = desc.bulgeZ; n.scalar4 = desc.bendFactor;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createArrayLinearMesh3(const ArrayLinearMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    requireFinite(desc.offsetMeters);
    requirePositive(desc.stepScale, "array stepScale must be positive");
    auto item = makeNode(GeometryNodeKind::ArrayLinearMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.integerParameter = std::max(1U, desc.count); item.point3 = desc.offsetMeters; item.scalar = desc.stepScale;
    return append(std::move(item));
}
void GeoArtDag::modifyArrayLinearMesh3(const ModifyArrayLinearMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::ArrayLinearMesh3) throw std::invalid_argument("node is not ArrayLinearMesh3");
    requireFinite(desc.offsetMeters);
    requirePositive(desc.stepScale, "array stepScale must be positive");
    n.integerParameter = std::max(1U, desc.count); n.point3 = desc.offsetMeters; n.scalar = desc.stepScale;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createArrayRadialMesh3(const ArrayRadialMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    requireFinite(desc.centerMeters);
    const auto axisParam = requireValidAxis3(desc.axis, "ArrayRadialMesh3");
    auto item = makeNode(GeometryNodeKind::ArrayRadialMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.integerParameter = std::max(1U, desc.count); item.axisParameter = axisParam;
    item.point3 = desc.centerMeters; item.scalar = desc.totalAngleRadians;
    return append(std::move(item));
}
void GeoArtDag::modifyArrayRadialMesh3(const ModifyArrayRadialMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::ArrayRadialMesh3) throw std::invalid_argument("node is not ArrayRadialMesh3");
    requireFinite(desc.centerMeters);
    n.integerParameter = std::max(1U, desc.count); n.axisParameter = requireValidAxis3(desc.axis, "ModifyArrayRadialMesh3");
    n.point3 = desc.centerMeters; n.scalar = desc.totalAngleRadians;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createScatterOnMesh3(const ScatterOnMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.targetMeshNode));
    static_cast<void>(requireNode(desc.instanceMeshNode));
    requirePositive(desc.scaleMin, "scatter scaleMin must be positive");
    if (desc.scaleMax < desc.scaleMin) throw std::invalid_argument("scatter scaleMax must be >= scaleMin");
    auto item = makeNode(GeometryNodeKind::ScatterOnMesh3);
    item.inputCount = 2; item.inputs[0] = desc.targetMeshNode; item.inputs[1] = desc.instanceMeshNode;
    item.integerParameter = std::max(1U, desc.count); item.integerParameter2 = desc.seed;
    item.scalar = desc.scaleMin; item.scalar2 = desc.scaleMax;
    return append(std::move(item));
}
void GeoArtDag::modifyScatterOnMesh3(const ModifyScatterOnMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::ScatterOnMesh3) throw std::invalid_argument("node is not ScatterOnMesh3");
    requirePositive(desc.scaleMin, "scatter scaleMin must be positive");
    if (desc.scaleMax < desc.scaleMin) throw std::invalid_argument("scatter scaleMax must be >= scaleMin");
    n.integerParameter = std::max(1U, desc.count); n.integerParameter2 = desc.seed;
    n.scalar = desc.scaleMin; n.scalar2 = desc.scaleMax;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createWireframeMesh3(const WireframeMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    requirePositive(desc.thicknessMeters, "wireframe thickness must be positive");
    auto item = makeNode(GeometryNodeKind::WireframeMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.scalar = desc.thicknessMeters; item.integerParameter = std::max(4U, desc.radialSegments);
    return append(std::move(item));
}
void GeoArtDag::modifyWireframeMesh3(const ModifyWireframeMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::WireframeMesh3) throw std::invalid_argument("node is not WireframeMesh3");
    requirePositive(desc.thicknessMeters, "wireframe thickness must be positive");
    n.scalar = desc.thicknessMeters; n.integerParameter = std::max(4U, desc.radialSegments);
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createBevelEdgesMesh3(const BevelEdgesMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    requirePositive(desc.widthMeters, "bevel width must be positive");
    auto item = makeNode(GeometryNodeKind::BevelEdgesMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.scalar = desc.widthMeters; item.scalar2 = desc.angleThresholdRadians;
    item.regionSelector = desc.region;
    return append(std::move(item));
}
void GeoArtDag::modifyBevelEdgesMesh3(const ModifyBevelEdgesMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::BevelEdgesMesh3) throw std::invalid_argument("node is not BevelEdgesMesh3");
    requirePositive(desc.widthMeters, "bevel width must be positive");
    n.scalar = desc.widthMeters; n.scalar2 = desc.angleThresholdRadians;
    n.regionSelector = desc.region;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createExtrudeFacesMesh3(const ExtrudeFacesMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    requirePositive(desc.scaleFactor, "extrude scaleFactor must be positive");
    auto item = makeNode(GeometryNodeKind::ExtrudeFacesMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.scalar = desc.distanceMeters; item.scalar2 = desc.scaleFactor;
    item.regionSelector = desc.region;
    return append(std::move(item));
}
void GeoArtDag::modifyExtrudeFacesMesh3(const ModifyExtrudeFacesMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::ExtrudeFacesMesh3) throw std::invalid_argument("node is not ExtrudeFacesMesh3");
    requirePositive(desc.scaleFactor, "extrude scaleFactor must be positive");
    n.scalar = desc.distanceMeters; n.scalar2 = desc.scaleFactor;
    n.regionSelector = desc.region;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createInsetFacesMesh3(const InsetFacesMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    auto item = makeNode(GeometryNodeKind::InsetFacesMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.scalar = desc.thicknessFactor; item.scalar2 = desc.depthMeters;
    item.regionSelector = desc.region;
    return append(std::move(item));
}
void GeoArtDag::modifyInsetFacesMesh3(const ModifyInsetFacesMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::InsetFacesMesh3) throw std::invalid_argument("node is not InsetFacesMesh3");
    n.scalar = desc.thicknessFactor; n.scalar2 = desc.depthMeters;
    n.regionSelector = desc.region;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createShrinkwrapMesh3(const ShrinkwrapMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.sourceMeshNode));
    static_cast<void>(requireNode(desc.targetMeshNode));
    auto item = makeNode(GeometryNodeKind::ShrinkwrapMesh3);
    item.inputCount = 2; item.inputs[0] = desc.sourceMeshNode; item.inputs[1] = desc.targetMeshNode;
    item.scalar = desc.offsetMeters; item.scalar2 = desc.blendFactor;
    return append(std::move(item));
}
void GeoArtDag::modifyShrinkwrapMesh3(const ModifyShrinkwrapMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::ShrinkwrapMesh3) throw std::invalid_argument("node is not ShrinkwrapMesh3");
    n.scalar = desc.offsetMeters; n.scalar2 = desc.blendFactor;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createFairMesh3(const FairMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    requirePositive(desc.regionRadiusMeters, "fair region radius must be positive");
    requireFinite(desc.centerMeters);
    auto item = makeNode(GeometryNodeKind::FairMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.scalar = desc.regionRadiusMeters; item.point3 = desc.centerMeters;
    return append(std::move(item));
}
void GeoArtDag::modifyFairMesh3(const ModifyFairMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::FairMesh3) throw std::invalid_argument("node is not FairMesh3");
    requirePositive(desc.regionRadiusMeters, "fair region radius must be positive");
    requireFinite(desc.centerMeters);
    n.scalar = desc.regionRadiusMeters; n.point3 = desc.centerMeters;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createVoxelizeRemeshMesh3(const VoxelizeRemeshMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    requirePositive(desc.voxelSizeMeters, "voxel size must be positive");
    auto item = makeNode(GeometryNodeKind::VoxelizeRemeshMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.scalar = desc.voxelSizeMeters;
    return append(std::move(item));
}
void GeoArtDag::modifyVoxelizeRemeshMesh3(const ModifyVoxelizeRemeshMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::VoxelizeRemeshMesh3) throw std::invalid_argument("node is not VoxelizeRemeshMesh3");
    requirePositive(desc.voxelSizeMeters, "voxel size must be positive");
    n.scalar = desc.voxelSizeMeters;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createFlipNormalsMesh3(const FlipNormalsMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    auto item = makeNode(GeometryNodeKind::FlipNormalsMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    return append(std::move(item));
}
void GeoArtDag::modifyFlipNormalsMesh3(const ModifyFlipNormalsMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::FlipNormalsMesh3) throw std::invalid_argument("node is not FlipNormalsMesh3");
    static_cast<void>(requireNode(desc.meshNode));
    n.inputs[0] = desc.meshNode;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createIcosphereMesh3(const IcosphereMesh3Desc& desc) {
    requirePositive(desc.radiusMeters, "icosphere radius must be positive");
    requireFinite(desc.centerMeters);
    auto item = makeNode(GeometryNodeKind::IcosphereMesh3);
    item.scalar = desc.radiusMeters; item.integerParameter = desc.subdivisions; item.point3 = desc.centerMeters;
    return append(std::move(item));
}
void GeoArtDag::modifyIcosphereMesh3(const ModifyIcosphereMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::IcosphereMesh3) throw std::invalid_argument("node is not IcosphereMesh3");
    requirePositive(desc.radiusMeters, "icosphere radius must be positive");
    requireFinite(desc.centerMeters);
    n.scalar = desc.radiusMeters; n.integerParameter = desc.subdivisions; n.point3 = desc.centerMeters;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createGridMesh3(const GridMesh3Desc& desc) {
    requirePositive(desc.sizeUMeters, "grid sizeU must be positive");
    requirePositive(desc.sizeVMeters, "grid sizeV must be positive");
    const auto axisParam = requireValidAxis3(desc.normalAxis, "GridMesh3");
    auto item = makeNode(GeometryNodeKind::GridMesh3);
    item.scalar = desc.sizeUMeters; item.scalar2 = desc.sizeVMeters;
    item.integerParameter = std::max(1U, desc.subdivisionsU);
    item.integerParameter2 = std::max(1U, desc.subdivisionsV);
    item.axisParameter = axisParam;
    return append(std::move(item));
}
void GeoArtDag::modifyGridMesh3(const ModifyGridMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::GridMesh3) throw std::invalid_argument("node is not GridMesh3");
    requirePositive(desc.sizeUMeters, "grid sizeU must be positive");
    requirePositive(desc.sizeVMeters, "grid sizeV must be positive");
    n.scalar = desc.sizeUMeters; n.scalar2 = desc.sizeVMeters;
    n.integerParameter = std::max(1U, desc.subdivisionsU);
    n.integerParameter2 = std::max(1U, desc.subdivisionsV);
    n.axisParameter = requireValidAxis3(desc.normalAxis, "ModifyGridMesh3");
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createGearMesh3(const GearMesh3Desc& desc) {
    if (desc.teethCount < 4) throw std::invalid_argument("gear teethCount must be >= 4");
    requirePositive(desc.outerRadiusMeters, "gear outerRadius must be positive");
    requirePositive(desc.innerRadiusMeters, "gear innerRadius must be positive");
    requirePositive(desc.thicknessMeters, "gear thickness must be positive");
    const auto axisParam = requireValidAxis3(desc.axis, "GearMesh3");
    auto item = makeNode(GeometryNodeKind::GearMesh3);
    item.integerParameter = desc.teethCount;
    item.scalar = desc.outerRadiusMeters; item.scalar2 = desc.innerRadiusMeters;
    item.scalar3 = desc.thicknessMeters; item.scalar4 = desc.boreRadiusMeters;
    item.axisParameter = axisParam;
    return append(std::move(item));
}
void GeoArtDag::modifyGearMesh3(const ModifyGearMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::GearMesh3) throw std::invalid_argument("node is not GearMesh3");
    if (desc.teethCount < 4) throw std::invalid_argument("gear teethCount must be >= 4");
    n.integerParameter = desc.teethCount;
    n.scalar = desc.outerRadiusMeters; n.scalar2 = desc.innerRadiusMeters;
    n.scalar3 = desc.thicknessMeters; n.scalar4 = desc.boreRadiusMeters;
    n.axisParameter = requireValidAxis3(desc.axis, "ModifyGearMesh3");
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createSuperellipsoidMesh3(const SuperellipsoidMesh3Desc& desc) {
    requirePositive(desc.radiusXMeters, "superellipsoid radiusX must be positive");
    requirePositive(desc.radiusYMeters, "superellipsoid radiusY must be positive");
    requirePositive(desc.radiusZMeters, "superellipsoid radiusZ must be positive");
    requirePositive(desc.e1, "superellipsoid e1 must be positive");
    requirePositive(desc.e2, "superellipsoid e2 must be positive");
    auto item = makeNode(GeometryNodeKind::SuperellipsoidMesh3);
    item.point3 = {desc.radiusXMeters, desc.radiusYMeters, desc.radiusZMeters};
    item.scalar = desc.e1; item.scalar2 = desc.e2; item.integerParameter = std::max(8U, desc.segments);
    return append(std::move(item));
}
void GeoArtDag::modifySuperellipsoidMesh3(const ModifySuperellipsoidMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::SuperellipsoidMesh3) throw std::invalid_argument("node is not SuperellipsoidMesh3");
    n.point3 = {desc.radiusXMeters, desc.radiusYMeters, desc.radiusZMeters};
    n.scalar = desc.e1; n.scalar2 = desc.e2; n.integerParameter = std::max(8U, desc.segments);
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createMobiusStripMesh3(const MobiusStripMesh3Desc& desc) {
    requirePositive(desc.radiusMeters, "mobius radius must be positive");
    requirePositive(desc.widthMeters, "mobius width must be positive");
    auto item = makeNode(GeometryNodeKind::MobiusStripMesh3);
    item.scalar = desc.radiusMeters; item.scalar2 = desc.widthMeters; item.scalar3 = desc.thicknessMeters;
    item.axisParameter = static_cast<std::uint8_t>(std::max(1U, desc.twists));
    item.integerParameter = std::max(16U, desc.segmentsU);
    item.integerParameter2 = std::max(2U, desc.segmentsV);
    return append(std::move(item));
}
void GeoArtDag::modifyMobiusStripMesh3(const ModifyMobiusStripMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::MobiusStripMesh3) throw std::invalid_argument("node is not MobiusStripMesh3");
    n.scalar = desc.radiusMeters; n.scalar2 = desc.widthMeters; n.scalar3 = desc.thicknessMeters;
    n.axisParameter = static_cast<std::uint8_t>(std::max(1U, desc.twists));
    n.integerParameter = std::max(16U, desc.segmentsU);
    n.integerParameter2 = std::max(2U, desc.segmentsV);
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createMergeMeshes3(const MergeMeshes3Desc& desc) {
    static_cast<void>(requireNode(desc.meshA));
    static_cast<void>(requireNode(desc.meshB));
    auto item = makeNode(GeometryNodeKind::MergeMeshes3);
    item.inputCount = 2; item.inputs[0] = desc.meshA; item.inputs[1] = desc.meshB;
    item.integerParameter = desc.manifoldUnion ? 1U : 0U;
    return append(std::move(item));
}
void GeoArtDag::modifyMergeMeshes3(const ModifyMergeMeshes3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::MergeMeshes3) throw std::invalid_argument("node is not MergeMeshes3");
    n.integerParameter = desc.manifoldUnion ? 1U : 0U;
    markDirty(desc.nodeId);
}

// Category F-I: Extended 16 Blender-style Mesh3 Nodes
std::uint32_t GeoArtDag::createInflateMesh3(const InflateMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    requireFinite(desc.distanceMeters, "inflate distance must be finite");
    auto item = makeNode(GeometryNodeKind::InflateMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.scalar = desc.distanceMeters;
    item.regionSelector = desc.region;
    return append(std::move(item));
}
void GeoArtDag::modifyInflateMesh3(const ModifyInflateMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::InflateMesh3) throw std::invalid_argument("node is not InflateMesh3");
    requireFinite(desc.distanceMeters, "inflate distance must be finite");
    n.scalar = desc.distanceMeters;
    n.regionSelector = desc.region;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createSculptGrabMesh3(const SculptGrabMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    requireFinite(desc.centerMeters);
    requirePositive(desc.radiusMeters, "sculpt grab radius must be positive");
    requireFinite(desc.deltaMeters);
    auto item = makeNode(GeometryNodeKind::SculptGrabMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.point3 = desc.centerMeters; item.boxMaximum = desc.deltaMeters; item.scalar = desc.radiusMeters;
    return append(std::move(item));
}
void GeoArtDag::modifySculptGrabMesh3(const ModifySculptGrabMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::SculptGrabMesh3) throw std::invalid_argument("node is not SculptGrabMesh3");
    requireFinite(desc.centerMeters);
    requirePositive(desc.radiusMeters, "sculpt grab radius must be positive");
    requireFinite(desc.deltaMeters);
    n.point3 = desc.centerMeters; n.boxMaximum = desc.deltaMeters; n.scalar = desc.radiusMeters;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createSculptPinchMesh3(const SculptPinchMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    requireFinite(desc.centerMeters);
    requirePositive(desc.radiusMeters, "sculpt pinch radius must be positive");
    requireFinite(desc.strength, "sculpt pinch strength must be finite");
    auto item = makeNode(GeometryNodeKind::SculptPinchMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.point3 = desc.centerMeters; item.scalar = desc.radiusMeters; item.scalar2 = desc.strength;
    return append(std::move(item));
}
void GeoArtDag::modifySculptPinchMesh3(const ModifySculptPinchMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::SculptPinchMesh3) throw std::invalid_argument("node is not SculptPinchMesh3");
    requireFinite(desc.centerMeters);
    requirePositive(desc.radiusMeters, "sculpt pinch radius must be positive");
    requireFinite(desc.strength, "sculpt pinch strength must be finite");
    n.point3 = desc.centerMeters; n.scalar = desc.radiusMeters; n.scalar2 = desc.strength;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createFlattenRegionMesh3(const FlattenRegionMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    requireFinite(desc.centerMeters);
    requireFinite(desc.planeNormal);
    requirePositive(desc.radiusMeters, "flatten radius must be positive");
    requireFinite(desc.strength, "flatten strength must be finite");
    const double nl = std::sqrt(desc.planeNormal.x * desc.planeNormal.x +
                                desc.planeNormal.y * desc.planeNormal.y +
                                desc.planeNormal.z * desc.planeNormal.z);
    if (nl <= 1e-12) throw std::invalid_argument("FlattenRegionMesh3 planeNormal must be non-zero");
    auto item = makeNode(GeometryNodeKind::FlattenRegionMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.point3 = desc.centerMeters; item.boxMaximum = desc.planeNormal;
    item.scalar = desc.radiusMeters; item.scalar2 = desc.strength;
    return append(std::move(item));
}
void GeoArtDag::modifyFlattenRegionMesh3(const ModifyFlattenRegionMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::FlattenRegionMesh3) throw std::invalid_argument("node is not FlattenRegionMesh3");
    requireFinite(desc.centerMeters);
    requireFinite(desc.planeNormal);
    requirePositive(desc.radiusMeters, "flatten radius must be positive");
    requireFinite(desc.strength, "flatten strength must be finite");
    const double nl = std::sqrt(desc.planeNormal.x * desc.planeNormal.x +
                                desc.planeNormal.y * desc.planeNormal.y +
                                desc.planeNormal.z * desc.planeNormal.z);
    if (nl <= 1e-12) throw std::invalid_argument("FlattenRegionMesh3 planeNormal must be non-zero");
    n.point3 = desc.centerMeters; n.boxMaximum = desc.planeNormal;
    n.scalar = desc.radiusMeters; n.scalar2 = desc.strength;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createSolidifyMesh3(const SolidifyMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    requireFinite(desc.thicknessMeters, "solidify thickness must be finite");
    if (std::abs(desc.thicknessMeters) <= 1e-9) throw std::invalid_argument("solidify thickness must be non-zero");
    requireFinite(desc.offsetFactor, "solidify offsetFactor must be finite");
    auto item = makeNode(GeometryNodeKind::SolidifyMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.scalar = desc.thicknessMeters; item.scalar2 = desc.offsetFactor;
    return append(std::move(item));
}
void GeoArtDag::modifySolidifyMesh3(const ModifySolidifyMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::SolidifyMesh3) throw std::invalid_argument("node is not SolidifyMesh3");
    requireFinite(desc.thicknessMeters, "solidify thickness must be finite");
    if (std::abs(desc.thicknessMeters) <= 1e-9) throw std::invalid_argument("solidify thickness must be non-zero");
    requireFinite(desc.offsetFactor, "solidify offsetFactor must be finite");
    n.scalar = desc.thicknessMeters; n.scalar2 = desc.offsetFactor;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createWeldVerticesMesh3(const WeldVerticesMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    requirePositive(desc.mergeDistanceMeters, "weld mergeDistance must be positive");
    auto item = makeNode(GeometryNodeKind::WeldVerticesMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.scalar = desc.mergeDistanceMeters;
    return append(std::move(item));
}
void GeoArtDag::modifyWeldVerticesMesh3(const ModifyWeldVerticesMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::WeldVerticesMesh3) throw std::invalid_argument("node is not WeldVerticesMesh3");
    requirePositive(desc.mergeDistanceMeters, "weld mergeDistance must be positive");
    n.scalar = desc.mergeDistanceMeters;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createSymmetrizeMesh3(const SymmetrizeMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    const auto axisParam = requireValidAxis3(desc.axis, "SymmetrizeMesh3");
    auto item = makeNode(GeometryNodeKind::SymmetrizeMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.axisParameter = axisParam; item.integerParameter = desc.positiveToNegative ? 1U : 0U;
    return append(std::move(item));
}
void GeoArtDag::modifySymmetrizeMesh3(const ModifySymmetrizeMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::SymmetrizeMesh3) throw std::invalid_argument("node is not SymmetrizeMesh3");
    n.axisParameter = requireValidAxis3(desc.axis, "ModifySymmetrizeMesh3");
    n.integerParameter = desc.positiveToNegative ? 1U : 0U;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createSplitEdgesMesh3(const SplitEdgesMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    auto item = makeNode(GeometryNodeKind::SplitEdgesMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    return append(std::move(item));
}
void GeoArtDag::modifySplitEdgesMesh3(const ModifySplitEdgesMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::SplitEdgesMesh3) throw std::invalid_argument("node is not SplitEdgesMesh3");
    static_cast<void>(requireNode(desc.meshNode));
    if (desc.meshNode >= desc.nodeId) throw std::invalid_argument("parent ID must be < nodeId");
    n.inputs[0] = desc.meshNode;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createTriangulateSpikeMesh3(const TriangulateSpikeMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    requireFinite(desc.spikeHeightMeters, "spikeHeight must be finite");
    auto item = makeNode(GeometryNodeKind::TriangulateSpikeMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.scalar = desc.spikeHeightMeters; item.integerParameter = desc.seed;
    return append(std::move(item));
}
void GeoArtDag::modifyTriangulateSpikeMesh3(const ModifyTriangulateSpikeMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::TriangulateSpikeMesh3) throw std::invalid_argument("node is not TriangulateSpikeMesh3");
    requireFinite(desc.spikeHeightMeters, "spikeHeight must be finite");
    n.scalar = desc.spikeHeightMeters; n.integerParameter = desc.seed;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createArrayCurveSpiralMesh3(const ArrayCurveSpiralMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    requirePositive(desc.scaleDecay, "spiral array scaleDecay must be positive");
    auto item = makeNode(GeometryNodeKind::ArrayCurveSpiralMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.integerParameter = std::max(1U, desc.count);
    item.scalar = desc.radiusMeters; item.scalar2 = desc.heightMeters;
    item.scalar3 = desc.turns; item.scalar4 = desc.scaleDecay;
    return append(std::move(item));
}
void GeoArtDag::modifyArrayCurveSpiralMesh3(const ModifyArrayCurveSpiralMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::ArrayCurveSpiralMesh3) throw std::invalid_argument("node is not ArrayCurveSpiralMesh3");
    requirePositive(desc.scaleDecay, "spiral array scaleDecay must be positive");
    n.integerParameter = std::max(1U, desc.count);
    n.scalar = desc.radiusMeters; n.scalar2 = desc.heightMeters;
    n.scalar3 = desc.turns; n.scalar4 = desc.scaleDecay;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createWarpTwistRadialMesh3(const WarpTwistRadialMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    const auto axisParam = requireValidAxis3(desc.axis, "WarpTwistRadialMesh3");
    requireFinite(desc.centerMeters);
    requirePositive(desc.radiusMeters, "warp twist radius must be positive");
    requireFinite(desc.angleRadians, "warp twist angle must be finite");
    auto item = makeNode(GeometryNodeKind::WarpTwistRadialMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.axisParameter = axisParam; item.point3 = desc.centerMeters;
    item.scalar = desc.radiusMeters; item.scalar2 = desc.angleRadians;
    return append(std::move(item));
}
void GeoArtDag::modifyWarpTwistRadialMesh3(const ModifyWarpTwistRadialMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::WarpTwistRadialMesh3) throw std::invalid_argument("node is not WarpTwistRadialMesh3");
    n.axisParameter = requireValidAxis3(desc.axis, "ModifyWarpTwistRadialMesh3");
    requireFinite(desc.centerMeters);
    requirePositive(desc.radiusMeters, "warp twist radius must be positive");
    requireFinite(desc.angleRadians, "warp twist angle must be finite");
    n.point3 = desc.centerMeters; n.scalar = desc.radiusMeters; n.scalar2 = desc.angleRadians;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createDisplaceSinusoidalMesh3(const DisplaceSinusoidalMesh3Desc& desc) {
    static_cast<void>(requireNode(desc.meshNode));
    requireFinite(desc.amplitudeMeters, "sinusoidal displace amplitude must be finite");
    auto item = makeNode(GeometryNodeKind::DisplaceSinusoidalMesh3);
    item.inputCount = 1; item.inputs[0] = desc.meshNode;
    item.point3 = {desc.freqX, desc.freqY, desc.freqZ};
    item.scalar = desc.amplitudeMeters;
    item.regionSelector = desc.region;
    return append(std::move(item));
}
void GeoArtDag::modifyDisplaceSinusoidalMesh3(const ModifyDisplaceSinusoidalMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::DisplaceSinusoidalMesh3) throw std::invalid_argument("node is not DisplaceSinusoidalMesh3");
    requireFinite(desc.amplitudeMeters, "sinusoidal displace amplitude must be finite");
    n.point3 = {desc.freqX, desc.freqY, desc.freqZ};
    n.scalar = desc.amplitudeMeters;
    n.regionSelector = desc.region;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createCapsuleMesh3(const CapsuleMesh3Desc& desc) {
    requirePositive(desc.radiusMeters, "capsule radius must be positive");
    requireNonNegative(desc.heightMeters, "capsule height must be non-negative");
    const auto axisParam = requireValidAxis3(desc.axis, "CapsuleMesh3");
    auto item = makeNode(GeometryNodeKind::CapsuleMesh3);
    item.scalar = desc.radiusMeters; item.scalar2 = desc.heightMeters;
    item.integerParameter = std::max(8U, desc.circularSegments);
    item.axisParameter = axisParam;
    return append(std::move(item));
}
void GeoArtDag::modifyCapsuleMesh3(const ModifyCapsuleMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::CapsuleMesh3) throw std::invalid_argument("node is not CapsuleMesh3");
    requirePositive(desc.radiusMeters, "capsule radius must be positive");
    requireNonNegative(desc.heightMeters, "capsule height must be non-negative");
    n.axisParameter = requireValidAxis3(desc.axis, "ModifyCapsuleMesh3");
    n.scalar = desc.radiusMeters; n.scalar2 = desc.heightMeters;
    n.integerParameter = std::max(8U, desc.circularSegments);
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createTorusKnotMesh3(const TorusKnotMesh3Desc& desc) {
    if (desc.p == 0 || desc.q == 0) throw std::invalid_argument("torus knot p and q must be positive");
    requirePositive(desc.majorRadiusMeters, "torus knot majorRadius must be positive");
    requirePositive(desc.minorRadiusMeters, "torus knot minorRadius must be positive");
    requirePositive(desc.tubeRadiusMeters, "torus knot tubeRadius must be positive");
    auto item = makeNode(GeometryNodeKind::TorusKnotMesh3);
    item.integerParameter = std::max(1U, desc.p);
    item.integerParameter2 = std::max(1U, desc.q);
    item.scalar = desc.majorRadiusMeters; item.scalar2 = desc.minorRadiusMeters; item.scalar3 = desc.tubeRadiusMeters;
    item.point3 = {static_cast<double>(std::max(24U, desc.segmentsU)), static_cast<double>(std::max(6U, desc.segmentsV)), 0.0};
    return append(std::move(item));
}
void GeoArtDag::modifyTorusKnotMesh3(const ModifyTorusKnotMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::TorusKnotMesh3) throw std::invalid_argument("node is not TorusKnotMesh3");
    if (desc.p == 0 || desc.q == 0) throw std::invalid_argument("torus knot p and q must be positive");
    n.integerParameter = std::max(1U, desc.p);
    n.integerParameter2 = std::max(1U, desc.q);
    n.scalar = desc.majorRadiusMeters; n.scalar2 = desc.minorRadiusMeters; n.scalar3 = desc.tubeRadiusMeters;
    n.point3 = {static_cast<double>(std::max(24U, desc.segmentsU)), static_cast<double>(std::max(6U, desc.segmentsV)), 0.0};
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createHelixTubeMesh3(const HelixTubeMesh3Desc& desc) {
    requirePositive(desc.radiusMeters, "helix radius must be positive");
    requirePositive(desc.pitchMeters, "helix pitch must be positive");
    requirePositive(desc.turns, "helix turns must be positive");
    requirePositive(desc.tubeRadiusMeters, "helix tubeRadius must be positive");
    const auto axisParam = requireValidAxis3(desc.axis, "HelixTubeMesh3");
    auto item = makeNode(GeometryNodeKind::HelixTubeMesh3);
    item.scalar = desc.radiusMeters; item.scalar2 = desc.pitchMeters;
    item.scalar3 = desc.turns; item.scalar4 = desc.tubeRadiusMeters;
    item.integerParameter = std::max(8U, desc.segmentsPerTurn);
    item.integerParameter2 = std::max(6U, desc.radialSegments);
    item.axisParameter = axisParam;
    return append(std::move(item));
}
void GeoArtDag::modifyHelixTubeMesh3(const ModifyHelixTubeMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::HelixTubeMesh3) throw std::invalid_argument("node is not HelixTubeMesh3");
    requirePositive(desc.radiusMeters, "helix radius must be positive");
    requirePositive(desc.pitchMeters, "helix pitch must be positive");
    requirePositive(desc.turns, "helix turns must be positive");
    requirePositive(desc.tubeRadiusMeters, "helix tubeRadius must be positive");
    n.axisParameter = requireValidAxis3(desc.axis, "ModifyHelixTubeMesh3");
    n.scalar = desc.radiusMeters; n.scalar2 = desc.pitchMeters;
    n.scalar3 = desc.turns; n.scalar4 = desc.tubeRadiusMeters;
    n.integerParameter = std::max(8U, desc.segmentsPerTurn);
    n.integerParameter2 = std::max(6U, desc.radialSegments);
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createStarPrismMesh3(const StarPrismMesh3Desc& desc) {
    if (desc.pointsCount < 3) throw std::invalid_argument("star prism pointsCount must be >= 3");
    requirePositive(desc.outerRadiusMeters, "star prism outerRadius must be positive");
    requirePositive(desc.innerRadiusMeters, "star prism innerRadius must be positive");
    requirePositive(desc.heightMeters, "star prism height must be positive");
    const auto axisParam = requireValidAxis3(desc.axis, "StarPrismMesh3");
    auto item = makeNode(GeometryNodeKind::StarPrismMesh3);
    item.integerParameter = desc.pointsCount;
    item.scalar = desc.outerRadiusMeters; item.scalar2 = desc.innerRadiusMeters; item.scalar3 = desc.heightMeters;
    item.axisParameter = axisParam;
    return append(std::move(item));
}
void GeoArtDag::modifyStarPrismMesh3(const ModifyStarPrismMesh3Desc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::StarPrismMesh3) throw std::invalid_argument("node is not StarPrismMesh3");
    if (desc.pointsCount < 3) throw std::invalid_argument("star prism pointsCount must be >= 3");
    n.axisParameter = requireValidAxis3(desc.axis, "ModifyStarPrismMesh3");
    n.integerParameter = desc.pointsCount;
    n.scalar = desc.outerRadiusMeters; n.scalar2 = desc.innerRadiusMeters; n.scalar3 = desc.heightMeters;
    markDirty(desc.nodeId);
}

void GeoArtDag::modifyMaterial(std::uint32_t nodeId, std::uint32_t materialId) {
    auto& n = mutableNode(nodeId);
    auto decRef = [this](std::uint32_t id) {
        if (id == 0U) return;
        if (auto it = artRefCount_.find(id); it != artRefCount_.end() && it->second > 0U) {
            if (--it->second == 0U) artRefCount_.erase(it);
        }
    };
    decRef(n.artMaterialId);
    decRef(n.vectorArtId);
    decRef(n.customShaderArtId);
    n.artMaterialId = materialId;
    n.vectorArtId = 0;
    n.customShaderArtId = 0;
    if (materialId != 0U) ++artRefCount_[materialId];
}

void GeoArtDag::modifyVectorArt(std::uint32_t nodeId, std::uint32_t vectorArtId) {
    auto& n = mutableNode(nodeId);
    auto decRef = [this](std::uint32_t id) {
        if (id == 0U) return;
        if (auto it = artRefCount_.find(id); it != artRefCount_.end() && it->second > 0U) {
            if (--it->second == 0U) artRefCount_.erase(it);
        }
    };
    decRef(n.artMaterialId);
    decRef(n.vectorArtId);
    decRef(n.customShaderArtId);
    n.vectorArtId = vectorArtId;
    n.artMaterialId = 0;
    n.customShaderArtId = 0;
    if (vectorArtId != 0U) ++artRefCount_[vectorArtId];
}

void GeoArtDag::modifyCustomShaderArt(std::uint32_t nodeId, std::uint32_t customShaderArtId) {
    auto& n = mutableNode(nodeId);
    auto decRef = [this](std::uint32_t id) {
        if (id == 0U) return;
        if (auto it = artRefCount_.find(id); it != artRefCount_.end() && it->second > 0U) {
            if (--it->second == 0U) artRefCount_.erase(it);
        }
    };
    decRef(n.artMaterialId);
    decRef(n.vectorArtId);
    decRef(n.customShaderArtId);
    n.customShaderArtId = customShaderArtId;
    n.artMaterialId = 0;
    n.vectorArtId = 0;
    if (customShaderArtId != 0U) ++artRefCount_[customShaderArtId];
}

void GeoArtDag::modifyArt(std::uint32_t nodeId, std::uint32_t artId) {
    if (art_.findVectorArt(artId) != nullptr) {
        modifyVectorArt(nodeId, artId);
    } else if (art_.findCustomShaderArt(artId) != nullptr) {
        modifyCustomShaderArt(nodeId, artId);
    } else {
        modifyMaterial(nodeId, artId);
    }
}

std::uint32_t GeoArtDag::createArt(stucanvas::art::ArtPayload payload) {
    return art_.addArt(std::move(payload));
}

std::uint32_t GeoArtDag::createLight(stucanvas::art::LightNode light) {
    return art_.addLight(std::move(light));
}

void GeoArtDag::setEnvironment(stucanvas::art::EnvironmentNode env) noexcept {
    art_.setEnvironment(std::move(env));
}

void GeoArtDag::modifyArt(std::uint32_t nodeId, stucanvas::art::ArtPayload payload) {
    const std::uint32_t artId = art_.addArt(std::move(payload));
    modifyArt(nodeId, artId);
}

void GeoArtDag::modifyNodeArt(std::uint32_t nodeId,
                              const std::function<void(stucanvas::art::ArtPayload&)>& mutator) {
    if (!mutator) {
        throw std::invalid_argument("GeoArtDag::modifyNodeArt: mutator must not be empty");
    }
    auto& n = mutableNode(nodeId);
    enum class MountedKind { Material, Vector, CustomShader };
    MountedKind mk = MountedKind::Material;
    std::uint32_t curArtId = 0U;
    if (n.customShaderArtId != 0U) {
        mk = MountedKind::CustomShader;
        curArtId = n.customShaderArtId;
    } else if (n.vectorArtId != 0U) {
        mk = MountedKind::Vector;
        curArtId = n.vectorArtId;
    } else if (n.artMaterialId != 0U) {
        mk = MountedKind::Material;
        curArtId = n.artMaterialId;
    } else {
        throw std::invalid_argument("GeoArtDag::modifyNodeArt: node has no mounted Art");
    }

    const auto refIt = artRefCount_.find(curArtId);
    const std::uint32_t mountedCount = (refIt != artRefCount_.end()) ? refIt->second : 1U;
    const bool sharedWithOtherNode = (art_.prototypeOf(curArtId) == 0U) || (mountedCount > 1U);

    if (sharedWithOtherNode) {
        const std::uint32_t oldArtId = curArtId;
        curArtId = art_.cowFork(curArtId);
        if (auto it = artRefCount_.find(oldArtId); it != artRefCount_.end() && it->second > 0U) {
            if (--it->second == 0U) artRefCount_.erase(it);
        }
        ++artRefCount_[curArtId];
        if (mk == MountedKind::CustomShader) {
            n.customShaderArtId = curArtId;
        } else if (mk == MountedKind::Vector) {
            n.vectorArtId = curArtId;
        } else {
            n.artMaterialId = curArtId;
        }
    }
    art_.cowMutate(curArtId, mutator);
}

void GeoArtDag::setMeshVertexColors(std::uint32_t nodeId, std::vector<float> rgbaPerVertex) {
    evaluateTargets({nodeId});
    auto& n = mutableNode(nodeId);
    if (n.outputTag != AssetKind::Mesh3d) {
        throw std::invalid_argument("GeoArtDag::setMeshVertexColors: node must evaluate to Mesh3d");
    }
    const auto& mesh = assets_.mesh3(n.output);
    const std::size_t expected = static_cast<std::size_t>(mesh.positionCount) * 4U;
    if (!rgbaPerVertex.empty() &&
        (rgbaPerVertex.size() != expected ||
         !std::all_of(rgbaPerVertex.begin(), rgbaPerVertex.end(), [](float v) { return std::isfinite(v); }))) {
        throw std::invalid_argument("GeoArtDag::setMeshVertexColors: expected 4 finite floats per vertex");
    }
    n.meshVertexColors = std::move(rgbaPerVertex);
}

void GeoArtDag::setMeshAttribute(std::uint32_t nodeId, std::string name, MeshAttributeKind kind, std::vector<float> data) {
    if (name.empty() || name.size() >= 64U) {
        throw std::invalid_argument("GeoArtDag::setMeshAttribute: attribute name must be 1..63 bytes");
    }
    evaluateTargets({nodeId});
    auto& n = mutableNode(nodeId);
    if (n.outputTag != AssetKind::Mesh3d) {
        throw std::invalid_argument("GeoArtDag::setMeshAttribute: node must evaluate to Mesh3d");
    }
    const auto& mesh = assets_.mesh3(n.output);
    const std::size_t comp = (kind == MeshAttributeKind::Float) ? 1U : ((kind == MeshAttributeKind::Float3) ? 3U : 4U);
    const std::size_t expected = static_cast<std::size_t>(mesh.positionCount) * comp;
    if (data.size() != expected ||
        !std::all_of(data.begin(), data.end(), [](float v) { return std::isfinite(v); })) {
        throw std::invalid_argument("GeoArtDag::setMeshAttribute: attribute float count or finiteness invalid");
    }
    for (auto& existing : n.meshAttributes) {
        if (existing.name == name) {
            existing.kind = kind;
            existing.data = std::move(data);
            return;
        }
    }
    n.meshAttributes.push_back(MeshNamedAttribute{std::move(name), kind, std::move(data)});
}

void GeoArtDag::paintMeshRegionVertexColors(std::uint32_t nodeId,
                                            const MeshRegionSelector& region,
                                            std::array<float, 4> rgba,
                                            double blend) {
    if (!std::isfinite(blend) || blend < 0.0 || blend > 1.0) {
        throw std::invalid_argument("GeoArtDag::paintMeshRegionVertexColors: blend must be in [0, 1]");
    }
    const auto weights = evaluateMeshRegionWeights(nodeId, region);
    auto& n = mutableNode(nodeId);
    const std::size_t vCount = weights.size();
    if (n.meshVertexColors.size() != vCount * 4U) {
        n.meshVertexColors.assign(vCount * 4U, 1.0f);
    }
    for (std::size_t v = 0; v < vCount; ++v) {
        const float t = static_cast<float>(weights[v] * blend);
        const float inv = 1.0f - t;
        for (std::size_t c = 0; c < 4U; ++c) {
            n.meshVertexColors[v * 4U + c] = n.meshVertexColors[v * 4U + c] * inv + rgba[c] * t;
        }
    }
}

void GeoArtDag::writeMeshRegionAttribute(std::uint32_t nodeId,
                                         const MeshRegionSelector& region,
                                         std::string name,
                                         float insideValue,
                                         float outsideValue) {
    if (!std::isfinite(insideValue) || !std::isfinite(outsideValue)) {
        throw std::invalid_argument("GeoArtDag::writeMeshRegionAttribute: values must be finite");
    }
    const auto weights = evaluateMeshRegionWeights(nodeId, region);
    std::vector<float> data(weights.size(), outsideValue);
    for (std::size_t v = 0; v < weights.size(); ++v) {
        const float t = static_cast<float>(weights[v]);
        data[v] = outsideValue * (1.0f - t) + insideValue * t;
    }
    setMeshAttribute(nodeId, std::move(name), MeshAttributeKind::Float, std::move(data));
}

const std::vector<float>& GeoArtDag::meshVertexColors(std::uint32_t nodeId) const {
    return requireNode(nodeId).meshVertexColors;
}

const std::vector<MeshNamedAttribute>& GeoArtDag::meshAttributes(std::uint32_t nodeId) const {
    return requireNode(nodeId).meshAttributes;
}

std::vector<double> GeoArtDag::evaluateMeshRegionWeights(std::uint32_t nodeId,
                                                         const MeshRegionSelector& region) const {
    evaluateTargets({nodeId});
    const auto& n = requireNode(nodeId);
    if (n.outputTag != AssetKind::Mesh3d) {
        throw std::invalid_argument("GeoArtDag::evaluateMeshRegionWeights: node must evaluate to Mesh3d");
    }
    const auto& mesh = assets_.mesh3(n.output);
    return computeMeshVertexRegionWeights(
        assets_.mesh3Positions(mesh), mesh.positionCount,
        assets_.mesh3Indices(mesh), mesh.triangleCount, region);
}

std::uint32_t GeoArtDag::createSvgX(stucanvas::svgx::SvgXDocument doc) {
    GeometryNode item = makeNode(GeometryNodeKind::SvgX2d);
    item.svgxDoc = StuCanvas::utils::CowArc<stucanvas::svgx::SvgXDocument>(std::move(doc));
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createSvgXFromSvg(std::string_view svgXml) {
    return createSvgX(stucanvas::svgx::parseSvgX(svgXml));
}

void GeoArtDag::modifySvgX(std::uint32_t nodeId, stucanvas::svgx::SvgXDocument doc) {
    auto& n = mutableNode(nodeId);
    if (n.kind != GeometryNodeKind::SvgX2d) {
        throw std::invalid_argument("GeoArtDag::modifySvgX: target node is not SvgX2d");
    }
    n.svgxDoc = StuCanvas::utils::CowArc<stucanvas::svgx::SvgXDocument>(std::move(doc));
    markDirty(nodeId);
}

void GeoArtDag::modifySvgX(std::uint32_t nodeId, const std::function<void(stucanvas::svgx::SvgXDocument&)>& mutator) {
    auto& n = mutableNode(nodeId);
    if (n.kind != GeometryNodeKind::SvgX2d) {
        throw std::invalid_argument("GeoArtDag::modifySvgX: target node is not SvgX2d");
    }
    if (mutator) {
        mutator(n.svgxDoc.write());
    }
    markDirty(nodeId);
}

const stucanvas::svgx::SvgXDocument& GeoArtDag::svgx(std::uint32_t nodeId) const {
    const auto& n = requireNode(nodeId);
    if (n.kind == GeometryNodeKind::SvgX2d) {
        return n.svgxDoc.read();
    }
    if (outputKind(n.kind) != AssetKind::SvgX2d) {
        throw std::invalid_argument("GeoArtDag::svgx: target node does not produce SvgX2d");
    }
    evaluateTargets({nodeId});
    return assets_.svgx(outputOf(nodeId));
}

StuCanvas::utils::CowArc<stucanvas::svgx::SvgXDocument> GeoArtDag::svgxCow(std::uint32_t nodeId) const {
    const auto& n = requireNode(nodeId);
    if (n.kind == GeometryNodeKind::SvgX2d) {
        return n.svgxDoc;
    }
    if (outputKind(n.kind) != AssetKind::SvgX2d) {
        throw std::invalid_argument("GeoArtDag::svgxCow: target node does not produce SvgX2d");
    }
    evaluateTargets({nodeId});
    return assets_.svgxCow(outputOf(nodeId));
}

stucanvas::svgx::SvgXDocument& GeoArtDag::svgxMutable(std::uint32_t nodeId) {
    auto& n = mutableNode(nodeId);
    if (n.kind != GeometryNodeKind::SvgX2d) {
        throw std::invalid_argument("GeoArtDag::svgxMutable: target node is not SvgX2d");
    }
    markDirty(nodeId);
    return n.svgxDoc.write();
}

std::uint32_t GeoArtDag::createSvgXWrite(const SvgXWrite2dDesc& desc) {
    requireInput(desc.svgxNodeId, AssetKind::SvgX2d);
    requireFinite(desc.progress, "SvgXWrite2d progress must be finite");
    GeometryNode item = makeNode(GeometryNodeKind::SvgXWrite2d);
    item.inputCount = 1;
    item.inputs[0] = desc.svgxNodeId;
    item.scalar = std::clamp(desc.progress, 0.0, 1.0);
    item.svgxWriteConfig = desc.config;
    return append(std::move(item));
}

void GeoArtDag::modifySvgXWrite(const ModifySvgXWriteDesc& desc) {
    requireFinite(desc.progress, "SvgXWrite2d progress must be finite");
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::SvgXWrite2d) {
        throw std::invalid_argument("GeoArtDag::modifySvgXWrite: target node is not SvgXWrite2d");
    }
    n.scalar = std::clamp(desc.progress, 0.0, 1.0);
    if (desc.config.has_value()) {
        n.svgxWriteConfig = *desc.config;
    }
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createSvgXWarp(const SvgXWarp2dDesc& desc) {
    requireInput(desc.svgxNodeId, AssetKind::SvgX2d);
    requireFinite(desc.config.progress, "SvgXWarp2d progress must be finite");
    GeometryNode item = makeNode(GeometryNodeKind::SvgXWarp2d);
    item.inputCount = 1;
    item.inputs[0] = desc.svgxNodeId;
    item.svgxWarpConfig = desc.config;
    item.svgxWarpConfig.subdivisions = std::max<std::uint32_t>(1U, item.svgxWarpConfig.subdivisions);
    return append(std::move(item));
}

void GeoArtDag::modifySvgXWarp(const ModifySvgXWarpDesc& desc) {
    requireFinite(desc.progress, "SvgXWarp2d progress must be finite");
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::SvgXWarp2d) {
        throw std::invalid_argument("GeoArtDag::modifySvgXWarp: target node is not SvgXWarp2d");
    }
    if (desc.config.has_value()) n.svgxWarpConfig = *desc.config;
    n.svgxWarpConfig.progress = desc.progress;
    if (desc.phase.has_value()) n.svgxWarpConfig.phase = *desc.phase;
    if (desc.amplitude.has_value()) n.svgxWarpConfig.amplitude = *desc.amplitude;
    if (desc.subdivisions.has_value()) {
        n.svgxWarpConfig.subdivisions = std::max<std::uint32_t>(1U, *desc.subdivisions);
    }
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createSvgXLocalWarp(const SvgXLocalWarp2dDesc& desc) {
    requireInput(desc.svgxNodeId, AssetKind::SvgX2d);
    requireFinite(desc.config.progress, "SvgXLocalWarp2d progress must be finite");
    requirePositive(desc.config.radius, "SvgXLocalWarp2d radius must be positive");
    GeometryNode item = makeNode(GeometryNodeKind::SvgXLocalWarp2d);
    item.inputCount = 1;
    item.inputs[0] = desc.svgxNodeId;
    item.svgxLocalWarpConfig = desc.config;
    item.svgxLocalWarpConfig.subdivisions = std::max<std::uint32_t>(1U, item.svgxLocalWarpConfig.subdivisions);
    return append(std::move(item));
}

void GeoArtDag::modifySvgXLocalWarp(const ModifySvgXLocalWarpDesc& desc) {
    requireFinite(desc.progress, "SvgXLocalWarp2d progress must be finite");
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::SvgXLocalWarp2d) {
        throw std::invalid_argument("GeoArtDag::modifySvgXLocalWarp: target node is not SvgXLocalWarp2d");
    }
    if (desc.config.has_value()) n.svgxLocalWarpConfig = *desc.config;
    n.svgxLocalWarpConfig.progress = desc.progress;
    if (desc.centerX.has_value()) n.svgxLocalWarpConfig.centerX = *desc.centerX;
    if (desc.centerY.has_value()) n.svgxLocalWarpConfig.centerY = *desc.centerY;
    if (desc.radius.has_value()) {
        requirePositive(*desc.radius, "SvgXLocalWarp2d radius must be positive");
        n.svgxLocalWarpConfig.radius = *desc.radius;
    }
    if (desc.strength.has_value()) n.svgxLocalWarpConfig.strength = *desc.strength;
    if (desc.subdivisions.has_value()) {
        n.svgxLocalWarpConfig.subdivisions = std::max<std::uint32_t>(1U, *desc.subdivisions);
    }
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createSvgXBoolean(const SvgXBoolean2dDesc& desc) {
    requireInput(desc.svgxNodeA, AssetKind::SvgX2d);
    requireInput(desc.svgxNodeB, AssetKind::SvgX2d);
    GeometryNode item = makeNode(GeometryNodeKind::SvgXBoolean2d);
    item.inputCount = 2;
    item.inputs[0] = desc.svgxNodeA;
    item.inputs[1] = desc.svgxNodeB;
    item.svgxBooleanOp = desc.operation;
    return append(std::move(item));
}

void GeoArtDag::modifySvgXBoolean(const ModifySvgXBooleanDesc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::SvgXBoolean2d) {
        throw std::invalid_argument("GeoArtDag::modifySvgXBoolean: target node is not SvgXBoolean2d");
    }
    n.svgxBooleanOp = desc.operation;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createSvgXCut(const SvgXCut2dDesc& desc) {
    requireInput(desc.svgxNodeId, AssetKind::SvgX2d);
    GeometryNode item = makeNode(GeometryNodeKind::SvgXCut2d);
    if (desc.cutterSvgXNodeId != 0U) {
        requireInput(desc.cutterSvgXNodeId, AssetKind::SvgX2d);
        item.inputCount = 2;
        item.inputs[0] = desc.svgxNodeId;
        item.inputs[1] = desc.cutterSvgXNodeId;
    } else {
        item.inputCount = 1;
        item.inputs[0] = desc.svgxNodeId;
    }
    item.svgxCutConfig = desc.config;
    return append(std::move(item));
}

void GeoArtDag::modifySvgXCut(const ModifySvgXCutDesc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::SvgXCut2d) {
        throw std::invalid_argument("GeoArtDag::modifySvgXCut: target node is not SvgXCut2d");
    }
    if (desc.config.has_value()) n.svgxCutConfig = *desc.config;
    if (desc.side.has_value()) n.svgxCutConfig.side = *desc.side;
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createSvgXMorph(const SvgXMorph2dDesc& desc) {
    requireInput(desc.sourceSvgXNodeId, AssetKind::SvgX2d);
    requireInput(desc.targetSvgXNodeId, AssetKind::SvgX2d);
    requireFinite(desc.config.progress, "SvgXMorph2d progress must be finite");
    GeometryNode item = makeNode(GeometryNodeKind::SvgXMorph2d);
    item.inputCount = 2;
    item.inputs[0] = desc.sourceSvgXNodeId;
    item.inputs[1] = desc.targetSvgXNodeId;
    item.svgxMorphConfig = desc.config;
    item.svgxMorphConfig.progress = std::clamp(item.svgxMorphConfig.progress, 0.0, 1.0);
    return append(std::move(item));
}

void GeoArtDag::modifySvgXMorph(const ModifySvgXMorphDesc& desc) {
    requireFinite(desc.progress, "SvgXMorph2d progress must be finite");
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::SvgXMorph2d) {
        throw std::invalid_argument("GeoArtDag::modifySvgXMorph: target node is not SvgXMorph2d");
    }
    if (desc.config.has_value()) n.svgxMorphConfig = *desc.config;
    n.svgxMorphConfig.progress = std::clamp(desc.progress, 0.0, 1.0);
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createSvgXFeatureMorph(const SvgXFeatureMorph2dDesc& desc) {
    requireInput(desc.sourceSvgXNodeId, AssetKind::SvgX2d);
    requireInput(desc.targetSvgXNodeId, AssetKind::SvgX2d);
    requireFinite(desc.config.progress, "SvgXFeatureMorph2d progress must be finite");
    GeometryNode item = makeNode(GeometryNodeKind::SvgXFeatureMorph2d);
    item.inputCount = 2;
    item.inputs[0] = desc.sourceSvgXNodeId;
    item.inputs[1] = desc.targetSvgXNodeId;
    item.svgxFeatureMorphConfig = desc.config;
    item.svgxFeatureMorphConfig.progress = std::clamp(item.svgxFeatureMorphConfig.progress, 0.0, 1.0);
    return append(std::move(item));
}

void GeoArtDag::modifySvgXFeatureMorph(const ModifySvgXFeatureMorphDesc& desc) {
    requireFinite(desc.progress, "SvgXFeatureMorph2d progress must be finite");
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::SvgXFeatureMorph2d) {
        throw std::invalid_argument("GeoArtDag::modifySvgXFeatureMorph: target node is not SvgXFeatureMorph2d");
    }
    if (desc.config.has_value()) n.svgxFeatureMorphConfig = *desc.config;
    n.svgxFeatureMorphConfig.progress = std::clamp(desc.progress, 0.0, 1.0);
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createSvgXToLineSegments2d(const SvgXToLineSegments2dDesc& desc) {
    requireInput(desc.svgxNodeId, AssetKind::SvgX2d);
    GeometryNode item = makeNode(GeometryNodeKind::SvgXToLineSegments2d);
    item.inputCount = 1;
    item.inputs[0] = desc.svgxNodeId;
    item.integerParameter = std::max<std::uint32_t>(1U, desc.curveSubdivisions);
    return append(std::move(item));
}

void GeoArtDag::modifySvgXToLineSegments2d(const ModifySvgXToLineSegments2dDesc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::SvgXToLineSegments2d) {
        throw std::invalid_argument("GeoArtDag::modifySvgXToLineSegments2d: target node mismatch");
    }
    n.integerParameter = std::max<std::uint32_t>(1U, desc.curveSubdivisions);
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createSvgXToPointCloud2d(const SvgXToPointCloud2dDesc& desc) {
    requireInput(desc.svgxNodeId, AssetKind::SvgX2d);
    GeometryNode item = makeNode(GeometryNodeKind::SvgXToPointCloud2d);
    item.inputCount = 1;
    item.inputs[0] = desc.svgxNodeId;
    item.integerParameter = std::max<std::uint32_t>(1U, desc.curveSubdivisions);
    return append(std::move(item));
}

void GeoArtDag::modifySvgXToPointCloud2d(const ModifySvgXToPointCloud2dDesc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::SvgXToPointCloud2d) {
        throw std::invalid_argument("GeoArtDag::modifySvgXToPointCloud2d: target node mismatch");
    }
    n.integerParameter = std::max<std::uint32_t>(1U, desc.curveSubdivisions);
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createSvgXToMesh2d(const SvgXToMesh2dDesc& desc) {
    requireInput(desc.svgxNodeId, AssetKind::SvgX2d);
    GeometryNode item = makeNode(GeometryNodeKind::SvgXToMesh2d);
    item.inputCount = 1;
    item.inputs[0] = desc.svgxNodeId;
    item.integerParameter = std::max<std::uint32_t>(1U, desc.curveSubdivisions);
    return append(std::move(item));
}

void GeoArtDag::modifySvgXToMesh2d(const ModifySvgXToMesh2dDesc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::SvgXToMesh2d) {
        throw std::invalid_argument("GeoArtDag::modifySvgXToMesh2d: target node mismatch");
    }
    n.integerParameter = std::max<std::uint32_t>(1U, desc.curveSubdivisions);
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createSvgXToMesh3d(const SvgXToMesh3dDesc& desc) {
    requireInput(desc.svgxNodeId, AssetKind::SvgX2d);
    requirePositive(desc.height, "SvgXToMesh3d height must be positive");
    GeometryNode item = makeNode(GeometryNodeKind::SvgXToMesh3d);
    item.inputCount = 1;
    item.inputs[0] = desc.svgxNodeId;
    item.scalar = desc.height;
    item.integerParameter = std::max<std::uint32_t>(1U, desc.curveSubdivisions);
    item.plotDomain.uSamples = std::max<std::uint32_t>(1U, desc.extrudeDivisions);
    item.plotDomain.vSamples = desc.centered ? 1U : 0U;
    return append(std::move(item));
}

void GeoArtDag::modifySvgXToMesh3d(const ModifySvgXToMesh3dDesc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::SvgXToMesh3d) {
        throw std::invalid_argument("GeoArtDag::modifySvgXToMesh3d: target node mismatch");
    }
    if (desc.height.has_value()) {
        requirePositive(*desc.height, "SvgXToMesh3d height must be positive");
        n.scalar = *desc.height;
    }
    if (desc.curveSubdivisions.has_value()) {
        n.integerParameter = std::max<std::uint32_t>(1U, *desc.curveSubdivisions);
    }
    if (desc.extrudeDivisions.has_value()) {
        n.plotDomain.uSamples = std::max<std::uint32_t>(1U, *desc.extrudeDivisions);
    }
    if (desc.centered.has_value()) {
        n.plotDomain.vSamples = *desc.centered ? 1U : 0U;
    }
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createGeometry2dToSvgX(const Geometry2dToSvgXDesc& desc) {
    const auto k = outputKind(requireNode(desc.geometryNodeId).kind);
    if (k != AssetKind::PointCloud2d && k != AssetKind::LineSegments2d && k != AssetKind::Mesh2d &&
        k != AssetKind::Circle2d && k != AssetKind::Rectangle2d && k != AssetKind::Segment2d &&
        k != AssetKind::Triangle2d && k != AssetKind::Arc2d) {
        throwGeometryTypeError("GeoArtDag::createGeometry2dToSvgX", "2D Geometry", k, desc.geometryNodeId);
    }
    GeometryNode item = makeNode(GeometryNodeKind::Geometry2dToSvgX);
    item.inputCount = 1;
    item.inputs[0] = desc.geometryNodeId;
    item.scalar = desc.canvasWidth;
    item.scalar2 = desc.canvasHeight;
    item.integerParameter = std::max<std::uint32_t>(4U, desc.arcSubdivisions);
    return append(std::move(item));
}

void GeoArtDag::modifyGeometry2dToSvgX(const ModifyGeometry2dToSvgXDesc& desc) {
    auto& n = mutableNode(desc.nodeId);
    if (n.kind != GeometryNodeKind::Geometry2dToSvgX) {
        throw std::invalid_argument("GeoArtDag::modifyGeometry2dToSvgX: target node mismatch");
    }
    if (desc.canvasWidth.has_value()) n.scalar = *desc.canvasWidth;
    if (desc.canvasHeight.has_value()) n.scalar2 = *desc.canvasHeight;
    if (desc.arcSubdivisions.has_value()) {
        n.integerParameter = std::max<std::uint32_t>(4U, *desc.arcSubdivisions);
    }
    markDirty(desc.nodeId);
}

std::uint32_t GeoArtDag::createDiscretizeCurve3(const DiscretizeCurve3Desc& desc) {
    auto curveNodeId = desc.curveNodeId;
    auto segments = desc.segments;
    auto extent = desc.extent;

    const auto k = outputKind(requireNode(curveNodeId).kind);
    if (k != AssetKind::Line2d && k != AssetKind::Ray2d && k != AssetKind::Segment2d &&
        k != AssetKind::Circle2d && k != AssetKind::Arc2d &&
        k != AssetKind::Line3d && k != AssetKind::Ray3d && k != AssetKind::Segment3d &&
        k != AssetKind::Circle3d && k != AssetKind::Arc3d) {
        throwGeometryTypeError("DiscretizeCurve3", "2D/3D curve (Line|Ray|Segment|Circle|Arc)", k, curveNodeId);
    }
    if (segments < 1) throw std::invalid_argument("DiscretizeCurve3 segments must be >= 1");
    requirePositive(extent, "DiscretizeCurve3 extent must be positive");
    auto item = makeNode(GeometryNodeKind::DiscretizeCurve3);
    item.inputCount = 1;
    item.inputs[0] = curveNodeId;
    item.integerParameter = segments;
    item.scalar = extent;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createDiscretizeSurface3(const DiscretizeSurface3Desc& desc) {
    auto surfaceNodeId = desc.surfaceNodeId;
    auto tolerance = desc.tolerance;
    auto gridSubdiv = desc.gridSubdiv;

    const auto k = outputKind(requireNode(surfaceNodeId).kind);
    if (k != AssetKind::Brep3d && k != AssetKind::Patch3d && k != AssetKind::Plane3d) {
        throwGeometryTypeError("DiscretizeSurface3", "Brep3d|Patch3d|Plane3d", k, surfaceNodeId);
    }
    requirePositive(tolerance, "DiscretizeSurface3 tolerance must be positive");
    if (gridSubdiv < 1) throw std::invalid_argument("DiscretizeSurface3 gridSubdiv must be >= 1");
    auto item = makeNode(GeometryNodeKind::DiscretizeSurface3);
    item.inputCount = 1;
    item.inputs[0] = surfaceNodeId;
    item.scalar = tolerance;
    item.integerParameter = gridSubdiv;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createVolumeGrid3(const VolumeGrid3Desc& desc) {
    const std::size_t expected = checkedVolumeVoxelCount(desc.width, desc.height, desc.depth);
    requireFinite(desc.boundsMin);
    requireFinite(desc.boundsMax);
    if (!desc.density.empty() && desc.density.size() != expected) {
        throw std::invalid_argument("VolumeGrid3 density size mismatch");
    }
    if (!desc.temperature.empty() && desc.temperature.size() != expected) {
        throw std::invalid_argument("VolumeGrid3 temperature size mismatch");
    }
    if (!desc.flame.empty() && desc.flame.size() != expected) {
        throw std::invalid_argument("VolumeGrid3 flame size mismatch");
    }
    auto item = makeNode(GeometryNodeKind::VolumeGrid3);
    item.volumeDims = {desc.width, desc.height, desc.depth};
    item.volumeBoundsMin = desc.boundsMin;
    item.volumeBoundsMax = desc.boundsMax;
    item.volumeFieldKind = desc.fieldKind;
    item.volumeDensityData = desc.density.empty() ? std::vector<float>(expected, 0.0f) : desc.density;
    item.volumeTemperatureData = desc.temperature;
    item.volumeFlameData = desc.flame;
    return append(std::move(item));
}

void GeoArtDag::modifyVolumeGrid3(const ModifyVolumeGrid3Desc& desc) {
    auto& target = mutableNode(desc.volumeNodeId);
    if (target.kind != GeometryNodeKind::VolumeGrid3) {
        throw std::invalid_argument("modifyVolumeGrid3: target node is not VolumeGrid3");
    }
    const std::size_t expected = checkedVolumeVoxelCount(desc.width, desc.height, desc.depth);
    requireFinite(desc.boundsMin);
    requireFinite(desc.boundsMax);
    if (!desc.density.empty() && desc.density.size() != expected) {
        throw std::invalid_argument("modifyVolumeGrid3 density size mismatch");
    }
    if (!desc.temperature.empty() && desc.temperature.size() != expected) {
        throw std::invalid_argument("modifyVolumeGrid3 temperature size mismatch");
    }
    if (!desc.flame.empty() && desc.flame.size() != expected) {
        throw std::invalid_argument("modifyVolumeGrid3 flame size mismatch");
    }
    target.volumeDims = {desc.width, desc.height, desc.depth};
    target.volumeBoundsMin = desc.boundsMin;
    target.volumeBoundsMax = desc.boundsMax;
    target.volumeFieldKind = desc.fieldKind;
    target.volumeDensityData = desc.density.empty() ? std::vector<float>(expected, 0.0f) : desc.density;
    target.volumeTemperatureData = desc.temperature;
    target.volumeFlameData = desc.flame;
    markDirty(desc.volumeNodeId);
}

std::uint32_t GeoArtDag::createVolumeSphere3(const VolumeSphere3Desc& desc) {
    requireFinite(desc.center);
    requirePositive(desc.radius, "VolumeSphere3 radius must be positive");
    requirePositive(desc.voxelSize, "VolumeSphere3 voxelSize must be positive");
    auto item = makeNode(GeometryNodeKind::VolumeSphere3);
    item.volumeBoundsMin = desc.center;
    item.scalar = desc.radius;
    item.scalar2 = desc.voxelSize;
    item.scalar3 = desc.halfWidth;
    item.volumeFieldKind = VolumeFieldKind::LevelSet;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createVolumeBox3(const VolumeBox3Desc& desc) {
    requireFinite(desc.boundsMin);
    requireFinite(desc.boundsMax);
    requirePositive(desc.voxelSize, "VolumeBox3 voxelSize must be positive");
    auto item = makeNode(GeometryNodeKind::VolumeBox3);
    item.volumeBoundsMin = desc.boundsMin;
    item.volumeBoundsMax = desc.boundsMax;
    item.scalar2 = desc.voxelSize;
    item.scalar3 = desc.halfWidth;
    item.volumeFieldKind = VolumeFieldKind::LevelSet;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createVolumeBoolean3(const VolumeBoolean3Desc& desc) {
    requireInput(desc.volumeA, AssetKind::Volume3d);
    requireInput(desc.volumeB, AssetKind::Volume3d);
    auto item = makeNode(GeometryNodeKind::VolumeBoolean3);
    item.inputCount = 2;
    item.inputs[0] = desc.volumeA;
    item.inputs[1] = desc.volumeB;
    item.booleanOperation = desc.operation;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createVolumeOffset3(const VolumeOffset3Desc& desc) {
    requireInput(desc.volumeNode, AssetKind::Volume3d);
    requireFinite(desc.offset, "VolumeOffset3 offset must be finite");
    auto item = makeNode(GeometryNodeKind::VolumeOffset3);
    item.inputCount = 1;
    item.inputs[0] = desc.volumeNode;
    item.scalar = desc.offset;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createVolumeSmooth3(const VolumeSmooth3Desc& desc) {
    requireInput(desc.volumeNode, AssetKind::Volume3d);
    auto item = makeNode(GeometryNodeKind::VolumeSmooth3);
    item.inputCount = 1;
    item.inputs[0] = desc.volumeNode;
    item.integerParameter = std::max(1U, desc.iterations);
    item.volumeDims[0] = std::max(1U, desc.filterWidth);
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createVolumeResample3(const VolumeResample3Desc& desc) {
    requireInput(desc.volumeNode, AssetKind::Volume3d);
    requirePositive(desc.voxelSize, "VolumeResample3 voxelSize must be positive");
    auto item = makeNode(GeometryNodeKind::VolumeResample3);
    item.inputCount = 1;
    item.inputs[0] = desc.volumeNode;
    item.scalar = desc.voxelSize;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createVolumeSdfToFog3(const VolumeSdfToFog3Desc& desc) {
    requireInput(desc.volumeNode, AssetKind::Volume3d);
    requireNonNegative(desc.cutoffDistance, "VolumeSdfToFog3 cutoffDistance must be non-negative");
    auto item = makeNode(GeometryNodeKind::VolumeSdfToFog3);
    item.inputCount = 1;
    item.inputs[0] = desc.volumeNode;
    item.scalar = desc.cutoffDistance;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createMeshToVolume3(const MeshToVolume3Desc& desc) {
    requireInput(desc.meshNode, AssetKind::Mesh3d);
    requirePositive(desc.voxelSize, "MeshToVolume3 voxelSize must be positive");
    auto item = makeNode(GeometryNodeKind::MeshToVolume3);
    item.inputCount = 1;
    item.inputs[0] = desc.meshNode;
    item.scalar = desc.voxelSize;
    item.scalar2 = desc.exteriorBandWidth;
    item.scalar3 = desc.interiorBandWidth;
    item.volumeFieldKind = desc.fieldKind;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createVolumeToMesh3(const VolumeToMesh3Desc& desc) {
    requireInput(desc.volumeNode, AssetKind::Volume3d);
    requireFinite(desc.isovalue, "VolumeToMesh3 isovalue must be finite");
    requireNonNegative(desc.adaptivity, "VolumeToMesh3 adaptivity must be non-negative");
    auto item = makeNode(GeometryNodeKind::VolumeToMesh3);
    item.inputCount = 1;
    item.inputs[0] = desc.volumeNode;
    item.scalar = desc.isovalue;
    item.scalar2 = desc.adaptivity;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createBrepToVolume3(const BrepToVolume3Desc& desc) {
    requireInput(desc.brepNode, AssetKind::Brep3d);
    requirePositive(desc.voxelSize, "BrepToVolume3 voxelSize must be positive");
    requirePositive(desc.tessellationTolerance, "BrepToVolume3 tessellationTolerance must be positive");
    auto item = makeNode(GeometryNodeKind::BrepToVolume3);
    item.inputCount = 1;
    item.inputs[0] = desc.brepNode;
    item.scalar = desc.voxelSize;
    item.scalar2 = desc.tessellationTolerance;
    item.volumeFieldKind = desc.fieldKind;
    return append(std::move(item));
}

std::uint32_t GeoArtDag::createVolumeToBrep3(const VolumeToBrep3Desc& desc) {
    requireInput(desc.volumeNode, AssetKind::Volume3d);
    requireFinite(desc.isovalue, "VolumeToBrep3 isovalue must be finite");
    requireNonNegative(desc.adaptivity, "VolumeToBrep3 adaptivity must be non-negative");
    requirePositive(desc.sewTolerance, "VolumeToBrep3 sewTolerance must be positive");
    auto item = makeNode(GeometryNodeKind::VolumeToBrep3);
    item.inputCount = 1;
    item.inputs[0] = desc.volumeNode;
    item.scalar = desc.isovalue;
    item.scalar2 = desc.adaptivity;
    item.scalar3 = desc.sewTolerance;
    return append(std::move(item));
}

void GeoArtDag::modifyParents(std::uint32_t nodeId, std::vector<std::uint32_t> newParents) {
    auto& target = mutableNode(nodeId);
    if (newParents.size() != target.inputCount) {
        throw std::invalid_argument("GeoArtDag::modifyParents: parent count mismatch");
    }
    for (std::size_t k = 0; k < newParents.size(); ++k) {
        const std::uint32_t pId = newParents[k];
        if (pId == 0 || pId >= nodeId) {
            throw std::invalid_argument("GeoArtDag::modifyParents: parent ID must be < nodeId to preserve topological DAG invariant");
        }
        const auto expectedKind = outputKind(requireNode(target.inputs[k]).kind);
        requireInput(pId, expectedKind);
    }
    for (std::size_t k = 0; k < newParents.size(); ++k) {
        target.inputs[k] = newParents[k];
    }
    markDirty(nodeId);
}

void GeoArtDag::modifyName(std::uint32_t nodeId, std::optional<std::string_view> name) {
    auto& n = mutableNode(nodeId);
    if (name.has_value()) {
        n.name = std::string(*name);
    } else {
        n.name.reset();
    }
    // Intentionally do NOT call markDirty(nodeId): renaming metadata does not invalidate geometry/art.
}

void GeoArtDag::modifyName(std::uint32_t nodeId, std::nullptr_t) {
    modifyName(nodeId, std::optional<std::string_view>{std::nullopt});
}

void NodeQuery::applyName(std::string_view name) {
    if (exactName_.has_value() && *exactName_ != name) {
        impossible_ = true;
        return;
    }
    exactName_ = std::string(name);
}

void NodeQuery::applyNamePrefix(std::string_view prefix) {
    if (namePrefix_.has_value()) {
        const auto& existing = *namePrefix_;
        if (prefix.size() >= existing.size()) {
            if (!prefix.starts_with(existing)) {
                impossible_ = true;
                return;
            }
            namePrefix_ = std::string(prefix);
        } else if (!existing.starts_with(prefix)) {
            impossible_ = true;
        }
        return;
    }
    namePrefix_ = std::string(prefix);
}

void NodeQuery::applyNameContains(std::string_view substr) {
    if (nameContains_.has_value() && *nameContains_ != substr) {
        std::string needle(substr);
        predicates_.push_back([needle = std::move(needle)](const GeometryNode& n) {
            return n.name.has_value() && n.name->find(needle) != std::string::npos;
        });
        return;
    }
    nameContains_ = std::string(substr);
}

void NodeQuery::applyNamed(bool hasName) {
    if (hasName_.has_value() && *hasName_ != hasName) {
        impossible_ = true;
        return;
    }
    hasName_ = hasName;
}

void NodeQuery::applyKind(GeometryNodeKind kind) {
    if (kind_.has_value() && *kind_ != kind) {
        impossible_ = true;
        return;
    }
    kind_ = kind;
}

void NodeQuery::applyOutputKind(AssetKind outputKind) {
    if (outputKind_.has_value() && *outputKind_ != outputKind) {
        impossible_ = true;
        return;
    }
    outputKind_ = outputKind;
}

void NodeQuery::applyDirty(bool dirty) {
    if (dirty_.has_value() && *dirty_ != dirty) {
        impossible_ = true;
        return;
    }
    dirty_ = dirty;
}

void NodeQuery::applyHasArt(bool mounted) {
    if (hasArt_.has_value() && *hasArt_ != mounted) {
        impossible_ = true;
        return;
    }
    hasArt_ = mounted;
}

void NodeQuery::applyMaterialId(std::uint32_t materialId) {
    if (materialId_.has_value() && *materialId_ != materialId) {
        impossible_ = true;
        return;
    }
    materialId_ = materialId;
}

void NodeQuery::applyVectorArtId(std::uint32_t vectorArtId) {
    if (vectorArtId_.has_value() && *vectorArtId_ != vectorArtId) {
        impossible_ = true;
        return;
    }
    vectorArtId_ = vectorArtId;
}

void NodeQuery::applyCustomShaderArtId(std::uint32_t customShaderArtId) {
    if (customShaderArtId_.has_value() && *customShaderArtId_ != customShaderArtId) {
        impossible_ = true;
        return;
    }
    customShaderArtId_ = customShaderArtId;
}

void NodeQuery::applyArtId(std::uint32_t artId) {
    if (artId_.has_value() && *artId_ != artId) {
        impossible_ = true;
        return;
    }
    artId_ = artId;
}

void NodeQuery::applyParent(std::uint32_t parentId) {
    parentIds_.push_back(parentId);
}

void NodeQuery::applyChild(std::uint32_t childId) {
    childIds_.push_back(childId);
}

void NodeQuery::applyWhere(std::function<bool(const GeometryNode&)> predicate) {
    if (predicate) {
        predicates_.push_back(std::move(predicate));
    }
}

#define STUCANVAS_NODE_QUERY_CHAIN(Method, ParamDecl, ApplyCall) \
    NodeQuery NodeQuery::Method(ParamDecl) const & {             \
        NodeQuery copy(*this);                                   \
        copy.ApplyCall;                                          \
        return copy;                                             \
    }                                                            \
    NodeQuery NodeQuery::Method(ParamDecl) && {                  \
        ApplyCall;                                               \
        return std::move(*this);                                 \
    }

STUCANVAS_NODE_QUERY_CHAIN(byName, std::string_view name, applyName(name))
STUCANVAS_NODE_QUERY_CHAIN(byNamePrefix, std::string_view prefix, applyNamePrefix(prefix))
STUCANVAS_NODE_QUERY_CHAIN(byNameContains, std::string_view substr, applyNameContains(substr))
STUCANVAS_NODE_QUERY_CHAIN(named, bool hasName, applyNamed(hasName))
STUCANVAS_NODE_QUERY_CHAIN(byKind, GeometryNodeKind kind, applyKind(kind))
STUCANVAS_NODE_QUERY_CHAIN(byOutputKind, AssetKind outputKind, applyOutputKind(outputKind))
STUCANVAS_NODE_QUERY_CHAIN(byDirty, bool dirty, applyDirty(dirty))
STUCANVAS_NODE_QUERY_CHAIN(hasArt, bool mounted, applyHasArt(mounted))
STUCANVAS_NODE_QUERY_CHAIN(byMaterialId, std::uint32_t materialId, applyMaterialId(materialId))
STUCANVAS_NODE_QUERY_CHAIN(byVectorArtId, std::uint32_t vectorArtId, applyVectorArtId(vectorArtId))
STUCANVAS_NODE_QUERY_CHAIN(byCustomShaderArtId, std::uint32_t customShaderArtId, applyCustomShaderArtId(customShaderArtId))
STUCANVAS_NODE_QUERY_CHAIN(byArtId, std::uint32_t artId, applyArtId(artId))
STUCANVAS_NODE_QUERY_CHAIN(byParent, std::uint32_t parentId, applyParent(parentId))
STUCANVAS_NODE_QUERY_CHAIN(byChild, std::uint32_t childId, applyChild(childId))
STUCANVAS_NODE_QUERY_CHAIN(where, std::function<bool(const GeometryNode&)> predicate, applyWhere(std::move(predicate)))

#undef STUCANVAS_NODE_QUERY_CHAIN

bool NodeQuery::matches(const GeometryNode& n) const {
    if (hasName_.has_value() && n.name.has_value() != *hasName_) return false;
    if (exactName_.has_value() && (!n.name.has_value() || *n.name != *exactName_)) return false;
    if (namePrefix_.has_value() && (!n.name.has_value() || !n.name->starts_with(*namePrefix_))) return false;
    if (nameContains_.has_value() && (!n.name.has_value() || n.name->find(*nameContains_) == std::string::npos)) {
        return false;
    }
    if (kind_.has_value() && n.kind != *kind_) return false;
    if (outputKind_.has_value() && n.outputTag != *outputKind_) return false;
    if (dirty_.has_value() && n.dirty != *dirty_) return false;

    if (hasArt_.has_value()) {
        const bool mounted = (n.artMaterialId != 0U || n.vectorArtId != 0U || n.customShaderArtId != 0U);
        if (mounted != *hasArt_) return false;
    }
    if (materialId_.has_value() && n.artMaterialId != *materialId_) return false;
    if (vectorArtId_.has_value() && n.vectorArtId != *vectorArtId_) return false;
    if (customShaderArtId_.has_value() && n.customShaderArtId != *customShaderArtId_) return false;
    if (artId_.has_value() && n.artMaterialId != *artId_ && n.vectorArtId != *artId_ &&
        n.customShaderArtId != *artId_) {
        return false;
    }

    for (const std::uint32_t pid : parentIds_) {
        bool foundParent = false;
        for (std::size_t k = 0; k < n.inputCount; ++k) {
            if (n.inputs[k] == pid) {
                foundParent = true;
                break;
            }
        }
        if (!foundParent) return false;
    }

    for (const std::uint32_t cid : childIds_) {
        if (cid == 0U || cid >= dag_->nodes_.size()) return false;
        const auto& child = dag_->nodes_[cid];
        bool foundInChild = false;
        for (std::size_t k = 0; k < child.inputCount; ++k) {
            if (child.inputs[k] == n.id) {
                foundInChild = true;
                break;
            }
        }
        if (!foundInChild) return false;
    }

    for (const auto& pred : predicates_) {
        if (!pred(n)) return false;
    }
    return true;
}

std::vector<std::uint32_t> NodeQuery::all() const {
    std::vector<std::uint32_t> out;
    if (dag_ == nullptr || impossible_) return out;
    for (std::size_t i = 1; i < dag_->nodes_.size(); ++i) {
        const auto& n = dag_->nodes_[i];
        if (matches(n)) {
            out.push_back(n.id);
        }
    }
    return out;
}

std::optional<std::uint32_t> NodeQuery::first() const {
    if (dag_ == nullptr || impossible_) return std::nullopt;
    for (std::size_t i = 1; i < dag_->nodes_.size(); ++i) {
        const auto& n = dag_->nodes_[i];
        if (matches(n)) {
            return n.id;
        }
    }
    return std::nullopt;
}

std::optional<std::uint32_t> NodeQuery::last() const {
    if (dag_ == nullptr || impossible_) return std::nullopt;
    for (std::size_t i = dag_->nodes_.size(); i > 1; --i) {
        const auto& n = dag_->nodes_[i - 1];
        if (matches(n)) {
            return n.id;
        }
    }
    return std::nullopt;
}

std::optional<std::uint32_t> NodeQuery::single() const {
    if (dag_ == nullptr || impossible_) return std::nullopt;
    std::optional<std::uint32_t> found;
    for (std::size_t i = 1; i < dag_->nodes_.size(); ++i) {
        const auto& n = dag_->nodes_[i];
        if (matches(n)) {
            if (found.has_value()) {
                return std::nullopt;
            }
            found = n.id;
        }
    }
    return found;
}

std::size_t NodeQuery::count() const {
    if (dag_ == nullptr || impossible_) return 0U;
    std::size_t total = 0U;
    for (std::size_t i = 1; i < dag_->nodes_.size(); ++i) {
        if (matches(dag_->nodes_[i])) {
            ++total;
        }
    }
    return total;
}

bool NodeQuery::exists() const {
    return first().has_value();
}

void GeoArtDag::markDirty(std::uint32_t nodeId) {
    static_cast<void>(requireNode(nodeId));
    std::vector<bool> dirtySet(nodes_.size(), false);
    dirtySet[nodeId] = true;
    nodes_[nodeId].dirty = true;
    // Nodes are append-only topological order: downstream dependents always have higher indices.
    for (std::size_t i = nodeId + 1; i < nodes_.size(); ++i) {
        for (std::size_t k = 0; k < nodes_[i].inputCount; ++k) {
            if (dirtySet[nodes_[i].inputs[k]]) {
                dirtySet[i] = true;
                nodes_[i].dirty = true;
                break;
            }
        }
    }
}

void GeoArtDag::evaluateNode(std::uint32_t id) const {
    auto& current = mutableNode(id);
    if (!current.dirty) return;
    for (std::size_t i = 0; i < current.inputCount; ++i) evaluateNode(current.inputs[i]);
    switch (current.kind) {
    case GeometryNodeKind::Scalar:
        current.output = assets_.addScalar(current.scalar, current.id);
        current.dirty = false;
        return;
    case GeometryNodeKind::Point2:
        current.output = assets_.addPoint2(current.point2, current.id);
        current.dirty = false;
        return;
    case GeometryNodeKind::Point3:
        current.output = assets_.addPoint3(current.point3, current.id);
        current.dirty = false;
        return;
    case GeometryNodeKind::RawMesh3:
    case GeometryNodeKind::BoxBrep3:
    case GeometryNodeKind::Rectangle2:
        current.dirty = false;
        return;
    case GeometryNodeKind::DistanceScalar: {
        const auto& rA = assets_.record(outputOf(current.inputs[0]));
        double d = 0.0;
        if (rA.kind == AssetKind::Point2d) {
            const auto a = assets_.point2(outputOf(current.inputs[0]));
            const auto b = assets_.point2(outputOf(current.inputs[1]));
            d = std::hypot(b.x - a.x, b.y - a.y);
        } else {
            const auto a = assets_.point3(outputOf(current.inputs[0]));
            const auto b = assets_.point3(outputOf(current.inputs[1]));
            const double dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
            d = std::sqrt(dx * dx + dy * dy + dz * dz);
        }
        current.output = assets_.addScalar(d, current.id);
        break;
    }
    case GeometryNodeKind::Circle2: {
        if (current.integerParameter == 0U) {
            const auto c = assets_.point2(outputOf(current.inputs[0]));
            current.output = assets_.addCircle2(Circle2d{c, current.scalar}, current.id);
        } else if (current.integerParameter == 1U) {
            const auto p0 = assets_.point2(outputOf(current.inputs[0]));
            const auto p1 = assets_.point2(outputOf(current.inputs[1]));
            const auto p2 = assets_.point2(outputOf(current.inputs[2]));
            const double dx1 = p1.x - p0.x;
            const double dy1 = p1.y - p0.y;
            const double dx2 = p2.x - p0.x;
            const double dy2 = p2.y - p0.y;
            const double dx12 = p2.x - p1.x;
            const double dy12 = p2.y - p1.y;
            const double l1 = dx1 * dx1 + dy1 * dy1;
            const double l2 = dx2 * dx2 + dy2 * dy2;
            const double l12 = dx12 * dx12 + dy12 * dy12;
            const double maxL2 = std::max({l1, l2, l12});
            const double d = 2.0 * (dx1 * dy2 - dx2 * dy1);
            if (!(maxL2 > 0.0) || std::abs(d) <= 1e-12 * maxL2) {
                throw std::invalid_argument("3 points are collinear; cannot form Circle2");
            }
            const double uxRel = (l1 * dy2 - l2 * dy1) / d;
            const double uyRel = (dx1 * l2 - dx2 * l1) / d;
            const double ux = p0.x + uxRel;
            const double uy = p0.y + uyRel;
            const double r = std::hypot(uxRel, uyRel);
            current.output = assets_.addCircle2(Circle2d{{ux, uy}, r}, current.id);
        } else {
            const auto c = assets_.point2(outputOf(current.inputs[0]));
            const double r = assets_.scalar(outputOf(current.inputs[1]));
            requirePositive(r, "Circle2 radius scalar must be positive");
            current.output = assets_.addCircle2(Circle2d{c, r}, current.id);
        }
        break;
    }
    case GeometryNodeKind::Line2: {
        const auto a = assets_.point2(outputOf(current.inputs[0]));
        const auto b = assets_.point2(outputOf(current.inputs[1]));
        const double l = std::hypot(b.x - a.x, b.y - a.y);
        if (l <= 1e-12) throw std::invalid_argument("Line2 requires two distinct points");
        current.output = assets_.addLine2(Line2d{a, {(b.x - a.x) / l, (b.y - a.y) / l}}, current.id);
        break;
    }
    case GeometryNodeKind::Ray2: {
        const auto a = assets_.point2(outputOf(current.inputs[0]));
        const auto b = assets_.point2(outputOf(current.inputs[1]));
        const double l = std::hypot(b.x - a.x, b.y - a.y);
        if (l <= 1e-12) throw std::invalid_argument("Ray2 requires two distinct points");
        current.output = assets_.addRay2(Ray2d{a, {(b.x - a.x) / l, (b.y - a.y) / l}}, current.id);
        break;
    }
    case GeometryNodeKind::PerpendicularLine2:
    case GeometryNodeKind::ParallelLine2: {
        const auto p = assets_.point2(outputOf(current.inputs[0]));
        const auto& rec = assets_.record(outputOf(current.inputs[1]));
        Point2d dir{};
        if (rec.kind == AssetKind::Line2d) dir = assets_.line2(outputOf(current.inputs[1])).direction;
        else if (rec.kind == AssetKind::Ray2d) dir = assets_.ray2(outputOf(current.inputs[1])).direction;
        else {
            const auto s = assets_.segment2(outputOf(current.inputs[1]));
            const double l = std::hypot(s.b.x - s.a.x, s.b.y - s.a.y);
            if (l <= 1e-12) throw std::invalid_argument("degenerate segment");
            dir = {(s.b.x - s.a.x) / l, (s.b.y - s.a.y) / l};
        }
        if (current.kind == GeometryNodeKind::PerpendicularLine2) {
            dir = {-dir.y, dir.x};
        }
        current.output = assets_.addLine2(Line2d{p, dir}, current.id);
        break;
    }
    case GeometryNodeKind::Arc2: {
        constexpr double kTwoPi = 6.28318530717958647692;
        auto wrap2Pi = [&](double a) {
            double r = std::fmod(a, kTwoPi);
            return r < 0.0 ? r + kTwoPi : r;
        };
        if (current.integerParameter == 0U) {
            const auto a = assets_.point2(outputOf(current.inputs[0]));
            const auto b = assets_.point2(outputOf(current.inputs[1]));
            const auto c = assets_.point2(outputOf(current.inputs[2]));
            const double dx1 = b.x - a.x;
            const double dy1 = b.y - a.y;
            const double dx2 = c.x - a.x;
            const double dy2 = c.y - a.y;
            const double dx12 = c.x - b.x;
            const double dy12 = c.y - b.y;
            const double l1 = dx1 * dx1 + dy1 * dy1;
            const double l2 = dx2 * dx2 + dy2 * dy2;
            const double l12 = dx12 * dx12 + dy12 * dy12;
            const double maxL2 = std::max({l1, l2, l12});
            const double d = 2.0 * (dx1 * dy2 - dx2 * dy1);
            if (!(maxL2 > 0.0) || std::abs(d) <= 1e-12 * maxL2) {
                throw std::invalid_argument("3 points are collinear; cannot form Arc2");
            }
            const double uxRel = (l1 * dy2 - l2 * dy1) / d;
            const double uyRel = (dx1 * l2 - dx2 * l1) / d;
            const double ux = a.x + uxRel;
            const double uy = a.y + uyRel;
            const double r = std::hypot(uxRel, uyRel);
            const double angA = std::atan2(a.y - uy, a.x - ux);
            const double angB = std::atan2(b.y - uy, b.x - ux);
            const double angC = std::atan2(c.y - uy, c.x - ux);
            const bool ccw = wrap2Pi(angB - angA) <= wrap2Pi(angC - angA);
            current.output = assets_.addArc2(Arc2d{{ux, uy}, r, angA, angC, ccw}, current.id);
        } else {
            const auto c = assets_.point2(outputOf(current.inputs[0]));
            const auto ps = assets_.point2(outputOf(current.inputs[1]));
            const auto pe = assets_.point2(outputOf(current.inputs[2]));
            const double r = std::hypot(ps.x - c.x, ps.y - c.y);
            if (r <= 1e-12) throw std::invalid_argument("Arc2 radius must be positive");
            const double angS = std::atan2(ps.y - c.y, ps.x - c.x);
            const double angE = std::atan2(pe.y - c.y, pe.x - c.x);
            current.output = assets_.addArc2(
                Arc2d{c, r, angS, angE, current.integerParameter == 1U}, current.id);
        }
        break;
    }
    case GeometryNodeKind::PointOnObject2:
    case GeometryNodeKind::ProjectPointOnObject2:
    case GeometryNodeKind::IntersectPoint2: {
        constexpr double kTwoPi = 6.28318530717958647692;
        auto wrap2Pi = [&](double a) {
            double r = std::fmod(a, kTwoPi);
            return r < 0.0 ? r + kTwoPi : r;
        };
        auto arcSweep = [&](const Arc2d& arc) {
            const double s = wrap2Pi(arc.startAngleRad);
            const double e = wrap2Pi(arc.endAngleRad);
            double d = arc.counterClockwise ? (e - s) : (s - e);
            if (d <= 0.0) d += kTwoPi;
            return d;
        };
        auto angleOnArc = [&](const Arc2d& arc, double ang) {
            const double s = wrap2Pi(arc.startAngleRad);
            const double a = wrap2Pi(ang);
            const double sw = arcSweep(arc);
            const double delta = arc.counterClockwise ? wrap2Pi(a - s) : wrap2Pi(s - a);
            return delta <= sw + 1e-7 || delta >= kTwoPi - 1e-7;
        };
        auto evalCurve = [&](std::uint32_t nid, double t) -> Point2d {
            const AssetId aid = outputOf(nid);
            const auto k = assets_.record(aid).kind;
            if (k == AssetKind::PointCloud2d) {
                const auto& cloud = assets_.pointCloud2(aid);
                if (cloud.count == 0) {
                    throwGeometryUnsupportedError("PointOnObject2", "PointCloud2d is empty", "二维散点云为空");
                }
                const double u = std::clamp(t, 0.0, 1.0);
                const std::size_t idx = static_cast<std::size_t>(
                    std::llround(u * static_cast<double>(cloud.count - 1U)));
                return assets_.pointCloud2Points(cloud)[std::min<std::size_t>(idx, cloud.count - 1U)];
            }
            if (k == AssetKind::Line2d) {
                const auto l = assets_.line2(aid);
                return {l.origin.x + l.direction.x * t, l.origin.y + l.direction.y * t};
            }
            if (k == AssetKind::Ray2d) {
                const auto r = assets_.ray2(aid);
                const double u = std::max(0.0, t);
                return {r.origin.x + r.direction.x * u, r.origin.y + r.direction.y * u};
            }
            if (k == AssetKind::Segment2d) {
                const auto s = assets_.segment2(aid);
                const double u = std::clamp(t, 0.0, 1.0);
                return {s.a.x + (s.b.x - s.a.x) * u, s.a.y + (s.b.y - s.a.y) * u};
            }
            if (k == AssetKind::Circle2d) {
                const auto c = assets_.circle2(aid);
                const double ang = t * kTwoPi;
                return {c.center.x + c.radius * std::cos(ang), c.center.y + c.radius * std::sin(ang)};
            }
            const auto arc = assets_.arc2(aid);
            const double u = std::clamp(t, 0.0, 1.0);
            const double sw = arcSweep(arc);
            const double ang = arc.counterClockwise ? (arc.startAngleRad + u * sw) : (arc.startAngleRad - u * sw);
            return {arc.center.x + arc.radius * std::cos(ang), arc.center.y + arc.radius * std::sin(ang)};
        };
        auto derivCurve = [&](std::uint32_t nid, double t) -> Point2d {
            const AssetId aid = outputOf(nid);
            const auto k = assets_.record(aid).kind;
            if (k == AssetKind::Line2d) return assets_.line2(aid).direction;
            if (k == AssetKind::Ray2d) return assets_.ray2(aid).direction;
            if (k == AssetKind::Segment2d) {
                const auto s = assets_.segment2(aid);
                return {s.b.x - s.a.x, s.b.y - s.a.y};
            }
            if (k == AssetKind::Circle2d) {
                const auto c = assets_.circle2(aid);
                const double ang = t * kTwoPi;
                return {-c.radius * kTwoPi * std::sin(ang), c.radius * kTwoPi * std::cos(ang)};
            }
            const auto arc = assets_.arc2(aid);
            const double u = std::clamp(t, 0.0, 1.0);
            const double dir = arc.counterClockwise ? arcSweep(arc) : -arcSweep(arc);
            const double ang = arc.startAngleRad + u * dir;
            return {-arc.radius * dir * std::sin(ang), arc.radius * dir * std::cos(ang)};
        };

        auto project2DAnalytic = [&](Point2d q, std::uint32_t targetNid) -> Point2d {
            const AssetId targetAid = outputOf(targetNid);
            const auto tk = assets_.record(targetAid).kind;
            if (tk == AssetKind::PointCloud2d) {
                const auto& cloud = assets_.pointCloud2(targetAid);
                if (cloud.count == 0) {
                    throwGeometryUnsupportedError("ProjectPointOnObject2", "PointCloud2d is empty", "二维散点云为空");
                }
                const auto* pts = assets_.pointCloud2Points(cloud);
                std::size_t bestIdx = 0;
                double bestD2 = std::numeric_limits<double>::infinity();
                for (std::uint32_t i = 0; i < cloud.count; ++i) {
                    const double dx = pts[i].x - q.x, dy = pts[i].y - q.y;
                    const double d2 = dx * dx + dy * dy;
                    if (d2 < bestD2) { bestD2 = d2; bestIdx = i; }
                }
                return pts[bestIdx];
            }
            if (tk == AssetKind::Line2d) {
                const auto l = assets_.line2(targetAid);
                const double t = (q.x - l.origin.x) * l.direction.x + (q.y - l.origin.y) * l.direction.y;
                return evalCurve(targetNid, t);
            }
            if (tk == AssetKind::Ray2d) {
                const auto r = assets_.ray2(targetAid);
                const double t = std::max(0.0, (q.x - r.origin.x) * r.direction.x + (q.y - r.origin.y) * r.direction.y);
                return evalCurve(targetNid, t);
            }
            if (tk == AssetKind::Segment2d) {
                const auto s = assets_.segment2(targetAid);
                const double dx = s.b.x - s.a.x, dy = s.b.y - s.a.y;
                const double dd = dx * dx + dy * dy;
                const double t = dd > 1e-24 ? std::clamp(((q.x - s.a.x) * dx + (q.y - s.a.y) * dy) / dd, 0.0, 1.0) : 0.0;
                return evalCurve(targetNid, t);
            }
            if (tk == AssetKind::Circle2d) {
                const auto c = assets_.circle2(targetAid);
                const double l = std::hypot(q.x - c.center.x, q.y - c.center.y);
                return l > 1e-12
                    ? Point2d{c.center.x + c.radius * (q.x - c.center.x) / l, c.center.y + c.radius * (q.y - c.center.y) / l}
                    : Point2d{c.center.x + c.radius, c.center.y};
            }
            const auto arc = assets_.arc2(targetAid);
            const double ang = std::atan2(q.y - arc.center.y, q.x - arc.center.x);
            if (angleOnArc(arc, ang)) {
                return {arc.center.x + arc.radius * std::cos(ang), arc.center.y + arc.radius * std::sin(ang)};
            }
            const Point2d p0 = evalCurve(targetNid, 0.0);
            const Point2d p1 = evalCurve(targetNid, 1.0);
            return (std::hypot(q.x - p0.x, q.y - p0.y) <= std::hypot(q.x - p1.x, q.y - p1.y)) ? p0 : p1;
        };

        if (current.kind == GeometryNodeKind::PointOnObject2) {
            current.output = assets_.addPoint2(evalCurve(current.inputs[0], current.scalar), current.id);
        } else if (current.kind == GeometryNodeKind::ProjectPointOnObject2) {
            const auto q = assets_.point2(outputOf(current.inputs[0]));
            const std::uint32_t targetNid = current.inputs[1];
            const AssetId targetAid = outputOf(targetNid);
            const auto tk = assets_.record(targetAid).kind;
            Point2d res{};
            if (tk == AssetKind::PointCloud2d || current.solveMode == SolveMode::Auto || current.solveMode == SolveMode::Analytic) {
                res = project2DAnalytic(q, targetNid);
            } else if (current.solveMode == SolveMode::Discrete) {
                const double tMin = (tk == AssetKind::Line2d) ? -50.0 : 0.0;
                const double tMax = (tk == AssetKind::Line2d || tk == AssetKind::Ray2d) ? 50.0 : 1.0;
                double bestD2 = std::numeric_limits<double>::infinity();
                for (int i = 0; i <= 256; ++i) {
                    const double t = tMin + (tMax - tMin) * (static_cast<double>(i) / 256.0);
                    const Point2d p = evalCurve(targetNid, t);
                    const double d2 = (p.x - q.x) * (p.x - q.x) + (p.y - q.y) * (p.y - q.y);
                    if (d2 < bestD2) { bestD2 = d2; res = p; }
                }
            } else {
                const double tMin = (tk == AssetKind::Line2d) ? -50.0 : 0.0;
                const double tMax = (tk == AssetKind::Line2d || tk == AssetKind::Ray2d) ? 50.0 : 1.0;
                double t = tMin, bestD2 = std::numeric_limits<double>::infinity();
                for (int i = 0; i <= 32; ++i) {
                    const double cand = tMin + (tMax - tMin) * (static_cast<double>(i) / 32.0);
                    const Point2d p = evalCurve(targetNid, cand);
                    const double d2 = (p.x - q.x) * (p.x - q.x) + (p.y - q.y) * (p.y - q.y);
                    if (d2 < bestD2) { bestD2 = d2; t = cand; }
                }
                for (int iter = 0; iter < 16; ++iter) {
                    const Point2d p = evalCurve(targetNid, t);
                    const Point2d dp = derivCurve(targetNid, t);
                    const double denom = dp.x * dp.x + dp.y * dp.y;
                    if (denom <= 1e-18) break;
                    const double dt = -((p.x - q.x) * dp.x + (p.y - q.y) * dp.y) / denom;
                    t += dt;
                    if (tk == AssetKind::Ray2d) t = std::max(0.0, t);
                    else if (tk == AssetKind::Segment2d || tk == AssetKind::Arc2d) t = std::clamp(t, 0.0, 1.0);
                    if (std::abs(dt) < 1e-12) break;
                }
                res = evalCurve(targetNid, t);
            }
            current.output = assets_.addPoint2(res, current.id);
        } else {
            // IntersectPoint2 (O(N) unified adapter: handles analytic curves + PointCloud2d intersections)
            const std::uint32_t nidA = current.inputs[0];
            const std::uint32_t nidB = current.inputs[1];
            const AssetId aidA = outputOf(nidA);
            const AssetId aidB = outputOf(nidB);
            const auto kA = assets_.record(aidA).kind;
            const auto kB = assets_.record(aidB).kind;
            std::vector<Point2d> roots;

            if (kA == AssetKind::PointCloud2d || kB == AssetKind::PointCloud2d) {
                if (current.solveMode == SolveMode::Analytic) {
                    throwGeometryUnsupportedError(
                        "IntersectPoint2",
                        "Analytic SolveMode cannot intersect discrete PointCloud2d; use Auto, Discrete, or Iterative",
                        "解析求解模式不支持直接对离散点云 PointCloud2d 求交，请改用 Auto、Discrete 或 Iterative 模式。",
                        "Pass SolveMode::Auto or SolveMode::Discrete when intersecting a function point cloud.",
                        "对函数散点云求交时请使用 SolveMode::Auto 或 SolveMode::Discrete。");
                }
                const std::uint32_t cloudNid = (kA == AssetKind::PointCloud2d) ? nidA : nidB;
                const std::uint32_t otherNid = (kA == AssetKind::PointCloud2d) ? nidB : nidA;
                const auto& cloud = assets_.pointCloud2(outputOf(cloudNid));
                if (cloud.count == 0) {
                    throwGeometryUnsupportedError("IntersectPoint2", "PointCloud2d is empty", "二维散点云为空");
                }
                const auto* pts = assets_.pointCloud2Points(cloud);
                struct Cand { Point2d p; double d2; };
                std::vector<Cand> cands;
                cands.reserve(cloud.count);
                for (std::uint32_t i = 0; i < cloud.count; ++i) {
                    const Point2d proj = project2DAnalytic(pts[i], otherNid);
                    const double dx = pts[i].x - proj.x, dy = pts[i].y - proj.y;
                    const Point2d mid{0.5 * (pts[i].x + proj.x), 0.5 * (pts[i].y + proj.y)};
                    cands.push_back({mid, dx * dx + dy * dy});
                }
                std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) { return a.d2 < b.d2; });
                for (const auto& c : cands) {
                    bool dup = false;
                    for (const auto& r : roots) {
                        if (std::hypot(r.x - c.p.x, r.y - c.p.y) < 0.2) { dup = true; break; }
                    }
                    if (!dup) roots.push_back(c.p);
                    if (roots.size() >= 8) break;
                }
            } else if (current.solveMode == SolveMode::Discrete || current.solveMode == SolveMode::Iterative) {
                const double tMinA = (kA == AssetKind::Line2d) ? -25.0 : 0.0;
                const double tMaxA = (kA == AssetKind::Line2d || kA == AssetKind::Ray2d) ? 25.0 : 1.0;
                const double tMinB = (kB == AssetKind::Line2d) ? -25.0 : 0.0;
                const double tMaxB = (kB == AssetKind::Line2d || kB == AssetKind::Ray2d) ? 25.0 : 1.0;
                constexpr int N = 160;
                double bestD2 = std::numeric_limits<double>::infinity(), bestTa = tMinA, bestTb = tMinB;
                for (int i = 0; i <= N; ++i) {
                    const double ta = tMinA + (tMaxA - tMinA) * (static_cast<double>(i) / N);
                    const Point2d pa = evalCurve(nidA, ta);
                    for (int j = 0; j <= N; ++j) {
                        const double tb = tMinB + (tMaxB - tMinB) * (static_cast<double>(j) / N);
                        const Point2d pb = evalCurve(nidB, tb);
                        const double d2 = (pa.x - pb.x) * (pa.x - pb.x) + (pa.y - pb.y) * (pa.y - pb.y);
                        if (d2 < bestD2) { bestD2 = d2; bestTa = ta; bestTb = tb; }
                    }
                }
                if (current.solveMode == SolveMode::Iterative) {
                    double ta = bestTa, tb = bestTb;
                    for (int iter = 0; iter < 20; ++iter) {
                        const Point2d pa = evalCurve(nidA, ta), pb = evalCurve(nidB, tb);
                        const Point2d F{pa.x - pb.x, pa.y - pb.y};
                        if (std::hypot(F.x, F.y) < 1e-11) break;
                        const Point2d da = derivCurve(nidA, ta), db = derivCurve(nidB, tb);
                        const double det = -da.x * db.y + da.y * db.x;
                        if (std::abs(det) <= 1e-14) break;
                        ta += (-F.x * (-db.y) + F.y * (-db.x)) / det;
                        tb += (da.x * (-F.y) - da.y * (-F.x)) / det;
                    }
                    const Point2d pa = evalCurve(nidA, ta), pb = evalCurve(nidB, tb);
                    if (std::hypot(pa.x - pb.x, pa.y - pb.y) < 1e-4) {
                        roots.push_back({0.5 * (pa.x + pb.x), 0.5 * (pa.y + pb.y)});
                    }
                } else if (bestD2 < 1.0) {
                    const Point2d pa = evalCurve(nidA, bestTa), pb = evalCurve(nidB, bestTb);
                    roots.push_back({0.5 * (pa.x + pb.x), 0.5 * (pa.y + pb.y)});
                }
            } else {
                // Analytic exact solver
                auto asLin = [&](AssetId aid, AssetKind k, Point2d& o, Point2d& d, double& tmin, double& tmax) {
                    if (k == AssetKind::Line2d) {
                        const auto l = assets_.line2(aid);
                        o = l.origin; d = l.direction; tmin = -1e12; tmax = 1e12; return true;
                    }
                    if (k == AssetKind::Ray2d) {
                        const auto r = assets_.ray2(aid);
                        o = r.origin; d = r.direction; tmin = -1e-9; tmax = 1e12; return true;
                    }
                    if (k == AssetKind::Segment2d) {
                        const auto s = assets_.segment2(aid);
                        o = s.a; d = {s.b.x - s.a.x, s.b.y - s.a.y}; tmin = -1e-9; tmax = 1.0 + 1e-9; return true;
                    }
                    return false;
                };
                auto asCir = [&](AssetId aid, AssetKind k, Circle2d& c, Arc2d& a, bool& isArc) {
                    if (k == AssetKind::Circle2d) { c = assets_.circle2(aid); isArc = false; return true; }
                    if (k == AssetKind::Arc2d) { a = assets_.arc2(aid); c = {a.center, a.radius}; isArc = true; return true; }
                    return false;
                };
                Point2d o1{}, d1{}, o2{}, d2{};
                double min1 = 0, max1 = 0, min2 = 0, max2 = 0;
                Circle2d c1{}, c2{};
                Arc2d arc1{}, arc2{};
                bool isArc1 = false, isArc2 = false;
                const bool l1 = asLin(aidA, kA, o1, d1, min1, max1);
                const bool l2 = asLin(aidB, kB, o2, d2, min2, max2);
                const bool q1 = asCir(aidA, kA, c1, arc1, isArc1);
                const bool q2 = asCir(aidB, kB, c2, arc2, isArc2);
                if (l1 && l2) {
                    const double denom = d1.x * d2.y - d1.y * d2.x;
                    if (std::abs(denom) > 1e-12) {
                        const Point2d diff{o2.x - o1.x, o2.y - o1.y};
                        const double t1 = (diff.x * d2.y - diff.y * d2.x) / denom;
                        const double t2 = (diff.x * d1.y - diff.y * d1.x) / denom;
                        if (t1 >= min1 && t1 <= max1 && t2 >= min2 && t2 <= max2) {
                            roots.push_back({o1.x + d1.x * t1, o1.y + d1.y * t1});
                        }
                    }
                } else if ((l1 && q2) || (q1 && l2)) {
                    const Point2d o = l1 ? o1 : o2;
                    const Point2d d = l1 ? d1 : d2;
                    const double tMin = l1 ? min1 : min2, tMax = l1 ? max1 : max2;
                    const Circle2d& c = l1 ? c2 : c1;
                    const Arc2d& arc = l1 ? arc2 : arc1;
                    const bool isArc = l1 ? isArc2 : isArc1;
                    const Point2d f{o.x - c.center.x, o.y - c.center.y};
                    const double A = d.x * d.x + d.y * d.y;
                    const double B = 2.0 * (f.x * d.x + f.y * d.y);
                    const double C = f.x * f.x + f.y * f.y - c.radius * c.radius;
                    const double disc = B * B - 4.0 * A * C;
                    if (disc >= -1e-10 && A > 1e-18) {
                        const double sd = std::sqrt(std::max(0.0, disc));
                        const std::array<double, 2> ts{(-B - sd) / (2.0 * A), (-B + sd) / (2.0 * A)};
                        for (double t : ts) {
                            if (t >= tMin && t <= tMax) {
                                const Point2d p{o.x + d.x * t, o.y + d.y * t};
                                if (!isArc || angleOnArc(arc, std::atan2(p.y - c.center.y, p.x - c.center.x))) {
                                    roots.push_back(p);
                                }
                            }
                            if (sd <= 1e-12) break;
                        }
                    }
                } else if (q1 && q2) {
                    const double dx = c2.center.x - c1.center.x, dy = c2.center.y - c1.center.y;
                    const double d = std::hypot(dx, dy);
                    if (d > 1e-12 && d <= c1.radius + c2.radius + 1e-9 && d >= std::abs(c1.radius - c2.radius) - 1e-9) {
                        const double aDist = (c1.radius * c1.radius - c2.radius * c2.radius + d * d) / (2.0 * d);
                        const double h = std::sqrt(std::max(0.0, c1.radius * c1.radius - aDist * aDist));
                        const Point2d dir{dx / d, dy / d};
                        const Point2d perp{-dir.y, dir.x};
                        const Point2d mid{c1.center.x + dir.x * aDist, c1.center.y + dir.y * aDist};
                        const std::array<Point2d, 2> cands{
                            Point2d{mid.x + perp.x * h, mid.y + perp.y * h},
                            Point2d{mid.x - perp.x * h, mid.y - perp.y * h}};
                        for (std::size_t i = 0; i < (h <= 1e-12 ? 1U : 2U); ++i) {
                            const Point2d p = cands[i];
                            const bool ok1 = !isArc1 || angleOnArc(arc1, std::atan2(p.y - c1.center.y, p.x - c1.center.x));
                            const bool ok2 = !isArc2 || angleOnArc(arc2, std::atan2(p.y - c2.center.y, p.x - c2.center.x));
                            if (ok1 && ok2) roots.push_back(p);
                        }
                    }
                }
            }
            if (roots.empty()) {
                throwGeometryUnsupportedError(
                    "IntersectPoint2",
                    "Objects [" + std::string(assetKindName(kA)) + "] and [" + std::string(assetKindName(kB)) + "] do not intersect",
                    "对象 [" + std::string(assetKindName(kA)) + "] 与 [" + std::string(assetKindName(kB)) + "] 无交点");
            }
            const std::size_t idx = std::min<std::size_t>(current.integerParameter, roots.size() - 1);
            current.output = assets_.addPoint2(roots[idx], current.id);
        }
        break;
    }
    case GeometryNodeKind::TangentLine2: {
        const auto p = assets_.point2(outputOf(current.inputs[0]));
        const auto& rec = assets_.record(outputOf(current.inputs[1]));
        const Circle2d c = (rec.kind == AssetKind::Circle2d)
            ? assets_.circle2(outputOf(current.inputs[1]))
            : Circle2d{assets_.arc2(outputOf(current.inputs[1])).center,
                       assets_.arc2(outputOf(current.inputs[1])).radius};
        const double dx = p.x - c.center.x, dy = p.y - c.center.y;
        const double d = std::hypot(dx, dy);
        if (d < c.radius - 1e-7) throw std::runtime_error("TangentLine2: point lies strictly inside circle");
        const double baseAng = std::atan2(dy, dx);
        if (std::abs(d - c.radius) <= 1e-7) {
            const double l = std::max(d, 1e-12);
            const Point2d dir{-dy / l, dx / l};
            current.output = assets_.addLine2(Line2d{p, dir}, current.id);
        } else {
            const double alpha = std::acos(std::clamp(c.radius / d, -1.0, 1.0));
            const double sign = (current.integerParameter & 1U) ? -1.0 : 1.0;
            const double tangAng = baseAng + sign * alpha;
            const Point2d touch{c.center.x + c.radius * std::cos(tangAng),
                                c.center.y + c.radius * std::sin(tangAng)};
            const double tl = std::hypot(touch.x - p.x, touch.y - p.y);
            current.output = assets_.addLine2(
                Line2d{p, {(touch.x - p.x) / tl, (touch.y - p.y) / tl}}, current.id);
        }
        break;
    }
    case GeometryNodeKind::CommonTangentLine2: {
        const auto c1 = assets_.circle2(outputOf(current.inputs[0]));
        const auto c2 = assets_.circle2(outputOf(current.inputs[1]));
        const double dx = c2.center.x - c1.center.x, dy = c2.center.y - c1.center.y;
        const double d = std::hypot(dx, dy);
        if (d <= 1e-12) throw std::runtime_error("CommonTangentLine2: concentric circles");
        const bool internal = (current.integerParameter >= 2U);
        const double sign = (current.integerParameter & 1U) ? -1.0 : 1.0;
        const double rDiff = internal ? (c1.radius + c2.radius) : (c1.radius - c2.radius);
        if (std::abs(rDiff) > d + 1e-9) {
            throw std::runtime_error("CommonTangentLine2: no common tangent for requested branch");
        }
        const double baseAng = std::atan2(dy, dx);
        const double ang = baseAng + sign * std::acos(std::clamp(rDiff / d, -1.0, 1.0));
        const Point2d n{std::cos(ang), std::sin(ang)};
        const Point2d p1{c1.center.x + c1.radius * n.x, c1.center.y + c1.radius * n.y};
        const Point2d dir{-n.y, n.x};
        current.output = assets_.addLine2(Line2d{p1, dir}, current.id);
        break;
    }
    case GeometryNodeKind::Line3: {
        const auto a = assets_.point3(outputOf(current.inputs[0]));
        const auto b = assets_.point3(outputOf(current.inputs[1]));
        const double dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
        const double l = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (l <= 1e-12) throw std::invalid_argument("Line3 requires two distinct points");
        current.output = assets_.addLine3(Line3d{a, {dx / l, dy / l, dz / l}}, current.id);
        break;
    }
    case GeometryNodeKind::Ray3: {
        const auto a = assets_.point3(outputOf(current.inputs[0]));
        const auto b = assets_.point3(outputOf(current.inputs[1]));
        const double dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
        const double l = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (l <= 1e-12) throw std::invalid_argument("Ray3 requires two distinct points");
        current.output = assets_.addRay3(Ray3d{a, {dx / l, dy / l, dz / l}}, current.id);
        break;
    }
    case GeometryNodeKind::Circle3: {
        if (current.integerParameter == 0U) {
            const auto c = assets_.point3(outputOf(current.inputs[0]));
            current.output = assets_.addCircle3(Circle3d{c, current.point3, current.scalar}, current.id);
        } else {
            const auto a = assets_.point3(outputOf(current.inputs[0]));
            const auto b = assets_.point3(outputOf(current.inputs[1]));
            const auto c = assets_.point3(outputOf(current.inputs[2]));
            const Point3d ab{b.x - a.x, b.y - a.y, b.z - a.z};
            const Point3d ac{c.x - a.x, c.y - a.y, c.z - a.z};
            const Point3d nRaw{ab.y * ac.z - ab.z * ac.y, ab.z * ac.x - ab.x * ac.z, ab.x * ac.y - ab.y * ac.x};
            const double nLen = std::sqrt(nRaw.x * nRaw.x + nRaw.y * nRaw.y + nRaw.z * nRaw.z);
            if (nLen <= 1e-12) throw std::invalid_argument("3D points collinear; cannot form Circle3");
            const Point3d n{nRaw.x / nLen, nRaw.y / nLen, nRaw.z / nLen};
            const double ab2 = ab.x * ab.x + ab.y * ab.y + ab.z * ab.z;
            const double ac2 = ac.x * ac.x + ac.y * ac.y + ac.z * ac.z;
            const Point3d nXab{nRaw.y * ab.z - nRaw.z * ab.y, nRaw.z * ab.x - nRaw.x * ab.z, nRaw.x * ab.y - nRaw.y * ab.x};
            const Point3d nXac{nRaw.y * ac.z - nRaw.z * ac.y, nRaw.z * ac.x - nRaw.x * ac.z, nRaw.x * ac.y - nRaw.y * ac.x};
            const double inv2n2 = 1.0 / (2.0 * nLen * nLen);
            const Point3d center{
                a.x + (nXab.x * ac2 - nXac.x * ab2) * inv2n2,
                a.y + (nXab.y * ac2 - nXac.y * ab2) * inv2n2,
                a.z + (nXab.z * ac2 - nXac.z * ab2) * inv2n2};
            const double r = std::sqrt((a.x - center.x) * (a.x - center.x) +
                                       (a.y - center.y) * (a.y - center.y) +
                                       (a.z - center.z) * (a.z - center.z));
            current.output = assets_.addCircle3(Circle3d{center, n, r}, current.id);
        }
        break;
    }
    case GeometryNodeKind::Arc3: {
        const auto a = assets_.point3(outputOf(current.inputs[0]));
        const auto b = assets_.point3(outputOf(current.inputs[1]));
        const auto c = assets_.point3(outputOf(current.inputs[2]));
        const Point3d ab{b.x - a.x, b.y - a.y, b.z - a.z};
        const Point3d ac{c.x - a.x, c.y - a.y, c.z - a.z};
        const Point3d nRaw{ab.y * ac.z - ab.z * ac.y, ab.z * ac.x - ab.x * ac.z, ab.x * ac.y - ab.y * ac.x};
        const double nLen = std::sqrt(nRaw.x * nRaw.x + nRaw.y * nRaw.y + nRaw.z * nRaw.z);
        if (nLen <= 1e-12) throw std::invalid_argument("3D points collinear; cannot form Arc3");
        Point3d n{nRaw.x / nLen, nRaw.y / nLen, nRaw.z / nLen};
        const double ab2 = ab.x * ab.x + ab.y * ab.y + ab.z * ab.z;
        const double ac2 = ac.x * ac.x + ac.y * ac.y + ac.z * ac.z;
        const Point3d nXab{nRaw.y * ab.z - nRaw.z * ab.y, nRaw.z * ab.x - nRaw.x * ab.z, nRaw.x * ab.y - nRaw.y * ab.x};
        const Point3d nXac{nRaw.y * ac.z - nRaw.z * ac.y, nRaw.z * ac.x - nRaw.x * ac.z, nRaw.x * ac.y - nRaw.y * ac.x};
        const double inv2n2 = 1.0 / (2.0 * nLen * nLen);
        const Point3d center{
            a.x + (nXab.x * ac2 - nXac.x * ab2) * inv2n2,
            a.y + (nXab.y * ac2 - nXac.y * ab2) * inv2n2,
            a.z + (nXab.z * ac2 - nXac.z * ab2) * inv2n2};
        const double r = std::sqrt((a.x - center.x) * (a.x - center.x) +
                                   (a.y - center.y) * (a.y - center.y) +
                                   (a.z - center.z) * (a.z - center.z));
        const Point3d u{(a.x - center.x) / r, (a.y - center.y) / r, (a.z - center.z) / r};
        auto angleInPlane = [&](Point3d p, Point3d nVec) {
            const Point3d v{nVec.y * u.z - nVec.z * u.y, nVec.z * u.x - nVec.x * u.z, nVec.x * u.y - nVec.y * u.x};
            const Point3d d{p.x - center.x, p.y - center.y, p.z - center.z};
            double ang = std::atan2(d.x * v.x + d.y * v.y + d.z * v.z, d.x * u.x + d.y * u.y + d.z * u.z);
            if (ang < 0.0) ang += 6.28318530717958647692;
            return ang;
        };
        double angB = angleInPlane(b, n);
        double angC = angleInPlane(c, n);
        if (angB > angC) {
            n = {-n.x, -n.y, -n.z};
            angC = angleInPlane(c, n);
        }
        current.output = assets_.addArc3(Arc3d{center, n, u, r, 0.0, angC}, current.id);
        break;
    }
    case GeometryNodeKind::Plane3: {
        if (current.integerParameter == 1U) {
            const auto p = assets_.point3(outputOf(current.inputs[0]));
            current.output = assets_.addPlane3(Plane3d{p, current.point3}, current.id);
        } else {
            const auto a = assets_.point3(outputOf(current.inputs[0]));
            const auto b = assets_.point3(outputOf(current.inputs[1]));
            const auto c = assets_.point3(outputOf(current.inputs[2]));
            const Point3d ab{b.x - a.x, b.y - a.y, b.z - a.z};
            const Point3d ac{c.x - a.x, c.y - a.y, c.z - a.z};
            const Point3d nRaw{ab.y * ac.z - ab.z * ac.y, ab.z * ac.x - ab.x * ac.z, ab.x * ac.y - ab.y * ac.x};
            const double l = std::sqrt(nRaw.x * nRaw.x + nRaw.y * nRaw.y + nRaw.z * nRaw.z);
            if (l <= 1e-12) throw std::invalid_argument("3D points collinear; cannot form Plane3");
            current.output = assets_.addPlane3(Plane3d{a, {nRaw.x / l, nRaw.y / l, nRaw.z / l}}, current.id);
        }
        break;
    }
    case GeometryNodeKind::Patch3: {
        const auto p0 = assets_.point3(outputOf(current.inputs[0]));
        const auto p1 = assets_.point3(outputOf(current.inputs[1]));
        const auto p2 = assets_.point3(outputOf(current.inputs[2]));
        const auto p3 = assets_.point3(outputOf(current.inputs[3]));
        current.output = assets_.addPatch3(Patch3d{p0, p1, p2, p3}, current.id);
        break;
    }
    case GeometryNodeKind::TangentPlane3: {
        const auto q = assets_.point3(outputOf(current.inputs[0]));
        const AssetId surfAid = outputOf(current.inputs[1]);
        const auto sk = assets_.record(surfAid).kind;
        Plane3d pl{};
        if (sk == AssetKind::Brep3d) {
            const auto& brep = assets_.brep3(surfAid);
            double px = 0, py = 0, pz = 0, nx = 0, ny = 0, nz = 1;
            if (sc_occt_tangent_plane_at_point(brep.backendShape, q.x, q.y, q.z,
                                               &px, &py, &pz, &nx, &ny, &nz) != 0) {
                throw std::runtime_error("OCCT TangentPlane3 failed");
            }
            pl = {{px, py, pz}, {nx, ny, nz}};
        } else if (sk == AssetKind::Mesh3d) {
            const auto& mesh = assets_.mesh3(surfAid);
            double px = 0, py = 0, pz = 0, nx = 0, ny = 0, nz = 1;
            if (sc_cgal_closest_point_normal_mesh3(
                    assets_.mesh3Positions(mesh), mesh.positionCount,
                    assets_.mesh3Indices(mesh), mesh.triangleCount,
                    q.x, q.y, q.z, &px, &py, &pz, &nx, &ny, &nz) != 0) {
                throw std::runtime_error("CGAL TangentPlane3 failed");
            }
            pl = {{px, py, pz}, {nx, ny, nz}};
        } else if (sk == AssetKind::Plane3d) {
            const auto ref = assets_.plane3(surfAid);
            const double dist = (q.x - ref.origin.x) * ref.normal.x +
                                (q.y - ref.origin.y) * ref.normal.y +
                                (q.z - ref.origin.z) * ref.normal.z;
            pl = {{q.x - dist * ref.normal.x, q.y - dist * ref.normal.y, q.z - dist * ref.normal.z}, ref.normal};
        } else {
            const auto patch = assets_.patch3(surfAid);
            const Point3d e1{patch.p1.x - patch.p0.x, patch.p1.y - patch.p0.y, patch.p1.z - patch.p0.z};
            const Point3d e2{patch.p3.x - patch.p0.x, patch.p3.y - patch.p0.y, patch.p3.z - patch.p0.z};
            const Point3d nRaw{e1.y * e2.z - e1.z * e2.y, e1.z * e2.x - e1.x * e2.z, e1.x * e2.y - e1.y * e2.x};
            const double l = std::sqrt(nRaw.x * nRaw.x + nRaw.y * nRaw.y + nRaw.z * nRaw.z);
            const Point3d n = l > 1e-12 ? Point3d{nRaw.x / l, nRaw.y / l, nRaw.z / l} : Point3d{0.0, 0.0, 1.0};
            const double dist = (q.x - patch.p0.x) * n.x + (q.y - patch.p0.y) * n.y + (q.z - patch.p0.z) * n.z;
            pl = {{q.x - dist * n.x, q.y - dist * n.y, q.z - dist * n.z}, n};
        }
        current.output = assets_.addPlane3(pl, current.id);
        break;
    }
    case GeometryNodeKind::PointOnObject3: {
        const AssetId aid = outputOf(current.inputs[0]);
        const auto k = assets_.record(aid).kind;
        const double u = current.scalar, v = current.scalar2;
        Point3d p{};
        if (k == AssetKind::PointCloud3d) {
            const auto& cloud = assets_.pointCloud3(aid);
            if (cloud.count == 0) {
                throwGeometryUnsupportedError("PointOnObject3", "PointCloud3d is empty", "三维散点云为空");
            }
            const double t = std::clamp(u, 0.0, 1.0);
            const std::size_t idx = static_cast<std::size_t>(
                std::llround(t * static_cast<double>(cloud.count - 1U)));
            p = assets_.pointCloud3Points(cloud)[std::min<std::size_t>(idx, cloud.count - 1U)];
        } else if (k == AssetKind::Line3d) {
            const auto l = assets_.line3(aid);
            p = {l.origin.x + l.direction.x * u, l.origin.y + l.direction.y * u, l.origin.z + l.direction.z * u};
        } else if (k == AssetKind::Ray3d) {
            const auto r = assets_.ray3(aid);
            const double t = std::max(0.0, u);
            p = {r.origin.x + r.direction.x * t, r.origin.y + r.direction.y * t, r.origin.z + r.direction.z * t};
        } else if (k == AssetKind::Segment3d) {
            const auto s = assets_.segment3(aid);
            const double t = std::clamp(u, 0.0, 1.0);
            p = {s.a.x + (s.b.x - s.a.x) * t, s.a.y + (s.b.y - s.a.y) * t, s.a.z + (s.b.z - s.a.z) * t};
        } else if (k == AssetKind::Circle3d) {
            const auto c = assets_.circle3(aid);
            const Point3d ref = std::abs(c.normal.z) < 0.9 ? Point3d{0.0, 0.0, 1.0} : Point3d{1.0, 0.0, 0.0};
            const Point3d uRaw{ref.y * c.normal.z - ref.z * c.normal.y,
                               ref.z * c.normal.x - ref.x * c.normal.z,
                               ref.x * c.normal.y - ref.y * c.normal.x};
            const double ul = std::sqrt(uRaw.x * uRaw.x + uRaw.y * uRaw.y + uRaw.z * uRaw.z);
            const Point3d uu{uRaw.x / ul, uRaw.y / ul, uRaw.z / ul};
            const Point3d vv{c.normal.y * uu.z - c.normal.z * uu.y,
                             c.normal.z * uu.x - c.normal.x * uu.z,
                             c.normal.x * uu.y - c.normal.y * uu.x};
            const double ang = u * 6.28318530717958647692;
            const double cs = std::cos(ang), sn = std::sin(ang);
            p = {c.center.x + c.radius * (cs * uu.x + sn * vv.x),
                 c.center.y + c.radius * (cs * uu.y + sn * vv.y),
                 c.center.z + c.radius * (cs * uu.z + sn * vv.z)};
        } else if (k == AssetKind::Arc3d) {
            const auto a = assets_.arc3(aid);
            const Point3d vv{a.normal.y * a.uAxis.z - a.normal.z * a.uAxis.y,
                             a.normal.z * a.uAxis.x - a.normal.x * a.uAxis.z,
                             a.normal.x * a.uAxis.y - a.normal.y * a.uAxis.x};
            const double t = std::clamp(u, 0.0, 1.0);
            const double ang = a.startAngleRad + t * (a.endAngleRad - a.startAngleRad);
            const double cs = std::cos(ang), sn = std::sin(ang);
            p = {a.center.x + a.radius * (cs * a.uAxis.x + sn * vv.x),
                 a.center.y + a.radius * (cs * a.uAxis.y + sn * vv.y),
                 a.center.z + a.radius * (cs * a.uAxis.z + sn * vv.z)};
        } else if (k == AssetKind::Plane3d) {
            const auto pl = assets_.plane3(aid);
            const Point3d ref = std::abs(pl.normal.z) < 0.9 ? Point3d{0.0, 0.0, 1.0} : Point3d{1.0, 0.0, 0.0};
            const Point3d uRaw{ref.y * pl.normal.z - ref.z * pl.normal.y,
                               ref.z * pl.normal.x - ref.x * pl.normal.z,
                               ref.x * pl.normal.y - ref.y * pl.normal.x};
            const double ul = std::sqrt(uRaw.x * uRaw.x + uRaw.y * uRaw.y + uRaw.z * uRaw.z);
            const Point3d uu{uRaw.x / ul, uRaw.y / ul, uRaw.z / ul};
            const Point3d vv{pl.normal.y * uu.z - pl.normal.z * uu.y,
                             pl.normal.z * uu.x - pl.normal.x * uu.z,
                             pl.normal.x * uu.y - pl.normal.y * uu.x};
            p = {pl.origin.x + u * uu.x + v * vv.x,
                 pl.origin.y + u * uu.y + v * vv.y,
                 pl.origin.z + u * uu.z + v * vv.z};
        } else {
            const auto pat = assets_.patch3(aid);
            const double su = std::clamp(u, 0.0, 1.0), sv = std::clamp(v, 0.0, 1.0);
            auto lerp3 = [](Point3d a, Point3d b, double t) -> Point3d {
                return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t};
            };
            p = lerp3(lerp3(pat.p0, pat.p1, su), lerp3(pat.p3, pat.p2, su), sv);
        }
        current.output = assets_.addPoint3(p, current.id);
        break;
    }
    case GeometryNodeKind::ProjectPointOnObject3: {
        const auto q = assets_.point3(outputOf(current.inputs[0]));
        const AssetId aid = outputOf(current.inputs[1]);
        const auto k = assets_.record(aid).kind;
        auto project3D = [&](AssetId targetId, AssetKind targetKind, Point3d pt) -> Point3d {
            if (targetKind == AssetKind::PointCloud3d) {
                const auto& cloud = assets_.pointCloud3(targetId);
                if (cloud.count == 0) {
                    throwGeometryUnsupportedError("ProjectPointOnObject3", "PointCloud3d is empty", "三维散点云为空");
                }
                const auto* pts = assets_.pointCloud3Points(cloud);
                Point3d best = pts[0];
                double bestD2 = std::numeric_limits<double>::infinity();
                for (std::size_t i = 0; i < cloud.count; ++i) {
                    const double dx = pts[i].x - pt.x;
                    const double dy = pts[i].y - pt.y;
                    const double dz = pts[i].z - pt.z;
                    const double d2 = dx * dx + dy * dy + dz * dz;
                    if (d2 < bestD2) {
                        bestD2 = d2;
                        best = pts[i];
                    }
                }
                return best;
            }
            if (targetKind == AssetKind::Brep3d) {
                double px = 0, py = 0, pz = 0, nx = 0, ny = 0, nz = 1;
                if (sc_occt_tangent_plane_at_point(assets_.brep3(targetId).backendShape, pt.x, pt.y, pt.z,
                                                   &px, &py, &pz, &nx, &ny, &nz) != 0) {
                    throwGeometryUnsupportedError("ProjectPointOnObject3", "OCCT projection failed", "OCCT 三维投影失败");
                }
                return {px, py, pz};
            }
            if (targetKind == AssetKind::Mesh3d) {
                const auto& mesh = assets_.mesh3(targetId);
                double px = 0, py = 0, pz = 0, nx = 0, ny = 0, nz = 1;
                if (sc_cgal_closest_point_normal_mesh3(
                        assets_.mesh3Positions(mesh), mesh.positionCount,
                        assets_.mesh3Indices(mesh), mesh.triangleCount,
                        pt.x, pt.y, pt.z, &px, &py, &pz, &nx, &ny, &nz) != 0) {
                    throwGeometryUnsupportedError("ProjectPointOnObject3", "CGAL mesh projection failed", "CGAL 网格投影失败");
                }
                return {px, py, pz};
            }
            if (targetKind == AssetKind::Plane3d) {
                const auto pl = assets_.plane3(targetId);
                const double d = (pt.x - pl.origin.x) * pl.normal.x +
                                 (pt.y - pl.origin.y) * pl.normal.y +
                                 (pt.z - pl.origin.z) * pl.normal.z;
                return {pt.x - d * pl.normal.x, pt.y - d * pl.normal.y, pt.z - d * pl.normal.z};
            }
            if (targetKind == AssetKind::Line3d) {
                const auto l = assets_.line3(targetId);
                const double t = (pt.x - l.origin.x) * l.direction.x +
                                 (pt.y - l.origin.y) * l.direction.y +
                                 (pt.z - l.origin.z) * l.direction.z;
                return {l.origin.x + l.direction.x * t, l.origin.y + l.direction.y * t, l.origin.z + l.direction.z * t};
            }
            if (targetKind == AssetKind::Ray3d) {
                const auto r = assets_.ray3(targetId);
                const double t = std::max(0.0, (pt.x - r.origin.x) * r.direction.x +
                                               (pt.y - r.origin.y) * r.direction.y +
                                               (pt.z - r.origin.z) * r.direction.z);
                return {r.origin.x + r.direction.x * t, r.origin.y + r.direction.y * t, r.origin.z + r.direction.z * t};
            }
            if (targetKind == AssetKind::Segment3d) {
                const auto s = assets_.segment3(targetId);
                const Point3d d{s.b.x - s.a.x, s.b.y - s.a.y, s.b.z - s.a.z};
                const double dd = d.x * d.x + d.y * d.y + d.z * d.z;
                const double t = dd > 1e-24 ? std::clamp(((pt.x - s.a.x) * d.x + (pt.y - s.a.y) * d.y + (pt.z - s.a.z) * d.z) / dd, 0.0, 1.0) : 0.0;
                return {s.a.x + d.x * t, s.a.y + d.y * t, s.a.z + d.z * t};
            }
            if (targetKind == AssetKind::Patch3d) {
                const auto pat = assets_.patch3(targetId);
                auto evalP = [&](double u, double v) -> Point3d {
                    auto lerp3 = [](Point3d a, Point3d b, double t) -> Point3d {
                        return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t};
                    };
                    return lerp3(lerp3(pat.p0, pat.p1, u), lerp3(pat.p3, pat.p2, u), v);
                };
                Point3d best{};
                double bestD2 = std::numeric_limits<double>::infinity();
                for (int i = 0; i <= 32; ++i) {
                    for (int j = 0; j <= 32; ++j) {
                        const Point3d cand = evalP(i / 32.0, j / 32.0);
                        const double d2 = (cand.x - pt.x) * (cand.x - pt.x) + (cand.y - pt.y) * (cand.y - pt.y) + (cand.z - pt.z) * (cand.z - pt.z);
                        if (d2 < bestD2) { bestD2 = d2; best = cand; }
                    }
                }
                return best;
            }
            throwGeometryUnsupportedError("ProjectPointOnObject3",
                                          std::string("Unsupported 3D target type: ") + std::string(assetKindName(targetKind)),
                                          std::string("不支持的三维投影目标类型: ") + std::string(assetKindName(targetKind)));
        };
        if (k == AssetKind::PointCloud3d && current.solveMode == SolveMode::Analytic) {
            throwGeometryUnsupportedError("ProjectPointOnObject3",
                                          "Analytic projection is not supported for PointCloud3d; use Auto or Discrete",
                                          "三维散点云投影不支持解析模式，请使用 Auto 或 Discrete");
        }
        const Point3d res = project3D(aid, k, q);
        current.output = assets_.addPoint3(res, current.id);
        break;
    }
    case GeometryNodeKind::IntersectPoint3: {
        const AssetId aidA = outputOf(current.inputs[0]);
        const AssetId aidB = outputOf(current.inputs[1]);
        const auto kA = assets_.record(aidA).kind;
        const auto kB = assets_.record(aidB).kind;
        auto project3D = [&](AssetId targetId, AssetKind targetKind, Point3d pt) -> Point3d {
            if (targetKind == AssetKind::PointCloud3d) {
                const auto& cloud = assets_.pointCloud3(targetId);
                if (cloud.count == 0) {
                    throwGeometryUnsupportedError("IntersectPoint3", "PointCloud3d is empty", "三维散点云为空");
                }
                const auto* pts = assets_.pointCloud3Points(cloud);
                Point3d best = pts[0];
                double bestD2 = std::numeric_limits<double>::infinity();
                for (std::size_t i = 0; i < cloud.count; ++i) {
                    const double dx = pts[i].x - pt.x;
                    const double dy = pts[i].y - pt.y;
                    const double dz = pts[i].z - pt.z;
                    const double d2 = dx * dx + dy * dy + dz * dz;
                    if (d2 < bestD2) { bestD2 = d2; best = pts[i]; }
                }
                return best;
            }
            if (targetKind == AssetKind::Brep3d) {
                double px = 0, py = 0, pz = 0, nx = 0, ny = 0, nz = 1;
                if (sc_occt_tangent_plane_at_point(assets_.brep3(targetId).backendShape, pt.x, pt.y, pt.z,
                                                   &px, &py, &pz, &nx, &ny, &nz) != 0) {
                    throwGeometryUnsupportedError("IntersectPoint3", "OCCT projection failed", "OCCT 三维求交投影失败");
                }
                return {px, py, pz};
            }
            if (targetKind == AssetKind::Mesh3d) {
                const auto& mesh = assets_.mesh3(targetId);
                double px = 0, py = 0, pz = 0, nx = 0, ny = 0, nz = 1;
                if (sc_cgal_closest_point_normal_mesh3(
                        assets_.mesh3Positions(mesh), mesh.positionCount,
                        assets_.mesh3Indices(mesh), mesh.triangleCount,
                        pt.x, pt.y, pt.z, &px, &py, &pz, &nx, &ny, &nz) != 0) {
                    throwGeometryUnsupportedError("IntersectPoint3", "CGAL mesh projection failed", "CGAL 网格求交投影失败");
                }
                return {px, py, pz};
            }
            if (targetKind == AssetKind::Plane3d) {
                const auto pl = assets_.plane3(targetId);
                const double d = (pt.x - pl.origin.x) * pl.normal.x +
                                 (pt.y - pl.origin.y) * pl.normal.y +
                                 (pt.z - pl.origin.z) * pl.normal.z;
                return {pt.x - d * pl.normal.x, pt.y - d * pl.normal.y, pt.z - d * pl.normal.z};
            }
            if (targetKind == AssetKind::Line3d) {
                const auto l = assets_.line3(targetId);
                const double t = (pt.x - l.origin.x) * l.direction.x +
                                 (pt.y - l.origin.y) * l.direction.y +
                                 (pt.z - l.origin.z) * l.direction.z;
                return {l.origin.x + l.direction.x * t, l.origin.y + l.direction.y * t, l.origin.z + l.direction.z * t};
            }
            if (targetKind == AssetKind::Ray3d) {
                const auto r = assets_.ray3(targetId);
                const double t = std::max(0.0, (pt.x - r.origin.x) * r.direction.x +
                                               (pt.y - r.origin.y) * r.direction.y +
                                               (pt.z - r.origin.z) * r.direction.z);
                return {r.origin.x + r.direction.x * t, r.origin.y + r.direction.y * t, r.origin.z + r.direction.z * t};
            }
            if (targetKind == AssetKind::Segment3d) {
                const auto s = assets_.segment3(targetId);
                const Point3d d{s.b.x - s.a.x, s.b.y - s.a.y, s.b.z - s.a.z};
                const double dd = d.x * d.x + d.y * d.y + d.z * d.z;
                const double t = dd > 1e-24 ? std::clamp(((pt.x - s.a.x) * d.x + (pt.y - s.a.y) * d.y + (pt.z - s.a.z) * d.z) / dd, 0.0, 1.0) : 0.0;
                return {s.a.x + d.x * t, s.a.y + d.y * t, s.a.z + d.z * t};
            }
            if (targetKind == AssetKind::Patch3d) {
                const auto pat = assets_.patch3(targetId);
                auto evalP = [&](double u, double v) -> Point3d {
                    auto lerp3 = [](Point3d a, Point3d b, double t) -> Point3d {
                        return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t};
                    };
                    return lerp3(lerp3(pat.p0, pat.p1, u), lerp3(pat.p3, pat.p2, u), v);
                };
                Point3d best{};
                double bestD2 = std::numeric_limits<double>::infinity();
                for (int i = 0; i <= 32; ++i) {
                    for (int j = 0; j <= 32; ++j) {
                        const Point3d cand = evalP(i / 32.0, j / 32.0);
                        const double d2 = (cand.x - pt.x) * (cand.x - pt.x) + (cand.y - pt.y) * (cand.y - pt.y) + (cand.z - pt.z) * (cand.z - pt.z);
                        if (d2 < bestD2) { bestD2 = d2; best = cand; }
                    }
                }
                return best;
            }
            throwGeometryUnsupportedError("IntersectPoint3",
                                          std::string("Unsupported 3D intersection operand: ") + std::string(assetKindName(targetKind)),
                                          std::string("不支持的三维求交操作数类型: ") + std::string(assetKindName(targetKind)));
        };
        auto asLin3 = [&](AssetId aid, AssetKind k, Point3d& o, Point3d& d, double& tmin, double& tmax) {
            if (k == AssetKind::Line3d) { const auto l = assets_.line3(aid); o = l.origin; d = l.direction; tmin = -1e12; tmax = 1e12; return true; }
            if (k == AssetKind::Ray3d) { const auto r = assets_.ray3(aid); o = r.origin; d = r.direction; tmin = -1e-9; tmax = 1e12; return true; }
            if (k == AssetKind::Segment3d) { const auto s = assets_.segment3(aid); o = s.a; d = {s.b.x - s.a.x, s.b.y - s.a.y, s.b.z - s.a.z}; tmin = -1e-9; tmax = 1.0 + 1e-9; return true; }
            return false;
        };
        Point3d hit{};
        if (kA == AssetKind::PointCloud3d || kB == AssetKind::PointCloud3d) {
            if (current.solveMode == SolveMode::Analytic) {
                throwGeometryUnsupportedError("IntersectPoint3",
                                              "Analytic mode is not supported for PointCloud3d intersections; use Auto or Discrete",
                                              "三维散点云求交不支持解析模式，请使用 Auto 或 Discrete");
            }
            const AssetId cloudId = (kA == AssetKind::PointCloud3d) ? aidA : aidB;
            const AssetId otherId = (kA == AssetKind::PointCloud3d) ? aidB : aidA;
            const AssetKind otherKind = (kA == AssetKind::PointCloud3d) ? kB : kA;
            const auto& cloud = assets_.pointCloud3(cloudId);
            if (cloud.count == 0) {
                throwGeometryUnsupportedError("IntersectPoint3", "PointCloud3d is empty", "三维散点云为空");
            }
            const auto* pts = assets_.pointCloud3Points(cloud);
            double bestD2 = std::numeric_limits<double>::infinity();
            for (std::size_t i = 0; i < cloud.count; ++i) {
                const Point3d p = pts[i];
                const Point3d q = project3D(otherId, otherKind, p);
                const double dx = p.x - q.x;
                const double dy = p.y - q.y;
                const double dz = p.z - q.z;
                const double d2 = dx * dx + dy * dy + dz * dz;
                if (d2 < bestD2) {
                    bestD2 = d2;
                    hit = {0.5 * (p.x + q.x), 0.5 * (p.y + q.y), 0.5 * (p.z + q.z)};
                }
            }
        } else {
            Point3d o1{}, d1{}, o2{}, d2{};
            double min1 = 0, max1 = 0, min2 = 0, max2 = 0;
            const bool l1 = asLin3(aidA, kA, o1, d1, min1, max1);
            const bool l2 = asLin3(aidB, kB, o2, d2, min2, max2);
            if ((l1 && kB == AssetKind::Plane3d) || (l2 && kA == AssetKind::Plane3d)) {
                const Point3d o = l1 ? o1 : o2, d = l1 ? d1 : d2;
                const double tMin = l1 ? min1 : min2, tMax = l1 ? max1 : max2;
                const auto pl = assets_.plane3(l1 ? aidB : aidA);
                const double denom = d.x * pl.normal.x + d.y * pl.normal.y + d.z * pl.normal.z;
                if (std::abs(denom) <= 1e-12) {
                    throwGeometryUnsupportedError("IntersectPoint3", "Line is parallel to plane", "直线与平面平行，无交点");
                }
                const double t = ((pl.origin.x - o.x) * pl.normal.x +
                                  (pl.origin.y - o.y) * pl.normal.y +
                                  (pl.origin.z - o.z) * pl.normal.z) / denom;
                if (t < tMin || t > tMax) {
                    throwGeometryUnsupportedError("IntersectPoint3", "Intersection outside ray/segment bounds", "交点超出射线或线段范围");
                }
                hit = {o.x + d.x * t, o.y + d.y * t, o.z + d.z * t};
            } else if (l1 && l2) {
                const Point3d w0{o1.x - o2.x, o1.y - o2.y, o1.z - o2.z};
                const double a = d1.x * d1.x + d1.y * d1.y + d1.z * d1.z;
                const double b = d1.x * d2.x + d1.y * d2.y + d1.z * d2.z;
                const double c = d2.x * d2.x + d2.y * d2.y + d2.z * d2.z;
                const double d = d1.x * w0.x + d1.y * w0.y + d1.z * w0.z;
                const double e = d2.x * w0.x + d2.y * w0.y + d2.z * w0.z;
                const double denom = a * c - b * b;
                if (std::abs(denom) <= 1e-12) {
                    throwGeometryUnsupportedError("IntersectPoint3", "Parallel 3D lines do not intersect", "三维直线平行，无交点");
                }
                const double s = (b * e - c * d) / denom;
                const double t = (a * e - b * d) / denom;
                const Point3d p1{o1.x + d1.x * s, o1.y + d1.y * s, o1.z + d1.z * s};
                const Point3d p2{o2.x + d2.x * t, o2.y + d2.y * t, o2.z + d2.z * t};
                if (std::sqrt((p1.x - p2.x) * (p1.x - p2.x) + (p1.y - p2.y) * (p1.y - p2.y) + (p1.z - p2.z) * (p1.z - p2.z)) > 1e-5) {
                    throwGeometryUnsupportedError("IntersectPoint3", "Skew 3D lines do not intersect", "异面直线不相交");
                }
                hit = {0.5 * (p1.x + p2.x), 0.5 * (p1.y + p2.y), 0.5 * (p1.z + p2.z)};
            } else {
                throwGeometryUnsupportedError("IntersectPoint3",
                                              std::string("Unsupported 3D operand pair: ") + std::string(assetKindName(kA)) + " vs " + std::string(assetKindName(kB)),
                                              std::string("不支持的三维求交组合: ") + std::string(assetKindName(kA)) + " 与 " + std::string(assetKindName(kB)));
            }
        }
        current.output = assets_.addPoint3(hit, current.id);
        break;
    }
    case GeometryNodeKind::PlatonicMesh3: {
        const Point3d center = assets_.point3(outputOf(current.inputs[0]));
        const double radius = assets_.scalar(outputOf(current.inputs[1]));
        requirePositive(radius, "PlatonicMesh3 radius must be positive");
        const PlatonicKind kind = (current.inputCount >= 3U)
            ? platonicKindFromFaceCount(assets_.scalar(outputOf(current.inputs[2])))
            : current.platonicKind;
        ScMeshBuffer buffer{};
        const auto status = sc_cgal_platonic_mesh3(
            static_cast<std::uint8_t>(kind),
            radius, center.x, center.y, center.z, &buffer);
        if (status != 0) throw std::runtime_error("CGAL PlatonicMesh3 failed");
        publishCgalMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::PlatonicBrep3: {
        const Point3d center = assets_.point3(outputOf(current.inputs[0]));
        const double radius = assets_.scalar(outputOf(current.inputs[1]));
        requirePositive(radius, "PlatonicBrep3 radius must be positive");
        const PlatonicKind kind = (current.inputCount >= 3U)
            ? platonicKindFromFaceCount(assets_.scalar(outputOf(current.inputs[2])))
            : current.platonicKind;
        ScMeshBuffer buffer{};
        if (sc_cgal_platonic_mesh3(
                static_cast<std::uint8_t>(kind),
                radius, center.x, center.y, center.z, &buffer) != 0) {
            throw std::runtime_error("CGAL PlatonicBrep3 mesh failed");
        }
        std::uint32_t shape{};
        const auto status = sc_occt_from_mesh(
            buffer.positions_xyz, buffer.vertex_count,
            buffer.triangle_indices, buffer.triangle_count, 1e-5, &shape);
        sc_cgal_epeck_release_mesh(&buffer);
        if (status != 0) throw std::runtime_error("OCCT PlatonicBrep3 sewing failed");
        publishBrep(current, shape, 1e-5);
        break;
    }
    case GeometryNodeKind::PatchMesh3: {
        const auto pat = assets_.patch3(outputOf(current.inputs[0]));
        const std::array<double, 12> pos{
            pat.p0.x, pat.p0.y, pat.p0.z,
            pat.p1.x, pat.p1.y, pat.p1.z,
            pat.p2.x, pat.p2.y, pat.p2.z,
            pat.p3.x, pat.p3.y, pat.p3.z};
        const std::array<std::uint32_t, 6> idx{0, 1, 2, 0, 2, 3};
        current.output = assets_.addMesh3(pos.data(), 4, idx.data(), 2, current.id);
        break;
    }
    case GeometryNodeKind::PatchBrep3: {
        const auto pat = assets_.patch3(outputOf(current.inputs[0]));
        const std::array<double, 12> pos{
            pat.p0.x, pat.p0.y, pat.p0.z,
            pat.p1.x, pat.p1.y, pat.p1.z,
            pat.p2.x, pat.p2.y, pat.p2.z,
            pat.p3.x, pat.p3.y, pat.p3.z};
        const std::array<std::uint32_t, 6> idx{0, 1, 2, 0, 2, 3};
        std::uint32_t shape{};
        if (sc_occt_from_mesh(pos.data(), 4, idx.data(), 2, 1e-4, &shape) != 0) {
            throw std::runtime_error("OCCT PatchBrep3 failed");
        }
        publishBrep(current, shape, 1e-4);
        break;
    }
    case GeometryNodeKind::ImplicitPlot2: {
        std::vector<StuPlot::Point2D<double>> rawPts;
        StuPlot::IntervalPlot2DDescriptor desc{};
        desc.function = current.implicit2Func;
        desc.result = &rawPts;
        desc.x_min = current.plotDomain.xMin;
        desc.x_max = current.plotDomain.xMax;
        desc.y_min = current.plotDomain.yMin;
        desc.y_max = current.plotDomain.yMax;
        desc.sampling_threshold = current.scalar;
        desc.max_recursion_depth = current.integerParameter;
        StuPlot::plot_interval_2D(desc);

        std::vector<Point2d> pts;
        pts.reserve(rawPts.size());
        for (const auto& p : rawPts) pts.push_back(Point2d{p.x, p.y});
        current.output = assets_.addPointCloud2(pts.data(), pts.size(), current.id);
        break;
    }
    case GeometryNodeKind::ImplicitPlot3: {
        std::vector<StuPlot::Point3D<double>> rawPts;
        StuPlot::IntervalPlot3DDescriptor desc{};
        desc.function = current.implicit3Func;
        desc.result = &rawPts;
        desc.x_min = current.plotDomain.xMin;
        desc.x_max = current.plotDomain.xMax;
        desc.y_min = current.plotDomain.yMin;
        desc.y_max = current.plotDomain.yMax;
        desc.z_min = current.plotDomain.zMin;
        desc.z_max = current.plotDomain.zMax;
        desc.sampling_threshold = current.scalar;
        desc.max_recursion_depth = current.integerParameter;
        StuPlot::plot_interval_3D(desc);

        std::vector<Point3d> pts;
        pts.reserve(rawPts.size());
        for (const auto& p : rawPts) pts.push_back(Point3d{p.x, p.y, p.z});
        current.output = assets_.addPointCloud3(pts.data(), pts.size(), current.id);
        break;
    }
    case GeometryNodeKind::ParametricPlot2: {
        std::vector<StuPlot::Point2D<double>> rawPts;
        StuPlot::ParametricPlot2DDescriptor desc{};
        desc.x_func = current.param2XFunc;
        desc.y_func = current.param2YFunc;
        desc.result = &rawPts;
        desc.t_min = current.plotDomain.uMin;
        desc.t_max = current.plotDomain.uMax;
        desc.x_min = current.plotDomain.xMin;
        desc.x_max = current.plotDomain.xMax;
        desc.y_min = current.plotDomain.yMin;
        desc.y_max = current.plotDomain.yMax;
        desc.point_spacing = current.scalar;
        desc.max_recursion_depth = current.integerParameter;
        StuPlot::plot_parametric_2D(desc);

        std::vector<Point2d> pts;
        pts.reserve(rawPts.size());
        for (const auto& p : rawPts) pts.push_back(Point2d{p.x, p.y});
        current.output = assets_.addPointCloud2(pts.data(), pts.size(), current.id);
        break;
    }
    case GeometryNodeKind::ParametricPlot3: {
        std::vector<StuPlot::Point3D<double>> rawPts;
        StuPlot::ParametricPlot3DDescriptor desc{};
        desc.x_func = current.param3XFunc;
        desc.y_func = current.param3YFunc;
        desc.z_func = current.param3ZFunc;
        desc.result = &rawPts;
        desc.u_min = current.plotDomain.uMin;
        desc.u_max = current.plotDomain.uMax;
        desc.v_min = current.plotDomain.vMin;
        desc.v_max = current.plotDomain.vMax;
        desc.x_min = current.plotDomain.xMin;
        desc.x_max = current.plotDomain.xMax;
        desc.y_min = current.plotDomain.yMin;
        desc.y_max = current.plotDomain.yMax;
        desc.z_min = current.plotDomain.zMin;
        desc.z_max = current.plotDomain.zMax;
        desc.point_spacing = current.scalar;
        desc.max_recursion_depth = current.integerParameter;
        StuPlot::plot_parametric_3D(desc);

        std::vector<Point3d> pts;
        pts.reserve(rawPts.size());
        for (const auto& p : rawPts) pts.push_back(Point3d{p.x, p.y, p.z});
        current.output = assets_.addPointCloud3(pts.data(), pts.size(), current.id);
        break;
    }
    case GeometryNodeKind::ImplicitContour2: {
        ScPointListBuffer buf{};
        ManifoldPointsGuard guard{&buf};
        auto evalFn = [](double x, double y, void* user) -> double {
            return (*static_cast<const ScalarImplicit2DFunc*>(user))(x, y);
        };
        const int st = sc_manifold_implicit_contour_2d(
            evalFn, &current.scalarImplicit2Func,
            current.plotDomain.xMin, current.plotDomain.xMax,
            current.plotDomain.yMin, current.plotDomain.yMax,
            current.scalar, current.plotDomain.isoLevel, &buf);
        if (st != 0) {
            throw std::runtime_error("Manifold ImplicitContour2 evaluation failed");
        }
        std::vector<Segment2d> segs;
        segs.reserve(static_cast<std::size_t>(buf.count));
        for (std::uint64_t i = 0; i < buf.count; ++i) {
            segs.push_back(Segment2d{
                Point2d{buf.coords[i * 4 + 0], buf.coords[i * 4 + 1]},
                Point2d{buf.coords[i * 4 + 2], buf.coords[i * 4 + 3]},
            });
        }
        current.output = assets_.addLineSegments2(segs.data(), segs.size(), current.id);
        break;
    }
    case GeometryNodeKind::ImplicitSurfaceMesh3: {
        ScMeshBuffer mb{};
        ManifoldBufferGuard guard{&mb};
        auto evalFn = [](double x, double y, double z, void* user) -> double {
            return (*static_cast<const ScalarImplicit3DFunc*>(user))(x, y, z);
        };
        const int st = sc_manifold_implicit_surface_mesh3(
            evalFn, &current.scalarImplicit3Func,
            current.plotDomain.xMin, current.plotDomain.xMax,
            current.plotDomain.yMin, current.plotDomain.yMax,
            current.plotDomain.zMin, current.plotDomain.zMax,
            current.scalar, current.plotDomain.isoLevel, current.scalar2, &mb);
        if (st != 0) {
            throw std::runtime_error("Manifold ImplicitSurfaceMesh3 evaluation failed");
        }
        current.output = assets_.addMesh3(mb.positions_xyz, mb.vertex_count, mb.triangle_indices, mb.triangle_count, current.id);
        break;
    }
    case GeometryNodeKind::ParametricCurve2: {
        ScPointListBuffer buf{};
        OcctPointsGuard guard{&buf};
        struct PairFn { const ScalarParametric2DFunc* fx; const ScalarParametric2DFunc* fy; };
        PairFn pair{&current.scalarParam2XFunc, &current.scalarParam2YFunc};
        auto evalX = [](double t, void* user) -> double { return (*static_cast<const PairFn*>(user)->fx)(t); };
        auto evalY = [](double t, void* user) -> double { return (*static_cast<const PairFn*>(user)->fy)(t); };
        const int st = sc_occt_parametric_curve_2d(
            evalX, evalY, &pair,
            current.plotDomain.uMin, current.plotDomain.uMax,
            current.plotDomain.uSamples, current.scalar, &buf);
        if (st != 0) {
            throw std::runtime_error("OCCT ParametricCurve2 evaluation failed");
        }
        std::vector<Point3d> pts;
        pts.reserve(static_cast<std::size_t>(buf.count));
        for (std::uint64_t i = 0; i < buf.count; ++i) {
            pts.push_back(Point3d{buf.coords[i * 3 + 0], buf.coords[i * 3 + 1], buf.coords[i * 3 + 2]});
        }
        current.output = assets_.addPolyline3(pts.data(), pts.size(), current.id);
        break;
    }
    case GeometryNodeKind::ParametricSurfaceMesh3: {
        ScOcctMeshBuffer mb{};
        OcctBufferGuard guard{&mb};
        struct TriFn {
            const ScalarParametric3DFunc* fx;
            const ScalarParametric3DFunc* fy;
            const ScalarParametric3DFunc* fz;
        };
        TriFn tri{&current.scalarParam3XFunc, &current.scalarParam3YFunc, &current.scalarParam3ZFunc};
        auto evalX = [](double u, double v, void* user) -> double { return (*static_cast<const TriFn*>(user)->fx)(u, v); };
        auto evalY = [](double u, double v, void* user) -> double { return (*static_cast<const TriFn*>(user)->fy)(u, v); };
        auto evalZ = [](double u, double v, void* user) -> double { return (*static_cast<const TriFn*>(user)->fz)(u, v); };
        const int st = sc_occt_parametric_surface_mesh3(
            evalX, evalY, evalZ, &tri,
            current.plotDomain.uMin, current.plotDomain.uMax,
            current.plotDomain.vMin, current.plotDomain.vMax,
            current.plotDomain.uSamples, current.plotDomain.vSamples,
            current.scalar, &mb);
        if (st != 0) {
            throw std::runtime_error("OCCT ParametricSurfaceMesh3 evaluation failed");
        }
        current.output = assets_.addMesh3(mb.positions_xyz, mb.vertex_count, mb.triangle_indices, mb.triangle_count, current.id);
        break;
    }
    case GeometryNodeKind::SphereBrep3: {
        std::uint32_t shape{};
        if (sc_occt_shape_sphere(current.point3.x, current.point3.y, current.point3.z, current.scalar, &shape) != 0)
            throw std::runtime_error("OCCT sphere construction failed");
        publishBrep(current, shape, 1e-9);
        break;
    }
    case GeometryNodeKind::CylinderBrep3: {
        std::uint32_t shape{};
        if (sc_occt_shape_cylinder(current.point3.x, current.point3.y, current.point3.z,
                                   current.scalar, current.scalar2, &shape) != 0)
            throw std::runtime_error("OCCT cylinder construction failed");
        publishBrep(current, shape, 1e-9);
        break;
    }
    case GeometryNodeKind::ConeBrep3: {
        std::uint32_t shape{};
        if (sc_occt_shape_cone(current.point3.x, current.point3.y, current.point3.z,
                               current.scalar, current.scalar2, current.scalar3, &shape) != 0)
            throw std::runtime_error("OCCT cone construction failed");
        publishBrep(current, shape, 1e-9);
        break;
    }
    case GeometryNodeKind::TorusBrep3: {
        std::uint32_t shape{};
        if (sc_occt_shape_torus(current.point3.x, current.point3.y, current.point3.z,
                                current.scalar, current.scalar2, &shape) != 0)
            throw std::runtime_error("OCCT torus construction failed");
        publishBrep(current, shape, 1e-9);
        break;
    }
    case GeometryNodeKind::WedgeBrep3: {
        std::uint32_t shape{};
        if (sc_occt_shape_wedge(current.point3.x, current.point3.y, current.point3.z,
                                current.scalar, &shape) != 0)
            throw std::runtime_error("OCCT wedge construction failed");
        publishBrep(current, shape, 1e-9);
        break;
    }
    case GeometryNodeKind::LoftBrep3: {
        const auto in0 = outputOf(current.inputs[0]);
        const auto in1 = outputOf(current.inputs[1]);
        std::uint32_t shape{};
        int status = 0;
        if (current.integerParameter == 0) {
            const auto c0 = assets_.circle2(in0);
            const auto c1 = assets_.circle2(in1);
            status = sc_occt_loft_circles(c0.center.x, c0.center.y, current.scalar, c0.radius,
                                          c1.center.x, c1.center.y, current.scalar2, c1.radius, &shape);
        } else {
            const auto r0 = assets_.rectangle2(in0);
            const auto r1 = assets_.rectangle2(in1);
            status = sc_occt_loft_rectangles(r0.minimum.x, r0.minimum.y, r0.maximum.x, r0.maximum.y, current.scalar,
                                             r1.minimum.x, r1.minimum.y, r1.maximum.x, r1.maximum.y, current.scalar2, &shape);
        }
        if (status != 0) throw std::runtime_error("OCCT loft failed");
        publishBrep(current, shape, 1e-9);
        break;
    }
    case GeometryNodeKind::MeasureBrep3: {
        const auto& brep = assets_.brep3(outputOf(current.inputs[0]));
        double vol = 0.0;
        double area = 0.0;
        if (sc_occt_measure_shape(brep.backendShape, &vol, &area) != 0)
            throw std::runtime_error("OCCT shape measurement failed");
        current.output = assets_.addMetrics3(GeometryMetrics3d{vol, area}, Representation::Brep, current.id);
        break;
    }
    case GeometryNodeKind::RevolveBrep3: {
        const auto input = outputOf(current.inputs[0]);
        std::uint32_t shape{};
        int status = 0;
        if (current.integerParameter == 0) {
            const auto profile = assets_.circle2(input);
            if (!(profile.center.x - profile.radius > 0.0))
                throw std::invalid_argument("revolve profile must lie strictly on positive X side of Y axis");
            status = sc_occt_revolve_circle(profile.center.x, profile.center.y,
                                            profile.radius, current.scalar, &shape);
        } else {
            const auto profile = assets_.rectangle2(input);
            status = sc_occt_revolve_rectangle(profile.minimum.x, profile.minimum.y,
                                               profile.maximum.x, profile.maximum.y,
                                               current.scalar, &shape);
        }
        if (status != 0) throw std::runtime_error("OCCT revolution failed");
        publishBrep(current, shape, 1e-9);
        break;
    }
    case GeometryNodeKind::ExtrudeBrep3: {
        const auto input = outputOf(current.inputs[0]);
        std::uint32_t shape{};
        int status = 0;
        if (current.integerParameter == 0) {
            const auto profile = assets_.circle2(input);
            status = sc_occt_extrude_circle(profile.center.x, profile.center.y, profile.radius, current.scalar, &shape);
        } else {
            const auto profile = assets_.rectangle2(input);
            status = sc_occt_extrude_rectangle(profile.minimum.x, profile.minimum.y,
                                               profile.maximum.x, profile.maximum.y, current.scalar, &shape);
        }
        if (status != 0) throw std::runtime_error("OCCT extrusion failed");
        publishBrep(current, shape, 1e-9);
        break;
    }
    case GeometryNodeKind::SweepBrep3: {
        const auto profile = assets_.circle2(outputOf(current.inputs[0]));
        const auto path = assets_.segment3(outputOf(current.inputs[1]));
        std::uint32_t shape{};
        if (sc_occt_sweep_circle(path.a.x, path.a.y, path.a.z,
                                 path.b.x, path.b.y, path.b.z,
                                 profile.radius, &shape) != 0)
            throw std::runtime_error("OCCT sweep failed");
        publishBrep(current, shape, 1e-9);
        break;
    }
    case GeometryNodeKind::DraftBrep3:
    case GeometryNodeKind::ChamferBrep3:
    case GeometryNodeKind::FilletBrep3:
    case GeometryNodeKind::ShellBrep3:
    case GeometryNodeKind::TransformBrep3:
    case GeometryNodeKind::MirrorBrep3: {
        const auto source = assets_.brep3(outputOf(current.inputs[0]));
        std::uint32_t shape{};
        int status = 0;
        if (current.kind == GeometryNodeKind::DraftBrep3)
            status = sc_occt_draft_face(source.backendShape, current.integerParameter,
                                        current.scalar, current.scalar2, &shape);
        else if (current.kind == GeometryNodeKind::ChamferBrep3)
            status = sc_occt_chamfer_all(source.backendShape, current.scalar, &shape);
        else if (current.kind == GeometryNodeKind::FilletBrep3)
            status = sc_occt_fillet_all(source.backendShape, current.scalar, &shape);
        else if (current.kind == GeometryNodeKind::ShellBrep3)
            status = sc_occt_shell_face(source.backendShape, current.integerParameter,
                                        current.scalar, &shape);
        else if (current.kind == GeometryNodeKind::TransformBrep3)
            status = sc_occt_transform(source.backendShape,
                                       current.point3.x, current.point3.y, current.point3.z,
                                       current.boxMaximum.x, current.boxMaximum.y, current.boxMaximum.z,
                                       current.scalar, &shape);
        else
            status = sc_occt_mirror(source.backendShape,
                                    current.point3.x, current.point3.y, current.point3.z,
                                    current.boxMaximum.x, current.boxMaximum.y, current.boxMaximum.z,
                                    &shape);
        if (status != 0) throw std::runtime_error("OCCT dress-up/transform feature failed");
        publishBrep(current, shape, source.tolerance);
        break;
    }
    case GeometryNodeKind::Segment2: {
        const auto a = assets_.point2(outputOf(current.inputs[0]));
        const auto b = assets_.point2(outputOf(current.inputs[1]));
        current.output = assets_.addSegment2(Segment2d{a, b}, current.id);
        break;
    }
    case GeometryNodeKind::Segment3: {
        const auto a = assets_.point3(outputOf(current.inputs[0]));
        const auto b = assets_.point3(outputOf(current.inputs[1]));
        current.output = assets_.addSegment3(Segment3d{a, b}, current.id);
        break;
    }
    case GeometryNodeKind::Triangle2: {
        const auto a = assets_.point2(outputOf(current.inputs[0]));
        const auto b = assets_.point2(outputOf(current.inputs[1]));
        const auto c = assets_.point2(outputOf(current.inputs[2]));
        current.output = assets_.addTriangle2(Triangle2d{a, b, c}, current.id);
        break;
    }
    case GeometryNodeKind::Triangle3: {
        const auto a = assets_.point3(outputOf(current.inputs[0]));
        const auto b = assets_.point3(outputOf(current.inputs[1]));
        const auto c = assets_.point3(outputOf(current.inputs[2]));
        current.output = assets_.addTriangle3(Triangle3d{a, b, c}, current.id);
        break;
    }
    case GeometryNodeKind::Triangulate2: {
        current.output = assets_.addMesh2Triangle(assets_.triangle2(outputOf(current.inputs[0])), current.id);
        break;
    }
    case GeometryNodeKind::Triangulate3: {
        const auto triangle = assets_.triangle3(outputOf(current.inputs[0]));
        const double positions[] = {triangle.a.x, triangle.a.y, triangle.a.z,
                                    triangle.b.x, triangle.b.y, triangle.b.z,
                                    triangle.c.x, triangle.c.y, triangle.c.z};
        const std::uint32_t indices[] = {0, 1, 2};
        current.output = assets_.addMesh3(positions, 3, indices, 1, current.id);
        break;
    }
    case GeometryNodeKind::TessellateBrep3: {
        const auto& brep = assets_.brep3(outputOf(current.inputs[0]));
        ScOcctMeshBuffer buffer{};
        const auto status = sc_occt_tessellate(brep.backendShape, current.scalar, current.point2.x, &buffer);
        if (status != 0) throw std::runtime_error("OCCT tessellation failed");
        OcctBufferGuard guard{&buffer};
        current.output = assets_.addMesh3(buffer.positions_xyz, buffer.vertex_count,
                                           buffer.triangle_indices, buffer.triangle_count, current.id);
        break;
    }
    case GeometryNodeKind::BoxMesh3: {
        ScMeshBuffer buffer{};
        const auto status = sc_manifold_primitive_cube(
            current.point3.x, current.point3.y, current.point3.z,
            static_cast<std::uint8_t>(current.integerParameter != 0), &buffer);
        if (status != 0) throw std::runtime_error("Manifold box primitive failed");
        publishManifoldMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::SphereMesh3: {
        ScMeshBuffer buffer{};
        const auto status = sc_manifold_primitive_sphere(
            current.scalar, static_cast<std::int32_t>(current.integerParameter), &buffer);
        if (status != 0) throw std::runtime_error("Manifold sphere primitive failed");
        publishManifoldMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::CylinderMesh3: {
        ScMeshBuffer buffer{};
        const auto status = sc_manifold_primitive_cylinder(
            current.scalar, current.scalar2, current.scalar3,
            static_cast<std::int32_t>(current.integerParameter),
            static_cast<std::uint8_t>(current.boxMaximum.x != 0.0), &buffer);
        if (status != 0) throw std::runtime_error("Manifold cylinder primitive failed");
        reorientZAxisBuffer(buffer, current.axisParameter);
        publishManifoldMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::StrutMesh3: {
        const double dx = current.boxMaximum.x - current.point3.x;
        const double dy = current.boxMaximum.y - current.point3.y;
        const double dz = current.boxMaximum.z - current.point3.z;
        const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
        ScMeshBuffer buffer{};
        const auto status = sc_manifold_primitive_cylinder(
            len, current.scalar, current.scalar2,
            static_cast<std::int32_t>(current.integerParameter),
            0U, &buffer);
        if (status != 0) throw std::runtime_error("Manifold strut primitive failed");
        orientStrutBuffer(buffer, current.point3, current.boxMaximum);
        publishManifoldMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::TorusMesh3: {
        ScMeshBuffer buffer{};
        const auto status = sc_manifold_primitive_torus(
            current.scalar, current.scalar2,
            static_cast<std::int32_t>(current.integerParameter), &buffer);
        if (status != 0) throw std::runtime_error("Manifold torus primitive failed");
        reorientZAxisBuffer(buffer, current.axisParameter);
        publishManifoldMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::ScrewMesh3: {
        ScMeshBuffer buffer{};
        const auto status = sc_manifold_primitive_screw(
            current.scalar, current.scalar2, current.scalar3,
            current.point3.x, static_cast<std::int32_t>(current.integerParameter),
            static_cast<std::uint8_t>(current.boxMaximum.x != 0.0), &buffer);
        if (status != 0) throw std::runtime_error("Manifold screw primitive failed");
        reorientZAxisBuffer(buffer, current.axisParameter);
        publishManifoldMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::ExtrudeMesh3: {
        const auto input = outputOf(current.inputs[0]);
        ScMeshBuffer buffer{};
        int status = 0;
        double offsetX = 0.0;
        double offsetY = 0.0;
        if (current.integerParameter == 0) {
            const auto profile = assets_.circle2(input);
            offsetX = profile.center.x;
            offsetY = profile.center.y;
            status = sc_manifold_extrude_circle(
                profile.radius, current.scalar, static_cast<std::int32_t>(current.boxMaximum.x), &buffer);
        } else {
            const auto profile = assets_.rectangle2(input);
            offsetX = (profile.minimum.x + profile.maximum.x) * 0.5;
            offsetY = (profile.minimum.y + profile.maximum.y) * 0.5;
            status = sc_manifold_extrude_square(
                profile.maximum.x - profile.minimum.x,
                profile.maximum.y - profile.minimum.y,
                current.scalar, 1, &buffer);
        }
        if (status != 0) throw std::runtime_error("Manifold extrusion failed");
        publishManifoldMesh(assets_, current, buffer, offsetX, offsetY, 0.0);
        break;
    }
    case GeometryNodeKind::RevolveMesh3: {
        const auto& rec = assets_.record(outputOf(current.inputs[0]));
        ScMeshBuffer buffer{};
        int status = 1;
        if (rec.kind == AssetKind::Circle2d) {
            const auto profile = assets_.circle2(outputOf(current.inputs[0]));
            status = sc_manifold_revolve_circle(
                profile.center.x, profile.center.y, profile.radius,
                static_cast<std::int32_t>(current.integerParameter), current.scalar, &buffer);
        } else {
            const auto rect = assets_.rectangle2(outputOf(current.inputs[0]));
            status = sc_manifold_revolve_rectangle(
                rect.minimum.x, rect.minimum.y, rect.maximum.x, rect.maximum.y,
                static_cast<std::int32_t>(current.integerParameter), current.scalar, &buffer);
        }
        if (status != 0) throw std::runtime_error("Manifold revolve failed");
        publishManifoldMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::TransformMesh3: {
        const auto& mesh = assets_.mesh3(outputOf(current.inputs[0]));
        ScMeshBuffer buffer{};
        const auto status = sc_manifold_transform_mesh3(
            assets_.mesh3Positions(mesh), mesh.positionCount,
            assets_.mesh3Indices(mesh), mesh.triangleCount,
            current.point3.x, current.point3.y, current.point3.z,
            current.boxMaximum.x, current.boxMaximum.y, current.boxMaximum.z,
            current.scalar, current.scalar2, current.scalar3, &buffer);
        if (status != 0) throw std::runtime_error("Manifold mesh transform failed");
        publishManifoldMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::MirrorMesh3: {
        const auto& mesh = assets_.mesh3(outputOf(current.inputs[0]));
        ScMeshBuffer buffer{};
        const auto status = sc_manifold_mirror_mesh3(
            assets_.mesh3Positions(mesh), mesh.positionCount,
            assets_.mesh3Indices(mesh), mesh.triangleCount,
            current.point3.x, current.point3.y, current.point3.z, &buffer);
        if (status != 0) throw std::runtime_error("Manifold mesh mirror failed");
        publishManifoldMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::TrimMesh3: {
        const auto& mesh = assets_.mesh3(outputOf(current.inputs[0]));
        ScMeshBuffer buffer{};
        const auto status = sc_manifold_trim_mesh3(
            assets_.mesh3Positions(mesh), mesh.positionCount,
            assets_.mesh3Indices(mesh), mesh.triangleCount,
            current.point3.x, current.point3.y, current.point3.z, current.scalar, &buffer);
        if (status != 0) throw std::runtime_error("Manifold mesh trim failed");
        publishManifoldMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::HullMesh3: {
        const auto& mesh = assets_.mesh3(outputOf(current.inputs[0]));
        ScMeshBuffer buffer{};
        const auto status = sc_manifold_hull_mesh3(
            assets_.mesh3Positions(mesh), mesh.positionCount,
            assets_.mesh3Indices(mesh), mesh.triangleCount, &buffer);
        if (status != 0) throw std::runtime_error("Manifold mesh hull failed");
        publishManifoldMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::RefineMesh3: {
        const auto& mesh = assets_.mesh3(outputOf(current.inputs[0]));
        ScMeshBuffer buffer{};
        const auto status = sc_manifold_refine_mesh3(
            assets_.mesh3Positions(mesh), mesh.positionCount,
            assets_.mesh3Indices(mesh), mesh.triangleCount, current.scalar, &buffer);
        if (status != 0) throw std::runtime_error("Manifold mesh refine failed");
        publishManifoldMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::Remesh3: {
        const auto& mesh = assets_.mesh3(outputOf(current.inputs[0]));
        ScMeshBuffer buffer{};
        const auto status = sc_cgal_remesh_mesh3(
            assets_.mesh3Positions(mesh), mesh.positionCount,
            assets_.mesh3Indices(mesh), mesh.triangleCount,
            current.scalar, current.integerParameter, &buffer);
        if (status != 0) throw std::runtime_error("CGAL remesh failed");
        publishCgalMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::SmoothMesh3: {
        const auto& mesh = assets_.mesh3(outputOf(current.inputs[0]));
        const double* p = assets_.mesh3Positions(mesh);
        const std::uint32_t* idx = assets_.mesh3Indices(mesh);
        ScMeshBuffer buffer{};
        const auto status = sc_cgal_smooth_mesh3(
            p, mesh.positionCount, idx, mesh.triangleCount,
            current.scalar, current.integerParameter, &buffer);
        if (status != 0) throw std::runtime_error("CGAL smooth failed");
        blendMeshBufferByRegion(p, mesh.positionCount, idx, mesh.triangleCount, current.regionSelector, buffer);
        publishCgalMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::RepairMesh3: {
        const auto& mesh = assets_.mesh3(outputOf(current.inputs[0]));
        ScMeshBuffer buffer{};
        const auto status = sc_cgal_repair_mesh3(
            assets_.mesh3Positions(mesh), mesh.positionCount,
            assets_.mesh3Indices(mesh), mesh.triangleCount, &buffer);
        if (status != 0) throw std::runtime_error("CGAL repair failed");
        publishCgalMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::SimplifyMesh3: {
        const auto& mesh = assets_.mesh3(outputOf(current.inputs[0]));
        ScMeshBuffer buffer{};
        const auto status = sc_cgal_simplify_mesh3(
            assets_.mesh3Positions(mesh), mesh.positionCount,
            assets_.mesh3Indices(mesh), mesh.triangleCount, current.scalar, &buffer);
        if (status != 0) throw std::runtime_error("CGAL simplify failed");
        publishCgalMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::SmoothRefineMesh3: {
        const auto& mesh = assets_.mesh3(outputOf(current.inputs[0]));
        ScMeshBuffer buffer{};
        const auto status = sc_manifold_smooth_refine_mesh3(
            assets_.mesh3Positions(mesh), mesh.positionCount,
            assets_.mesh3Indices(mesh), mesh.triangleCount,
            current.scalar, current.scalar2, static_cast<std::int32_t>(current.integerParameter), &buffer);
        if (status != 0) throw std::runtime_error("Manifold smooth-refine failed");
        publishManifoldMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::FillHolesMesh3: {
        const auto& mesh = assets_.mesh3(outputOf(current.inputs[0]));
        ScMeshBuffer buffer{};
        const auto status = sc_cgal_fill_holes_mesh3(
            assets_.mesh3Positions(mesh), mesh.positionCount,
            assets_.mesh3Indices(mesh), mesh.triangleCount, &buffer);
        if (status != 0) throw std::runtime_error("CGAL hole filling failed");
        publishCgalMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::KeepLargestMesh3: {
        const auto& mesh = assets_.mesh3(outputOf(current.inputs[0]));
        ScMeshBuffer buffer{};
        const auto status = sc_cgal_keep_largest_mesh3(
            assets_.mesh3Positions(mesh), mesh.positionCount,
            assets_.mesh3Indices(mesh), mesh.triangleCount, &buffer);
        if (status != 0) throw std::runtime_error("CGAL keep-largest failed");
        publishCgalMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::MeasureMesh3: {
        const auto& mesh = assets_.mesh3(outputOf(current.inputs[0]));
        double vol = 0.0;
        double area = 0.0;
        if (sc_cgal_measure_mesh3(assets_.mesh3Positions(mesh), mesh.positionCount,
                                  assets_.mesh3Indices(mesh), mesh.triangleCount, &vol, &area) != 0) {
            throw std::runtime_error("CGAL mesh measurement failed");
        }
        current.output = assets_.addMetrics3(GeometryMetrics3d{vol, area}, Representation::Discrete3d, current.id);
        break;
    }
    case GeometryNodeKind::BooleanMesh3: {
        const auto& a = assets_.mesh3(outputOf(current.inputs[0]));
        const auto& b = assets_.mesh3(outputOf(current.inputs[1]));
        ScMeshBuffer buffer{};
        if (current.meshBooleanMode == MeshBooleanMode::RobustCGAL) {
            const int status = sc_cgal_epeck_boolean_mesh3(
                assets_.mesh3Positions(a), a.positionCount, assets_.mesh3Indices(a), a.triangleCount,
                assets_.mesh3Positions(b), b.positionCount, assets_.mesh3Indices(b), b.triangleCount,
                static_cast<std::uint8_t>(current.booleanOperation), &buffer);
            if (status != 0) throw std::runtime_error("CGAL mesh Boolean backend failed");
            publishCgalMesh(assets_, current, buffer);
        } else {
            const int status = sc_manifold_fast_boolean_mesh3(
                assets_.mesh3Positions(a), a.positionCount, assets_.mesh3Indices(a), a.triangleCount,
                assets_.mesh3Positions(b), b.positionCount, assets_.mesh3Indices(b), b.triangleCount,
                static_cast<std::uint8_t>(current.booleanOperation), &buffer);
            if (status != 0) throw std::runtime_error("Manifold mesh Boolean backend failed");
            publishManifoldMesh(assets_, current, buffer);
        }
        break;
    }
    case GeometryNodeKind::ValidateMesh3: {
        const auto& mesh = assets_.mesh3(outputOf(current.inputs[0]));
        std::uint8_t closed{}, selfIntersecting{};
        const auto status = sc_cgal_epeck_validate_mesh3(
            assets_.mesh3Positions(mesh), mesh.positionCount,
            assets_.mesh3Indices(mesh), mesh.triangleCount, &closed, &selfIntersecting);
        current.output = assets_.addValidation3(
            MeshValidation3d{status == 0, closed != 0, selfIntersecting != 0}, current.id);
        break;
    }
    case GeometryNodeKind::BooleanBrep3: {
        const auto& a = assets_.brep3(outputOf(current.inputs[0]));
        const auto& b = assets_.brep3(outputOf(current.inputs[1]));
        std::uint32_t shape{};
        const auto status = sc_occt_boolean(a.backendShape, b.backendShape,
                                            static_cast<std::uint8_t>(current.booleanOperation), current.scalar, &shape);
        if (status != 0) throwGeometryError(
            "OCCT B-Rep boolean operation failed",
            "OCCT B-Rep 布尔运算失败",
            status,
            "Ensure both B-Rep solids are valid and non-degenerate, or adjust fuzzyTolerance.",
            "请检查两个 B-Rep 实体是否合法且非退化，或适当增大 fuzzyTolerance 容差。");
        try { current.output = assets_.addBrep3(shape, current.id, std::max(a.tolerance, b.tolerance)); }
        catch (...) { sc_occt_release_shape(shape); throw; }
        break;
    }
    case GeometryNodeKind::PipePathBrep3: {
        std::vector<double> pts;
        pts.reserve(current.spinePoints.size() * 3U);
        for (const auto& p : current.spinePoints) {
            pts.push_back(p.x);
            pts.push_back(p.y);
            pts.push_back(p.z);
        }
        std::uint32_t shape{};
        const auto status = sc_occt_pipe_bspline(pts.data(), current.spinePoints.size(), current.scalar, &shape);
        if (status != 0) throwGeometryError(
            "OCCT B-spline pipe sweep failed",
            "OCCT B 样条管道扫掠失败",
            status,
            "Check that spine points are distinct and radius is smaller than minimum bend curvature.",
            "请确保路径控制点不重合，且管道半径小于最小弯曲曲率半径。");
        try { current.output = assets_.addBrep3(shape, current.id, 1e-6); }
        catch (...) { sc_occt_release_shape(shape); throw; }
        break;
    }
    case GeometryNodeKind::OffsetBrep3: {
        const auto& src = assets_.brep3(outputOf(current.inputs[0]));
        std::uint32_t shape{};
        const auto status = sc_occt_offset_shape(src.backendShape, current.scalar, &shape);
        if (status != 0) throwGeometryError(
            "OCCT B-Rep offset failed",
            "OCCT B-Rep 等距偏置失败",
            status,
            "Negative offset magnitude must not exceed the minimum solid thickness.",
            "负向偏置距离不得超过实体最小壁厚或半径。");
        try { current.output = assets_.addBrep3(shape, current.id, src.tolerance); }
        catch (...) { sc_occt_release_shape(shape); throw; }
        break;
    }
    case GeometryNodeKind::SliceBrepPlane3: {
        const auto& src = assets_.brep3(outputOf(current.inputs[0]));
        std::uint32_t shape{};
        const auto status = sc_occt_slice_plane(
            src.backendShape,
            current.point3.x, current.point3.y, current.point3.z,
            current.boxMaximum.x, current.boxMaximum.y, current.boxMaximum.z, &shape);
        if (status != 0) throwGeometryError(
            "OCCT B-Rep plane slice failed",
            "OCCT B-Rep 平面剖切失败",
            status,
            "Verify the slicing plane intersects the solid and planeNormal is non-zero.",
            "请确认剖切平面法线非零且与实体有效相交。");
        try { current.output = assets_.addBrep3(shape, current.id, src.tolerance); }
        catch (...) { sc_occt_release_shape(shape); throw; }
        break;
    }
    case GeometryNodeKind::ScrewBrep3: {
        std::uint32_t shape{};
        const auto status = sc_occt_shape_screw(
            current.point3.x, current.point3.y, current.point3.z,
            current.scalar, static_cast<std::uint8_t>(current.integerParameter != 0), &shape);
        if (status != 0) throw std::runtime_error("OCCT screw primitive failed");
        try { current.output = assets_.addBrep3(shape, current.id, 1e-6); }
        catch (...) { sc_occt_release_shape(shape); throw; }
        break;
    }
    case GeometryNodeKind::ExtrudePolygon2Brep3: {
        std::vector<double> xy;
        xy.reserve(current.polygonA.size() * 2U);
        for (const auto& p : current.polygonA) { xy.push_back(p.x); xy.push_back(p.y); }
        std::uint32_t shape{};
        const auto status = sc_occt_extrude_polygon2(
            xy.data(), current.polygonA.size(), current.scalar,
            static_cast<std::uint8_t>(current.integerParameter & 1U), &shape);
        if (status != 0) throw std::runtime_error("OCCT 2D polygon extrusion failed");
        try { current.output = assets_.addBrep3(shape, current.id, 1e-6); }
        catch (...) { sc_occt_release_shape(shape); throw; }
        break;
    }
    case GeometryNodeKind::MorphPolygon2Brep3: {
        std::vector<double> xyA;
        xyA.reserve(current.polygonA.size() * 2U);
        for (const auto& p : current.polygonA) { xyA.push_back(p.x); xyA.push_back(p.y); }
        std::vector<double> xyB;
        xyB.reserve(current.polygonB.size() * 2U);
        for (const auto& p : current.polygonB) { xyB.push_back(p.x); xyB.push_back(p.y); }
        ScMeshBuffer buffer{};
        const std::uint32_t resCount = current.integerParameter >> 1U;
        const std::uint8_t centered = static_cast<std::uint8_t>(current.integerParameter & 1U);
        if (sc_manifold_morph_polygon2_extrude(
                xyA.data(), current.polygonA.size(),
                xyB.data(), current.polygonB.size(),
                current.scalar, current.scalar2, resCount, centered, &buffer) != 0) {
            throw std::runtime_error("MorphPolygon2Brep3 2D morph failed");
        }
        std::uint32_t shape{};
        const auto status = sc_occt_from_mesh(
            buffer.positions_xyz, buffer.vertex_count,
            buffer.triangle_indices, buffer.triangle_count, 1e-4, &shape);
        sc_manifold_ops_release_mesh(&buffer);
        if (status != 0) throw std::runtime_error("MorphPolygon2Brep3 OCCT sewing failed");
        try { current.output = assets_.addBrep3(shape, current.id, 1e-4); }
        catch (...) { sc_occt_release_shape(shape); throw; }
        break;
    }
    case GeometryNodeKind::HullBrep3: {
        const auto& src = assets_.brep3(outputOf(current.inputs[0]));
        ScOcctMeshBuffer tess{};
        if (sc_occt_tessellate(src.backendShape, 0.02, 0.35, &tess) != 0) {
            throw std::runtime_error("HullBrep3 tessellation failed");
        }
        OcctBufferGuard guard{&tess};
        ScMeshBuffer hullBuf{};
        if (sc_manifold_hull_mesh3(tess.positions_xyz, tess.vertex_count,
                                   tess.triangle_indices, tess.triangle_count, &hullBuf) != 0) {
            throw std::runtime_error("HullBrep3 Manifold hull failed");
        }
        std::uint32_t shape{};
        const auto status = sc_occt_from_mesh(
            hullBuf.positions_xyz, hullBuf.vertex_count,
            hullBuf.triangle_indices, hullBuf.triangle_count, 1e-4, &shape);
        sc_manifold_ops_release_mesh(&hullBuf);
        if (status != 0) throw std::runtime_error("HullBrep3 OCCT solid conversion failed");
        try { current.output = assets_.addBrep3(shape, current.id, 1e-4); }
        catch (...) { sc_occt_release_shape(shape); throw; }
        break;
    }
    case GeometryNodeKind::MeshToBrep3: {
        const auto& mesh = assets_.mesh3(outputOf(current.inputs[0]));
        std::uint32_t shape{};
        const auto status = sc_occt_from_mesh(
            assets_.mesh3Positions(mesh), mesh.positionCount,
            assets_.mesh3Indices(mesh), mesh.triangleCount, current.scalar, &shape);
        if (status != 0) throw std::runtime_error("OCCT MeshToBrep3 sewing failed");
        try { current.output = assets_.addBrep3(shape, current.id, current.scalar); }
        catch (...) { sc_occt_release_shape(shape); throw; }
        break;
    }
    case GeometryNodeKind::ConeMesh3: {
        ScMeshBuffer buffer{};
        const auto status = sc_manifold_primitive_cylinder(
            current.scalar, current.scalar2, current.scalar3,
            static_cast<std::int32_t>(current.integerParameter >> 1U),
            static_cast<std::uint8_t>(current.integerParameter & 1U), &buffer);
        if (status != 0) throw std::runtime_error("Manifold cone primitive failed");
        reorientZAxisBuffer(buffer, current.axisParameter);
        publishManifoldMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::WedgeMesh3: {
        std::uint32_t shape{};
        if (sc_occt_shape_wedge(current.point3.x, current.point3.y, current.point3.z,
                                current.scalar, &shape) != 0) {
            throw std::runtime_error("WedgeMesh3 OCCT wedge failed");
        }
        ScOcctMeshBuffer tess{};
        const int ts = sc_occt_tessellate(shape, 0.01, 0.25, &tess);
        sc_occt_release_shape(shape);
        if (ts != 0) throw std::runtime_error("WedgeMesh3 tessellation failed");
        OcctBufferGuard guard{&tess};
        current.output = assets_.addMesh3(tess.positions_xyz, tess.vertex_count,
                                           tess.triangle_indices, tess.triangle_count, current.id);
        break;
    }
    case GeometryNodeKind::LoftMesh3: {
        const auto& rec = assets_.record(outputOf(current.inputs[0]));
        std::uint32_t shape{};
        int status = 1;
        if (rec.kind == AssetKind::Circle2d) {
            const auto c0 = assets_.circle2(outputOf(current.inputs[0]));
            const auto c1 = assets_.circle2(outputOf(current.inputs[1]));
            status = sc_occt_loft_circles(
                c0.center.x, c0.center.y, current.scalar, c0.radius,
                c1.center.x, c1.center.y, current.scalar2, c1.radius, &shape);
        } else {
            const auto r0 = assets_.rectangle2(outputOf(current.inputs[0]));
            const auto r1 = assets_.rectangle2(outputOf(current.inputs[1]));
            status = sc_occt_loft_rectangles(
                r0.minimum.x, r0.minimum.y, r0.maximum.x, r0.maximum.y, current.scalar,
                r1.minimum.x, r1.minimum.y, r1.maximum.x, r1.maximum.y, current.scalar2, &shape);
        }
        if (status != 0) throw std::runtime_error("LoftMesh3 OCCT loft failed");
        ScOcctMeshBuffer tess{};
        const int ts = sc_occt_tessellate(shape, 0.01, 0.25, &tess);
        sc_occt_release_shape(shape);
        if (ts != 0) throw std::runtime_error("LoftMesh3 tessellation failed");
        OcctBufferGuard guard{&tess};
        current.output = assets_.addMesh3(tess.positions_xyz, tess.vertex_count,
                                           tess.triangle_indices, tess.triangle_count, current.id);
        break;
    }
    case GeometryNodeKind::SweepMesh3: {
        const auto c = assets_.circle2(outputOf(current.inputs[0]));
        std::uint32_t shape{};
        if (sc_occt_sweep_circle(
                current.point3.x, current.point3.y, current.point3.z,
                current.boxMaximum.x, current.boxMaximum.y, current.boxMaximum.z,
                c.radius, &shape) != 0) {
            throw std::runtime_error("SweepMesh3 OCCT sweep failed");
        }
        ScOcctMeshBuffer tess{};
        const int ts = sc_occt_tessellate(shape, 0.01, 0.25, &tess);
        sc_occt_release_shape(shape);
        if (ts != 0) throw std::runtime_error("SweepMesh3 tessellation failed");
        OcctBufferGuard guard{&tess};
        current.output = assets_.addMesh3(tess.positions_xyz, tess.vertex_count,
                                           tess.triangle_indices, tess.triangle_count, current.id);
        break;
    }
    case GeometryNodeKind::PipePathMesh3: {
        std::vector<double> pts;
        pts.reserve(current.spinePoints.size() * 3U);
        for (const auto& p : current.spinePoints) {
            pts.push_back(p.x);
            pts.push_back(p.y);
            pts.push_back(p.z);
        }
        std::uint32_t shape{};
        if (sc_occt_pipe_bspline(pts.data(), current.spinePoints.size(), current.scalar, &shape) != 0) {
            throw std::runtime_error("PipePathMesh3 OCCT pipe sweep failed");
        }
        ScOcctMeshBuffer tess{};
        const int ts = sc_occt_tessellate(shape, 0.01, 0.25, &tess);
        sc_occt_release_shape(shape);
        if (ts != 0) throw std::runtime_error("PipePathMesh3 tessellation failed");
        OcctBufferGuard guard{&tess};
        current.output = assets_.addMesh3(tess.positions_xyz, tess.vertex_count,
                                           tess.triangle_indices, tess.triangle_count, current.id);
        break;
    }
    case GeometryNodeKind::OffsetMesh3: {
        const auto& mesh = assets_.mesh3(outputOf(current.inputs[0]));
        ScMeshBuffer buffer{};
        const auto status = sc_cgal_offset_mesh3(
            assets_.mesh3Positions(mesh), mesh.positionCount,
            assets_.mesh3Indices(mesh), mesh.triangleCount,
            current.scalar, current.scalar2, &buffer);
        if (status != 0) throw std::runtime_error("CGAL/Manifold OffsetMesh3 failed");
        publishCgalMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::ShellMesh3: {
        const auto& mesh = assets_.mesh3(outputOf(current.inputs[0]));
        ScMeshBuffer buffer{};
        const auto status = sc_cgal_shell_mesh3(
            assets_.mesh3Positions(mesh), mesh.positionCount,
            assets_.mesh3Indices(mesh), mesh.triangleCount,
            current.scalar, current.scalar2, &buffer);
        if (status != 0) throw std::runtime_error("CGAL/Manifold ShellMesh3 failed");
        publishCgalMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::SliceMeshPlane3: {
        const auto& mesh = assets_.mesh3(outputOf(current.inputs[0]));
        const double originOffset =
            current.point3.x * current.boxMaximum.x +
            current.point3.y * current.boxMaximum.y +
            current.point3.z * current.boxMaximum.z;
        ScMeshBuffer buffer{};
        const auto status = sc_manifold_trim_mesh3(
            assets_.mesh3Positions(mesh), mesh.positionCount,
            assets_.mesh3Indices(mesh), mesh.triangleCount,
            -current.boxMaximum.x, -current.boxMaximum.y, -current.boxMaximum.z,
            -originOffset, &buffer);
        if (status != 0) throw std::runtime_error("Manifold SliceMeshPlane3 failed");
        publishManifoldMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::SubdivideLoopMesh3: {
        const auto& mesh = assets_.mesh3(outputOf(current.inputs[0]));
        ScMeshBuffer buffer{};
        const auto status = sc_cgal_subdivide_loop_mesh3(
            assets_.mesh3Positions(mesh), mesh.positionCount,
            assets_.mesh3Indices(mesh), mesh.triangleCount,
            current.integerParameter, &buffer);
        if (status != 0) throwGeometryError(
            "CGAL Loop subdivision failed",
            "CGAL Loop 曲面细分失败",
            status,
            "Input mesh must be a valid manifold triangle mesh.",
            "输入网格必须是合法的流形三角网格。");
        publishCgalMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::SubdivideCatmullClarkMesh3:
    case GeometryNodeKind::SubdivideDooSabinMesh3:
    case GeometryNodeKind::SubdivideSqrt3Mesh3:
    case GeometryNodeKind::DualMesh3:
    case GeometryNodeKind::PokeFacesMesh3:
    case GeometryNodeKind::BendMesh3:
    case GeometryNodeKind::TwistMesh3:
    case GeometryNodeKind::TaperMesh3:
    case GeometryNodeKind::ShearMesh3:
    case GeometryNodeKind::WaveDeformMesh3:
    case GeometryNodeKind::DisplaceNoiseMesh3:
    case GeometryNodeKind::SpherifyMesh3:
    case GeometryNodeKind::LatticeDeformMesh3:
    case GeometryNodeKind::ArrayLinearMesh3:
    case GeometryNodeKind::ArrayRadialMesh3:
    case GeometryNodeKind::WireframeMesh3:
    case GeometryNodeKind::BevelEdgesMesh3:
    case GeometryNodeKind::ExtrudeFacesMesh3:
    case GeometryNodeKind::InsetFacesMesh3:
    case GeometryNodeKind::FairMesh3:
    case GeometryNodeKind::VoxelizeRemeshMesh3:
    case GeometryNodeKind::FlipNormalsMesh3: {
        const auto& mesh = assets_.mesh3(outputOf(current.inputs[0]));
        const double* p = assets_.mesh3Positions(mesh);
        const std::uint32_t* idx = assets_.mesh3Indices(mesh);
        ScMeshBuffer buffer{};
        int status = 1;
        switch (current.kind) {
        case GeometryNodeKind::SubdivideCatmullClarkMesh3:
            status = sc_art_subdivide_catmull_clark_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, current.integerParameter, &buffer); break;
        case GeometryNodeKind::SubdivideDooSabinMesh3:
            status = sc_art_subdivide_doo_sabin_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, current.integerParameter, &buffer); break;
        case GeometryNodeKind::SubdivideSqrt3Mesh3:
            status = sc_art_subdivide_sqrt3_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, current.integerParameter, &buffer); break;
        case GeometryNodeKind::DualMesh3:
            status = sc_art_dual_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, &buffer); break;
        case GeometryNodeKind::PokeFacesMesh3:
            status = sc_art_poke_faces_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, current.scalar, &buffer); break;
        case GeometryNodeKind::BendMesh3:
            status = sc_art_bend_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, current.axisParameter, current.scalar, &buffer); break;
        case GeometryNodeKind::TwistMesh3:
            status = sc_art_twist_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, current.axisParameter, current.scalar, &buffer); break;
        case GeometryNodeKind::TaperMesh3:
            status = sc_art_taper_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, current.axisParameter, current.scalar, &buffer); break;
        case GeometryNodeKind::ShearMesh3:
            status = sc_art_shear_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, current.axisParameter, current.scalar, current.scalar2, &buffer); break;
        case GeometryNodeKind::WaveDeformMesh3:
            status = sc_art_wave_deform_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, current.scalar, current.scalar2, current.scalar3, static_cast<std::uint8_t>(current.integerParameter & 1U), &buffer); break;
        case GeometryNodeKind::DisplaceNoiseMesh3:
            status = sc_art_displace_noise_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, current.scalar, current.scalar2, current.integerParameter, current.integerParameter2, &buffer); break;
        case GeometryNodeKind::SpherifyMesh3:
            status = sc_art_spherify_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, current.scalar, current.scalar2, current.point3.x, current.point3.y, current.point3.z, &buffer); break;
        case GeometryNodeKind::LatticeDeformMesh3:
            status = sc_art_lattice_deform_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, current.scalar, current.scalar2, current.scalar3, current.scalar4, &buffer); break;
        case GeometryNodeKind::ArrayLinearMesh3:
            status = sc_art_array_linear_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, current.integerParameter, current.point3.x, current.point3.y, current.point3.z, current.scalar, &buffer); break;
        case GeometryNodeKind::ArrayRadialMesh3:
            status = sc_art_array_radial_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, current.integerParameter, current.axisParameter, current.point3.x, current.point3.y, current.point3.z, current.scalar, &buffer); break;
        case GeometryNodeKind::WireframeMesh3:
            status = sc_art_wireframe_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, current.scalar, current.integerParameter, &buffer); break;
        case GeometryNodeKind::BevelEdgesMesh3: {
            const bool hasRegion = (current.regionSelector.kind != MeshRegionKind::All || current.regionSelector.invert);
            const auto faceMask = hasRegion ? computeMeshFaceRegionMask(p, mesh.positionCount, idx, mesh.triangleCount, current.regionSelector) : std::vector<std::uint8_t>{};
            status = sc_art_bevel_edges_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, current.scalar, current.scalar2, &buffer, faceMask.empty() ? nullptr : faceMask.data());
            break;
        }
        case GeometryNodeKind::ExtrudeFacesMesh3: {
            const bool hasRegion = (current.regionSelector.kind != MeshRegionKind::All || current.regionSelector.invert);
            const auto faceMask = hasRegion ? computeMeshFaceRegionMask(p, mesh.positionCount, idx, mesh.triangleCount, current.regionSelector) : std::vector<std::uint8_t>{};
            status = sc_art_extrude_faces_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, current.scalar, current.scalar2, &buffer, faceMask.empty() ? nullptr : faceMask.data());
            break;
        }
        case GeometryNodeKind::InsetFacesMesh3: {
            const bool hasRegion = (current.regionSelector.kind != MeshRegionKind::All || current.regionSelector.invert);
            const auto faceMask = hasRegion ? computeMeshFaceRegionMask(p, mesh.positionCount, idx, mesh.triangleCount, current.regionSelector) : std::vector<std::uint8_t>{};
            status = sc_art_inset_faces_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, current.scalar, current.scalar2, &buffer, faceMask.empty() ? nullptr : faceMask.data());
            break;
        }
        case GeometryNodeKind::FairMesh3:
            status = sc_art_fair_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, current.scalar, current.point3.x, current.point3.y, current.point3.z, &buffer); break;
        case GeometryNodeKind::VoxelizeRemeshMesh3:
            status = sc_art_voxelize_remesh_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, current.scalar, &buffer); break;
        case GeometryNodeKind::FlipNormalsMesh3:
            status = sc_art_flip_normals_mesh3(p, mesh.positionCount, idx, mesh.triangleCount, &buffer); break;
        default: break;
        }
        if (status != 0) throwGeometryError(
            "Artistic mesh operation failed",
            "艺术网格算子求值失败",
            status,
            "Ensure input mesh and parameters are valid.",
            "请确认输入网格与参数有效。");
        if (current.kind == GeometryNodeKind::BendMesh3 || current.kind == GeometryNodeKind::TwistMesh3 ||
            current.kind == GeometryNodeKind::TaperMesh3 || current.kind == GeometryNodeKind::ShearMesh3 ||
            current.kind == GeometryNodeKind::WaveDeformMesh3 || current.kind == GeometryNodeKind::DisplaceNoiseMesh3 ||
            current.kind == GeometryNodeKind::SpherifyMesh3) {
            blendMeshBufferByRegion(p, mesh.positionCount, idx, mesh.triangleCount, current.regionSelector, buffer);
        }
        publishCgalMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::ScatterOnMesh3:
    case GeometryNodeKind::ShrinkwrapMesh3:
    case GeometryNodeKind::MergeMeshes3: {
        const auto& meshA = assets_.mesh3(outputOf(current.inputs[0]));
        const auto& meshB = assets_.mesh3(outputOf(current.inputs[1]));
        ScMeshBuffer buffer{};
        int status = 1;
        if (current.kind == GeometryNodeKind::ScatterOnMesh3) {
            status = sc_art_scatter_on_mesh3(
                assets_.mesh3Positions(meshA), meshA.positionCount, assets_.mesh3Indices(meshA), meshA.triangleCount,
                assets_.mesh3Positions(meshB), meshB.positionCount, assets_.mesh3Indices(meshB), meshB.triangleCount,
                current.integerParameter, current.scalar, current.scalar2, current.integerParameter2, &buffer);
        } else if (current.kind == GeometryNodeKind::ShrinkwrapMesh3) {
            status = sc_art_shrinkwrap_mesh3(
                assets_.mesh3Positions(meshA), meshA.positionCount, assets_.mesh3Indices(meshA), meshA.triangleCount,
                assets_.mesh3Positions(meshB), meshB.positionCount, assets_.mesh3Indices(meshB), meshB.triangleCount,
                current.scalar, current.scalar2, &buffer);
        } else {
            status = sc_art_merge_meshes3(
                assets_.mesh3Positions(meshA), meshA.positionCount, assets_.mesh3Indices(meshA), meshA.triangleCount,
                assets_.mesh3Positions(meshB), meshB.positionCount, assets_.mesh3Indices(meshB), meshB.triangleCount,
                static_cast<std::uint8_t>(current.integerParameter & 1U), &buffer);
        }
        if (status != 0) throwGeometryError(
            "Binary artistic mesh operation failed",
            "双输入艺术网格算子求值失败",
            status,
            "Ensure both input meshes and parameters are valid.",
            "请确认两个输入网格与参数有效。");
        publishCgalMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::IcosphereMesh3:
    case GeometryNodeKind::GridMesh3:
    case GeometryNodeKind::GearMesh3:
    case GeometryNodeKind::SuperellipsoidMesh3:
    case GeometryNodeKind::MobiusStripMesh3: {
        ScMeshBuffer buffer{};
        int status = 1;
        if (current.kind == GeometryNodeKind::IcosphereMesh3) {
            status = sc_art_icosphere_mesh3(current.scalar, current.integerParameter, current.point3.x, current.point3.y, current.point3.z, &buffer);
        } else if (current.kind == GeometryNodeKind::GridMesh3) {
            status = sc_art_grid_mesh3(current.scalar, current.scalar2, current.integerParameter, current.integerParameter2, &buffer);
            if (status == 0) reorientYNormalBuffer(buffer, current.axisParameter);
        } else if (current.kind == GeometryNodeKind::GearMesh3) {
            status = sc_art_gear_mesh3(current.integerParameter, current.scalar, current.scalar2, current.scalar3, current.scalar4, &buffer);
            if (status == 0) reorientZAxisBuffer(buffer, current.axisParameter);
        } else if (current.kind == GeometryNodeKind::SuperellipsoidMesh3) {
            status = sc_art_superellipsoid_mesh3(current.point3.x, current.point3.y, current.point3.z, current.scalar, current.scalar2, current.integerParameter, &buffer);
        } else {
            status = sc_art_mobius_strip_mesh3(current.scalar, current.scalar2, current.scalar3, current.axisParameter, current.integerParameter, current.integerParameter2, &buffer);
        }
        if (status != 0) throwGeometryError(
            "Artistic mesh generator failed",
            "艺术网格生成器求值失败",
            status,
            "Ensure generator parameters are valid.",
            "请确认生成器参数有效。");
        publishCgalMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::ExtrudePolygon2Mesh3: {
        std::vector<double> xy;
        xy.reserve(current.polygonA.size() * 2U);
        for (const auto& p : current.polygonA) {
            xy.push_back(p.x);
            xy.push_back(p.y);
        }
        ScMeshBuffer buffer{};
        const auto status = sc_manifold_extrude_polygon2(
            xy.data(), current.polygonA.size(), current.scalar,
            static_cast<std::uint8_t>(current.integerParameter & 1U), &buffer);
        if (status != 0) throwGeometryError(
            "Manifold 2D polygon extrusion failed",
            "Manifold 2D 多边形拉伸失败",
            status,
            "Ensure the 2D polygon is simple (non-self-intersecting) with >= 3 vertices.",
            "请确保二维多边形顶点数 >= 3 且无自相交。");
        publishManifoldMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::MorphPolygon2Mesh3: {
        std::vector<double> xyA;
        xyA.reserve(current.polygonA.size() * 2U);
        for (const auto& p : current.polygonA) { xyA.push_back(p.x); xyA.push_back(p.y); }
        std::vector<double> xyB;
        xyB.reserve(current.polygonB.size() * 2U);
        for (const auto& p : current.polygonB) { xyB.push_back(p.x); xyB.push_back(p.y); }
        ScMeshBuffer buffer{};
        const std::uint32_t resCount = current.integerParameter >> 1U;
        const std::uint8_t centered = static_cast<std::uint8_t>(current.integerParameter & 1U);
        const auto status = sc_manifold_morph_polygon2_extrude(
            xyA.data(), current.polygonA.size(),
            xyB.data(), current.polygonB.size(),
            current.scalar, current.scalar2, resCount, centered, &buffer);
        if (status != 0) throwGeometryError(
            "2D polygon morph failed",
            "2D 多边形补间变形失败",
            status,
            "Both polygons must have >= 3 finite vertices and positive extrusion height.",
            "请确保两个多边形均包含至少 3 个有限顶点且拉伸高度为正。");
        publishManifoldMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::MorphMesh3: {
        const AssetId idA = outputOf(current.inputs[0]);
        const AssetId idB = outputOf(current.inputs[1]);
        const double brepTol = (current.scalar3 > 0.0) ? current.scalar3 : 0.02;

        ScOcctMeshBuffer occtA{};
        ScOcctMeshBuffer occtB{};
        OcctBufferGuard guardA{&occtA};
        OcctBufferGuard guardB{&occtB};

        auto resolveMeshData = [&](std::uint32_t nodeId, AssetId assetId, ScOcctMeshBuffer& tmpBuf,
                                   const double*& outPos, std::uint64_t& outV,
                                   const std::uint32_t*& outIdx, std::uint64_t& outT) {
            if (outputKind(requireNode(nodeId).kind) == AssetKind::Brep3d) {
                const auto& brep = assets_.brep3(assetId);
                const int st = sc_occt_tessellate(brep.backendShape, brepTol, 0.5, &tmpBuf);
                if (st != 0) throwGeometryError(
                    "OCCT B-Rep tessellation for Morph3 failed",
                    "Morph3 所需的 OCCT B-Rep 离散化失败",
                    st);
                outPos = tmpBuf.positions_xyz;
                outV = tmpBuf.vertex_count;
                outIdx = tmpBuf.triangle_indices;
                outT = tmpBuf.triangle_count;
            } else {
                const auto& m = assets_.mesh3(assetId);
                outPos = assets_.mesh3Positions(m);
                outV = m.positionCount;
                outIdx = assets_.mesh3Indices(m);
                outT = m.triangleCount;
            }
        };

        const double* posA = nullptr;
        const std::uint32_t* idxA = nullptr;
        std::uint64_t vA = 0, tA = 0;
        resolveMeshData(current.inputs[0], idA, occtA, posA, vA, idxA, tA);

        const double* posB = nullptr;
        const std::uint32_t* idxB = nullptr;
        std::uint64_t vB = 0, tB = 0;
        resolveMeshData(current.inputs[1], idB, occtB, posB, vB, idxB, tB);

        ScMeshBuffer buffer{};
        const auto status = sc_cgal_morph_mesh3(
            posA, vA, idxA, tA,
            posB, vB, idxB, tB,
            current.scalar, current.scalar2, &buffer);
        if (status != 0) throwGeometryError(
            "3D SDF morph failed",
            "3D 网格/B-Rep 拓扑变形失败",
            status,
            "Ensure inputs contain valid non-degenerate triangles; try adjusting voxelEdgeLength.",
            "请确保输入包含有效非退化三角形；可尝试调整 voxelEdgeLength 体素步长。");
        publishCgalMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::InflateMesh3:
    case GeometryNodeKind::SculptGrabMesh3:
    case GeometryNodeKind::SculptPinchMesh3:
    case GeometryNodeKind::FlattenRegionMesh3:
    case GeometryNodeKind::SolidifyMesh3:
    case GeometryNodeKind::WeldVerticesMesh3:
    case GeometryNodeKind::SymmetrizeMesh3:
    case GeometryNodeKind::SplitEdgesMesh3:
    case GeometryNodeKind::TriangulateSpikeMesh3:
    case GeometryNodeKind::ArrayCurveSpiralMesh3:
    case GeometryNodeKind::WarpTwistRadialMesh3:
    case GeometryNodeKind::DisplaceSinusoidalMesh3: {
        const auto inMesh = assets_.mesh3(outputOf(current.inputs[0]));
        const double* xyz = assets_.mesh3Positions(inMesh);
        const std::uint32_t* idx = assets_.mesh3Indices(inMesh);
        ScMeshBuffer buffer{};
        int status = 1;
        if (current.kind == GeometryNodeKind::InflateMesh3) {
            status = sc_art_inflate_mesh3(xyz, inMesh.positionCount, idx, inMesh.triangleCount, current.scalar, &buffer);
        } else if (current.kind == GeometryNodeKind::SculptGrabMesh3) {
            status = sc_art_sculpt_grab_mesh3(xyz, inMesh.positionCount, idx, inMesh.triangleCount,
                current.point3.x, current.point3.y, current.point3.z, current.scalar,
                current.boxMaximum.x, current.boxMaximum.y, current.boxMaximum.z, &buffer);
        } else if (current.kind == GeometryNodeKind::SculptPinchMesh3) {
            status = sc_art_sculpt_pinch_mesh3(xyz, inMesh.positionCount, idx, inMesh.triangleCount,
                current.point3.x, current.point3.y, current.point3.z, current.scalar, current.scalar2, &buffer);
        } else if (current.kind == GeometryNodeKind::FlattenRegionMesh3) {
            status = sc_art_flatten_region_mesh3(xyz, inMesh.positionCount, idx, inMesh.triangleCount,
                current.point3.x, current.point3.y, current.point3.z,
                current.boxMaximum.x, current.boxMaximum.y, current.boxMaximum.z,
                current.scalar, current.scalar2, &buffer);
        } else if (current.kind == GeometryNodeKind::SolidifyMesh3) {
            status = sc_art_solidify_mesh3(xyz, inMesh.positionCount, idx, inMesh.triangleCount, current.scalar, current.scalar2, &buffer);
        } else if (current.kind == GeometryNodeKind::WeldVerticesMesh3) {
            status = sc_art_weld_vertices_mesh3(xyz, inMesh.positionCount, idx, inMesh.triangleCount, current.scalar, &buffer);
        } else if (current.kind == GeometryNodeKind::SymmetrizeMesh3) {
            status = sc_art_symmetrize_mesh3(xyz, inMesh.positionCount, idx, inMesh.triangleCount,
                current.axisParameter, static_cast<std::uint8_t>(current.integerParameter != 0), &buffer);
        } else if (current.kind == GeometryNodeKind::SplitEdgesMesh3) {
            status = sc_art_split_edges_mesh3(xyz, inMesh.positionCount, idx, inMesh.triangleCount, &buffer);
        } else if (current.kind == GeometryNodeKind::TriangulateSpikeMesh3) {
            status = sc_art_triangulate_spike_mesh3(xyz, inMesh.positionCount, idx, inMesh.triangleCount, current.scalar, current.integerParameter, &buffer);
        } else if (current.kind == GeometryNodeKind::ArrayCurveSpiralMesh3) {
            status = sc_art_array_curve_spiral_mesh3(xyz, inMesh.positionCount, idx, inMesh.triangleCount,
                current.integerParameter, current.scalar, current.scalar2, current.scalar3, current.scalar4, &buffer);
        } else if (current.kind == GeometryNodeKind::WarpTwistRadialMesh3) {
            status = sc_art_warp_twist_radial_mesh3(xyz, inMesh.positionCount, idx, inMesh.triangleCount,
                current.axisParameter, current.point3.x, current.point3.y, current.point3.z, current.scalar, current.scalar2, &buffer);
        } else {
            status = sc_art_displace_sinusoidal_mesh3(xyz, inMesh.positionCount, idx, inMesh.triangleCount,
                current.point3.x, current.point3.y, current.point3.z, current.scalar, &buffer);
        }
        if (status != 0) throwGeometryError(
            "Artistic mesh modifier failed",
            "艺术网格修改器求值失败",
            status,
            "Ensure input mesh and modifier parameters are valid.",
            "请确认输入网格和修改器参数有效。");
        if (current.kind == GeometryNodeKind::InflateMesh3 ||
            current.kind == GeometryNodeKind::DisplaceSinusoidalMesh3) {
            blendMeshBufferByRegion(xyz, inMesh.positionCount, idx, inMesh.triangleCount, current.regionSelector, buffer);
        }
        publishCgalMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::CapsuleMesh3:
    case GeometryNodeKind::TorusKnotMesh3:
    case GeometryNodeKind::HelixTubeMesh3:
    case GeometryNodeKind::StarPrismMesh3: {
        ScMeshBuffer buffer{};
        int status = 1;
        if (current.kind == GeometryNodeKind::CapsuleMesh3) {
            status = sc_art_capsule_mesh3(current.scalar, current.scalar2, current.integerParameter, current.axisParameter, &buffer);
        } else if (current.kind == GeometryNodeKind::TorusKnotMesh3) {
            status = sc_art_torus_knot_mesh3(current.integerParameter, current.integerParameter2,
                current.scalar, current.scalar2, current.scalar3,
                static_cast<std::uint32_t>(current.point3.x), static_cast<std::uint32_t>(current.point3.y), &buffer);
        } else if (current.kind == GeometryNodeKind::HelixTubeMesh3) {
            status = sc_art_helix_tube_mesh3(current.scalar, current.scalar2, current.scalar3, current.scalar4,
                current.integerParameter, current.integerParameter2, current.axisParameter, &buffer);
        } else {
            status = sc_art_star_prism_mesh3(current.integerParameter, current.scalar, current.scalar2, current.scalar3, current.axisParameter, &buffer);
        }
        if (status != 0) throwGeometryError(
            "Artistic mesh primitive failed",
            "艺术网格原语生成失败",
            status,
            "Ensure primitive parameters are valid.",
            "请确认原语参数有效。");
        publishCgalMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::DiscretizeCurve3: {
        const AssetId aid = outputOf(current.inputs[0]);
        const auto kind = outputKind(requireNode(current.inputs[0]).kind);
        const std::uint32_t segs = std::max<std::uint32_t>(1U, current.integerParameter);
        const double extent = std::max(1e-4, current.scalar);
        std::vector<Point3d> pts;
        auto normDir3 = [](Point3d v) {
            const double len = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
            return len > 1e-12 ? Point3d{v.x / len, v.y / len, v.z / len} : Point3d{1.0, 0.0, 0.0};
        };
        if (kind == AssetKind::Segment2d) {
            const auto s = assets_.segment2(aid);
            pts = {{s.a.x, s.a.y, 0.0}, {s.b.x, s.b.y, 0.0}};
        } else if (kind == AssetKind::Segment3d) {
            const auto s = assets_.segment3(aid);
            pts = {s.a, s.b};
        } else if (kind == AssetKind::Line2d) {
            const auto l = assets_.line2(aid);
            const double len = std::hypot(l.direction.x, l.direction.y);
            const double dx = len > 1e-12 ? l.direction.x / len : 1.0;
            const double dy = len > 1e-12 ? l.direction.y / len : 0.0;
            pts = {{l.origin.x - dx * extent, l.origin.y - dy * extent, 0.0},
                   {l.origin.x + dx * extent, l.origin.y + dy * extent, 0.0}};
        } else if (kind == AssetKind::Ray2d) {
            const auto r = assets_.ray2(aid);
            const double len = std::hypot(r.direction.x, r.direction.y);
            const double dx = len > 1e-12 ? r.direction.x / len : 1.0;
            const double dy = len > 1e-12 ? r.direction.y / len : 0.0;
            pts = {{r.origin.x, r.origin.y, 0.0},
                   {r.origin.x + dx * extent, r.origin.y + dy * extent, 0.0}};
        } else if (kind == AssetKind::Line3d) {
            const auto l = assets_.line3(aid);
            const auto d = normDir3(l.direction);
            pts = {{l.origin.x - d.x * extent, l.origin.y - d.y * extent, l.origin.z - d.z * extent},
                   {l.origin.x + d.x * extent, l.origin.y + d.y * extent, l.origin.z + d.z * extent}};
        } else if (kind == AssetKind::Ray3d) {
            const auto r = assets_.ray3(aid);
            const auto d = normDir3(r.direction);
            pts = {r.origin, {r.origin.x + d.x * extent, r.origin.y + d.y * extent, r.origin.z + d.z * extent}};
        } else if (kind == AssetKind::Circle2d) {
            const auto c = assets_.circle2(aid);
            pts.reserve(segs + 1U);
            for (std::uint32_t i = 0; i <= segs; ++i) {
                const double a = (2.0 * 3.14159265358979323846 * i) / segs;
                pts.push_back(Point3d{c.center.x + c.radius * std::cos(a), c.center.y + c.radius * std::sin(a), 0.0});
            }
        } else if (kind == AssetKind::Arc2d) {
            const auto arc = assets_.arc2(aid);
            double sweep = arc.endAngleRad - arc.startAngleRad;
            if (arc.counterClockwise && sweep < 0.0) sweep += 2.0 * 3.14159265358979323846;
            if (!arc.counterClockwise && sweep > 0.0) sweep -= 2.0 * 3.14159265358979323846;
            pts.reserve(segs + 1U);
            for (std::uint32_t i = 0; i <= segs; ++i) {
                const double a = arc.startAngleRad + sweep * (static_cast<double>(i) / segs);
                pts.push_back(Point3d{arc.center.x + arc.radius * std::cos(a), arc.center.y + arc.radius * std::sin(a), 0.0});
            }
        } else if (kind == AssetKind::Circle3d || kind == AssetKind::Arc3d) {
            Point3d center{}, n{}, uAxis{};
            double radius = 1.0, startA = 0.0, sweep = 2.0 * 3.14159265358979323846;
            if (kind == AssetKind::Circle3d) {
                const auto c = assets_.circle3(aid);
                center = c.center;
                n = normDir3(c.normal);
                radius = c.radius;
                const Point3d tmp = std::abs(n.x) < 0.8 ? Point3d{1.0, 0.0, 0.0} : Point3d{0.0, 1.0, 0.0};
                uAxis = normDir3({n.y * tmp.z - n.z * tmp.y, n.z * tmp.x - n.x * tmp.z, n.x * tmp.y - n.y * tmp.x});
            } else {
                const auto a = assets_.arc3(aid);
                center = a.center;
                n = normDir3(a.normal);
                uAxis = normDir3(a.uAxis);
                radius = a.radius;
                startA = a.startAngleRad;
                sweep = a.endAngleRad - a.startAngleRad;
            }
            const Point3d vAxis{n.y * uAxis.z - n.z * uAxis.y, n.z * uAxis.x - n.x * uAxis.z, n.x * uAxis.y - n.y * uAxis.x};
            pts.reserve(segs + 1U);
            for (std::uint32_t i = 0; i <= segs; ++i) {
                const double ang = startA + sweep * (static_cast<double>(i) / segs);
                const double ca = std::cos(ang), sa = std::sin(ang);
                pts.push_back(Point3d{
                    center.x + radius * (uAxis.x * ca + vAxis.x * sa),
                    center.y + radius * (uAxis.y * ca + vAxis.y * sa),
                    center.z + radius * (uAxis.z * ca + vAxis.z * sa),
                });
            }
        }
        current.output = assets_.addPolyline3(pts.data(), pts.size(), current.id);
        break;
    }
    case GeometryNodeKind::DiscretizeSurface3: {
        const AssetId aid = outputOf(current.inputs[0]);
        const auto kind = outputKind(requireNode(current.inputs[0]).kind);
        if (kind == AssetKind::Brep3d) {
            const auto& brep = assets_.brep3(aid);
            ScOcctMeshBuffer buffer{};
            const auto status = sc_occt_tessellate(brep.backendShape, current.scalar, 0.5, &buffer);
            if (status != 0) throw std::runtime_error("DiscretizeSurface3 OCCT tessellation failed");
            OcctBufferGuard guard{&buffer};
            current.output = assets_.addMesh3(buffer.positions_xyz, buffer.vertex_count,
                                               buffer.triangle_indices, buffer.triangle_count, current.id);
        } else if (kind == AssetKind::Patch3d) {
            const auto pat = assets_.patch3(aid);
            const std::uint32_t sub = std::max<std::uint32_t>(1U, current.integerParameter);
            std::vector<double> pos;
            std::vector<std::uint32_t> idx;
            pos.reserve(static_cast<std::size_t>(sub + 1) * (sub + 1) * 3U);
            auto lerp3 = [](Point3d a, Point3d b, double t) -> Point3d {
                return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t};
            };
            for (std::uint32_t j = 0; j <= sub; ++j) {
                const double v = static_cast<double>(j) / sub;
                for (std::uint32_t i = 0; i <= sub; ++i) {
                    const double u = static_cast<double>(i) / sub;
                    const Point3d p = lerp3(lerp3(pat.p0, pat.p1, u), lerp3(pat.p3, pat.p2, u), v);
                    pos.push_back(p.x);
                    pos.push_back(p.y);
                    pos.push_back(p.z);
                }
            }
            for (std::uint32_t j = 0; j < sub; ++j) {
                for (std::uint32_t i = 0; i < sub; ++i) {
                    const std::uint32_t row0 = j * (sub + 1U) + i;
                    const std::uint32_t row1 = (j + 1U) * (sub + 1U) + i;
                    idx.push_back(row0); idx.push_back(row0 + 1U); idx.push_back(row1 + 1U);
                    idx.push_back(row0); idx.push_back(row1 + 1U); idx.push_back(row1);
                }
            }
            current.output = assets_.addMesh3(pos.data(), pos.size() / 3U, idx.data(), idx.size() / 3U, current.id);
        } else if (kind == AssetKind::Plane3d) {
            const auto pl = assets_.plane3(aid);
            const double len = std::sqrt(pl.normal.x * pl.normal.x + pl.normal.y * pl.normal.y + pl.normal.z * pl.normal.z);
            const Point3d n = len > 1e-12 ? Point3d{pl.normal.x / len, pl.normal.y / len, pl.normal.z / len} : Point3d{0.0, 1.0, 0.0};
            const Point3d tmp = std::abs(n.x) < 0.8 ? Point3d{1.0, 0.0, 0.0} : Point3d{0.0, 1.0, 0.0};
            const double ux = n.y * tmp.z - n.z * tmp.y, uy = n.z * tmp.x - n.x * tmp.z, uz = n.x * tmp.y - n.y * tmp.x;
            const double ulen = std::sqrt(ux * ux + uy * uy + uz * uz);
            const Point3d u{ux / ulen, uy / ulen, uz / ulen};
            const Point3d v{n.y * u.z - n.z * u.y, n.z * u.x - n.x * u.z, n.x * u.y - n.y * u.x};
            const double h = 5.0;
            const std::array<double, 12> pos{
                pl.origin.x - h * u.x - h * v.x, pl.origin.y - h * u.y - h * v.y, pl.origin.z - h * u.z - h * v.z,
                pl.origin.x + h * u.x - h * v.x, pl.origin.y + h * u.y - h * v.y, pl.origin.z + h * u.z - h * v.z,
                pl.origin.x + h * u.x + h * v.x, pl.origin.y + h * u.y + h * v.y, pl.origin.z + h * u.z + h * v.z,
                pl.origin.x - h * u.x + h * v.x, pl.origin.y - h * u.y + h * v.y, pl.origin.z - h * u.z + h * v.z,
            };
            const std::array<std::uint32_t, 6> idx{0, 1, 2, 0, 2, 3};
            current.output = assets_.addMesh3(pos.data(), 4, idx.data(), 2, current.id);
        }
        break;
    }
    case GeometryNodeKind::VolumeGrid3: {
        const double dx = (current.volumeBoundsMax.x - current.volumeBoundsMin.x) / static_cast<double>(std::max(1U, current.volumeDims[0]));
        const double dy = (current.volumeBoundsMax.y - current.volumeBoundsMin.y) / static_cast<double>(std::max(1U, current.volumeDims[1]));
        const double dz = (current.volumeBoundsMax.z - current.volumeBoundsMin.z) / static_cast<double>(std::max(1U, current.volumeDims[2]));
        const double vs = std::max(1e-5, std::min({std::abs(dx), std::abs(dy), std::abs(dz)}));
        current.output = assets_.addVolume3(
            current.volumeDims[0], current.volumeDims[1], current.volumeDims[2],
            current.volumeBoundsMin, current.volumeBoundsMax, vs, current.volumeFieldKind,
            current.volumeDensityData.data(),
            current.volumeTemperatureData.empty() ? nullptr : current.volumeTemperatureData.data(),
            current.volumeFlameData.empty() ? nullptr : current.volumeFlameData.data(),
            current.id);
        break;
    }
    case GeometryNodeKind::VolumeSphere3: {
        const double c[3]{current.volumeBoundsMin.x, current.volumeBoundsMin.y, current.volumeBoundsMin.z};
        const auto vdb = detail::createSphereVolumeVdb(c, current.scalar, current.scalar2, current.scalar3);
        current.output = assets_.addVolume3(
            vdb.width, vdb.height, vdb.depth,
            {vdb.boundsMin[0], vdb.boundsMin[1], vdb.boundsMin[2]},
            {vdb.boundsMax[0], vdb.boundsMax[1], vdb.boundsMax[2]},
            vdb.voxelSize,
            vdb.kind == detail::VdbFieldKind::LevelSet ? VolumeFieldKind::LevelSet : VolumeFieldKind::Fog,
            vdb.density.data(), nullptr, nullptr, current.id);
        break;
    }
    case GeometryNodeKind::VolumeBox3: {
        const double bMin[3]{current.volumeBoundsMin.x, current.volumeBoundsMin.y, current.volumeBoundsMin.z};
        const double bMax[3]{current.volumeBoundsMax.x, current.volumeBoundsMax.y, current.volumeBoundsMax.z};
        const auto vdb = detail::createBoxVolumeVdb(bMin, bMax, current.scalar2, current.scalar3);
        current.output = assets_.addVolume3(
            vdb.width, vdb.height, vdb.depth,
            {vdb.boundsMin[0], vdb.boundsMin[1], vdb.boundsMin[2]},
            {vdb.boundsMax[0], vdb.boundsMax[1], vdb.boundsMax[2]},
            vdb.voxelSize,
            vdb.kind == detail::VdbFieldKind::LevelSet ? VolumeFieldKind::LevelSet : VolumeFieldKind::Fog,
            vdb.density.data(), nullptr, nullptr, current.id);
        break;
    }
    case GeometryNodeKind::VolumeBoolean3:
    case GeometryNodeKind::VolumeOffset3:
    case GeometryNodeKind::VolumeSmooth3:
    case GeometryNodeKind::VolumeResample3:
    case GeometryNodeKind::VolumeSdfToFog3:
    case GeometryNodeKind::VolumeToMesh3:
    case GeometryNodeKind::VolumeToBrep3: {
        auto toVdbDense = [&](const Volume3dRecord& rec) {
            detail::VdbDenseVolume dv{};
            dv.width = rec.width;
            dv.height = rec.height;
            dv.depth = rec.depth;
            dv.boundsMin[0] = rec.boundsMin.x; dv.boundsMin[1] = rec.boundsMin.y; dv.boundsMin[2] = rec.boundsMin.z;
            dv.boundsMax[0] = rec.boundsMax.x; dv.boundsMax[1] = rec.boundsMax.y; dv.boundsMax[2] = rec.boundsMax.z;
            dv.voxelSize = rec.voxelSize;
            dv.kind = (rec.fieldKind == VolumeFieldKind::LevelSet) ? detail::VdbFieldKind::LevelSet : detail::VdbFieldKind::Fog;
            const float* dPtr = assets_.volume3Density(rec);
            dv.density.assign(dPtr, dPtr + rec.voxelCount);
            return dv;
        };
        const auto& recA = assets_.volume3(outputOf(current.inputs[0]));
        const auto dvA = toVdbDense(recA);
        auto resampleAuxChannel = [&](const float* srcData, const detail::VdbDenseVolume& outVol) -> std::vector<float> {
            if (srcData == nullptr || outVol.width == 0 || outVol.height == 0 || outVol.depth == 0) return {};
            const std::size_t outCount =
                static_cast<std::size_t>(outVol.width) * outVol.height * outVol.depth;
            std::vector<float> dst(outCount, 0.0f);
            if (outVol.width == recA.width && outVol.height == recA.height && outVol.depth == recA.depth &&
                outVol.boundsMin[0] == recA.boundsMin.x && outVol.boundsMin[1] == recA.boundsMin.y &&
                outVol.boundsMin[2] == recA.boundsMin.z && outVol.boundsMax[0] == recA.boundsMax.x &&
                outVol.boundsMax[1] == recA.boundsMax.y && outVol.boundsMax[2] == recA.boundsMax.z) {
                dst.assign(srcData, srcData + outCount);
                return dst;
            }
            const double srcDx = (recA.boundsMax.x - recA.boundsMin.x) / static_cast<double>(std::max<std::uint32_t>(1, recA.width));
            const double srcDy = (recA.boundsMax.y - recA.boundsMin.y) / static_cast<double>(std::max<std::uint32_t>(1, recA.height));
            const double srcDz = (recA.boundsMax.z - recA.boundsMin.z) / static_cast<double>(std::max<std::uint32_t>(1, recA.depth));
            const double dstDx = (outVol.boundsMax[0] - outVol.boundsMin[0]) / static_cast<double>(outVol.width);
            const double dstDy = (outVol.boundsMax[1] - outVol.boundsMin[1]) / static_cast<double>(outVol.height);
            const double dstDz = (outVol.boundsMax[2] - outVol.boundsMin[2]) / static_cast<double>(outVol.depth);
            auto sampleSrc = [&](int ix, int iy, int iz) -> float {
                if (ix < 0 || iy < 0 || iz < 0 ||
                    ix >= static_cast<int>(recA.width) ||
                    iy >= static_cast<int>(recA.height) ||
                    iz >= static_cast<int>(recA.depth)) {
                    return 0.0f;
                }
                const std::size_t idx =
                    (static_cast<std::size_t>(iz) * recA.height + static_cast<std::size_t>(iy)) * recA.width +
                    static_cast<std::size_t>(ix);
                return srcData[idx];
            };
            for (std::uint32_t z = 0; z < outVol.depth; ++z) {
                const double wz = outVol.boundsMin[2] + (static_cast<double>(z) + 0.5) * dstDz;
                const double fz = (srcDz > 1e-12) ? ((wz - recA.boundsMin.z) / srcDz - 0.5) : 0.0;
                const int z0 = static_cast<int>(std::floor(fz));
                const float tz = static_cast<float>(fz - z0);
                for (std::uint32_t y = 0; y < outVol.height; ++y) {
                    const double wy = outVol.boundsMin[1] + (static_cast<double>(y) + 0.5) * dstDy;
                    const double fy = (srcDy > 1e-12) ? ((wy - recA.boundsMin.y) / srcDy - 0.5) : 0.0;
                    const int y0 = static_cast<int>(std::floor(fy));
                    const float ty = static_cast<float>(fy - y0);
                    for (std::uint32_t x = 0; x < outVol.width; ++x) {
                        const double wx = outVol.boundsMin[0] + (static_cast<double>(x) + 0.5) * dstDx;
                        const double fx = (srcDx > 1e-12) ? ((wx - recA.boundsMin.x) / srcDx - 0.5) : 0.0;
                        const int x0 = static_cast<int>(std::floor(fx));
                        const float tx = static_cast<float>(fx - x0);
                        const float c00 = sampleSrc(x0, y0, z0) * (1.0f - tx) + sampleSrc(x0 + 1, y0, z0) * tx;
                        const float c10 = sampleSrc(x0, y0 + 1, z0) * (1.0f - tx) + sampleSrc(x0 + 1, y0 + 1, z0) * tx;
                        const float c01 = sampleSrc(x0, y0, z0 + 1) * (1.0f - tx) + sampleSrc(x0 + 1, y0, z0 + 1) * tx;
                        const float c11 = sampleSrc(x0, y0 + 1, z0 + 1) * (1.0f - tx) + sampleSrc(x0 + 1, y0 + 1, z0 + 1) * tx;
                        const float c0 = c00 * (1.0f - ty) + c10 * ty;
                        const float c1 = c01 * (1.0f - ty) + c11 * ty;
                        const std::size_t outIdx =
                            (static_cast<std::size_t>(z) * outVol.height + y) * outVol.width + x;
                        dst[outIdx] = c0 * (1.0f - tz) + c1 * tz;
                    }
                }
            }
            return dst;
        };
        auto publishVdb = [&](const detail::VdbDenseVolume& vdb, bool preserveAuxChannels = false) {
            std::vector<float> tempOut;
            std::vector<float> flameOut;
            if (preserveAuxChannels) {
                tempOut = resampleAuxChannel(assets_.volume3Temperature(recA), vdb);
                flameOut = resampleAuxChannel(assets_.volume3Flame(recA), vdb);
            }
            current.output = assets_.addVolume3(
                vdb.width, vdb.height, vdb.depth,
                {vdb.boundsMin[0], vdb.boundsMin[1], vdb.boundsMin[2]},
                {vdb.boundsMax[0], vdb.boundsMax[1], vdb.boundsMax[2]},
                vdb.voxelSize,
                vdb.kind == detail::VdbFieldKind::LevelSet ? VolumeFieldKind::LevelSet : VolumeFieldKind::Fog,
                vdb.density.data(),
                tempOut.empty() ? nullptr : tempOut.data(),
                flameOut.empty() ? nullptr : flameOut.data(),
                current.id);
        };
        if (current.kind == GeometryNodeKind::VolumeBoolean3) {
            const auto& recB = assets_.volume3(outputOf(current.inputs[1]));
            const int op = (current.booleanOperation == BooleanOperation::Difference) ? 1
                : ((current.booleanOperation == BooleanOperation::Intersection) ? 2 : 0);
            publishVdb(detail::booleanVolumeVdb(dvA, toVdbDense(recB), op), false);
        } else if (current.kind == GeometryNodeKind::VolumeOffset3) {
            publishVdb(detail::offsetVolumeVdb(dvA, current.scalar), true);
        } else if (current.kind == GeometryNodeKind::VolumeSmooth3) {
            publishVdb(detail::smoothVolumeVdb(dvA, static_cast<int>(current.integerParameter), static_cast<int>(current.volumeDims[0])), true);
        } else if (current.kind == GeometryNodeKind::VolumeResample3) {
            publishVdb(detail::resampleVolumeVdb(dvA, current.scalar), true);
        } else if (current.kind == GeometryNodeKind::VolumeSdfToFog3) {
            publishVdb(detail::sdfToFogVolumeVdb(dvA, current.scalar), true);
        } else if (current.kind == GeometryNodeKind::VolumeToMesh3) {
            std::vector<double> xyz;
            std::vector<std::uint32_t> idx;
            detail::volumeToMeshVdb(dvA, current.scalar, current.scalar2, xyz, idx);
            current.output = assets_.addMesh3(xyz.data(), xyz.size() / 3, idx.data(), idx.size() / 3, current.id);
        } else {
            std::vector<double> xyz;
            std::vector<std::uint32_t> idx;
            detail::volumeToMeshVdb(dvA, current.scalar, current.scalar2, xyz, idx);
            std::uint32_t shape = 0;
            const int status = sc_occt_from_mesh(xyz.data(), xyz.size() / 3, idx.data(), idx.size() / 3, current.scalar3, &shape);
            if (status != 0) throwGeometryError("VolumeToBrep3 OCCT mesh-to-brep failed", "VolumeToBrep3 OCCT 网格转 B-Rep 失败", status);
            publishBrep(current, shape, current.scalar3);
        }
        break;
    }
    case GeometryNodeKind::MeshToVolume3: {
        const auto& mesh = assets_.mesh3(outputOf(current.inputs[0]));
        const auto vdb = detail::meshToVolumeVdb(
            assets_.mesh3Positions(mesh), mesh.positionCount,
            assets_.mesh3Indices(mesh), mesh.triangleCount,
            current.scalar,
            current.volumeFieldKind == VolumeFieldKind::LevelSet ? detail::VdbFieldKind::LevelSet : detail::VdbFieldKind::Fog,
            current.scalar2, current.scalar3);
        current.output = assets_.addVolume3(
            vdb.width, vdb.height, vdb.depth,
            {vdb.boundsMin[0], vdb.boundsMin[1], vdb.boundsMin[2]},
            {vdb.boundsMax[0], vdb.boundsMax[1], vdb.boundsMax[2]},
            vdb.voxelSize,
            vdb.kind == detail::VdbFieldKind::LevelSet ? VolumeFieldKind::LevelSet : VolumeFieldKind::Fog,
            vdb.density.data(), nullptr, nullptr, current.id);
        break;
    }
    case GeometryNodeKind::BrepToVolume3: {
        const auto& brep = assets_.brep3(outputOf(current.inputs[0]));
        ScOcctMeshBuffer buffer{};
        const auto status = sc_occt_tessellate(brep.backendShape, current.scalar2, 0.5, &buffer);
        if (status != 0) throwGeometryError("BrepToVolume3 OCCT tessellation failed", "BrepToVolume3 OCCT 离散化失败", status);
        OcctBufferGuard guard{&buffer};
        const auto vdb = detail::meshToVolumeVdb(
            buffer.positions_xyz, buffer.vertex_count,
            buffer.triangle_indices, buffer.triangle_count,
            current.scalar,
            current.volumeFieldKind == VolumeFieldKind::LevelSet ? detail::VdbFieldKind::LevelSet : detail::VdbFieldKind::Fog,
            3.0, 3.0);
        current.output = assets_.addVolume3(
            vdb.width, vdb.height, vdb.depth,
            {vdb.boundsMin[0], vdb.boundsMin[1], vdb.boundsMin[2]},
            {vdb.boundsMax[0], vdb.boundsMax[1], vdb.boundsMax[2]},
            vdb.voxelSize,
            vdb.kind == detail::VdbFieldKind::LevelSet ? VolumeFieldKind::LevelSet : VolumeFieldKind::Fog,
            vdb.density.data(), nullptr, nullptr, current.id);
        break;
    }
    case GeometryNodeKind::SvgX2d: {
        current.output = assets_.addSvgX(current.svgxDoc, current.id);
        break;
    }
    case GeometryNodeKind::SvgXWrite2d: {
        const auto& srcDoc = assets_.svgx(outputOf(current.inputs[0]));
        current.output = assets_.addSvgX(
            stucanvas::svgx::applySvgXWriteAnimation(srcDoc, current.scalar, current.svgxWriteConfig),
            current.id);
        break;
    }
    case GeometryNodeKind::SvgXWarp2d: {
        const auto& srcDoc = assets_.svgx(outputOf(current.inputs[0]));
        current.output = assets_.addSvgX(
            stucanvas::svgx::applySvgXWarp(srcDoc, current.svgxWarpConfig),
            current.id);
        break;
    }
    case GeometryNodeKind::SvgXLocalWarp2d: {
        const auto& srcDoc = assets_.svgx(outputOf(current.inputs[0]));
        current.output = assets_.addSvgX(
            stucanvas::svgx::applySvgXLocalWarp(srcDoc, current.svgxLocalWarpConfig),
            current.id);
        break;
    }
    case GeometryNodeKind::SvgXBoolean2d: {
        const auto& docA = assets_.svgx(outputOf(current.inputs[0]));
        const auto& docB = assets_.svgx(outputOf(current.inputs[1]));
        current.output = assets_.addSvgX(
            stucanvas::svgx::applySvgXBoolean(docA, docB, current.svgxBooleanOp),
            current.id);
        break;
    }
    case GeometryNodeKind::SvgXCut2d: {
        const auto& srcDoc = assets_.svgx(outputOf(current.inputs[0]));
        if (current.inputCount == 2) {
            const auto& cutterDoc = assets_.svgx(outputOf(current.inputs[1]));
            current.output = assets_.addSvgX(
                stucanvas::svgx::applySvgXCutByDocument(srcDoc, cutterDoc, current.svgxCutConfig.side),
                current.id);
        } else {
            current.output = assets_.addSvgX(
                stucanvas::svgx::applySvgXCut(srcDoc, current.svgxCutConfig),
                current.id);
        }
        break;
    }
    case GeometryNodeKind::SvgXMorph2d: {
        const auto& docA = assets_.svgx(outputOf(current.inputs[0]));
        const auto& docB = assets_.svgx(outputOf(current.inputs[1]));
        current.output = assets_.addSvgX(
            stucanvas::svgx::applySvgXMorph(docA, docB, current.svgxMorphConfig),
            current.id);
        break;
    }
    case GeometryNodeKind::SvgXFeatureMorph2d: {
        const auto& docA = assets_.svgx(outputOf(current.inputs[0]));
        const auto& docB = assets_.svgx(outputOf(current.inputs[1]));
        current.output = assets_.addSvgX(
            stucanvas::svgx::applySvgXFeatureMorph(docA, docB, current.svgxFeatureMorphConfig),
            current.id);
        break;
    }
    case GeometryNodeKind::SvgXToLineSegments2d: {
        const auto& srcDoc = assets_.svgx(outputOf(current.inputs[0]));
        const auto flat = stucanvas::svgx::extractSvgXContours(srcDoc, current.integerParameter);
        std::vector<Segment2d> segs;
        for (std::size_t r = 0; r < flat.contours.size(); ++r) {
            const auto& ring = flat.contours[r];
            const bool isClosed = (r < flat.closed.size()) ? flat.closed[r] : false;
            for (std::size_t i = 0; i + 1U < ring.size(); ++i) {
                segs.push_back(Segment2d{{ring[i][0], ring[i][1]}, {ring[i + 1U][0], ring[i + 1U][1]}});
            }
            if (isClosed && ring.size() >= 2U) {
                segs.push_back(Segment2d{{ring.back()[0], ring.back()[1]}, {ring.front()[0], ring.front()[1]}});
            }
        }
        current.output = assets_.addLineSegments2(segs.data(), segs.size(), current.id);
        break;
    }
    case GeometryNodeKind::SvgXToPointCloud2d: {
        const auto& srcDoc = assets_.svgx(outputOf(current.inputs[0]));
        const auto flat = stucanvas::svgx::extractSvgXContours(srcDoc, current.integerParameter);
        std::vector<Point2d> pts;
        for (const auto& ring : flat.contours) {
            for (const auto& p : ring) {
                pts.push_back(Point2d{p[0], p[1]});
            }
        }
        current.output = assets_.addPointCloud2(pts.data(), pts.size(), current.id);
        break;
    }
    case GeometryNodeKind::SvgXToMesh2d: {
        const auto& srcDoc = assets_.svgx(outputOf(current.inputs[0]));
        const auto flat = stucanvas::svgx::extractSvgXContours(srcDoc, current.integerParameter, true);
        std::vector<double> xy;
        std::vector<std::uint32_t> ringCounts;
        std::vector<std::uint32_t> pathRingCounts;
        std::vector<std::uint8_t> pathFillRules;
        std::size_t ringCursor = 0;
        for (std::size_t pIdx = 0; pIdx < flat.pathRingCounts.size(); ++pIdx) {
            const std::uint32_t rawRCount = flat.pathRingCounts[pIdx];
            std::uint32_t validRCount = 0;
            for (std::uint32_t r = 0; r < rawRCount && ringCursor < flat.contours.size(); ++r, ++ringCursor) {
                const auto& ring = flat.contours[ringCursor];
                if (ring.size() < 3U) continue;
                ringCounts.push_back(static_cast<std::uint32_t>(ring.size()));
                for (const auto& p : ring) {
                    xy.push_back(p[0]);
                    xy.push_back(p[1]);
                }
                ++validRCount;
            }
            if (validRCount > 0U) {
                pathRingCounts.push_back(validRCount);
                pathFillRules.push_back(pIdx < flat.pathFillRules.size() ? flat.pathFillRules[pIdx] : 0U);
            }
        }
        if (pathRingCounts.empty()) {
            current.output = assets_.addMesh2(nullptr, 0U, nullptr, 0U, current.id);
            break;
        }
        ScMeshBuffer buf{};
        ManifoldBufferGuard guard{&buf};
        if (sc_manifold_triangulate_svgx_paths2(
                xy.data(), ringCounts.data(), pathRingCounts.data(), pathFillRules.data(),
                static_cast<std::uint32_t>(pathRingCounts.size()), &buf) != 0) {
            throw std::runtime_error("SvgXToMesh2d: Manifold triangulation failed");
        }
        std::vector<Point2d> pos2(buf.vertex_count);
        for (std::uint64_t i = 0; i < buf.vertex_count; ++i) {
            pos2[i] = Point2d{buf.positions_xyz[i * 3U + 0U], buf.positions_xyz[i * 3U + 1U]};
        }
        current.output = assets_.addMesh2(pos2.data(), buf.vertex_count,
                                          buf.triangle_indices, buf.triangle_count, current.id);
        break;
    }
    case GeometryNodeKind::SvgXToMesh3d: {
        const auto& srcDoc = assets_.svgx(outputOf(current.inputs[0]));
        const auto flat = stucanvas::svgx::extractSvgXContours(srcDoc, current.integerParameter, true);
        std::vector<double> xy;
        std::vector<std::uint32_t> ringCounts;
        std::vector<std::uint32_t> pathRingCounts;
        std::vector<std::uint8_t> pathFillRules;
        std::size_t ringCursor = 0;
        for (std::size_t pIdx = 0; pIdx < flat.pathRingCounts.size(); ++pIdx) {
            const std::uint32_t rawRCount = flat.pathRingCounts[pIdx];
            std::uint32_t validRCount = 0;
            for (std::uint32_t r = 0; r < rawRCount && ringCursor < flat.contours.size(); ++r, ++ringCursor) {
                const auto& ring = flat.contours[ringCursor];
                if (ring.size() < 3U) continue;
                ringCounts.push_back(static_cast<std::uint32_t>(ring.size()));
                for (const auto& p : ring) {
                    xy.push_back(p[0]);
                    xy.push_back(p[1]);
                }
                ++validRCount;
            }
            if (validRCount > 0U) {
                pathRingCounts.push_back(validRCount);
                pathFillRules.push_back(pIdx < flat.pathFillRules.size() ? flat.pathFillRules[pIdx] : 0U);
            }
        }
        if (pathRingCounts.empty()) {
            throw std::runtime_error("SvgXToMesh3d: no closed polygon contours with >= 3 vertices");
        }
        ScMeshBuffer buf{};
        if (sc_manifold_extrude_svgx_paths2(
                xy.data(), ringCounts.data(), pathRingCounts.data(), pathFillRules.data(),
                static_cast<std::uint32_t>(pathRingCounts.size()),
                current.scalar, std::max<std::uint32_t>(1U, current.plotDomain.uSamples),
                static_cast<std::uint8_t>(current.plotDomain.vSamples != 0U ? 1U : 0U), &buf) != 0) {
            throw std::runtime_error("SvgXToMesh3d: Manifold extrusion failed");
        }
        current.output = assets_.addMesh3(buf.positions_xyz, buf.vertex_count,
                                          buf.triangle_indices, buf.triangle_count, current.id);
        sc_manifold_ops_release_mesh(&buf);
        break;
    }
    case GeometryNodeKind::Geometry2dToSvgX: {
        const AssetId srcId = outputOf(current.inputs[0]);
        const AssetKind srcKind = assets_.record(srcId).kind;
        stucanvas::svgx::SvgXFlattenedContours flat;
        double maxX = 0.0, maxY = 0.0;
        auto trackPt = [&](Point2d p) {
            maxX = std::max(maxX, p.x);
            maxY = std::max(maxY, p.y);
        };
        if (srcKind == AssetKind::PointCloud2d) {
            const auto& pc = assets_.pointCloud2(srcId);
            const Point2d* pts = assets_.pointCloud2Points(pc);
            double minX = 0.0, minY = 0.0;
            if (pc.count > 0 && pts != nullptr) {
                minX = maxX = pts[0].x;
                minY = maxY = pts[0].y;
                for (std::uint32_t i = 1; i < pc.count; ++i) {
                    minX = std::min(minX, pts[i].x);
                    minY = std::min(minY, pts[i].y);
                    maxX = std::max(maxX, pts[i].x);
                    maxY = std::max(maxY, pts[i].y);
                }
            }
            const double span = std::max(maxX - minX, maxY - minY);
            const double dotR = (span > 1e-9) ? (0.0045 * span) : 0.02;
            constexpr double kSqrt2_2 = 0.7071067811865476;

            stucanvas::svgx::SvgXDocument pcDoc{};
            pcDoc.width = (current.scalar > 0.0) ? current.scalar : std::max(1.0, maxX + dotR);
            pcDoc.height = (current.scalar2 > 0.0) ? current.scalar2 : std::max(1.0, maxY + dotR);
            stucanvas::svgx::SvgXGroup rootGrp{};
            rootGrp.children.reserve(pc.count);
            for (std::uint32_t i = 0; i < pc.count; ++i) {
                const double cx = pts[i].x;
                const double cy = pts[i].y;
                stucanvas::svgx::SvgXPath dot{};
                dot.visible = true;
                dot.fill.present = true;
                dot.fill.paint.kind = stucanvas::svgx::SvgXPaintKind::Color;
                dot.fill.paint.color = stucanvas::svgx::SvgXColor{20, 20, 20, 255};
                dot.stroke.present = false;
                dot.segments = {
                    {stucanvas::svgx::SvgXPathVerb::MoveTo, cx + dotR, cy},
                    {stucanvas::svgx::SvgXPathVerb::ConicTo, cx + dotR, cy + dotR, cx, cy + dotR, 0.0, 0.0, kSqrt2_2},
                    {stucanvas::svgx::SvgXPathVerb::ConicTo, cx - dotR, cy + dotR, cx - dotR, cy, 0.0, 0.0, kSqrt2_2},
                    {stucanvas::svgx::SvgXPathVerb::ConicTo, cx - dotR, cy - dotR, cx, cy - dotR, 0.0, 0.0, kSqrt2_2},
                    {stucanvas::svgx::SvgXPathVerb::ConicTo, cx + dotR, cy - dotR, cx + dotR, cy, 0.0, 0.0, kSqrt2_2},
                    {stucanvas::svgx::SvgXPathVerb::Close},
                };
                stucanvas::svgx::SvgXNode dn{};
                dn.payload = std::move(dot);
                rootGrp.children.push_back(std::move(dn));
            }
            pcDoc.root.payload = std::move(rootGrp);
            current.output = assets_.addSvgX(std::move(pcDoc), current.id);
            break;
        } else if (srcKind == AssetKind::LineSegments2d) {
            const auto& ls = assets_.lineSegments2(srcId);
            const Segment2d* segs = assets_.lineSegments2Data(ls);
            for (std::uint32_t i = 0; i < ls.count; ++i) {
                trackPt(segs[i].a);
                trackPt(segs[i].b);
                flat.contours.push_back({{segs[i].a.x, segs[i].a.y}, {segs[i].b.x, segs[i].b.y}});
                flat.closed.push_back(false);
            }
        } else if (srcKind == AssetKind::Mesh2d) {
            const auto& m2 = assets_.mesh2(srcId);
            const Point2d* pos = assets_.mesh2Positions(m2);
            const std::uint32_t* idx = assets_.mesh2Indices(m2);
            for (std::uint32_t tIdx = 0; tIdx < m2.triangleCount; ++tIdx) {
                const Point2d a = pos[idx[tIdx * 3U + 0U]];
                const Point2d b = pos[idx[tIdx * 3U + 1U]];
                const Point2d c = pos[idx[tIdx * 3U + 2U]];
                trackPt(a); trackPt(b); trackPt(c);
                flat.contours.push_back({{a.x, a.y}, {b.x, b.y}, {c.x, c.y}});
                flat.closed.push_back(true);
            }
        } else if (srcKind == AssetKind::Segment2d) {
            const auto& s = assets_.segment2(srcId);
            trackPt(s.a); trackPt(s.b);
            flat.contours.push_back({{s.a.x, s.a.y}, {s.b.x, s.b.y}});
            flat.closed.push_back(false);
        } else if (srcKind == AssetKind::Triangle2d) {
            const auto& tri = assets_.triangle2(srcId);
            trackPt(tri.a); trackPt(tri.b); trackPt(tri.c);
            flat.contours.push_back({{tri.a.x, tri.a.y}, {tri.b.x, tri.b.y}, {tri.c.x, tri.c.y}});
            flat.closed.push_back(true);
        } else if (srcKind == AssetKind::Rectangle2d) {
            const auto& r = assets_.rectangle2(srcId);
            trackPt(r.minimum); trackPt(r.maximum);
            flat.contours.push_back({{r.minimum.x, r.minimum.y}, {r.maximum.x, r.minimum.y},
                                     {r.maximum.x, r.maximum.y}, {r.minimum.x, r.maximum.y}});
            flat.closed.push_back(true);
        } else if (srcKind == AssetKind::Circle2d) {
            const auto& c = assets_.circle2(srcId);
            const std::uint32_t n = std::max<std::uint32_t>(8U, current.integerParameter);
            std::vector<std::array<double, 2>> ring;
            ring.reserve(n);
            for (std::uint32_t i = 0; i < n; ++i) {
                const double ang = 2.0 * 3.14159265358979323846 * static_cast<double>(i) / static_cast<double>(n);
                const Point2d p{c.center.x + c.radius * std::cos(ang), c.center.y + c.radius * std::sin(ang)};
                trackPt(p);
                ring.push_back({p.x, p.y});
            }
            flat.contours.push_back(std::move(ring));
            flat.closed.push_back(true);
        } else if (srcKind == AssetKind::Arc2d) {
            const auto& a = assets_.arc2(srcId);
            const std::uint32_t n = std::max<std::uint32_t>(4U, current.integerParameter);
            std::vector<std::array<double, 2>> ring;
            ring.reserve(n + 1U);
            for (std::uint32_t i = 0; i <= n; ++i) {
                const double u = static_cast<double>(i) / static_cast<double>(n);
                const double ang = a.startAngleRad + u * (a.endAngleRad - a.startAngleRad);
                const Point2d p{a.center.x + a.radius * std::cos(ang), a.center.y + a.radius * std::sin(ang)};
                trackPt(p);
                ring.push_back({p.x, p.y});
            }
            flat.contours.push_back(std::move(ring));
            flat.closed.push_back(false);
        }
        flat.width = current.scalar > 0.0 ? current.scalar : std::max(100.0, maxX + 10.0);
        flat.height = current.scalar2 > 0.0 ? current.scalar2 : std::max(100.0, maxY + 10.0);
        current.output = assets_.addSvgX(stucanvas::svgx::createSvgXFromContours(flat), current.id);
        break;
    }
    }
    if (current.outputTag != AssetKind::Empty && current.output.slot != 0) {
        const auto actualTag = assets_.record(current.output).kind;
        if (actualTag != current.outputTag) {
            throwGeometryTypeError("GeoArtDag::evaluateNode", assetKindName(current.outputTag), actualTag, current.id);
        }
    }
    current.dirty = false;
}

void GeoArtDag::requireFinite(double value, const char* message) {
    if (!std::isfinite(value)) throw std::invalid_argument(message);
}
void GeoArtDag::requirePositive(double value, const char* message) {
    if (!std::isfinite(value) || value <= 0.0) throw std::invalid_argument(message);
}
void GeoArtDag::requireNonNegative(double value, const char* message) {
    if (!std::isfinite(value) || value < 0.0) throw std::invalid_argument(message);
}
void GeoArtDag::requireFinite(Point2d p) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y))
        throw std::invalid_argument("coordinates must be finite");
}
void GeoArtDag::requireFinite(Point3d p) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
        throw std::invalid_argument("coordinates must be finite");
}
void GeoArtDag::validateMeshInput(const double* xyz, std::uint64_t vertices,
                                      const std::uint32_t* indices, std::uint64_t triangles) {
    if (vertices > UINT32_MAX || triangles > UINT32_MAX / 3)
        throw std::length_error("mesh exceeds supported index range");
    if ((vertices && !xyz) || (triangles && !indices)) throw std::invalid_argument("null mesh buffer");
    for (std::uint64_t i = 0; i < vertices * 3; ++i)
        if (!std::isfinite(xyz[i])) throw std::invalid_argument("mesh coordinates must be finite");
    for (std::uint64_t i = 0; i < triangles * 3; ++i)
        if (indices[i] >= vertices) throw std::out_of_range("mesh index out of range");
}
void GeoArtDag::publishBrep(GeometryNode& current, std::uint32_t shape, double tolerance) const {
    ShapeGuard guard{shape};
    current.output = assets_.addBrep3(shape, current.id, tolerance);
    guard.value = 0;
}

GeometryNode GeoArtDag::makeNode(GeometryNodeKind kind) const {
    GeometryNode item;
    item.kind = kind;
    item.outputTag = outputKind(kind);
    return item;
}
std::uint32_t GeoArtDag::append(GeometryNode item) {
    if (nodes_.size() > UINT32_MAX) throw std::length_error("geometry node id overflow");
    item.id = static_cast<std::uint32_t>(nodes_.size());
    nodes_.push_back(std::move(item));
    return nodes_.back().id;
}
std::uint32_t GeoArtDag::createBinary(GeometryNodeKind kind, std::uint32_t a, std::uint32_t b) {
    auto item = makeNode(kind); item.inputCount = 2; item.inputs = {a, b, 0}; return append(std::move(item));
}
std::uint32_t GeoArtDag::createTernary(GeometryNodeKind kind, std::uint32_t a, std::uint32_t b, std::uint32_t c) {
    auto item = makeNode(kind); item.inputCount = 3; item.inputs = {a, b, c}; return append(std::move(item));
}
GeometryNode& GeoArtDag::mutableNode(std::uint32_t id) const {
    if (id == 0 || id >= nodes_.size()) throw std::out_of_range("unknown geometry node");
    return nodes_[id];
}

void GeoArtDag::evaluate() const {
    const std::size_t n = nodes_.size();
    if (n <= 1) return;
    std::vector<std::uint32_t> allTargets;
    allTargets.reserve(n - 1);
    for (std::size_t i = 1; i < n; ++i) {
        if (nodes_[i].dirty) {
            allTargets.push_back(static_cast<std::uint32_t>(i));
        }
    }
    if (!allTargets.empty()) {
        evaluateTargets(allTargets);
    }
}

void GeoArtDag::evaluateTargets(const std::vector<std::uint32_t>& targets) const {
    std::lock_guard<std::mutex> evalLock(evalMutex_);
    const std::size_t n = nodes_.size();
    if (n <= 1 || targets.empty()) return;

    // Reuse scratch buffers to avoid per-frame O(N) heap allocations
    auto& inSubgraph = scratch_.inSubgraph;
    auto& inDegree = scratch_.inDegree;
    auto& dependents = scratch_.dependents;
    auto& stack = scratch_.stack;
    auto& wavefront = scratch_.wavefront;
    auto& nextWavefront = scratch_.nextWavefront;

    inSubgraph.assign(n, 0);
    inDegree.assign(n, 0);
    if (dependents.size() < n) dependents.resize(n);
    stack.clear();
    wavefront.clear();
    nextWavefront.clear();

    // 1. Collect reachable subgraph from requested targets
    for (const std::uint32_t t : targets) {
        if (t > 0 && t < n && !inSubgraph[t]) {
            inSubgraph[t] = 1;
            stack.push_back(t);
        }
    }
    while (!stack.empty()) {
        const std::uint32_t id = stack.back();
        stack.pop_back();
        const auto& node = nodes_[id];
        for (std::size_t k = 0; k < node.inputCount; ++k) {
            const std::uint32_t dep = node.inputs[k];
            if (dep > 0 && dep < n && !inSubgraph[dep]) {
                inSubgraph[dep] = 1;
                stack.push_back(dep);
            }
        }
    }

    // 2. Propagate dirty flags forward within reachable subgraph and build Kahn in-degrees
    bool anyDirty = false;
    for (std::size_t id = 1; id < n; ++id) {
        if (!inSubgraph[id]) continue;
        dependents[id].clear();
        auto& node = nodes_[id];
        if (!node.dirty) {
            for (std::size_t k = 0; k < node.inputCount; ++k) {
                if (node.inputs[k] != 0 && nodes_[node.inputs[k]].dirty) {
                    node.dirty = true;
                    break;
                }
            }
        }
        if (!node.dirty) continue;
        anyDirty = true;
        for (std::size_t k = 0; k < node.inputCount; ++k) {
            const std::uint32_t dep = node.inputs[k];
            if (dep != 0 && nodes_[dep].dirty) {
                ++inDegree[id];
                dependents[dep].push_back(static_cast<std::uint32_t>(id));
            }
        }
    }
    if (!anyDirty) return;

    // 3. Kahn wavefront queue + TBB parallel evaluation for independent mesh & compute nodes
    for (std::size_t id = 1; id < n; ++id) {
        if (inSubgraph[id] && nodes_[id].dirty && inDegree[id] == 0) {
            wavefront.push_back(static_cast<std::uint32_t>(id));
        }
    }

    struct ParallelSlot {
        ScMeshBuffer meshBuf{};
        bool isCgal{false};
        bool hasMesh{false};
        std::vector<Point2d> pts2{};
        bool hasPts2{false};
        std::vector<Point3d> pts3{};
        bool hasPts3{false};
        int status{0};
    };

    struct BatchParallelGuard {
        std::vector<ParallelSlot>& slots;
        ~BatchParallelGuard() {
            for (auto& s : slots) {
                if (s.hasMesh && (s.meshBuf.positions_xyz != nullptr || s.meshBuf.triangle_indices != nullptr)) {
                    if (s.isCgal) {
                        CgalBufferGuard cg{&s.meshBuf};
                    } else {
                        ManifoldBufferGuard mg{&s.meshBuf};
                    }
                }
            }
        }
    };

    auto isParallelCapable = [](GeometryNodeKind k) noexcept {
        return k == GeometryNodeKind::BoxMesh3 ||
               k == GeometryNodeKind::CylinderMesh3 ||
               k == GeometryNodeKind::SphereMesh3 ||
               k == GeometryNodeKind::ExtrudePolygon2Mesh3 ||
               k == GeometryNodeKind::SmoothRefineMesh3 ||
               k == GeometryNodeKind::Remesh3 ||
               k == GeometryNodeKind::BooleanMesh3 ||
               k == GeometryNodeKind::ImplicitPlot2 ||
               k == GeometryNodeKind::ImplicitPlot3 ||
               k == GeometryNodeKind::ParametricPlot2 ||
               k == GeometryNodeKind::ParametricPlot3;
    };

    while (!wavefront.empty()) {
        if (wavefront.size() > 1) {
            std::vector<ParallelSlot> slots(wavefront.size());
            BatchParallelGuard batchGuard{slots};

            oneapi::tbb::parallel_for(std::size_t{0}, wavefront.size(), [&](std::size_t idx) {
                const auto& cur = nodes_[wavefront[idx]];
                if (!isParallelCapable(cur.kind)) return;
                auto& s = slots[idx];
                switch (cur.kind) {
                case GeometryNodeKind::BoxMesh3:
                    s.status = sc_manifold_primitive_cube(cur.point3.x, cur.point3.y, cur.point3.z,
                                                          static_cast<std::uint8_t>(cur.integerParameter != 0), &s.meshBuf);
                    s.hasMesh = true;
                    break;
                case GeometryNodeKind::CylinderMesh3:
                    s.status = sc_manifold_primitive_cylinder(cur.scalar, cur.scalar2, cur.scalar3,
                                                              static_cast<std::int32_t>(cur.integerParameter),
                                                              static_cast<std::uint8_t>(cur.boxMaximum.x != 0.0), &s.meshBuf);
                    if (s.status == 0) reorientZAxisBuffer(s.meshBuf, cur.axisParameter);
                    s.hasMesh = true;
                    break;
                case GeometryNodeKind::SphereMesh3:
                    s.status = sc_manifold_primitive_sphere(cur.scalar, static_cast<std::int32_t>(cur.integerParameter), &s.meshBuf);
                    s.hasMesh = true;
                    break;
                case GeometryNodeKind::ExtrudePolygon2Mesh3: {
                    std::vector<double> xy;
                    xy.reserve(cur.polygonA.size() * 2U);
                    for (const auto& p : cur.polygonA) {
                        xy.push_back(p.x);
                        xy.push_back(p.y);
                    }
                    s.status = sc_manifold_extrude_polygon2(
                        xy.data(), cur.polygonA.size(), cur.scalar,
                        static_cast<std::uint8_t>(cur.integerParameter & 1U), &s.meshBuf);
                    s.hasMesh = true;
                    break;
                }
                case GeometryNodeKind::SmoothRefineMesh3: {
                    const auto& mesh = assets_.mesh3(outputOf(cur.inputs[0]));
                    s.status = sc_manifold_smooth_refine_mesh3(
                        assets_.mesh3Positions(mesh), mesh.positionCount,
                        assets_.mesh3Indices(mesh), mesh.triangleCount,
                        cur.scalar, cur.scalar2, static_cast<std::int32_t>(cur.integerParameter), &s.meshBuf);
                    s.hasMesh = true;
                    break;
                }
                case GeometryNodeKind::Remesh3: {
                    const auto& mesh = assets_.mesh3(outputOf(cur.inputs[0]));
                    s.status = sc_cgal_remesh_mesh3(
                        assets_.mesh3Positions(mesh), mesh.positionCount,
                        assets_.mesh3Indices(mesh), mesh.triangleCount,
                        cur.scalar, cur.integerParameter, &s.meshBuf);
                    s.isCgal = true;
                    s.hasMesh = true;
                    break;
                }
                case GeometryNodeKind::BooleanMesh3: {
                    const auto& a = assets_.mesh3(outputOf(cur.inputs[0]));
                    const auto& b = assets_.mesh3(outputOf(cur.inputs[1]));
                    if (cur.meshBooleanMode == MeshBooleanMode::RobustCGAL) {
                        s.status = sc_cgal_epeck_boolean_mesh3(
                            assets_.mesh3Positions(a), a.positionCount, assets_.mesh3Indices(a), a.triangleCount,
                            assets_.mesh3Positions(b), b.positionCount, assets_.mesh3Indices(b), b.triangleCount,
                            static_cast<std::uint8_t>(cur.booleanOperation), &s.meshBuf);
                        s.isCgal = true;
                    } else {
                        s.status = sc_manifold_fast_boolean_mesh3(
                            assets_.mesh3Positions(a), a.positionCount, assets_.mesh3Indices(a), a.triangleCount,
                            assets_.mesh3Positions(b), b.positionCount, assets_.mesh3Indices(b), b.triangleCount,
                            static_cast<std::uint8_t>(cur.booleanOperation), &s.meshBuf);
                    }
                    s.hasMesh = true;
                    break;
                }
                case GeometryNodeKind::ImplicitPlot2: {
                    std::vector<StuPlot::Point2D<double>> rawPts;
                    StuPlot::IntervalPlot2DDescriptor desc{};
                    desc.function = cur.implicit2Func;
                    desc.result = &rawPts;
                    desc.x_min = cur.plotDomain.xMin;
                    desc.x_max = cur.plotDomain.xMax;
                    desc.y_min = cur.plotDomain.yMin;
                    desc.y_max = cur.plotDomain.yMax;
                    desc.sampling_threshold = cur.scalar;
                    desc.max_recursion_depth = cur.integerParameter;
                    StuPlot::plot_interval_2D(desc);
                    s.pts2.reserve(rawPts.size());
                    for (const auto& p : rawPts) s.pts2.push_back(Point2d{p.x, p.y});
                    s.hasPts2 = true;
                    break;
                }
                case GeometryNodeKind::ParametricPlot2: {
                    std::vector<StuPlot::Point2D<double>> rawPts;
                    StuPlot::ParametricPlot2DDescriptor desc{};
                    desc.x_func = cur.param2XFunc;
                    desc.y_func = cur.param2YFunc;
                    desc.result = &rawPts;
                    desc.t_min = cur.plotDomain.uMin;
                    desc.t_max = cur.plotDomain.uMax;
                    desc.x_min = cur.plotDomain.xMin;
                    desc.x_max = cur.plotDomain.xMax;
                    desc.y_min = cur.plotDomain.yMin;
                    desc.y_max = cur.plotDomain.yMax;
                    desc.point_spacing = cur.scalar;
                    desc.max_recursion_depth = cur.integerParameter;
                    StuPlot::plot_parametric_2D(desc);
                    s.pts2.reserve(rawPts.size());
                    for (const auto& p : rawPts) s.pts2.push_back(Point2d{p.x, p.y});
                    s.hasPts2 = true;
                    break;
                }
                case GeometryNodeKind::ImplicitPlot3: {
                    std::vector<StuPlot::Point3D<double>> rawPts;
                    StuPlot::IntervalPlot3DDescriptor desc{};
                    desc.function = cur.implicit3Func;
                    desc.result = &rawPts;
                    desc.x_min = cur.plotDomain.xMin;
                    desc.x_max = cur.plotDomain.xMax;
                    desc.y_min = cur.plotDomain.yMin;
                    desc.y_max = cur.plotDomain.yMax;
                    desc.z_min = cur.plotDomain.zMin;
                    desc.z_max = cur.plotDomain.zMax;
                    desc.sampling_threshold = cur.scalar;
                    desc.max_recursion_depth = cur.integerParameter;
                    StuPlot::plot_interval_3D(desc);
                    s.pts3.reserve(rawPts.size());
                    for (const auto& p : rawPts) s.pts3.push_back(Point3d{p.x, p.y, p.z});
                    s.hasPts3 = true;
                    break;
                }
                case GeometryNodeKind::ParametricPlot3: {
                    std::vector<StuPlot::Point3D<double>> rawPts;
                    StuPlot::ParametricPlot3DDescriptor desc{};
                    desc.x_func = cur.param3XFunc;
                    desc.y_func = cur.param3YFunc;
                    desc.z_func = cur.param3ZFunc;
                    desc.result = &rawPts;
                    desc.u_min = cur.plotDomain.uMin;
                    desc.u_max = cur.plotDomain.uMax;
                    desc.v_min = cur.plotDomain.vMin;
                    desc.v_max = cur.plotDomain.vMax;
                    desc.x_min = cur.plotDomain.xMin;
                    desc.x_max = cur.plotDomain.xMax;
                    desc.y_min = cur.plotDomain.yMin;
                    desc.y_max = cur.plotDomain.yMax;
                    desc.z_min = cur.plotDomain.zMin;
                    desc.z_max = cur.plotDomain.zMax;
                    desc.point_spacing = cur.scalar;
                    desc.max_recursion_depth = cur.integerParameter;
                    StuPlot::plot_parametric_3D(desc);
                    s.pts3.reserve(rawPts.size());
                    for (const auto& p : rawPts) s.pts3.push_back(Point3d{p.x, p.y, p.z});
                    s.hasPts3 = true;
                    break;
                }
                default:
                    return;
                }
            });

            for (std::size_t idx = 0; idx < wavefront.size(); ++idx) {
                const std::uint32_t id = wavefront[idx];
                auto& s = slots[idx];
                if (s.hasMesh) {
                    if (s.status != 0) {
                        throwGeometryError("Parallel mesh evaluation failed",
                                           "并行网格解算失败", s.status,
                                           "Check mesh operands and parameters.", "请检查网格操作数与参数。");
                    }
                    auto& cur = nodes_[id];
                    if (s.isCgal) {
                        publishCgalMesh(assets_, cur, s.meshBuf);
                    } else {
                        publishManifoldMesh(assets_, cur, s.meshBuf);
                    }
                    s.meshBuf = ScMeshBuffer{};
                    cur.dirty = false;
                } else if (s.hasPts2) {
                    auto& cur = nodes_[id];
                    cur.output = assets_.addPointCloud2(s.pts2.data(), s.pts2.size(), cur.id);
                    cur.dirty = false;
                } else if (s.hasPts3) {
                    auto& cur = nodes_[id];
                    cur.output = assets_.addPointCloud3(s.pts3.data(), s.pts3.size(), cur.id);
                    cur.dirty = false;
                } else {
                    evaluateNode(id);
                }
            }
        } else {
            evaluateNode(wavefront[0]);
        }

        nextWavefront.clear();
        for (const std::uint32_t u : wavefront) {
            for (const std::uint32_t v : dependents[u]) {
                if (--inDegree[v] == 0) {
                    nextWavefront.push_back(v);
                }
            }
        }
        wavefront.swap(nextWavefront);
    }
}
const GeometryNode& GeoArtDag::requireNode(std::uint32_t id) const {
    if (id == 0 || id >= nodes_.size()) throw std::out_of_range("unknown geometry node");
    return nodes_[id];
}
AssetId GeoArtDag::outputOf(std::uint32_t id) const {
    const auto& item = requireNode(id);
    if (item.dirty || item.output.slot == 0) throw std::logic_error("geometry input is not evaluated");
    return item.output;
}
AssetKind GeoArtDag::outputKind(GeometryNodeKind kind) const noexcept {
    switch (kind) {
    case GeometryNodeKind::Scalar:
    case GeometryNodeKind::DistanceScalar: return AssetKind::Scalar;
    case GeometryNodeKind::Point2:
    case GeometryNodeKind::PointOnObject2:
    case GeometryNodeKind::ProjectPointOnObject2:
    case GeometryNodeKind::IntersectPoint2: return AssetKind::Point2d;
    case GeometryNodeKind::Point3:
    case GeometryNodeKind::PointOnObject3:
    case GeometryNodeKind::ProjectPointOnObject3:
    case GeometryNodeKind::IntersectPoint3: return AssetKind::Point3d;
    case GeometryNodeKind::Line2:
    case GeometryNodeKind::PerpendicularLine2:
    case GeometryNodeKind::ParallelLine2:
    case GeometryNodeKind::TangentLine2:
    case GeometryNodeKind::CommonTangentLine2: return AssetKind::Line2d;
    case GeometryNodeKind::Ray2: return AssetKind::Ray2d;
    case GeometryNodeKind::Arc2: return AssetKind::Arc2d;
    case GeometryNodeKind::Line3: return AssetKind::Line3d;
    case GeometryNodeKind::Ray3: return AssetKind::Ray3d;
    case GeometryNodeKind::Circle3: return AssetKind::Circle3d;
    case GeometryNodeKind::Arc3: return AssetKind::Arc3d;
    case GeometryNodeKind::Plane3:
    case GeometryNodeKind::TangentPlane3: return AssetKind::Plane3d;
    case GeometryNodeKind::Patch3: return AssetKind::Patch3d;
    case GeometryNodeKind::ImplicitPlot2:
    case GeometryNodeKind::ParametricPlot2: return AssetKind::PointCloud2d;
    case GeometryNodeKind::ImplicitPlot3:
    case GeometryNodeKind::ParametricPlot3: return AssetKind::PointCloud3d;
    case GeometryNodeKind::ImplicitContour2: return AssetKind::LineSegments2d;
    case GeometryNodeKind::ParametricCurve2: return AssetKind::Polyline3d;
    case GeometryNodeKind::ImplicitSurfaceMesh3:
    case GeometryNodeKind::ParametricSurfaceMesh3: return AssetKind::Mesh3d;
    case GeometryNodeKind::PlatonicMesh3:
    case GeometryNodeKind::PatchMesh3:
    case GeometryNodeKind::RawMesh3: return AssetKind::Mesh3d;
    case GeometryNodeKind::Segment2: return AssetKind::Segment2d;
    case GeometryNodeKind::Segment3: return AssetKind::Segment3d;
    case GeometryNodeKind::Triangle2: return AssetKind::Triangle2d;
    case GeometryNodeKind::Triangle3: return AssetKind::Triangle3d;
    case GeometryNodeKind::Circle2: return AssetKind::Circle2d;
    case GeometryNodeKind::Rectangle2: return AssetKind::Rectangle2d;
    case GeometryNodeKind::Triangulate2: return AssetKind::Mesh2d;
    case GeometryNodeKind::Triangulate3: return AssetKind::Mesh3d;
    case GeometryNodeKind::BoxBrep3:
    case GeometryNodeKind::SphereBrep3:
    case GeometryNodeKind::CylinderBrep3:
    case GeometryNodeKind::ConeBrep3:
    case GeometryNodeKind::TorusBrep3:
    case GeometryNodeKind::WedgeBrep3:
    case GeometryNodeKind::BooleanBrep3:
    case GeometryNodeKind::ExtrudeBrep3:
    case GeometryNodeKind::RevolveBrep3:
    case GeometryNodeKind::LoftBrep3:
    case GeometryNodeKind::SweepBrep3:
    case GeometryNodeKind::DraftBrep3:
    case GeometryNodeKind::ChamferBrep3:
    case GeometryNodeKind::FilletBrep3:
    case GeometryNodeKind::ShellBrep3:
    case GeometryNodeKind::TransformBrep3:
    case GeometryNodeKind::MirrorBrep3:
    case GeometryNodeKind::PipePathBrep3:
    case GeometryNodeKind::OffsetBrep3:
    case GeometryNodeKind::SliceBrepPlane3:
    case GeometryNodeKind::ScrewBrep3:
    case GeometryNodeKind::ExtrudePolygon2Brep3:
    case GeometryNodeKind::MorphPolygon2Brep3:
    case GeometryNodeKind::HullBrep3:
    case GeometryNodeKind::MeshToBrep3:
    case GeometryNodeKind::PlatonicBrep3:
    case GeometryNodeKind::PatchBrep3: return AssetKind::Brep3d;
    case GeometryNodeKind::TessellateBrep3:
    case GeometryNodeKind::BoxMesh3:
    case GeometryNodeKind::SphereMesh3:
    case GeometryNodeKind::CylinderMesh3:
    case GeometryNodeKind::StrutMesh3:
    case GeometryNodeKind::ConeMesh3:
    case GeometryNodeKind::TorusMesh3:
    case GeometryNodeKind::WedgeMesh3:
    case GeometryNodeKind::ScrewMesh3:
    case GeometryNodeKind::ExtrudeMesh3:
    case GeometryNodeKind::RevolveMesh3:
    case GeometryNodeKind::LoftMesh3:
    case GeometryNodeKind::SweepMesh3:
    case GeometryNodeKind::PipePathMesh3:
    case GeometryNodeKind::OffsetMesh3:
    case GeometryNodeKind::ShellMesh3:
    case GeometryNodeKind::SliceMeshPlane3:
    case GeometryNodeKind::TransformMesh3:
    case GeometryNodeKind::MirrorMesh3:
    case GeometryNodeKind::TrimMesh3:
    case GeometryNodeKind::HullMesh3:
    case GeometryNodeKind::RefineMesh3:
    case GeometryNodeKind::SmoothRefineMesh3:
    case GeometryNodeKind::Remesh3:
    case GeometryNodeKind::SmoothMesh3:
    case GeometryNodeKind::RepairMesh3:
    case GeometryNodeKind::SimplifyMesh3:
    case GeometryNodeKind::FillHolesMesh3:
    case GeometryNodeKind::KeepLargestMesh3:
    case GeometryNodeKind::SubdivideLoopMesh3:
    case GeometryNodeKind::ExtrudePolygon2Mesh3:
    case GeometryNodeKind::MorphPolygon2Mesh3:
    case GeometryNodeKind::MorphMesh3:
    case GeometryNodeKind::BooleanMesh3:
    case GeometryNodeKind::SubdivideCatmullClarkMesh3:
    case GeometryNodeKind::SubdivideDooSabinMesh3:
    case GeometryNodeKind::SubdivideSqrt3Mesh3:
    case GeometryNodeKind::DualMesh3:
    case GeometryNodeKind::PokeFacesMesh3:
    case GeometryNodeKind::BendMesh3:
    case GeometryNodeKind::TwistMesh3:
    case GeometryNodeKind::TaperMesh3:
    case GeometryNodeKind::ShearMesh3:
    case GeometryNodeKind::WaveDeformMesh3:
    case GeometryNodeKind::DisplaceNoiseMesh3:
    case GeometryNodeKind::SpherifyMesh3:
    case GeometryNodeKind::LatticeDeformMesh3:
    case GeometryNodeKind::ArrayLinearMesh3:
    case GeometryNodeKind::ArrayRadialMesh3:
    case GeometryNodeKind::ScatterOnMesh3:
    case GeometryNodeKind::WireframeMesh3:
    case GeometryNodeKind::BevelEdgesMesh3:
    case GeometryNodeKind::ExtrudeFacesMesh3:
    case GeometryNodeKind::InsetFacesMesh3:
    case GeometryNodeKind::ShrinkwrapMesh3:
    case GeometryNodeKind::FairMesh3:
    case GeometryNodeKind::VoxelizeRemeshMesh3:
    case GeometryNodeKind::FlipNormalsMesh3:
    case GeometryNodeKind::IcosphereMesh3:
    case GeometryNodeKind::GridMesh3:
    case GeometryNodeKind::GearMesh3:
    case GeometryNodeKind::SuperellipsoidMesh3:
    case GeometryNodeKind::MobiusStripMesh3:
    case GeometryNodeKind::MergeMeshes3:
    case GeometryNodeKind::InflateMesh3:
    case GeometryNodeKind::SculptGrabMesh3:
    case GeometryNodeKind::SculptPinchMesh3:
    case GeometryNodeKind::FlattenRegionMesh3:
    case GeometryNodeKind::SolidifyMesh3:
    case GeometryNodeKind::WeldVerticesMesh3:
    case GeometryNodeKind::SymmetrizeMesh3:
    case GeometryNodeKind::SplitEdgesMesh3:
    case GeometryNodeKind::TriangulateSpikeMesh3:
    case GeometryNodeKind::ArrayCurveSpiralMesh3:
    case GeometryNodeKind::WarpTwistRadialMesh3:
    case GeometryNodeKind::DisplaceSinusoidalMesh3:
    case GeometryNodeKind::CapsuleMesh3:
    case GeometryNodeKind::TorusKnotMesh3:
    case GeometryNodeKind::HelixTubeMesh3:
    case GeometryNodeKind::StarPrismMesh3:
    case GeometryNodeKind::DiscretizeSurface3:
    case GeometryNodeKind::VolumeToMesh3: return AssetKind::Mesh3d;
    case GeometryNodeKind::VolumeGrid3:
    case GeometryNodeKind::VolumeSphere3:
    case GeometryNodeKind::VolumeBox3:
    case GeometryNodeKind::VolumeBoolean3:
    case GeometryNodeKind::VolumeOffset3:
    case GeometryNodeKind::VolumeSmooth3:
    case GeometryNodeKind::VolumeResample3:
    case GeometryNodeKind::VolumeSdfToFog3:
    case GeometryNodeKind::MeshToVolume3:
    case GeometryNodeKind::BrepToVolume3: return AssetKind::Volume3d;
    case GeometryNodeKind::VolumeToBrep3: return AssetKind::Brep3d;
    case GeometryNodeKind::DiscretizeCurve3: return AssetKind::Polyline3d;
    case GeometryNodeKind::SvgX2d:
    case GeometryNodeKind::SvgXWrite2d:
    case GeometryNodeKind::SvgXWarp2d:
    case GeometryNodeKind::SvgXLocalWarp2d:
    case GeometryNodeKind::SvgXBoolean2d:
    case GeometryNodeKind::SvgXCut2d:
    case GeometryNodeKind::SvgXMorph2d:
    case GeometryNodeKind::SvgXFeatureMorph2d:
    case GeometryNodeKind::Geometry2dToSvgX: return AssetKind::SvgX2d;
    case GeometryNodeKind::SvgXToLineSegments2d: return AssetKind::LineSegments2d;
    case GeometryNodeKind::SvgXToPointCloud2d: return AssetKind::PointCloud2d;
    case GeometryNodeKind::SvgXToMesh2d: return AssetKind::Mesh2d;
    case GeometryNodeKind::SvgXToMesh3d: return AssetKind::Mesh3d;
    case GeometryNodeKind::ValidateMesh3: return AssetKind::MeshValidation3d;
    case GeometryNodeKind::MeasureBrep3:
    case GeometryNodeKind::MeasureMesh3: return AssetKind::GeometryMetrics3d;
    }
    return AssetKind::Empty;
}
void GeoArtDag::requireInput(std::uint32_t id, AssetKind expected) const {
    const auto actual = outputKind(requireNode(id).kind);
    if (actual != expected) {
        throwGeometryTypeError("GeoArtDag::requireInput", assetKindName(expected), actual, id);
    }
}

void exportGeometryAsset(const GeoArtDag& graph, std::uint32_t nodeId,
                         std::string_view filePath, GeometryExportFormat format) {
    if (filePath.empty() || filePath.find('\0') != std::string_view::npos)
        throw std::invalid_argument("invalid export file path");
    graph.evaluate();
    const auto& n = graph.node(nodeId);
    if (n.dirty || n.output.slot == 0)
        throw std::logic_error("geometry node is not evaluated");
    if (format == GeometryExportFormat::Auto) {
        const auto dot = filePath.rfind('.');
        const auto slash = filePath.find_last_of("/\\");
        if (dot == std::string_view::npos || (slash != std::string_view::npos && dot < slash))
            throw std::invalid_argument("cannot infer export format without file extension");
        std::string ext;
        ext.reserve(filePath.size() - dot);
        for (const char ch : filePath.substr(dot))
            ext.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
        if (ext == ".off") format = GeometryExportFormat::Off;
        else if (ext == ".stl") format = GeometryExportFormat::Stl;
        else if (ext == ".obj") format = GeometryExportFormat::Obj;
        else if (ext == ".ply") format = GeometryExportFormat::Ply;
        else if (ext == ".brep" || ext == ".brp") format = GeometryExportFormat::Brep;
        else throw std::invalid_argument("unsupported export file extension");
    }
    const auto& rec = graph.assets().record(n.output);
    const std::string path(filePath);
    if (rec.kind == AssetKind::Mesh3d &&
        (format == GeometryExportFormat::Off || format == GeometryExportFormat::Stl ||
         format == GeometryExportFormat::Obj || format == GeometryExportFormat::Ply)) {
        const auto& mesh = graph.assets().mesh3(n.output);
        if (sc_cgal_export_mesh3(graph.assets().mesh3Positions(mesh), mesh.positionCount,
                                 graph.assets().mesh3Indices(mesh), mesh.triangleCount,
                                 path.c_str(), static_cast<std::uint8_t>(format)) != 0) {
            throw std::runtime_error("mesh export failed");
        }
        return;
    }
    if (rec.kind == AssetKind::Brep3d && format == GeometryExportFormat::Brep) {
        const auto& brep = graph.assets().brep3(n.output);
        if (sc_occt_export_brep(brep.backendShape, path.c_str()) != 0)
            throw std::runtime_error("B-rep export failed");
        return;
    }
    throw std::invalid_argument("unsupported asset kind or format for export");
}

} // namespace stucanvas::geometry
