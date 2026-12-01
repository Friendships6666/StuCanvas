module;

#include "geometry_cgal_ops.h"
#include "geometry_manifold_ops.h"
#include "geometry_occt.h"
#include "geometry_openvdb_ops.h"
#include <oneapi/tbb/parallel_for.h>
#include <stuplot/stuplot.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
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
struct ShapeGuard { std::uint32_t value; ~ShapeGuard() { if (value) sc_occt_release_shape(value); } };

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
    current.output = assets.addMesh3(buffer.positions_xyz, buffer.vertex_count,
                                     buffer.triangle_indices, buffer.triangle_count, current.id);
}

void publishCgalMesh(AssetStore& assets, GeometryNode& current, ScMeshBuffer& buffer) {
    CgalBufferGuard guard{&buffer};
    current.output = assets.addMesh3(buffer.positions_xyz, buffer.vertex_count,
                                     buffer.triangle_indices, buffer.triangle_count, current.id);
}

} // namespace

// =========================================================================
// AssetStore
// =========================================================================

AssetStore::AssetStore() {
    records_.push_back(AssetRecord{});
    nodeSlots_.emplace_back();
}

AssetStore::~AssetStore() {
    for (const auto& slot : nodeSlots_) {
        if (const auto* brep = slot.get<Brep3dRecord>(); brep != nullptr && brep->backendShape != 0) {
            sc_occt_release_shape(brep->backendShape);
        }
    }
}

void AssetStore::reserve(std::size_t assetCount) {
    records_.reserve(assetCount + 1);
    nodeSlots_.reserve(assetCount + 1);
}

void AssetStore::ensureNodeSlot(std::uint32_t node) {
    if (node == 0) {
        throw std::out_of_range("AssetStore: node id 0 is reserved");
    }
    if (node >= records_.size()) {
        records_.resize(static_cast<std::size_t>(node) + 1U);
        nodeSlots_.resize(static_cast<std::size_t>(node) + 1U);
    }
}

AssetId AssetStore::addPoint2(Point2d value, std::uint32_t node) {
    ensureNodeSlot(node);
    nodeSlots_[node].set<Point2d>(value);
    return setRecord(AssetKind::Point2d, Representation::Analytic2d, node);
}
AssetId AssetStore::addCircle2(Circle2d value, std::uint32_t node) {
    ensureNodeSlot(node);
    nodeSlots_[node].set<Circle2d>(value);
    return setRecord(AssetKind::Circle2d, Representation::Analytic2d, node);
}
AssetId AssetStore::addRectangle2(Rectangle2d value, std::uint32_t node) {
    ensureNodeSlot(node);
    nodeSlots_[node].set<Rectangle2d>(value);
    return setRecord(AssetKind::Rectangle2d, Representation::Analytic2d, node);
}
AssetId AssetStore::addPoint3(Point3d value, std::uint32_t node) {
    ensureNodeSlot(node);
    nodeSlots_[node].set<Point3d>(value);
    return setRecord(AssetKind::Point3d, Representation::Analytic3d, node);
}
AssetId AssetStore::addSegment2(Segment2d value, std::uint32_t node) {
    ensureNodeSlot(node);
    nodeSlots_[node].set<Segment2d>(value);
    return setRecord(AssetKind::Segment2d, Representation::Analytic2d, node);
}
AssetId AssetStore::addSegment3(Segment3d value, std::uint32_t node) {
    ensureNodeSlot(node);
    nodeSlots_[node].set<Segment3d>(value);
    return setRecord(AssetKind::Segment3d, Representation::Analytic3d, node);
}
AssetId AssetStore::addTriangle2(Triangle2d value, std::uint32_t node) {
    ensureNodeSlot(node);
    nodeSlots_[node].set<Triangle2d>(value);
    return setRecord(AssetKind::Triangle2d, Representation::Analytic2d, node);
}
AssetId AssetStore::addTriangle3(Triangle3d value, std::uint32_t node) {
    ensureNodeSlot(node);
    nodeSlots_[node].set<Triangle3d>(value);
    return setRecord(AssetKind::Triangle3d, Representation::Analytic3d, node);
}
AssetId AssetStore::addMesh2Triangle(Triangle2d value, std::uint32_t node) {
    const auto positionOffset = checkedSize(positions2_.size());
    const auto indexOffset = checkedSize(indices2_.size());
    positions2_.insert(positions2_.end(), {value.a, value.b, value.c});
    indices2_.insert(indices2_.end(), {0, 1, 2});
    const Mesh2dRecord mesh{positionOffset, 3, indexOffset, 1};
    const auto idx = checkedSize(meshes2_.size());
    meshes2_.push_back(mesh);
    ensureNodeSlot(node);
    records_[node] = AssetRecord{AssetKind::Mesh2d, Representation::Discrete2d, idx, node, 0};
    return AssetId{node};
}
AssetId AssetStore::addScalar(double value, std::uint32_t node) {
    ensureNodeSlot(node);
    nodeSlots_[node].set<double>(value);
    return setRecord(AssetKind::Scalar, Representation::Analytic2d, node);
}
AssetId AssetStore::addLine2(Line2d value, std::uint32_t node) {
    ensureNodeSlot(node);
    nodeSlots_[node].set<Line2d>(value);
    return setRecord(AssetKind::Line2d, Representation::Analytic2d, node);
}
AssetId AssetStore::addRay2(Ray2d value, std::uint32_t node) {
    ensureNodeSlot(node);
    nodeSlots_[node].set<Ray2d>(value);
    return setRecord(AssetKind::Ray2d, Representation::Analytic2d, node);
}
AssetId AssetStore::addArc2(Arc2d value, std::uint32_t node) {
    ensureNodeSlot(node);
    nodeSlots_[node].set<Arc2d>(value);
    return setRecord(AssetKind::Arc2d, Representation::Analytic2d, node);
}
AssetId AssetStore::addLine3(Line3d value, std::uint32_t node) {
    ensureNodeSlot(node);
    nodeSlots_[node].set<Line3d>(value);
    return setRecord(AssetKind::Line3d, Representation::Analytic3d, node);
}
AssetId AssetStore::addRay3(Ray3d value, std::uint32_t node) {
    ensureNodeSlot(node);
    nodeSlots_[node].set<Ray3d>(value);
    return setRecord(AssetKind::Ray3d, Representation::Analytic3d, node);
}
AssetId AssetStore::addCircle3(Circle3d value, std::uint32_t node) {
    ensureNodeSlot(node);
    nodeSlots_[node].set<Circle3d>(value);
    return setRecord(AssetKind::Circle3d, Representation::Analytic3d, node);
}
AssetId AssetStore::addArc3(Arc3d value, std::uint32_t node) {
    ensureNodeSlot(node);
    nodeSlots_[node].set<Arc3d>(value);
    return setRecord(AssetKind::Arc3d, Representation::Analytic3d, node);
}
AssetId AssetStore::addPlane3(Plane3d value, std::uint32_t node) {
    ensureNodeSlot(node);
    nodeSlots_[node].set<Plane3d>(value);
    return setRecord(AssetKind::Plane3d, Representation::Analytic3d, node);
}
AssetId AssetStore::addPatch3(Patch3d value, std::uint32_t node) {
    ensureNodeSlot(node);
    nodeSlots_[node].set<Patch3d>(value);
    return setRecord(AssetKind::Patch3d, Representation::Analytic3d, node);
}
AssetId AssetStore::addBrep3(std::uint32_t backendShape, std::uint32_t node, double tolerance) {
    ensureNodeSlot(node);
    if (auto* existing = nodeSlots_[node].get<Brep3dRecord>(); existing != nullptr) {
        if (existing->backendShape != 0 && existing->backendShape != backendShape) {
            sc_occt_release_shape(existing->backendShape);
        }
    }
    nodeSlots_[node].set<Brep3dRecord>(Brep3dRecord{backendShape, tolerance});
    return setRecord(AssetKind::Brep3d, Representation::Brep, node);
}
AssetId AssetStore::addValidation3(MeshValidation3d value, std::uint32_t node) {
    ensureNodeSlot(node);
    nodeSlots_[node].set<MeshValidation3d>(value);
    return setRecord(AssetKind::MeshValidation3d, Representation::Discrete3d, node);
}
AssetId AssetStore::addMetrics3(GeometryMetrics3d value, Representation rep, std::uint32_t node) {
    ensureNodeSlot(node);
    nodeSlots_[node].set<GeometryMetrics3d>(value);
    return setRecord(AssetKind::GeometryMetrics3d, rep, node);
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

    ensureNodeSlot(node);
    auto* storage = nodeSlots_[node].get<Mesh3dStorage>();
    if (storage == nullptr) {
        nodeSlots_[node].set<Mesh3dStorage>(Mesh3dStorage{});
        storage = nodeSlots_[node].get<Mesh3dStorage>();
    }
    storage->positions.clear();
    storage->indices.clear();
    if (vertexCount != 0) {
        storage->positions.assign(xyz, xyz + vertexCount * 3U);
    }
    if (triangleCount != 0) {
        storage->indices.assign(indices, indices + triangleCount * 3U);
    }
    storage->record = Mesh3dRecord{
        0U,
        static_cast<std::uint32_t>(vertexCount),
        0U,
        static_cast<std::uint32_t>(triangleCount),
        node};
    return setRecord(AssetKind::Mesh3d, Representation::Discrete3d, node);
}
AssetId AssetStore::addVolume3(std::uint32_t width, std::uint32_t height, std::uint32_t depth,
                               Point3d boundsMin, Point3d boundsMax, double voxelSize,
                               VolumeFieldKind fieldKind,
                               const float* density, const float* temperature, const float* flame,
                               std::uint32_t node) {
    if (width == 0 || height == 0 || depth == 0) {
        throw std::invalid_argument("volume3 dimensions must be positive");
    }
    const std::size_t voxelCountSz = static_cast<std::size_t>(width) * height * depth;
    if (voxelCountSz > UINT32_MAX) {
        throw std::length_error("volume3 voxel count exceeds 32-bit range");
    }
    if (density == nullptr) {
        throw std::invalid_argument("volume3 density buffer must not be null");
    }

    ensureNodeSlot(node);
    auto* storage = nodeSlots_[node].get<Volume3dStorage>();
    if (storage == nullptr) {
        nodeSlots_[node].set<Volume3dStorage>(Volume3dStorage{});
        storage = nodeSlots_[node].get<Volume3dStorage>();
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

    auto fnvMix = [](std::uint64_t h, const void* data, std::size_t bytes) noexcept {
        const auto* p = static_cast<const std::uint8_t*>(data);
        for (std::size_t i = 0; i < bytes; ++i) {
            h ^= p[i];
            h *= 1099511628211ULL;
        }
        return h;
    };
    std::uint64_t hash = 14695981039346656037ULL;
    hash = fnvMix(hash, &width, sizeof(width));
    hash = fnvMix(hash, &height, sizeof(height));
    hash = fnvMix(hash, &depth, sizeof(depth));
    hash = fnvMix(hash, &boundsMin, sizeof(boundsMin));
    hash = fnvMix(hash, &boundsMax, sizeof(boundsMax));
    hash = fnvMix(hash, &fieldKind, sizeof(fieldKind));
    hash = fnvMix(hash, density, voxelCountSz * sizeof(float));
    if (hasTemp) hash = fnvMix(hash, temperature, voxelCountSz * sizeof(float));
    if (hasFlm) hash = fnvMix(hash, flame, voxelCountSz * sizeof(float));

    storage->record = Volume3dRecord{
        width, height, depth,
        boundsMin, boundsMax,
        voxelSize, fieldKind,
        0U, 0U, 0U,
        static_cast<std::uint32_t>(voxelCountSz),
        node,
        hasTemp, hasFlm, hash};
    return setRecord(AssetKind::Volume3d, Representation::Volume, node);
}
AssetId AssetStore::addPointCloud2(const Point2d* points, std::uint64_t count, std::uint32_t node) {
    if (count > UINT32_MAX) throw std::length_error("point cloud exceeds 32-bit range");
    if (count != 0 && points == nullptr) throw std::invalid_argument("null point cloud buffer");
    ensureNodeSlot(node);
    auto* storage = nodeSlots_[node].get<PointCloud2dStorage>();
    if (storage == nullptr) {
        nodeSlots_[node].set<PointCloud2dStorage>(PointCloud2dStorage{});
        storage = nodeSlots_[node].get<PointCloud2dStorage>();
    }
    if (count != 0) storage->points.assign(points, points + count);
    else storage->points.clear();
    storage->record = PointCloud2dRecord{0U, static_cast<std::uint32_t>(count), node};
    return setRecord(AssetKind::PointCloud2d, Representation::Discrete2d, node);
}
AssetId AssetStore::addPointCloud3(const Point3d* points, std::uint64_t count, std::uint32_t node) {
    if (count > UINT32_MAX) throw std::length_error("point cloud exceeds 32-bit range");
    if (count != 0 && points == nullptr) throw std::invalid_argument("null point cloud buffer");
    ensureNodeSlot(node);
    auto* storage = nodeSlots_[node].get<PointCloud3dStorage>();
    if (storage == nullptr) {
        nodeSlots_[node].set<PointCloud3dStorage>(PointCloud3dStorage{});
        storage = nodeSlots_[node].get<PointCloud3dStorage>();
    }
    if (count != 0) storage->points.assign(points, points + count);
    else storage->points.clear();
    storage->record = PointCloud3dRecord{0U, static_cast<std::uint32_t>(count), node};
    return setRecord(AssetKind::PointCloud3d, Representation::Discrete3d, node);
}
AssetId AssetStore::addLineSegments2(const Segment2d* segments, std::uint64_t count, std::uint32_t node) {
    if (count > UINT32_MAX) throw std::length_error("lineSegments2 exceeds 32-bit range");
    if (count != 0 && segments == nullptr) throw std::invalid_argument("null lineSegments2 buffer");
    ensureNodeSlot(node);
    auto* storage = nodeSlots_[node].get<LineSegments2dStorage>();
    if (storage == nullptr) {
        nodeSlots_[node].set<LineSegments2dStorage>(LineSegments2dStorage{});
        storage = nodeSlots_[node].get<LineSegments2dStorage>();
    }
    if (count != 0) storage->segments.assign(segments, segments + count);
    else storage->segments.clear();
    storage->record = LineSegments2dRecord{0U, static_cast<std::uint32_t>(count), node};
    return setRecord(AssetKind::LineSegments2d, Representation::Discrete2d, node);
}
AssetId AssetStore::addPolyline3(const Point3d* points, std::uint64_t count, std::uint32_t node) {
    if (count > UINT32_MAX) throw std::length_error("polyline3 exceeds 32-bit range");
    if (count != 0 && points == nullptr) throw std::invalid_argument("null polyline3 buffer");
    ensureNodeSlot(node);
    auto* storage = nodeSlots_[node].get<Polyline3dStorage>();
    if (storage == nullptr) {
        nodeSlots_[node].set<Polyline3dStorage>(Polyline3dStorage{});
        storage = nodeSlots_[node].get<Polyline3dStorage>();
    }
    if (count != 0) storage->points.assign(points, points + count);
    else storage->points.clear();
    storage->record = Polyline3dRecord{0U, static_cast<std::uint32_t>(count), node};
    return setRecord(AssetKind::Polyline3d, Representation::Discrete3d, node);
}

const AssetRecord& AssetStore::record(AssetId id) const {
    validate(id);
    return records_[id.slot];
}
double AssetStore::scalar(AssetId id) const { return payload<double>(id, AssetKind::Scalar); }
const Point2d& AssetStore::point2(AssetId id) const { return payload<Point2d>(id, AssetKind::Point2d); }
const Circle2d& AssetStore::circle2(AssetId id) const { return payload<Circle2d>(id, AssetKind::Circle2d); }
const Rectangle2d& AssetStore::rectangle2(AssetId id) const { return payload<Rectangle2d>(id, AssetKind::Rectangle2d); }
const Line2d& AssetStore::line2(AssetId id) const { return payload<Line2d>(id, AssetKind::Line2d); }
const Ray2d& AssetStore::ray2(AssetId id) const { return payload<Ray2d>(id, AssetKind::Ray2d); }
const Arc2d& AssetStore::arc2(AssetId id) const { return payload<Arc2d>(id, AssetKind::Arc2d); }
const Point3d& AssetStore::point3(AssetId id) const { return payload<Point3d>(id, AssetKind::Point3d); }
const Line3d& AssetStore::line3(AssetId id) const { return payload<Line3d>(id, AssetKind::Line3d); }
const Ray3d& AssetStore::ray3(AssetId id) const { return payload<Ray3d>(id, AssetKind::Ray3d); }
const Circle3d& AssetStore::circle3(AssetId id) const { return payload<Circle3d>(id, AssetKind::Circle3d); }
const Arc3d& AssetStore::arc3(AssetId id) const { return payload<Arc3d>(id, AssetKind::Arc3d); }
const Plane3d& AssetStore::plane3(AssetId id) const { return payload<Plane3d>(id, AssetKind::Plane3d); }
const Patch3d& AssetStore::patch3(AssetId id) const { return payload<Patch3d>(id, AssetKind::Patch3d); }
const Segment2d& AssetStore::segment2(AssetId id) const { return payload<Segment2d>(id, AssetKind::Segment2d); }
const Segment3d& AssetStore::segment3(AssetId id) const { return payload<Segment3d>(id, AssetKind::Segment3d); }
const Triangle2d& AssetStore::triangle2(AssetId id) const { return payload<Triangle2d>(id, AssetKind::Triangle2d); }
const Triangle3d& AssetStore::triangle3(AssetId id) const { return payload<Triangle3d>(id, AssetKind::Triangle3d); }
const Mesh3dRecord& AssetStore::mesh3(AssetId id) const { return payload<Mesh3dStorage>(id, AssetKind::Mesh3d).record; }
const PointCloud2dRecord& AssetStore::pointCloud2(AssetId id) const {
    return payload<PointCloud2dStorage>(id, AssetKind::PointCloud2d).record;
}
const PointCloud3dRecord& AssetStore::pointCloud3(AssetId id) const {
    return payload<PointCloud3dStorage>(id, AssetKind::PointCloud3d).record;
}
const LineSegments2dRecord& AssetStore::lineSegments2(AssetId id) const {
    return payload<LineSegments2dStorage>(id, AssetKind::LineSegments2d).record;
}
const Polyline3dRecord& AssetStore::polyline3(AssetId id) const {
    return payload<Polyline3dStorage>(id, AssetKind::Polyline3d).record;
}
const Point2d* AssetStore::pointCloud2Points(const PointCloud2dRecord& cloud) const noexcept {
    if (cloud.count == 0 || cloud.ownerNode >= nodeSlots_.size()) return nullptr;
    const auto* st = nodeSlots_[cloud.ownerNode].get<PointCloud2dStorage>();
    return st ? st->points.data() : nullptr;
}
const Point3d* AssetStore::pointCloud3Points(const PointCloud3dRecord& cloud) const noexcept {
    if (cloud.count == 0 || cloud.ownerNode >= nodeSlots_.size()) return nullptr;
    const auto* st = nodeSlots_[cloud.ownerNode].get<PointCloud3dStorage>();
    return st ? st->points.data() : nullptr;
}
const Segment2d* AssetStore::lineSegments2Data(const LineSegments2dRecord& segs) const noexcept {
    if (segs.count == 0 || segs.ownerNode >= nodeSlots_.size()) return nullptr;
    const auto* st = nodeSlots_[segs.ownerNode].get<LineSegments2dStorage>();
    return st ? st->segments.data() : nullptr;
}
const Point3d* AssetStore::polyline3Points(const Polyline3dRecord& poly) const noexcept {
    if (poly.count == 0 || poly.ownerNode >= nodeSlots_.size()) return nullptr;
    const auto* st = nodeSlots_[poly.ownerNode].get<Polyline3dStorage>();
    return st ? st->points.data() : nullptr;
}
const Brep3dRecord& AssetStore::brep3(AssetId id) const { return payload<Brep3dRecord>(id, AssetKind::Brep3d); }
const Volume3dRecord& AssetStore::volume3(AssetId id) const { return payload<Volume3dStorage>(id, AssetKind::Volume3d).record; }
const MeshValidation3d& AssetStore::validation3(AssetId id) const {
    return payload<MeshValidation3d>(id, AssetKind::MeshValidation3d);
}
const GeometryMetrics3d& AssetStore::metrics3(AssetId id) const {
    return payload<GeometryMetrics3d>(id, AssetKind::GeometryMetrics3d);
}
const double* AssetStore::mesh3Positions(const Mesh3dRecord& mesh) const noexcept {
    if (mesh.positionCount == 0 || mesh.ownerNode >= nodeSlots_.size()) return nullptr;
    const auto* st = nodeSlots_[mesh.ownerNode].get<Mesh3dStorage>();
    return st ? st->positions.data() : nullptr;
}
const std::uint32_t* AssetStore::mesh3Indices(const Mesh3dRecord& mesh) const noexcept {
    if (mesh.triangleCount == 0 || mesh.ownerNode >= nodeSlots_.size()) return nullptr;
    const auto* st = nodeSlots_[mesh.ownerNode].get<Mesh3dStorage>();
    return st ? st->indices.data() : nullptr;
}
const float* AssetStore::volume3Density(const Volume3dRecord& vol) const noexcept {
    if (vol.voxelCount == 0 || vol.ownerNode >= nodeSlots_.size()) return nullptr;
    const auto* st = nodeSlots_[vol.ownerNode].get<Volume3dStorage>();
    return st ? st->density.data() : nullptr;
}
const float* AssetStore::volume3Temperature(const Volume3dRecord& vol) const noexcept {
    if (!vol.hasTemperature || vol.voxelCount == 0 || vol.ownerNode >= nodeSlots_.size()) return nullptr;
    const auto* st = nodeSlots_[vol.ownerNode].get<Volume3dStorage>();
    return st ? st->temperature.data() : nullptr;
}
const float* AssetStore::volume3Flame(const Volume3dRecord& vol) const noexcept {
    if (!vol.hasFlame || vol.voxelCount == 0 || vol.ownerNode >= nodeSlots_.size()) return nullptr;
    const auto* st = nodeSlots_[vol.ownerNode].get<Volume3dStorage>();
    return st ? st->flame.data() : nullptr;
}

std::uint32_t AssetStore::checkedSize(std::size_t value) {
    if (value > UINT32_MAX) throw std::length_error("asset pool exceeds 32-bit index range");
    return static_cast<std::uint32_t>(value);
}
AssetId AssetStore::setRecord(AssetKind kind, Representation representation, std::uint32_t node) {
    records_[node] = AssetRecord{kind, representation, node, node, 0};
    return AssetId{node};
}
void AssetStore::validate(AssetId id) const {
    if (id.slot == 0 || id.slot >= records_.size() || records_[id.slot].kind == AssetKind::Empty)
        throw std::out_of_range("invalid stateless node asset handle");
}
template <class T>
const T& AssetStore::payload(AssetId id, AssetKind expected) const {
    const auto& asset = record(id);
    if (asset.kind != expected || id.slot >= nodeSlots_.size())
        throw std::invalid_argument("asset representation mismatch");
    const T* ptr = nodeSlots_[id.slot].get<T>();
    if (ptr == nullptr) {
        throw std::invalid_argument("asset representation missing in node FlexVector");
    }
    return *ptr;
}

// =========================================================================
// GeometryGraph
// =========================================================================

GeometryGraph::GeometryGraph(std::size_t expectedNodes) {
    nodes_.reserve(expectedNodes + 1);
    nodes_.push_back(GeometryNode{});
    assets_.reserve(expectedNodes * 2);
}

const GeometryNode& GeometryGraph::node(std::uint32_t id) const { return requireNode(id); }

BrepShapeStats GeometryGraph::brepStats(AssetId id) const {
    const auto& brep = assets_.brep3(id);
    BrepShapeStats stats{};
    if (sc_occt_shape_stats(brep.backendShape, &stats.solids, &stats.shells,
                            &stats.faces, &stats.edges) != 0) {
        throw std::runtime_error("OCCT shape stats query failed");
    }
    return stats;
}

std::uint32_t GeometryGraph::createScalar(double value) {
    requireFinite(value, "scalar must be finite");
    auto item = makeNode(GeometryNodeKind::Scalar);
    item.scalar = value;
    const auto id = append(std::move(item));
    nodes_[id].output = assets_.addScalar(value, id);
    nodes_[id].dirty = false;
    return id;
}

void GeometryGraph::modifyScalar(std::uint32_t scalarNodeId, double value) {
    auto& target = mutableNode(scalarNodeId);
    if (target.kind != GeometryNodeKind::Scalar) {
        throw std::invalid_argument("node is not a free Scalar");
    }
    requireFinite(value, "scalar must be finite");
    target.scalar = value;
    markDirty(scalarNodeId);
}

std::uint32_t GeometryGraph::createDistanceScalar(const DistanceScalarDesc& desc) {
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

std::uint32_t GeometryGraph::createPoint2(Point2d value) {
    requireFinite(value);
    auto item = makeNode(GeometryNodeKind::Point2);
    item.point2 = value;
    const auto id = append(std::move(item));
    nodes_[id].output = assets_.addPoint2(value, id);
    nodes_[id].dirty = false;
    return id;
}

void GeometryGraph::modifyPoint2(std::uint32_t pointNodeId, Point2d value) {
    auto& target = mutableNode(pointNodeId);
    if (target.kind != GeometryNodeKind::Point2) {
        throw std::invalid_argument("node is not a free Point2");
    }
    requireFinite(value);
    target.point2 = value;
    markDirty(pointNodeId);
}

std::uint32_t GeometryGraph::createCircle2(const Circle2CenterRadiusDesc& desc) {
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

std::uint32_t GeometryGraph::createCircle2(const Circle2ThreePointsDesc& desc) {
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

std::uint32_t GeometryGraph::createCircle2FromScalar(const Circle2FromScalarDesc& desc) {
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

std::uint32_t GeometryGraph::createLine2(const Line2Desc& desc) {
    auto pointA = desc.pointA;
    auto pointB = desc.pointB;

    requireInput(pointA, AssetKind::Point2d);
    requireInput(pointB, AssetKind::Point2d);
    return createBinary(GeometryNodeKind::Line2, pointA, pointB);
}

std::uint32_t GeometryGraph::createPerpendicularLine2(const PerpendicularLine2Desc& desc) {
    auto pointId = desc.pointId;
    auto lineOrRayOrSegId = desc.lineOrRayOrSegId;

    requireInput(pointId, AssetKind::Point2d);
    const auto k = outputKind(requireNode(lineOrRayOrSegId).kind);
    if (k != AssetKind::Line2d && k != AssetKind::Ray2d && k != AssetKind::Segment2d) {
        throw std::invalid_argument("PerpendicularLine2 expects Line2d, Ray2d, or Segment2d");
    }
    return createBinary(GeometryNodeKind::PerpendicularLine2, pointId, lineOrRayOrSegId);
}

std::uint32_t GeometryGraph::createParallelLine2(const ParallelLine2Desc& desc) {
    auto pointId = desc.pointId;
    auto lineOrRayOrSegId = desc.lineOrRayOrSegId;

    requireInput(pointId, AssetKind::Point2d);
    const auto k = outputKind(requireNode(lineOrRayOrSegId).kind);
    if (k != AssetKind::Line2d && k != AssetKind::Ray2d && k != AssetKind::Segment2d) {
        throw std::invalid_argument("ParallelLine2 expects Line2d, Ray2d, or Segment2d");
    }
    return createBinary(GeometryNodeKind::ParallelLine2, pointId, lineOrRayOrSegId);
}

std::uint32_t GeometryGraph::createRay2(const Ray2Desc& desc) {
    auto originPointId = desc.originPointId;
    auto throughPointId = desc.throughPointId;

    requireInput(originPointId, AssetKind::Point2d);
    requireInput(throughPointId, AssetKind::Point2d);
    return createBinary(GeometryNodeKind::Ray2, originPointId, throughPointId);
}

std::uint32_t GeometryGraph::createArc2ByThreePoints(const Arc2ByThreePointsDesc& desc) {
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

std::uint32_t GeometryGraph::createArc2ByCenterAndPoints(const Arc2ByCenterAndPointsDesc& desc) {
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

std::uint32_t GeometryGraph::createPointOnObject2(const PointOnObject2Desc& desc) {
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

std::uint32_t GeometryGraph::createProjectPointOnObject2(const ProjectPointOnObject2Desc& desc) {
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

std::uint32_t GeometryGraph::createIntersectPoint2(const IntersectPoint2Desc& desc) {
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

std::uint32_t GeometryGraph::createTangentLine2(const TangentLine2Desc& desc) {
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

std::uint32_t GeometryGraph::createCommonTangentLine2(const CommonTangentLine2Desc& desc) {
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

void GeometryGraph::modifyPoint3(std::uint32_t pointNodeId, Point3d value) {
    auto& target = mutableNode(pointNodeId);
    if (target.kind != GeometryNodeKind::Point3) {
        throw std::invalid_argument("node is not a free Point3");
    }
    requireFinite(value);
    target.point3 = value;
    markDirty(pointNodeId);
}

std::uint32_t GeometryGraph::createLine3(const Line3Desc& desc) {
    auto pointA = desc.pointA;
    auto pointB = desc.pointB;

    requireInput(pointA, AssetKind::Point3d);
    requireInput(pointB, AssetKind::Point3d);
    return createBinary(GeometryNodeKind::Line3, pointA, pointB);
}

std::uint32_t GeometryGraph::createRay3(const Ray3Desc& desc) {
    auto originPointId = desc.originPointId;
    auto throughPointId = desc.throughPointId;

    requireInput(originPointId, AssetKind::Point3d);
    requireInput(throughPointId, AssetKind::Point3d);
    return createBinary(GeometryNodeKind::Ray3, originPointId, throughPointId);
}

std::uint32_t GeometryGraph::createCircle3(const Circle3CenterRadiusDesc& desc) {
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

std::uint32_t GeometryGraph::createCircle3(const Circle3ThreePointsDesc& desc) {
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

std::uint32_t GeometryGraph::createArc3ByThreePoints(const Arc3ByThreePointsDesc& desc) {
    auto pStartId = desc.pStartId;
    auto pMidId = desc.pMidId;
    auto pEndId = desc.pEndId;

    requireInput(pStartId, AssetKind::Point3d);
    requireInput(pMidId, AssetKind::Point3d);
    requireInput(pEndId, AssetKind::Point3d);
    return createTernary(GeometryNodeKind::Arc3, pStartId, pMidId, pEndId);
}

std::uint32_t GeometryGraph::createPlane3(const Plane3Desc& desc) {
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

std::uint32_t GeometryGraph::createPlane3PointNormal(const Plane3PointNormalDesc& desc) {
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

std::uint32_t GeometryGraph::createPatch3(const Patch3Desc& desc) {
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

std::uint32_t GeometryGraph::createPointOnObject3(const PointOnObject3Desc& desc) {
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

std::uint32_t GeometryGraph::createProjectPointOnObject3(const ProjectPointOnObject3Desc& desc) {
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

std::uint32_t GeometryGraph::createIntersectPoint3(const IntersectPoint3Desc& desc) {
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

std::uint32_t GeometryGraph::createTangentPlane3(const TangentPlane3Desc& desc) {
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

std::uint32_t GeometryGraph::createPlatonicMesh3(const PlatonicMesh3FromNodesDesc& desc) {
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

std::uint32_t GeometryGraph::createPlatonicMesh3FromFaceCount(const PlatonicMesh3FromFaceCountDesc& desc) {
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

std::uint32_t GeometryGraph::createPlatonicMesh3(const PlatonicMesh3Desc& desc) {
    auto kind = desc.kind;
    auto radius = desc.radius;
    auto center = desc.center;

    requirePositive(radius, "PlatonicMesh3 radius must be positive");
    requireFinite(center);
    return createPlatonicMesh3({.kind = kind, .centerPointId = createPoint3(center), .radiusScalarId = createScalar(radius)});
}

std::uint32_t GeometryGraph::createPlatonicBrep3(const PlatonicBrep3FromNodesDesc& desc) {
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

std::uint32_t GeometryGraph::createPlatonicBrep3FromFaceCount(const PlatonicBrep3FromFaceCountDesc& desc) {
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

std::uint32_t GeometryGraph::createPlatonicBrep3(const PlatonicBrep3Desc& desc) {
    auto kind = desc.kind;
    auto radius = desc.radius;
    auto center = desc.center;

    requirePositive(radius, "PlatonicBrep3 radius must be positive");
    requireFinite(center);
    return createPlatonicBrep3({.kind = kind, .centerPointId = createPoint3(center), .radiusScalarId = createScalar(radius)});
}

std::uint32_t GeometryGraph::createPatchMesh3(std::uint32_t patchNodeId) {
    requireInput(patchNodeId, AssetKind::Patch3d);
    auto item = makeNode(GeometryNodeKind::PatchMesh3);
    item.inputCount = 1;
    item.inputs[0] = patchNodeId;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createPatchBrep3(const PatchBrep3Desc& desc) {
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

std::uint32_t GeometryGraph::createImplicitPlot2(const ImplicitPlot2Desc& desc) {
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

std::uint32_t GeometryGraph::createImplicitPlot3(const ImplicitPlot3Desc& desc) {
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

std::uint32_t GeometryGraph::createParametricPlot2(const ParametricPlot2Desc& desc) {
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

std::uint32_t GeometryGraph::createParametricPlot3(const ParametricPlot3Desc& desc) {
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

std::uint32_t GeometryGraph::createImplicitContour2(const ImplicitContour2Desc& desc) {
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

void GeometryGraph::modifyImplicitContour2(const ModifyImplicitContour2Desc& desc) {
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

std::uint32_t GeometryGraph::createImplicitSurfaceMesh3(const ImplicitSurfaceMesh3Desc& desc) {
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

void GeometryGraph::modifyImplicitSurfaceMesh3(const ModifyImplicitSurfaceMesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createParametricCurve2(const ParametricCurve2Desc& desc) {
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

void GeometryGraph::modifyParametricCurve2(const ModifyParametricCurve2Desc& desc) {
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

std::uint32_t GeometryGraph::createParametricSurfaceMesh3(const ParametricSurfaceMesh3Desc& desc) {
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

void GeometryGraph::modifyParametricSurfaceMesh3(const ModifyParametricSurfaceMesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createRectangle2(const Rectangle2Desc& desc) {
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

std::uint32_t GeometryGraph::createSquare2(const Square2Desc& desc) {
    auto center = desc.center;
    auto side = desc.side;

    requireFinite(center);
    requirePositive(side, "square side must be positive");
    const double half = side * 0.5;
    return createRectangle2({.minimum = Point2d{center.x - half, center.y - half}, .maximum = Point2d{center.x + half, center.y + half}});
}

std::uint32_t GeometryGraph::createBrepPrimitive(const BrepPrimitiveDesc& desc) {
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

std::uint32_t GeometryGraph::createExtrudeCircleBrep3(const ExtrudeCircleBrep3Desc& desc) {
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

std::uint32_t GeometryGraph::createExtrudeRectangleBrep3(const ExtrudeRectangleBrep3Desc& desc) {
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

std::uint32_t GeometryGraph::createSweepCircleBrep3(const SweepCircleBrep3Desc& desc) {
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

std::uint32_t GeometryGraph::createBrepEdgeFeature(const BrepEdgeFeatureDesc& desc) {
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

std::uint32_t GeometryGraph::createDraftBrep3(const DraftBrep3Desc& desc) {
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

std::uint32_t GeometryGraph::createTorusBrep3(const TorusBrep3Desc& desc) {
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

std::uint32_t GeometryGraph::createRevolveCircleBrep3(const RevolveCircleBrep3Desc& desc) {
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

std::uint32_t GeometryGraph::createRevolveRectangleBrep3(const RevolveRectangleBrep3Desc& desc) {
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

std::uint32_t GeometryGraph::createShellBrep3(const ShellBrep3Desc& desc) {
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

std::uint32_t GeometryGraph::createTransformBrep3(const TransformBrep3Desc& desc) {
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

std::uint32_t GeometryGraph::createMirrorBrep3(const MirrorBrep3Desc& desc) {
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

std::uint32_t GeometryGraph::createWedgeBrep3(const WedgeBrep3Desc& desc) {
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

std::uint32_t GeometryGraph::createLoftCirclesBrep3(const LoftCirclesBrep3Desc& desc) {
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

std::uint32_t GeometryGraph::createLoftRectanglesBrep3(const LoftRectanglesBrep3Desc& desc) {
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

std::uint32_t GeometryGraph::createMeasureBrep3(std::uint32_t brep) {
    requireInput(brep, AssetKind::Brep3d);
    auto item = makeNode(GeometryNodeKind::MeasureBrep3);
    item.inputCount = 1;
    item.inputs[0] = brep;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createPoint3(Point3d value) {
    requireFinite(value);
    auto item = makeNode(GeometryNodeKind::Point3);
    item.point3 = value;
    const auto id = append(std::move(item));
    nodes_[id].output = assets_.addPoint3(value, id);
    nodes_[id].dirty = false;
    return id;
}

std::uint32_t GeometryGraph::createMesh3(const Mesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createSegment2(const Segment2Desc& desc) {
    auto a = desc.a;
    auto b = desc.b;

    requireInput(a, AssetKind::Point2d);
    requireInput(b, AssetKind::Point2d);
    return createBinary(GeometryNodeKind::Segment2, a, b);
}

std::uint32_t GeometryGraph::createSegment3(const Segment3Desc& desc) {
    auto a = desc.a;
    auto b = desc.b;

    requireInput(a, AssetKind::Point3d);
    requireInput(b, AssetKind::Point3d);
    return createBinary(GeometryNodeKind::Segment3, a, b);
}

std::uint32_t GeometryGraph::createTriangle2(const Triangle2Desc& desc) {
    auto a = desc.a;
    auto b = desc.b;
    auto c = desc.c;

    requireInput(a, AssetKind::Point2d);
    requireInput(b, AssetKind::Point2d);
    requireInput(c, AssetKind::Point2d);
    return createTernary(GeometryNodeKind::Triangle2, a, b, c);
}

std::uint32_t GeometryGraph::createTriangle3(const Triangle3Desc& desc) {
    auto a = desc.a;
    auto b = desc.b;
    auto c = desc.c;

    requireInput(a, AssetKind::Point3d);
    requireInput(b, AssetKind::Point3d);
    requireInput(c, AssetKind::Point3d);
    return createTernary(GeometryNodeKind::Triangle3, a, b, c);
}

std::uint32_t GeometryGraph::createTriangulate2(std::uint32_t triangle) {
    requireInput(triangle, AssetKind::Triangle2d);
    auto item = makeNode(GeometryNodeKind::Triangulate2);
    item.inputCount = 1;
    item.inputs[0] = triangle;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createTriangulate3(std::uint32_t triangle) {
    requireInput(triangle, AssetKind::Triangle3d);
    auto item = makeNode(GeometryNodeKind::Triangulate3);
    item.inputCount = 1;
    item.inputs[0] = triangle;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createBoxBrep3(const BoxBrep3Desc& desc) {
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

std::uint32_t GeometryGraph::createBrepBoolean3(const BrepBoolean3Desc& desc) {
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

std::uint32_t GeometryGraph::createTessellateBrep3(const TessellateBrep3Desc& desc) {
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

std::uint32_t GeometryGraph::createBoxMesh3(const BoxMesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createSphereMesh3(const SphereMesh3Desc& desc) {
    auto radius = desc.radius;
    auto circularSegments = desc.circularSegments;

    requirePositive(radius, "mesh sphere radius must be positive");
    if (circularSegments < 0) throw std::invalid_argument("segments must be non-negative");
    auto item = makeNode(GeometryNodeKind::SphereMesh3);
    item.scalar = radius;
    item.integerParameter = static_cast<std::uint32_t>(circularSegments);
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createCylinderMesh3(const CylinderMesh3Desc& desc) {
    auto height = desc.height;
    auto radiusLow = desc.radiusLow;
    auto radiusHigh = desc.radiusHigh;
    auto circularSegments = desc.circularSegments;
    auto centered = desc.centered;

    requirePositive(height, "mesh cylinder height must be positive");
    requirePositive(radiusLow, "mesh cylinder lower radius must be positive");
    requireNonNegative(radiusHigh, "mesh cylinder upper radius must be non-negative");
    if (circularSegments < 0) throw std::invalid_argument("segments must be non-negative");
    auto item = makeNode(GeometryNodeKind::CylinderMesh3);
    item.scalar = height;
    item.scalar2 = radiusLow;
    item.scalar3 = radiusHigh;
    item.integerParameter = static_cast<std::uint32_t>(circularSegments);
    item.boxMaximum.x = centered ? 1.0 : 0.0;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createExtrudeCircleMesh3(const ExtrudeCircleMesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createExtrudeRectangleMesh3(const ExtrudeRectangleMesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createRevolveCircleMesh3(const RevolveCircleMesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createTransformMesh3(const TransformMesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createMirrorMesh3(const MirrorMesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createTrimMesh3(const TrimMesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createHullMesh3(std::uint32_t meshNode) {
    requireInput(meshNode, AssetKind::Mesh3d);
    auto item = makeNode(GeometryNodeKind::HullMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createRefineMesh3(const RefineMesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createRemesh3(const Remesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createSmoothMesh3(const SmoothMesh3Desc& desc) {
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
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createRepairMesh3(std::uint32_t meshNode) {
    requireInput(meshNode, AssetKind::Mesh3d);
    auto item = makeNode(GeometryNodeKind::RepairMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createTorusMesh3(const TorusMesh3Desc& desc) {
    auto majorRadius = desc.majorRadius;
    auto minorRadius = desc.minorRadius;
    auto circularSegments = desc.circularSegments;

    requirePositive(majorRadius, "mesh torus major radius must be positive");
    requirePositive(minorRadius, "mesh torus minor radius must be positive");
    if (!(majorRadius > minorRadius))
        throw std::invalid_argument("mesh torus major radius must exceed minor radius");
    if (circularSegments < 0) throw std::invalid_argument("segments must be non-negative");
    auto item = makeNode(GeometryNodeKind::TorusMesh3);
    item.scalar = majorRadius;
    item.scalar2 = minorRadius;
    item.integerParameter = static_cast<std::uint32_t>(circularSegments);
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createScrewMesh3(const ScrewMesh3Desc& desc) {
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
    auto item = makeNode(GeometryNodeKind::ScrewMesh3);
    item.scalar = length;
    item.scalar2 = majorRadius;
    item.scalar3 = minorRadius;
    item.point3.x = pitch;
    item.boxMaximum.x = centered ? 1.0 : 0.0;
    item.integerParameter = static_cast<std::uint32_t>(circularSegments);
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createSimplifyMesh3(const SimplifyMesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createSmoothRefineMesh3(const SmoothRefineMesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createFillHolesMesh3(std::uint32_t meshNode) {
    requireInput(meshNode, AssetKind::Mesh3d);
    auto item = makeNode(GeometryNodeKind::FillHolesMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createKeepLargestMesh3(std::uint32_t meshNode) {
    requireInput(meshNode, AssetKind::Mesh3d);
    auto item = makeNode(GeometryNodeKind::KeepLargestMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createMeasureMesh3(std::uint32_t meshNode) {
    requireInput(meshNode, AssetKind::Mesh3d);
    auto item = makeNode(GeometryNodeKind::MeasureMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createMeshBoolean3(const MeshBoolean3Desc& desc) {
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

std::uint32_t GeometryGraph::createValidateMesh3(std::uint32_t meshNode) {
    requireInput(meshNode, AssetKind::Mesh3d);
    auto item = makeNode(GeometryNodeKind::ValidateMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createPipePathBrep3(const PipePathBrep3Desc& desc) {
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

std::uint32_t GeometryGraph::createOffsetBrep3(const OffsetBrep3Desc& desc) {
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

std::uint32_t GeometryGraph::createSliceBrepPlane3(const SliceBrepPlane3Desc& desc) {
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

std::uint32_t GeometryGraph::createSubdivideLoopMesh3(const SubdivideLoopMesh3Desc& desc) {
    auto meshNode = desc.meshNode;
    auto iterations = desc.iterations;

    requireInput(meshNode, AssetKind::Mesh3d);
    auto item = makeNode(GeometryNodeKind::SubdivideLoopMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    item.integerParameter = std::clamp(iterations, 1U, 4U);
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createExtrudePolygon2Mesh3(const ExtrudePolygon2Mesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createMorphPolygon2Mesh3(const MorphPolygon2Mesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createMorphMesh3(const MorphMesh3Desc& desc) {
    auto meshA = desc.meshA;
    auto meshB = desc.meshB;
    auto t = desc.t;
    auto voxelEdgeLength = desc.voxelEdgeLength;

    requireInput(meshA, AssetKind::Mesh3d);
    requireInput(meshB, AssetKind::Mesh3d);
    return createMorph3({.nodeA = meshA, .nodeB = meshB, .t = t, .voxelEdgeLength = voxelEdgeLength, .brepTolerance = 0.02});
}

std::uint32_t GeometryGraph::createMorphBrep3(const MorphBrep3Desc& desc) {
    auto brepA = desc.brepA;
    auto brepB = desc.brepB;
    auto t = desc.t;
    auto voxelEdgeLength = desc.voxelEdgeLength;
    auto brepTolerance = desc.brepTolerance;

    requireInput(brepA, AssetKind::Brep3d);
    requireInput(brepB, AssetKind::Brep3d);
    return createMorph3({.nodeA = brepA, .nodeB = brepB, .t = t, .voxelEdgeLength = voxelEdgeLength, .brepTolerance = brepTolerance});
}

std::uint32_t GeometryGraph::createMorph3(const Morph3Desc& desc) {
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

void GeometryGraph::modifyMorphProgress(const ModifyMorphProgressDesc& desc) {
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

std::uint32_t GeometryGraph::createScrewBrep3(const ScrewBrep3Desc& desc) {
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

std::uint32_t GeometryGraph::createExtrudePolygon2Brep3(const ExtrudePolygon2Brep3Desc& desc) {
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

std::uint32_t GeometryGraph::createMorphPolygon2Brep3(const MorphPolygon2Brep3Desc& desc) {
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

std::uint32_t GeometryGraph::createHullBrep3(std::uint32_t brep) {
    requireInput(brep, AssetKind::Brep3d);
    auto item = makeNode(GeometryNodeKind::HullBrep3);
    item.inputCount = 1;
    item.inputs[0] = brep;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createMeshToBrep3(const MeshToBrep3Desc& desc) {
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

std::uint32_t GeometryGraph::createConeMesh3(const ConeMesh3Desc& desc) {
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
    auto item = makeNode(GeometryNodeKind::ConeMesh3);
    item.scalar = height;
    item.scalar2 = radiusLow;
    item.scalar3 = radiusHigh;
    item.integerParameter = (static_cast<std::uint32_t>(circularSegments) << 1U) | (centered ? 1U : 0U);
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createWedgeMesh3(const WedgeMesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createRevolveRectangleMesh3(const RevolveRectangleMesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createLoftCirclesMesh3(const LoftCirclesMesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createLoftRectanglesMesh3(const LoftRectanglesMesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createSweepCircleMesh3(const SweepCircleMesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createPipePathMesh3(const PipePathMesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createOffsetMesh3(const OffsetMesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createShellMesh3(const ShellMesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createSliceMeshPlane3(const SliceMeshPlane3Desc& desc) {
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

void GeometryGraph::modifyTransformMesh3(const ModifyTransformMesh3Desc& desc) {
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

void GeometryGraph::modifyMaterial(std::uint32_t nodeId, std::uint32_t materialId) {
    auto& n = mutableNode(nodeId);
    n.artMaterialId = materialId;
    n.vectorArtId = 0;
    n.customShaderArtId = 0;
}

void GeometryGraph::modifyVectorArt(std::uint32_t nodeId, std::uint32_t vectorArtId) {
    auto& n = mutableNode(nodeId);
    n.vectorArtId = vectorArtId;
    n.artMaterialId = 0;
    n.customShaderArtId = 0;
}

void GeometryGraph::modifyCustomShaderArt(std::uint32_t nodeId, std::uint32_t customShaderArtId) {
    auto& n = mutableNode(nodeId);
    n.customShaderArtId = customShaderArtId;
    n.artMaterialId = 0;
    n.vectorArtId = 0;
}

void GeometryGraph::modifyArt(std::uint32_t nodeId, std::uint32_t artId) {
    if ((artId & 0x80000000U) != 0U) {
        modifyVectorArt(nodeId, artId);
    } else if ((artId & 0x40000000U) != 0U) {
        modifyCustomShaderArt(nodeId, artId);
    } else {
        modifyMaterial(nodeId, artId);
    }
}

std::uint32_t GeometryGraph::createDiscretizeCurve3(const DiscretizeCurve3Desc& desc) {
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

std::uint32_t GeometryGraph::createDiscretizeSurface3(const DiscretizeSurface3Desc& desc) {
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

std::uint32_t GeometryGraph::createVolumeGrid3(const VolumeGrid3Desc& desc) {
    if (desc.width == 0 || desc.height == 0 || desc.depth == 0) {
        throw std::invalid_argument("VolumeGrid3 dimensions must be positive");
    }
    requireFinite(desc.boundsMin);
    requireFinite(desc.boundsMax);
    const std::size_t expected = static_cast<std::size_t>(desc.width) * desc.height * desc.depth;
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

void GeometryGraph::modifyVolumeGrid3(const ModifyVolumeGrid3Desc& desc) {
    auto& target = mutableNode(desc.volumeNodeId);
    if (target.kind != GeometryNodeKind::VolumeGrid3) {
        throw std::invalid_argument("modifyVolumeGrid3: target node is not VolumeGrid3");
    }
    if (desc.width == 0 || desc.height == 0 || desc.depth == 0) {
        throw std::invalid_argument("modifyVolumeGrid3 dimensions must be positive");
    }
    requireFinite(desc.boundsMin);
    requireFinite(desc.boundsMax);
    const std::size_t expected = static_cast<std::size_t>(desc.width) * desc.height * desc.depth;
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

std::uint32_t GeometryGraph::createVolumeSphere3(const VolumeSphere3Desc& desc) {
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

std::uint32_t GeometryGraph::createVolumeBox3(const VolumeBox3Desc& desc) {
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

std::uint32_t GeometryGraph::createVolumeBoolean3(const VolumeBoolean3Desc& desc) {
    requireInput(desc.volumeA, AssetKind::Volume3d);
    requireInput(desc.volumeB, AssetKind::Volume3d);
    auto item = makeNode(GeometryNodeKind::VolumeBoolean3);
    item.inputCount = 2;
    item.inputs[0] = desc.volumeA;
    item.inputs[1] = desc.volumeB;
    item.booleanOperation = desc.operation;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createVolumeOffset3(const VolumeOffset3Desc& desc) {
    requireInput(desc.volumeNode, AssetKind::Volume3d);
    requireFinite(desc.offset, "VolumeOffset3 offset must be finite");
    auto item = makeNode(GeometryNodeKind::VolumeOffset3);
    item.inputCount = 1;
    item.inputs[0] = desc.volumeNode;
    item.scalar = desc.offset;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createVolumeSmooth3(const VolumeSmooth3Desc& desc) {
    requireInput(desc.volumeNode, AssetKind::Volume3d);
    auto item = makeNode(GeometryNodeKind::VolumeSmooth3);
    item.inputCount = 1;
    item.inputs[0] = desc.volumeNode;
    item.integerParameter = std::max(1U, desc.iterations);
    item.volumeDims[0] = std::max(1U, desc.filterWidth);
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createVolumeResample3(const VolumeResample3Desc& desc) {
    requireInput(desc.volumeNode, AssetKind::Volume3d);
    requirePositive(desc.voxelSize, "VolumeResample3 voxelSize must be positive");
    auto item = makeNode(GeometryNodeKind::VolumeResample3);
    item.inputCount = 1;
    item.inputs[0] = desc.volumeNode;
    item.scalar = desc.voxelSize;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createVolumeSdfToFog3(const VolumeSdfToFog3Desc& desc) {
    requireInput(desc.volumeNode, AssetKind::Volume3d);
    requireNonNegative(desc.cutoffDistance, "VolumeSdfToFog3 cutoffDistance must be non-negative");
    auto item = makeNode(GeometryNodeKind::VolumeSdfToFog3);
    item.inputCount = 1;
    item.inputs[0] = desc.volumeNode;
    item.scalar = desc.cutoffDistance;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createMeshToVolume3(const MeshToVolume3Desc& desc) {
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

std::uint32_t GeometryGraph::createVolumeToMesh3(const VolumeToMesh3Desc& desc) {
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

std::uint32_t GeometryGraph::createBrepToVolume3(const BrepToVolume3Desc& desc) {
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

std::uint32_t GeometryGraph::createVolumeToBrep3(const VolumeToBrep3Desc& desc) {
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

void GeometryGraph::modifyParents(std::uint32_t nodeId, std::vector<std::uint32_t> newParents) {
    auto& target = mutableNode(nodeId);
    if (newParents.size() != target.inputCount) {
        throw std::invalid_argument("GeometryGraph::modifyParents: parent count mismatch");
    }
    for (std::size_t k = 0; k < newParents.size(); ++k) {
        const std::uint32_t pId = newParents[k];
        if (pId == 0 || pId >= nodeId) {
            throw std::invalid_argument("GeometryGraph::modifyParents: parent ID must be < nodeId to preserve topological DAG invariant");
        }
        const auto expectedKind = outputKind(requireNode(target.inputs[k]).kind);
        requireInput(pId, expectedKind);
    }
    for (std::size_t k = 0; k < newParents.size(); ++k) {
        target.inputs[k] = newParents[k];
    }
    markDirty(nodeId);
}

void GeometryGraph::markDirty(std::uint32_t nodeId) {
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

void GeometryGraph::evaluateNode(std::uint32_t id) const {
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
            const double d = 2.0 * (p0.x * (p1.y - p2.y) + p1.x * (p2.y - p0.y) + p2.x * (p0.y - p1.y));
            if (std::abs(d) <= 1e-12) throw std::invalid_argument("3 points are collinear; cannot form Circle2");
            const double a2 = p0.x * p0.x + p0.y * p0.y;
            const double b2 = p1.x * p1.x + p1.y * p1.y;
            const double c2 = p2.x * p2.x + p2.y * p2.y;
            const double ux = (a2 * (p1.y - p2.y) + b2 * (p2.y - p0.y) + c2 * (p0.y - p1.y)) / d;
            const double uy = (a2 * (p2.x - p1.x) + b2 * (p0.x - p2.x) + c2 * (p1.x - p0.x)) / d;
            const double r = std::hypot(p0.x - ux, p0.y - uy);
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
            const double d = 2.0 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
            if (std::abs(d) <= 1e-12) throw std::invalid_argument("3 points are collinear; cannot form Arc2");
            const double a2 = a.x * a.x + a.y * a.y;
            const double b2 = b.x * b.x + b.y * b.y;
            const double c2 = c.x * c.x + c.y * c.y;
            const double ux = (a2 * (b.y - c.y) + b2 * (c.y - a.y) + c2 * (a.y - b.y)) / d;
            const double uy = (a2 * (c.x - b.x) + b2 * (a.x - c.x) + c2 * (b.x - a.x)) / d;
            const double r = std::hypot(a.x - ux, a.y - uy);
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
                        for (int i = 0; i < (h <= 1e-12 ? 1 : 2); ++i) {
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
        auto evalFn = [](double x, double y, void* user) -> double {
            return (*static_cast<const ScalarImplicit2DFunc*>(user))(x, y);
        };
        const int st = sc_manifold_implicit_contour_2d(
            evalFn, &current.scalarImplicit2Func,
            current.plotDomain.xMin, current.plotDomain.xMax,
            current.plotDomain.yMin, current.plotDomain.yMax,
            current.scalar, current.plotDomain.isoLevel, &buf);
        if (st != 0) {
            sc_manifold_ops_release_points(&buf);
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
        sc_manifold_ops_release_points(&buf);
        current.output = assets_.addLineSegments2(segs.data(), segs.size(), current.id);
        break;
    }
    case GeometryNodeKind::ImplicitSurfaceMesh3: {
        ScMeshBuffer mb{};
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
            sc_manifold_ops_release_mesh(&mb);
            throw std::runtime_error("Manifold ImplicitSurfaceMesh3 evaluation failed");
        }
        current.output = assets_.addMesh3(mb.positions_xyz, mb.vertex_count, mb.triangle_indices, mb.triangle_count, current.id);
        sc_manifold_ops_release_mesh(&mb);
        break;
    }
    case GeometryNodeKind::ParametricCurve2: {
        ScPointListBuffer buf{};
        struct PairFn { const ScalarParametric2DFunc* fx; const ScalarParametric2DFunc* fy; };
        PairFn pair{&current.scalarParam2XFunc, &current.scalarParam2YFunc};
        auto evalX = [](double t, void* user) -> double { return (*static_cast<const PairFn*>(user)->fx)(t); };
        auto evalY = [](double t, void* user) -> double { return (*static_cast<const PairFn*>(user)->fy)(t); };
        const int st = sc_occt_parametric_curve_2d(
            evalX, evalY, &pair,
            current.plotDomain.uMin, current.plotDomain.uMax,
            current.plotDomain.uSamples, current.scalar, &buf);
        if (st != 0) {
            sc_occt_release_points(&buf);
            throw std::runtime_error("OCCT ParametricCurve2 evaluation failed");
        }
        std::vector<Point3d> pts;
        pts.reserve(static_cast<std::size_t>(buf.count));
        for (std::uint64_t i = 0; i < buf.count; ++i) {
            pts.push_back(Point3d{buf.coords[i * 3 + 0], buf.coords[i * 3 + 1], buf.coords[i * 3 + 2]});
        }
        sc_occt_release_points(&buf);
        current.output = assets_.addPolyline3(pts.data(), pts.size(), current.id);
        break;
    }
    case GeometryNodeKind::ParametricSurfaceMesh3: {
        ScOcctMeshBuffer mb{};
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
            sc_occt_release_mesh(&mb);
            throw std::runtime_error("OCCT ParametricSurfaceMesh3 evaluation failed");
        }
        current.output = assets_.addMesh3(mb.positions_xyz, mb.vertex_count, mb.triangle_indices, mb.triangle_count, current.id);
        sc_occt_release_mesh(&mb);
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
        publishManifoldMesh(assets_, current, buffer);
        break;
    }
    case GeometryNodeKind::TorusMesh3: {
        ScMeshBuffer buffer{};
        const auto status = sc_manifold_primitive_torus(
            current.scalar, current.scalar2,
            static_cast<std::int32_t>(current.integerParameter), &buffer);
        if (status != 0) throw std::runtime_error("Manifold torus primitive failed");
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
        ScMeshBuffer buffer{};
        const auto status = sc_cgal_smooth_mesh3(
            assets_.mesh3Positions(mesh), mesh.positionCount,
            assets_.mesh3Indices(mesh), mesh.triangleCount,
            current.scalar, current.integerParameter, &buffer);
        if (status != 0) throw std::runtime_error("CGAL smooth failed");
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

        auto resolveMeshData = [&](std::uint32_t nodeId, AssetId id, ScOcctMeshBuffer& tmpBuf,
                                   const double*& outPos, std::uint64_t& outV,
                                   const std::uint32_t*& outIdx, std::uint64_t& outT) {
            if (outputKind(requireNode(nodeId).kind) == AssetKind::Brep3d) {
                const auto& brep = assets_.brep3(id);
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
                const auto& m = assets_.mesh3(id);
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
        auto publishVdb = [&](const detail::VdbDenseVolume& vdb) {
            current.output = assets_.addVolume3(
                vdb.width, vdb.height, vdb.depth,
                {vdb.boundsMin[0], vdb.boundsMin[1], vdb.boundsMin[2]},
                {vdb.boundsMax[0], vdb.boundsMax[1], vdb.boundsMax[2]},
                vdb.voxelSize,
                vdb.kind == detail::VdbFieldKind::LevelSet ? VolumeFieldKind::LevelSet : VolumeFieldKind::Fog,
                vdb.density.data(), nullptr, nullptr, current.id);
        };
        const auto& recA = assets_.volume3(outputOf(current.inputs[0]));
        const auto dvA = toVdbDense(recA);
        if (current.kind == GeometryNodeKind::VolumeBoolean3) {
            const auto& recB = assets_.volume3(outputOf(current.inputs[1]));
            const int op = (current.booleanOperation == BooleanOperation::Difference) ? 1
                : ((current.booleanOperation == BooleanOperation::Intersection) ? 2 : 0);
            publishVdb(detail::booleanVolumeVdb(dvA, toVdbDense(recB), op));
        } else if (current.kind == GeometryNodeKind::VolumeOffset3) {
            publishVdb(detail::offsetVolumeVdb(dvA, current.scalar));
        } else if (current.kind == GeometryNodeKind::VolumeSmooth3) {
            publishVdb(detail::smoothVolumeVdb(dvA, static_cast<int>(current.integerParameter), static_cast<int>(current.volumeDims[0])));
        } else if (current.kind == GeometryNodeKind::VolumeResample3) {
            publishVdb(detail::resampleVolumeVdb(dvA, current.scalar));
        } else if (current.kind == GeometryNodeKind::VolumeSdfToFog3) {
            publishVdb(detail::sdfToFogVolumeVdb(dvA, current.scalar));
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
    }
    if (current.outputTag != AssetKind::Empty && current.output.slot != 0) {
        const auto actualTag = assets_.record(current.output).kind;
        if (actualTag != current.outputTag) {
            throwGeometryTypeError("GeometryGraph::evaluateNode", assetKindName(current.outputTag), actualTag, current.id);
        }
    }
    current.dirty = false;
}

void GeometryGraph::requireFinite(double value, const char* message) {
    if (!std::isfinite(value)) throw std::invalid_argument(message);
}
void GeometryGraph::requirePositive(double value, const char* message) {
    if (!std::isfinite(value) || value <= 0.0) throw std::invalid_argument(message);
}
void GeometryGraph::requireNonNegative(double value, const char* message) {
    if (!std::isfinite(value) || value < 0.0) throw std::invalid_argument(message);
}
void GeometryGraph::requireFinite(Point2d p) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y))
        throw std::invalid_argument("coordinates must be finite");
}
void GeometryGraph::requireFinite(Point3d p) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
        throw std::invalid_argument("coordinates must be finite");
}
void GeometryGraph::validateMeshInput(const double* xyz, std::uint64_t vertices,
                                      const std::uint32_t* indices, std::uint64_t triangles) {
    if (vertices > UINT32_MAX || triangles > UINT32_MAX / 3)
        throw std::length_error("mesh exceeds supported index range");
    if ((vertices && !xyz) || (triangles && !indices)) throw std::invalid_argument("null mesh buffer");
    for (std::uint64_t i = 0; i < vertices * 3; ++i)
        if (!std::isfinite(xyz[i])) throw std::invalid_argument("mesh coordinates must be finite");
    for (std::uint64_t i = 0; i < triangles * 3; ++i)
        if (indices[i] >= vertices) throw std::out_of_range("mesh index out of range");
}
void GeometryGraph::publishBrep(GeometryNode& current, std::uint32_t shape, double tolerance) const {
    ShapeGuard guard{shape};
    current.output = assets_.addBrep3(shape, current.id, tolerance);
    guard.value = 0;
}

GeometryNode GeometryGraph::makeNode(GeometryNodeKind kind) const {
    GeometryNode item;
    item.kind = kind;
    item.outputTag = outputKind(kind);
    return item;
}
std::uint32_t GeometryGraph::append(GeometryNode item) {
    if (nodes_.size() > UINT32_MAX) throw std::length_error("geometry node id overflow");
    item.id = static_cast<std::uint32_t>(nodes_.size());
    nodes_.push_back(std::move(item));
    return nodes_.back().id;
}
std::uint32_t GeometryGraph::createBinary(GeometryNodeKind kind, std::uint32_t a, std::uint32_t b) {
    auto item = makeNode(kind); item.inputCount = 2; item.inputs = {a, b, 0}; return append(std::move(item));
}
std::uint32_t GeometryGraph::createTernary(GeometryNodeKind kind, std::uint32_t a, std::uint32_t b, std::uint32_t c) {
    auto item = makeNode(kind); item.inputCount = 3; item.inputs = {a, b, c}; return append(std::move(item));
}
GeometryNode& GeometryGraph::mutableNode(std::uint32_t id) const {
    if (id == 0 || id >= nodes_.size()) throw std::out_of_range("unknown geometry node");
    return nodes_[id];
}

void GeometryGraph::evaluate() const {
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
        evaluate(allTargets);
    }
}

void GeometryGraph::evaluate(std::uint32_t targetId) const {
    evaluate(std::vector<std::uint32_t>{targetId});
}

void GeometryGraph::evaluate(const std::vector<std::uint32_t>& targets) const {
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
const GeometryNode& GeometryGraph::requireNode(std::uint32_t id) const {
    if (id == 0 || id >= nodes_.size()) throw std::out_of_range("unknown geometry node");
    return nodes_[id];
}
AssetId GeometryGraph::outputOf(std::uint32_t id) const {
    const auto& item = requireNode(id);
    if (item.dirty || item.output.slot == 0) throw std::logic_error("geometry input is not evaluated");
    return item.output;
}
AssetKind GeometryGraph::outputKind(GeometryNodeKind kind) const noexcept {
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
    case GeometryNodeKind::ValidateMesh3: return AssetKind::MeshValidation3d;
    case GeometryNodeKind::MeasureBrep3:
    case GeometryNodeKind::MeasureMesh3: return AssetKind::GeometryMetrics3d;
    }
    return AssetKind::Empty;
}
void GeometryGraph::requireInput(std::uint32_t id, AssetKind expected) const {
    const auto actual = outputKind(requireNode(id).kind);
    if (actual != expected) {
        throwGeometryTypeError("GeometryGraph::requireInput", assetKindName(expected), actual, id);
    }
}

void exportGeometryAsset(const GeometryGraph& graph, std::uint32_t nodeId,
                         std::string_view filePath, GeometryExportFormat format) {
    if (filePath.empty() || filePath.find('\0') != std::string_view::npos)
        throw std::invalid_argument("invalid export file path");
    graph.evaluate(nodeId);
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
