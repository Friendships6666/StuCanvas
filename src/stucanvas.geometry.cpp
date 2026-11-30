module;

#include "geometry_cgal_ops.h"
#include "geometry_manifold_ops.h"
#include "geometry_occt.h"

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

namespace stucanvas::geometry {

namespace {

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

AssetStore::AssetStore() { records_.push_back(AssetRecord{}); }

AssetStore::~AssetStore() {
    for (const auto& brep : breps3_)
        if (brep.backendShape != 0) sc_occt_release_shape(brep.backendShape);
}

void AssetStore::reserve(std::size_t assetCount) { records_.reserve(assetCount + 1); }

AssetId AssetStore::addPoint2(Point2d value, std::uint32_t node) {
    return add(AssetKind::Point2d, Representation::Analytic2d, append(points2_, value), node);
}
AssetId AssetStore::addCircle2(Circle2d value, std::uint32_t node) {
    return add(AssetKind::Circle2d, Representation::Analytic2d, append(circles2_, value), node);
}
AssetId AssetStore::addRectangle2(Rectangle2d value, std::uint32_t node) {
    return add(AssetKind::Rectangle2d, Representation::Analytic2d, append(rectangles2_, value), node);
}
AssetId AssetStore::addPoint3(Point3d value, std::uint32_t node) {
    return add(AssetKind::Point3d, Representation::Analytic3d, append(points3_, value), node);
}
AssetId AssetStore::addSegment2(Segment2d value, std::uint32_t node) {
    return add(AssetKind::Segment2d, Representation::Analytic2d, append(segments2_, value), node);
}
AssetId AssetStore::addSegment3(Segment3d value, std::uint32_t node) {
    return add(AssetKind::Segment3d, Representation::Analytic3d, append(segments3_, value), node);
}
AssetId AssetStore::addTriangle2(Triangle2d value, std::uint32_t node) {
    return add(AssetKind::Triangle2d, Representation::Analytic2d, append(triangles2_, value), node);
}
AssetId AssetStore::addTriangle3(Triangle3d value, std::uint32_t node) {
    return add(AssetKind::Triangle3d, Representation::Analytic3d, append(triangles3_, value), node);
}
AssetId AssetStore::addMesh2Triangle(Triangle2d value, std::uint32_t node) {
    const auto positionOffset = checkedSize(positions2_.size());
    const auto indexOffset = checkedSize(indices2_.size());
    positions2_.insert(positions2_.end(), {value.a, value.b, value.c});
    indices2_.insert(indices2_.end(), {0, 1, 2});
    const Mesh2dRecord mesh{positionOffset, 3, indexOffset, 1};
    return add(AssetKind::Mesh2d, Representation::Discrete2d, append(meshes2_, mesh), node);
}
AssetId AssetStore::addBrep3(std::uint32_t backendShape, std::uint32_t node, double tolerance) {
    const auto payloadIndex = append(breps3_, Brep3dRecord{backendShape, tolerance});
    try {
        return add(AssetKind::Brep3d, Representation::Brep, payloadIndex, node);
    } catch (...) {
        breps3_.pop_back();
        throw;
    }
}
AssetId AssetStore::addValidation3(MeshValidation3d value, std::uint32_t node) {
    return add(AssetKind::MeshValidation3d, Representation::Discrete3d, append(validations3_, value), node);
}
AssetId AssetStore::addMetrics3(GeometryMetrics3d value, Representation rep, std::uint32_t node) {
    return add(AssetKind::GeometryMetrics3d, rep, append(metrics3_, value), node);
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
    const auto positionOffset = checkedSize(positions3_.size() / 3);
    const auto indexOffset = checkedSize(indices3_.size());
    if (vertexCount != 0) positions3_.insert(positions3_.end(), xyz, xyz + vertexCount * 3);
    if (triangleCount != 0) indices3_.insert(indices3_.end(), indices, indices + triangleCount * 3);
    const Mesh3dRecord mesh{positionOffset, static_cast<std::uint32_t>(vertexCount),
                            indexOffset, static_cast<std::uint32_t>(triangleCount)};
    return add(AssetKind::Mesh3d, Representation::Discrete3d, append(meshes3_, mesh), node);
}

const AssetRecord& AssetStore::record(AssetId id) const {
    validate(id);
    return records_[id.slot];
}
const Point2d& AssetStore::point2(AssetId id) const { return payload(points2_, id, AssetKind::Point2d); }
const Circle2d& AssetStore::circle2(AssetId id) const { return payload(circles2_, id, AssetKind::Circle2d); }
const Rectangle2d& AssetStore::rectangle2(AssetId id) const { return payload(rectangles2_, id, AssetKind::Rectangle2d); }
const Point3d& AssetStore::point3(AssetId id) const { return payload(points3_, id, AssetKind::Point3d); }
const Segment2d& AssetStore::segment2(AssetId id) const { return payload(segments2_, id, AssetKind::Segment2d); }
const Segment3d& AssetStore::segment3(AssetId id) const { return payload(segments3_, id, AssetKind::Segment3d); }
const Triangle2d& AssetStore::triangle2(AssetId id) const { return payload(triangles2_, id, AssetKind::Triangle2d); }
const Triangle3d& AssetStore::triangle3(AssetId id) const { return payload(triangles3_, id, AssetKind::Triangle3d); }
const Mesh3dRecord& AssetStore::mesh3(AssetId id) const { return payload(meshes3_, id, AssetKind::Mesh3d); }
const Brep3dRecord& AssetStore::brep3(AssetId id) const { return payload(breps3_, id, AssetKind::Brep3d); }
const MeshValidation3d& AssetStore::validation3(AssetId id) const {
    return payload(validations3_, id, AssetKind::MeshValidation3d);
}
const GeometryMetrics3d& AssetStore::metrics3(AssetId id) const {
    return payload(metrics3_, id, AssetKind::GeometryMetrics3d);
}
const double* AssetStore::mesh3Positions(const Mesh3dRecord& mesh) const noexcept {
    return positions3_.data() + static_cast<std::size_t>(mesh.positionOffset) * 3;
}
const std::uint32_t* AssetStore::mesh3Indices(const Mesh3dRecord& mesh) const noexcept {
    return indices3_.data() + mesh.indexOffset;
}

template <class T>
std::uint32_t AssetStore::append(std::vector<T>& pool, const T& value) {
    const auto index = checkedSize(pool.size());
    pool.push_back(value);
    return index;
}
std::uint32_t AssetStore::checkedSize(std::size_t value) {
    if (value > UINT32_MAX) throw std::length_error("asset pool exceeds 32-bit index range");
    return static_cast<std::uint32_t>(value);
}
AssetId AssetStore::add(AssetKind kind, Representation representation,
                        std::uint32_t payloadIndex, std::uint32_t node) {
    const auto slot = checkedSize(records_.size());
    records_.push_back(AssetRecord{kind, representation, payloadIndex, node, 0});
    return AssetId{slot};
}
void AssetStore::validate(AssetId id) const {
    if (id.slot == 0 || id.slot >= records_.size())
        throw std::out_of_range("invalid append-only asset handle");
}
template <class T>
const T& AssetStore::payload(const std::vector<T>& pool, AssetId id, AssetKind expected) const {
    const auto& asset = record(id);
    if (asset.kind != expected || asset.payloadIndex >= pool.size())
        throw std::invalid_argument("asset representation mismatch");
    return pool[asset.payloadIndex];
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

std::uint32_t GeometryGraph::createPoint2(Point2d value) {
    requireFinite(value);
    auto item = makeNode(GeometryNodeKind::Point2);
    item.point2 = value;
    const auto id = append(std::move(item));
    nodes_[id].output = assets_.addPoint2(value, id);
    nodes_[id].dirty = false;
    return id;
}

std::uint32_t GeometryGraph::createCircle2(Point2d center, double radius) {
    requireFinite(center);
    requirePositive(radius, "invalid circle");
    auto item = makeNode(GeometryNodeKind::Circle2);
    item.point2 = center;
    item.scalar = radius;
    const auto id = append(std::move(item));
    nodes_[id].output = assets_.addCircle2(Circle2d{center, radius}, id);
    nodes_[id].dirty = false;
    return id;
}

std::uint32_t GeometryGraph::createRectangle2(Point2d minimum, Point2d maximum) {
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

std::uint32_t GeometryGraph::createSquare2(Point2d center, double side) {
    requireFinite(center);
    requirePositive(side, "square side must be positive");
    const double half = side * 0.5;
    return createRectangle2(Point2d{center.x - half, center.y - half},
                            Point2d{center.x + half, center.y + half});
}

std::uint32_t GeometryGraph::createBrepPrimitive(GeometryNodeKind kind, Point3d origin,
                                                 double a, double b, double c) {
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

std::uint32_t GeometryGraph::createExtrudeCircleBrep3(std::uint32_t circle, double height) {
    requireInput(circle, AssetKind::Circle2d);
    requirePositive(height, "extrude height must be positive");
    auto item = makeNode(GeometryNodeKind::ExtrudeBrep3);
    item.inputCount = 1;
    item.inputs[0] = circle;
    item.scalar = height;
    item.integerParameter = 0;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createExtrudeRectangleBrep3(std::uint32_t rectangle, double height) {
    requireInput(rectangle, AssetKind::Rectangle2d);
    requirePositive(height, "extrude height must be positive");
    auto item = makeNode(GeometryNodeKind::ExtrudeBrep3);
    item.inputCount = 1;
    item.inputs[0] = rectangle;
    item.scalar = height;
    item.integerParameter = 1;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createSweepCircleBrep3(std::uint32_t circle, Point3d start, Point3d end) {
    requireInput(circle, AssetKind::Circle2d);
    requireFinite(start);
    requireFinite(end);
    if (start.x == end.x && start.y == end.y && start.z == end.z)
        throw std::invalid_argument("sweep spine must have non-zero length");
    const auto pathStart = createPoint3(start);
    const auto pathEnd = createPoint3(end);
    const auto path = createSegment3(pathStart, pathEnd);
    auto item = makeNode(GeometryNodeKind::SweepBrep3);
    item.inputCount = 2;
    item.inputs[0] = circle;
    item.inputs[1] = path;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createBrepEdgeFeature(std::uint32_t brep, GeometryNodeKind kind, double amount) {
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

std::uint32_t GeometryGraph::createDraftBrep3(std::uint32_t brep, std::uint32_t faceIndex,
                                              double angleRadians, double neutralZ) {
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

std::uint32_t GeometryGraph::createTorusBrep3(Point3d origin, double majorRadius, double minorRadius) {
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

std::uint32_t GeometryGraph::createRevolveCircleBrep3(std::uint32_t circle, double angleRadians) {
    requireInput(circle, AssetKind::Circle2d);
    requirePositive(angleRadians, "revolve angle must be positive");
    const auto profile = assets_.circle2(node(circle).output);
    if (!(profile.center.x - profile.radius > 0.0))
        throw std::invalid_argument("revolve profile must lie strictly on positive X side of Y axis");
    auto item = makeNode(GeometryNodeKind::RevolveBrep3);
    item.inputCount = 1;
    item.inputs[0] = circle;
    item.scalar = angleRadians;
    item.integerParameter = 0;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createRevolveRectangleBrep3(std::uint32_t rectangle, double angleRadians) {
    requireInput(rectangle, AssetKind::Rectangle2d);
    requirePositive(angleRadians, "revolve angle must be positive");
    const auto profile = assets_.rectangle2(node(rectangle).output);
    if (!(profile.minimum.x > 0.0))
        throw std::invalid_argument("revolve profile must lie strictly on positive X side of Y axis");
    auto item = makeNode(GeometryNodeKind::RevolveBrep3);
    item.inputCount = 1;
    item.inputs[0] = rectangle;
    item.scalar = angleRadians;
    item.integerParameter = 1;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createShellBrep3(std::uint32_t brep, std::uint32_t faceIndex, double thickness) {
    requireInput(brep, AssetKind::Brep3d);
    requirePositive(thickness, "shell thickness must be positive");
    auto item = makeNode(GeometryNodeKind::ShellBrep3);
    item.inputCount = 1;
    item.inputs[0] = brep;
    item.integerParameter = faceIndex;
    item.scalar = thickness;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createTransformBrep3(std::uint32_t brep, Point3d translation,
                                                  Point3d rotationDegrees, double uniformScale) {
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

std::uint32_t GeometryGraph::createMirrorBrep3(std::uint32_t brep, Point3d planePoint, Point3d planeNormal) {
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

std::uint32_t GeometryGraph::createWedgeBrep3(double dx, double dy, double dz, double ltx) {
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

std::uint32_t GeometryGraph::createLoftCirclesBrep3(std::uint32_t circle0, double z0,
                                                    std::uint32_t circle1, double z1) {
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

std::uint32_t GeometryGraph::createLoftRectanglesBrep3(std::uint32_t rect0, double z0,
                                                       std::uint32_t rect1, double z1) {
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

std::uint32_t GeometryGraph::createMesh3(const double* positions, std::uint64_t vertexCount,
                                         const std::uint32_t* indices, std::uint64_t triangleCount) {
    validateMeshInput(positions, vertexCount, indices, triangleCount);
    auto item = makeNode(GeometryNodeKind::RawMesh3);
    const auto id = append(std::move(item));
    nodes_[id].output = assets_.addMesh3(positions, vertexCount, indices, triangleCount, id);
    nodes_[id].dirty = false;
    return id;
}

std::uint32_t GeometryGraph::createSegment2(std::uint32_t a, std::uint32_t b) {
    requireInput(a, AssetKind::Point2d);
    requireInput(b, AssetKind::Point2d);
    return createBinary(GeometryNodeKind::Segment2, a, b);
}

std::uint32_t GeometryGraph::createSegment3(std::uint32_t a, std::uint32_t b) {
    requireInput(a, AssetKind::Point3d);
    requireInput(b, AssetKind::Point3d);
    return createBinary(GeometryNodeKind::Segment3, a, b);
}

std::uint32_t GeometryGraph::createTriangle2(std::uint32_t a, std::uint32_t b, std::uint32_t c) {
    requireInput(a, AssetKind::Point2d);
    requireInput(b, AssetKind::Point2d);
    requireInput(c, AssetKind::Point2d);
    return createTernary(GeometryNodeKind::Triangle2, a, b, c);
}

std::uint32_t GeometryGraph::createTriangle3(std::uint32_t a, std::uint32_t b, std::uint32_t c) {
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

std::uint32_t GeometryGraph::createBoxBrep3(Point3d minimum, Point3d maximum, double tolerance) {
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

std::uint32_t GeometryGraph::createBrepBoolean3(std::uint32_t a, std::uint32_t b,
                                                BooleanOperation operation, double fuzzyTolerance) {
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

std::uint32_t GeometryGraph::createTessellateBrep3(std::uint32_t brep, double linearTolerance,
                                                   double angularTolerance) {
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

std::uint32_t GeometryGraph::createBoxMesh3(Point3d size, bool centered) {
    requirePositive(size.x, "mesh box dimensions must be positive");
    requirePositive(size.y, "mesh box dimensions must be positive");
    requirePositive(size.z, "mesh box dimensions must be positive");
    auto item = makeNode(GeometryNodeKind::BoxMesh3);
    item.point3 = size;
    item.integerParameter = centered ? 1u : 0u;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createSphereMesh3(double radius, std::int32_t circularSegments) {
    requirePositive(radius, "mesh sphere radius must be positive");
    if (circularSegments < 0) throw std::invalid_argument("segments must be non-negative");
    auto item = makeNode(GeometryNodeKind::SphereMesh3);
    item.scalar = radius;
    item.integerParameter = static_cast<std::uint32_t>(circularSegments);
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createCylinderMesh3(double height, double radiusLow, double radiusHigh,
                                                 std::int32_t circularSegments, bool centered) {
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

std::uint32_t GeometryGraph::createExtrudeCircleMesh3(std::uint32_t circle, double height,
                                                      std::int32_t circularSegments) {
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

std::uint32_t GeometryGraph::createExtrudeRectangleMesh3(std::uint32_t rectangle, double height) {
    requireInput(rectangle, AssetKind::Rectangle2d);
    requirePositive(height, "mesh extrude height must be positive");
    auto item = makeNode(GeometryNodeKind::ExtrudeMesh3);
    item.inputCount = 1;
    item.inputs[0] = rectangle;
    item.scalar = height;
    item.integerParameter = 1;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createRevolveCircleMesh3(std::uint32_t circle, double revolveDegrees,
                                                      std::int32_t circularSegments) {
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

std::uint32_t GeometryGraph::createTransformMesh3(std::uint32_t meshNode, Point3d translation,
                                                  Point3d rotationDegrees, Point3d scale) {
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

std::uint32_t GeometryGraph::createMirrorMesh3(std::uint32_t meshNode, Point3d normal) {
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

std::uint32_t GeometryGraph::createTrimMesh3(std::uint32_t meshNode, Point3d normal, double originOffset) {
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

std::uint32_t GeometryGraph::createRefineMesh3(std::uint32_t meshNode, double maxEdgeLength) {
    requireInput(meshNode, AssetKind::Mesh3d);
    requirePositive(maxEdgeLength, "refine max edge length must be positive");
    auto item = makeNode(GeometryNodeKind::RefineMesh3);
    item.inputCount = 1;
    item.inputs[0] = meshNode;
    item.scalar = maxEdgeLength;
    return append(std::move(item));
}

std::uint32_t GeometryGraph::createRemesh3(std::uint32_t meshNode, double targetEdgeLength,
                                           std::uint32_t iterations) {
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

std::uint32_t GeometryGraph::createSmoothMesh3(std::uint32_t meshNode, double timeStep,
                                               std::uint32_t iterations) {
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

std::uint32_t GeometryGraph::createTorusMesh3(double majorRadius, double minorRadius,
                                              std::int32_t circularSegments) {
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

std::uint32_t GeometryGraph::createScrewMesh3(double length, double majorRadius, double minorRadius,
                                              double pitch, std::int32_t circularSegments,
                                              bool centered) {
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

std::uint32_t GeometryGraph::createSimplifyMesh3(std::uint32_t meshNode, double targetRatio) {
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

std::uint32_t GeometryGraph::createSmoothRefineMesh3(std::uint32_t meshNode, double minSharpAngleDeg,
                                                     double minSmoothness, std::int32_t subdivisions) {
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

std::uint32_t GeometryGraph::createMeshBoolean3(std::uint32_t a, std::uint32_t b,
                                                BooleanOperation operation, MeshBooleanMode mode) {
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

void GeometryGraph::setTransformMesh3(std::uint32_t nodeId, Point3d translation,
                                      Point3d rotationDegrees, Point3d scale) {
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

void GeometryGraph::setMaterial(std::uint32_t nodeId, std::uint32_t materialId) {
    mutableNode(nodeId).artMaterialId = materialId;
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

void GeometryGraph::evaluateNode(std::uint32_t id) {
    auto& current = mutableNode(id);
    if (!current.dirty) return;
    for (std::size_t i = 0; i < current.inputCount; ++i) evaluateNode(current.inputs[i]);
    switch (current.kind) {
    case GeometryNodeKind::Point2:
    case GeometryNodeKind::Point3:
    case GeometryNodeKind::RawMesh3:
    case GeometryNodeKind::BoxBrep3:
    case GeometryNodeKind::Circle2:
    case GeometryNodeKind::Rectangle2:
        current.dirty = false;
        return;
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
        const auto profile = assets_.circle2(outputOf(current.inputs[0]));
        ScMeshBuffer buffer{};
        const auto status = sc_manifold_revolve_circle(
            profile.center.x, profile.center.y, profile.radius,
            static_cast<std::int32_t>(current.integerParameter), current.scalar, &buffer);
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
        if (status != 0) throw std::runtime_error("OCCT B-rep boolean failed");
        try { current.output = assets_.addBrep3(shape, current.id, std::max(a.tolerance, b.tolerance)); }
        catch (...) { sc_occt_release_shape(shape); throw; }
        break;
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
void GeometryGraph::publishBrep(GeometryNode& current, std::uint32_t shape, double tolerance) {
    ShapeGuard guard{shape};
    current.output = assets_.addBrep3(shape, current.id, tolerance);
    guard.value = 0;
}

AssetStore::Checkpoint AssetStore::checkpoint() const noexcept {
    Checkpoint cp{};
    cp.records = records_.size();
    cp.points2 = points2_.size();
    cp.circles2 = circles2_.size();
    cp.rectangles2 = rectangles2_.size();
    cp.points3 = points3_.size();
    cp.segments2 = segments2_.size();
    cp.segments3 = segments3_.size();
    cp.triangles2 = triangles2_.size();
    cp.triangles3 = triangles3_.size();
    cp.meshes2 = meshes2_.size();
    cp.positions2 = positions2_.size();
    cp.indices2 = indices2_.size();
    cp.meshes3 = meshes3_.size();
    cp.positions3 = positions3_.size();
    cp.indices3 = indices3_.size();
    cp.breps3 = breps3_.size();
    cp.validations3 = validations3_.size();
    cp.metrics3 = metrics3_.size();
    return cp;
}

void AssetStore::rollbackTo(const Checkpoint& cp) noexcept {
    for (std::size_t i = cp.breps3; i < breps3_.size(); ++i) {
        if (breps3_[i].backendShape != 0) {
            sc_occt_release_shape(breps3_[i].backendShape);
        }
    }
    records_.resize(std::min(cp.records, records_.size()));
    points2_.resize(std::min(cp.points2, points2_.size()));
    circles2_.resize(std::min(cp.circles2, circles2_.size()));
    rectangles2_.resize(std::min(cp.rectangles2, rectangles2_.size()));
    points3_.resize(std::min(cp.points3, points3_.size()));
    segments2_.resize(std::min(cp.segments2, segments2_.size()));
    segments3_.resize(std::min(cp.segments3, segments3_.size()));
    triangles2_.resize(std::min(cp.triangles2, triangles2_.size()));
    triangles3_.resize(std::min(cp.triangles3, triangles3_.size()));
    meshes2_.resize(std::min(cp.meshes2, meshes2_.size()));
    positions2_.resize(std::min(cp.positions2, positions2_.size()));
    indices2_.resize(std::min(cp.indices2, indices2_.size()));
    meshes3_.resize(std::min(cp.meshes3, meshes3_.size()));
    positions3_.resize(std::min(cp.positions3, positions3_.size()));
    indices3_.resize(std::min(cp.indices3, indices3_.size()));
    breps3_.resize(std::min(cp.breps3, breps3_.size()));
    validations3_.resize(std::min(cp.validations3, validations3_.size()));
    metrics3_.resize(std::min(cp.metrics3, metrics3_.size()));
}

void GeometryGraph::commitStaticCheckpoint() noexcept {
    staticCheckpoint_ = assets_.checkpoint();
    staticNodeCount_ = nodes_.size();
    hasStaticCheckpoint_ = true;
}

void GeometryGraph::resetTransientFrame() noexcept {
    if (!hasStaticCheckpoint_) {
        return;
    }
    assets_.rollbackTo(staticCheckpoint_);
    for (std::size_t i = 1; i < nodes_.size(); ++i) {
        if (nodes_[i].output.slot >= staticCheckpoint_.records) {
            nodes_[i].output = AssetId{};
            nodes_[i].dirty = true;
        }
    }
    if (nodes_.size() > staticNodeCount_) {
        nodes_.resize(staticNodeCount_);
    }
}
GeometryNode GeometryGraph::makeNode(GeometryNodeKind kind) const { GeometryNode item; item.kind = kind; return item; }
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
GeometryNode& GeometryGraph::mutableNode(std::uint32_t id) {
    if (id == 0 || id >= nodes_.size()) throw std::out_of_range("unknown geometry node");
    return nodes_[id];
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
    case GeometryNodeKind::Point2: return AssetKind::Point2d;
    case GeometryNodeKind::Point3: return AssetKind::Point3d;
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
    case GeometryNodeKind::MirrorBrep3: return AssetKind::Brep3d;
    case GeometryNodeKind::TessellateBrep3:
    case GeometryNodeKind::BoxMesh3:
    case GeometryNodeKind::SphereMesh3:
    case GeometryNodeKind::CylinderMesh3:
    case GeometryNodeKind::TorusMesh3:
    case GeometryNodeKind::ScrewMesh3:
    case GeometryNodeKind::ExtrudeMesh3:
    case GeometryNodeKind::RevolveMesh3:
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
    case GeometryNodeKind::BooleanMesh3: return AssetKind::Mesh3d;
    case GeometryNodeKind::ValidateMesh3: return AssetKind::MeshValidation3d;
    case GeometryNodeKind::MeasureBrep3:
    case GeometryNodeKind::MeasureMesh3: return AssetKind::GeometryMetrics3d;
    }
    return AssetKind::Empty;
}
void GeometryGraph::requireInput(std::uint32_t id, AssetKind expected) const {
    if (outputKind(requireNode(id).kind) != expected) throw std::invalid_argument("geometry input port type mismatch");
}

void exportGeometryAsset(const GeometryGraph& graph, std::uint32_t nodeId,
                         std::string_view filePath, GeometryExportFormat format) {
    if (filePath.empty() || filePath.find('\0') != std::string_view::npos)
        throw std::invalid_argument("invalid export file path");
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
