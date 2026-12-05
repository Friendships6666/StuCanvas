#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <variant>
#include <vector>
#include <stuplot/utils/interval.hpp>

import stucanvas;

using namespace stucanvas::backend;
using namespace stucanvas::geometry;
using namespace stucanvas::svgx;

namespace {

template <class Fn>
void expectThrowsInvariant(GeometryGraph& graph, Fn&& fn) {
    const auto nodesBefore = graph.nodeCount();
    const auto assetsBefore = graph.assets().size();
    bool threw = false;
    try {
        fn();
    } catch (const std::exception&) {
        threw = true;
    }
    assert(threw);
    assert(graph.nodeCount() == nodesBefore);
    assert(graph.assets().size() == assetsBefore);
}

void assertValidClosedMesh(GeometryGraph& graph, std::uint32_t meshNode, const char* label = "mesh") {
    const auto validation = graph.createValidateMesh3(meshNode);
    graph.evaluate();
    const auto result = graph.assets().validation3(graph.node(validation).output);
    if (!result.valid || !result.closed || result.selfIntersecting) {
        std::cerr << "mesh validation failed for " << label
                  << ": valid=" << result.valid
                  << " closed=" << result.closed
                  << " selfIntersecting=" << result.selfIntersecting << "\n";
    }
    assert(result.valid);
    assert(result.closed);
    assert(!result.selfIntersecting);
}

struct MeshBounds {
    Point3d min{};
    Point3d max{};
};

MeshBounds meshBounds(const GeometryGraph& graph, std::uint32_t meshNode) {
    const auto& mesh = graph.assets().mesh3(graph.node(meshNode).output);
    assert(mesh.positionCount > 0);
    const double* pos = graph.assets().mesh3Positions(mesh);
    MeshBounds bounds{Point3d{pos[0], pos[1], pos[2]}, Point3d{pos[0], pos[1], pos[2]}};
    for (std::uint32_t i = 1; i < mesh.positionCount; ++i) {
        bounds.min.x = std::min(bounds.min.x, pos[i * 3 + 0]);
        bounds.min.y = std::min(bounds.min.y, pos[i * 3 + 1]);
        bounds.min.z = std::min(bounds.min.z, pos[i * 3 + 2]);
        bounds.max.x = std::max(bounds.max.x, pos[i * 3 + 0]);
        bounds.max.y = std::max(bounds.max.y, pos[i * 3 + 1]);
        bounds.max.z = std::max(bounds.max.z, pos[i * 3 + 2]);
    }
    return bounds;
}

} // namespace

int main() {
    Timeline timeline(FrameRate{30000, 1001});
    assert(timeline.frameRate() == FrameRate(30000, 1001));
    timeline.addClip(Clip{10, FrameTime{5}, 4, 1, false, Easing::Linear});
    timeline.addClip(Clip{20, FrameTime{0}, 8, 2, true, Easing::SmoothStep});
    assert(timeline.activeClips(FrameTime{5}).size() == 2);
    assert(timeline.activeClips(FrameTime{8}).size() == 1);
    assert(timeline.activeClips(FrameTime{9}).empty());
    assert(std::abs(timeline.findClip(10)->progressAt(FrameTime{7}) - 2.0 / 3.0) < 1e-12);
    assert(timeline.findClip(20)->progressAt(FrameTime{0}) == 1.0);
    timeline.seek(FrameTime{12});
    timeline.advance(-4);
    assert(timeline.currentTime() == FrameTime{8});

    constexpr auto firstFrame = std::numeric_limits<std::int64_t>::min();
    constexpr auto lastFrame = std::numeric_limits<std::int64_t>::max();
    const Clip earlyClip{.start = {.frame = firstFrame}, .duration = 2};
    assert(earlyClip.activeAt(FrameTime{.frame = firstFrame + 1}));
    assert(!earlyClip.activeAt(FrameTime{.frame = lastFrame}));
    assert(earlyClip.progressAt(FrameTime{.frame = lastFrame}) == 1.0);
    const Clip lateClip{.start = {.frame = lastFrame - 2}, .duration = 2};
    assert(lateClip.progressAt(FrameTime{.frame = firstFrame}) == 0.0);

    RatingTrack incrementalTrack;
    incrementalTrack.addKeyframe(0.0, 0.0, rating::smooth).addKeyframe(1.0, 1.0);
    assert(std::abs(incrementalTrack.evaluate(0.25) - 0.15625) < 1e-12);

    DependencyGraph graph;
    graph.addNode(3);
    graph.addNode(1);
    graph.addNode(2);
    graph.setDependencies(2, {1});
    graph.setDependencies(3, {2});
    assert((graph.topologicalOrder() == std::vector<NodeId>{1, 2, 3}));
    graph.markClean(1);
    graph.markClean(2);
    graph.markClean(3);
    graph.markDirty(1);
    assert((graph.dirtyOrder() == std::vector<NodeId>{1, 2, 3}));
    graph.markClean(1);
    assert((graph.dirtyOrder() == std::vector<NodeId>{2, 3}));

    graph.markDirty(1);
    std::vector<NodeId> evaluated;
    graph.evaluateDirty([&](NodeId id) { evaluated.push_back(id); }, 2);
    assert((evaluated == std::vector<NodeId>{1, 2, 3}));

    DependencyGraph parallelGraph;
    for (NodeId id = 1; id <= 256; ++id) parallelGraph.addNode(id);
    std::atomic_size_t evaluatedCount{};
    parallelGraph.evaluateDirty([&](NodeId) { evaluatedCount.fetch_add(1, std::memory_order_relaxed); }, 4);
    assert(evaluatedCount.load(std::memory_order_relaxed) == 256);

    DependencyGraph cycleGraph;
    cycleGraph.addNode(1);
    cycleGraph.addNode(2);
    cycleGraph.setDependencies(1, {2});
    cycleGraph.setDependencies(2, {1});
    bool cycleRejected = false;
    try { static_cast<void>(cycleGraph.topologicalOrder()); }
    catch (const std::logic_error&) { cycleRejected = true; }
    assert(cycleRejected);
    assert((graph.topologicalOrder() == std::vector<NodeId>{1, 2, 3}));

    bool duplicateClipRejected = false;
    try { timeline.addClip(Clip{10, FrameTime{0}, 1}); }
    catch (const std::invalid_argument&) { duplicateClipRejected = true; }
    assert(duplicateClipRejected);

    GeometryGraph geometry(8);
    const auto p2a = geometry.createPoint2(Point2d{1.0, 2.0});
    const auto p2b = geometry.createPoint2(Point2d{3.0, 4.0});
    const auto segment2 = geometry.createSegment2({.a = p2a, .b = p2b});
    geometry.evaluate();
    assert(geometry.assets().record(geometry.node(segment2).output).kind == AssetKind::Segment2d);
    assert(geometry.assets().segment2(geometry.node(segment2).output).b.x == 3.0);
    const auto p3 = geometry.createPoint3(Point3d{1.0, 2.0, 3.0});
    bool dimensionRejected = false;
    try { static_cast<void>(geometry.createSegment2({.a = p2a, .b = p3})); }
    catch (const std::exception&) { dimensionRejected = true; }
    assert(dimensionRejected);
    const auto p2c = geometry.createPoint2(Point2d{2.0, 5.0});
    const auto triangle2 = geometry.createTriangle2({.a = p2a, .b = p2b, .c = p2c});
    const auto mesh2 = geometry.createTriangulate2(triangle2);
    geometry.evaluate();
    assert(geometry.assets().record(geometry.node(mesh2).output).kind == AssetKind::Mesh2d);
    const auto p3b = geometry.createPoint3(Point3d{2.0, 2.0, 3.0});
    const auto p3c = geometry.createPoint3(Point3d{1.0, 3.0, 3.0});
    const auto triangle3 = geometry.createTriangle3({.a = p3, .b = p3b, .c = p3c});
    const auto mesh3 = geometry.createTriangulate3(triangle3);
    geometry.evaluate();
    assert(geometry.assets().record(geometry.node(mesh3).output).kind == AssetKind::Mesh3d);
    const auto circle = geometry.createCircle2({.centerPointId = geometry.createPoint2(Point2d{0.0, 0.0}), .radius = 0.25});
    const auto sweep = geometry.createSweepCircleBrep3({.circle = circle, .start = Point3d{2.0, 3.0, 0.0}, .end = Point3d{2.0, 3.0, 1.0}});
    geometry.evaluate();
    assert(geometry.assets().record(geometry.node(sweep).output).kind == AssetKind::Brep3d);
    const auto sweepStats = geometry.brepStats(geometry.node(sweep).output);
    assert(sweepStats.solids == 1);
    assert(sweepStats.faces >= 3);
    const auto sweepMesh = geometry.createTessellateBrep3({.brep = sweep, .linearTolerance = 0.01});
    geometry.evaluate();
    assertValidClosedMesh(geometry, sweepMesh, "sweepMesh");

    const auto sphere = geometry.createBrepPrimitive({.kind = GeometryNodeKind::SphereBrep3, .origin = Point3d{0.0, 0.0, 0.0}, .a = 0.8});
    geometry.evaluate();
    assert(geometry.brepStats(geometry.node(sphere).output).solids == 1);
    const auto sphereMesh = geometry.createTessellateBrep3({.brep = sphere, .linearTolerance = 0.02});
    geometry.evaluate();
    assertValidClosedMesh(geometry, sphereMesh, "sphereMesh");

    const auto cylinder = geometry.createBrepPrimitive({.kind = GeometryNodeKind::CylinderBrep3, .origin = Point3d{1.0, 0.0, 0.0}, .a = 0.5, .b = 1.5});
    geometry.evaluate();
    assert(geometry.brepStats(geometry.node(cylinder).output).solids == 1);
    const auto cylinderMesh = geometry.createTessellateBrep3({.brep = cylinder, .linearTolerance = 0.02});
    geometry.evaluate();
    assertValidClosedMesh(geometry, cylinderMesh, "cylinderMesh");

    const auto cone = geometry.createBrepPrimitive({.kind = GeometryNodeKind::ConeBrep3, .origin = Point3d{-1.0, 0.0, 0.0}, .a = 0.6, .b = 0.2, .c = 1.2});
    geometry.evaluate();
    assert(geometry.brepStats(geometry.node(cone).output).solids == 1);
    const auto coneMesh = geometry.createTessellateBrep3({.brep = cone, .linearTolerance = 0.02});
    geometry.evaluate();
    assertValidClosedMesh(geometry, coneMesh, "coneMesh");

    const auto torusBrep = geometry.createTorusBrep3({.origin = Point3d{0.0, 0.0, 0.0}, .majorRadius = 1.5, .minorRadius = 0.4});
    geometry.evaluate();
    assert(geometry.brepStats(geometry.node(torusBrep).output).solids == 1);
    const auto torusBrepMesh = geometry.createTessellateBrep3({.brep = torusBrep, .linearTolerance = 0.02});
    geometry.evaluate();
    assertValidClosedMesh(geometry, torusBrepMesh, "torusBrepMesh");

    const auto revCircleProfile = geometry.createCircle2({.centerPointId = geometry.createPoint2(Point2d{2.0, 0.0}), .radius = 0.4});
    const auto revCircleBrep = geometry.createRevolveCircleBrep3({.circle = revCircleProfile, .angleRadians = 2.0 * 3.14159265358979323846});
    geometry.evaluate();
    assert(geometry.brepStats(geometry.node(revCircleBrep).output).solids == 1);
    const auto revRectProfile = geometry.createRectangle2({.minimum = Point2d{1.5, -0.5}, .maximum = Point2d{2.5, 0.5}});
    const auto revRectBrep = geometry.createRevolveRectangleBrep3({.rectangle = revRectProfile, .angleRadians = 3.14159265358979323846});
    geometry.evaluate();
    assert(geometry.brepStats(geometry.node(revRectBrep).output).solids == 1);
    const auto revRectMesh = geometry.createTessellateBrep3({.brep = revRectBrep, .linearTolerance = 0.02});
    geometry.evaluate();
    assertValidClosedMesh(geometry, revRectMesh, "revRectBrepMesh");

    const auto wedgeBrep = geometry.createWedgeBrep3({.dx = 2.0, .dy = 1.5, .dz = 1.0, .ltx = 0.8});
    geometry.evaluate();
    assert(geometry.brepStats(geometry.node(wedgeBrep).output).solids == 1);
    const auto wedgeMesh = geometry.createTessellateBrep3({.brep = wedgeBrep, .linearTolerance = 0.02});
    geometry.evaluate();
    assertValidClosedMesh(geometry, wedgeMesh, "wedgeBrepMesh");

    const auto loftCircleA = geometry.createCircle2({.centerPointId = geometry.createPoint2(Point2d{0.0, 0.0}), .radius = 0.8});
    const auto loftCircleB = geometry.createCircle2({.centerPointId = geometry.createPoint2(Point2d{0.0, 0.0}), .radius = 0.3});
    const auto loftCircles = geometry.createLoftCirclesBrep3({.circle0 = loftCircleA, .z0 = 0.0, .circle1 = loftCircleB, .z1 = 1.5});
    geometry.evaluate();
    assert(geometry.brepStats(geometry.node(loftCircles).output).solids == 1);
    const auto loftCirclesMesh = geometry.createTessellateBrep3({.brep = loftCircles, .linearTolerance = 0.02});
    geometry.evaluate();
    assertValidClosedMesh(geometry, loftCirclesMesh, "loftCirclesBrepMesh");

    const auto loftRectA = geometry.createRectangle2({.minimum = Point2d{0.0, 0.0}, .maximum = Point2d{2.0, 2.0}});
    const auto loftRectB = geometry.createRectangle2({.minimum = Point2d{0.5, 0.5}, .maximum = Point2d{1.5, 1.5}});
    const auto loftRects = geometry.createLoftRectanglesBrep3({.rect0 = loftRectA, .z0 = 0.0, .rect1 = loftRectB, .z1 = 1.5});
    geometry.evaluate();
    assert(geometry.brepStats(geometry.node(loftRects).output).solids == 1);
    const auto loftRectsMesh = geometry.createTessellateBrep3({.brep = loftRects, .linearTolerance = 0.02});
    geometry.evaluate();
    assertValidClosedMesh(geometry, loftRectsMesh, "loftRectsBrepMesh");

    const auto extrudeCircle = geometry.createExtrudeCircleBrep3({.circle = circle, .height = 1.5});
    geometry.evaluate();
    assert(geometry.brepStats(geometry.node(extrudeCircle).output).solids == 1);
    const auto rect = geometry.createRectangle2({.minimum = Point2d{0.0, 0.0}, .maximum = Point2d{1.0, 1.0}});
    const auto extrudeRect = geometry.createExtrudeRectangleBrep3({.rectangle = rect, .height = 2.0});
    geometry.evaluate();
    assert(geometry.brepStats(geometry.node(extrudeRect).output).solids == 1);

    const auto box = geometry.createBoxBrep3({.minimum = Point3d{0.0, 0.0, 0.0}, .maximum = Point3d{1.0, 2.0, 3.0}});
    assert(geometry.assets().record(geometry.node(box).output).representation == Representation::Brep);
    const auto boxRecordBefore = geometry.assets().brep3(geometry.node(box).output);
    const auto boxStatsBefore = geometry.brepStats(geometry.node(box).output);
    assert(boxStatsBefore.solids == 1);
    assert(boxStatsBefore.faces == 6);
    assert(boxStatsBefore.edges == 12);

    const auto boxMetricsNode = geometry.createMeasureBrep3(box);
    geometry.evaluate();
    const auto boxMetrics = geometry.assets().metrics3(geometry.node(boxMetricsNode).output);
    assert(std::abs(boxMetrics.volume - 6.0) < 1e-9);
    assert(std::abs(boxMetrics.surfaceArea - 22.0) < 1e-9);

    const auto chamfered = geometry.createBrepEdgeFeature({.brep = box, .kind = GeometryNodeKind::ChamferBrep3, .amount = 0.05});
    geometry.evaluate();
    const auto chamferStats = geometry.brepStats(geometry.node(chamfered).output);
    assert(chamferStats.solids == 1);
    assert(chamferStats.faces > boxStatsBefore.faces);

    const auto filleted = geometry.createBrepEdgeFeature({.brep = box, .kind = GeometryNodeKind::FilletBrep3, .amount = 0.05});
    geometry.evaluate();
    const auto filletStats = geometry.brepStats(geometry.node(filleted).output);
    assert(filletStats.solids == 1);
    assert(filletStats.faces > boxStatsBefore.faces);
    const auto filletMesh = geometry.createTessellateBrep3({.brep = filleted, .linearTolerance = 0.01});
    geometry.evaluate();
    assertValidClosedMesh(geometry, filletMesh, "filletMesh");

    const auto drafted = geometry.createDraftBrep3({.brep = box, .faceIndex = 0, .angleRadians = 0.08, .neutralZ = 0.0});
    geometry.evaluate();
    assert(geometry.brepStats(geometry.node(drafted).output).solids == 1);

    const auto shelled = geometry.createShellBrep3({.brep = box, .faceIndex = 0, .thickness = 0.05});
    geometry.evaluate();
    const auto shellStats = geometry.brepStats(geometry.node(shelled).output);
    assert(shellStats.solids == 1);
    assert(shellStats.faces > boxStatsBefore.faces);
    const auto shellMesh = geometry.createTessellateBrep3({.brep = shelled, .linearTolerance = 0.02});
    geometry.evaluate();
    assertValidClosedMesh(geometry, shellMesh, "shellBrepMesh");

    const auto transformedBrep = geometry.createTransformBrep3({.brep = box, .translation = Point3d{2.0, 1.0, 0.0}, .rotationDegrees = Point3d{0.0, 0.0, 45.0}, .uniformScale = 1.5});
    geometry.evaluate();
    assert(geometry.brepStats(geometry.node(transformedBrep).output).solids == 1);
    const auto mirroredBrep = geometry.createMirrorBrep3({.brep = box, .planePoint = Point3d{0.0, 0.0, 0.0}, .planeNormal = Point3d{1.0, 0.0, 0.0}});
    geometry.evaluate();
    assert(geometry.brepStats(geometry.node(mirroredBrep).output).solids == 1);
    const auto mirroredBrepMesh = geometry.createTessellateBrep3({.brep = mirroredBrep, .linearTolerance = 0.02});
    geometry.evaluate();
    assertValidClosedMesh(geometry, mirroredBrepMesh, "mirroredBrepMesh");
    {
        GeometryGraph badDraftDag;
        const auto badDraftBox = badDraftDag.createBoxBrep3({.minimum = Point3d{0.0, 0.0, 0.0}, .maximum = Point3d{1.0, 2.0, 3.0}});
        static_cast<void>(badDraftDag.createDraftBrep3({.brep = badDraftBox, .faceIndex = 99, .angleRadians = 0.08, .neutralZ = 0.0}));
        bool draftBadFaceFailed = false;
        try { badDraftDag.evaluate(); }
        catch (const std::runtime_error&) { draftBadFaceFailed = true; }
        assert(draftBadFaceFailed);
    }

    const auto tessellated = geometry.createTessellateBrep3({.brep = box, .linearTolerance = 0.01});
    geometry.evaluate();
    assert(geometry.assets().record(geometry.node(tessellated).output).kind == AssetKind::Mesh3d);
    assertValidClosedMesh(geometry, tessellated, "tessellatedBox");

    const auto box2 = geometry.createBoxBrep3({.minimum = Point3d{0.5, 0.5, 0.5}, .maximum = Point3d{1.5, 2.5, 3.5}});
    const auto boxUnion = geometry.createBrepBoolean3({.a = box, .b = box2, .operation = BooleanOperation::Union, .fuzzyTolerance = 1e-5});
    const auto boxDiff = geometry.createBrepBoolean3({.a = box, .b = box2, .operation = BooleanOperation::Difference, .fuzzyTolerance = 1e-5});
    const auto boxInter = geometry.createBrepBoolean3({.a = box, .b = box2, .operation = BooleanOperation::Intersection, .fuzzyTolerance = 1e-5});
    geometry.evaluate();
    geometry.evaluate();
    geometry.evaluate();
    assert(geometry.assets().record(geometry.node(boxUnion).output).kind == AssetKind::Brep3d);
    assert(geometry.brepStats(geometry.node(boxUnion).output).solids == 1);
    assert(geometry.brepStats(geometry.node(boxDiff).output).solids == 1);
    assert(geometry.brepStats(geometry.node(boxInter).output).solids == 1);

    // Source B-rep immutability check.
    const auto boxRecordAfter = geometry.assets().brep3(geometry.node(box).output);
    const auto boxStatsAfter = geometry.brepStats(geometry.node(box).output);
    assert(boxRecordAfter.backendShape == boxRecordBefore.backendShape);
    assert(boxStatsAfter.faces == boxStatsBefore.faces);
    assert(boxStatsAfter.edges == boxStatsBefore.edges);

    const auto tessellated2 = geometry.createTessellateBrep3({.brep = box2, .linearTolerance = 0.01});
    geometry.evaluate();
    for (const auto op : {BooleanOperation::Union, BooleanOperation::Difference, BooleanOperation::Intersection}) {
        const auto fastBool = geometry.createMeshBoolean3({.a = tessellated, .b = tessellated2, .operation = op, .mode = MeshBooleanMode::FastManifold});
        geometry.evaluate();
        assert(geometry.assets().record(geometry.node(fastBool).output).kind == AssetKind::Mesh3d);
        assertValidClosedMesh(geometry, fastBool, "fastBool");

        const auto robustBool = geometry.createMeshBoolean3({.a = tessellated, .b = tessellated2, .operation = op, .mode = MeshBooleanMode::RobustCGAL});
        geometry.evaluate();
        assert(geometry.assets().record(geometry.node(robustBool).output).kind == AssetKind::Mesh3d);
        assertValidClosedMesh(geometry, robustBool, "robustBool");
    }

    // Manifold native discrete 3D primitives and features.
    const auto mBox = geometry.createBoxMesh3({.size = Point3d{1.0, 1.0, 1.0}, .centered = false});
    const auto mSphere = geometry.createSphereMesh3({.radius = 0.5, .circularSegments = 24});
    const auto mCyl = geometry.createCylinderMesh3({.height = 1.2, .radiusLow = 0.4, .radiusHigh = 0.2, .circularSegments = 24, .centered = false});
    const auto mTorus = geometry.createTorusMesh3({.majorRadius = 1.5, .minorRadius = 0.4, .circularSegments = 24});
    const auto mExtCircle = geometry.createExtrudeCircleMesh3({.circle = circle, .height = 1.0, .circularSegments = 24});
    const auto mExtRect = geometry.createExtrudeRectangleMesh3({.rectangle = rect, .height = 1.0});
    const auto mRevCircle = geometry.createRevolveCircleMesh3({.circle = circle, .revolveDegrees = 360.0, .circularSegments = 24});
    for (const auto nodeId : {mBox, mSphere, mCyl, mTorus, mExtCircle, mExtRect, mRevCircle}) {
        geometry.evaluate();
        assert(geometry.assets().record(geometry.node(nodeId).output).kind == AssetKind::Mesh3d);
        assertValidClosedMesh(geometry, nodeId, "manifoldPrimitiveOrFeature");
    }

    // Manifold mesh transform, mirror, trim, hull, refine.
    const auto mTransformed = geometry.createTransformMesh3({.meshNode = mBox, .translation = Point3d{3.0, 0.0, 0.0}, .rotationDegrees = Point3d{0.0, 0.0, 0.0}, .scale = Point3d{2.0, 1.0, 1.0}});
    geometry.evaluate();
    assertValidClosedMesh(geometry, mTransformed, "transformMesh3");
    const auto tBounds = meshBounds(geometry, mTransformed);
    assert(std::abs(tBounds.min.x - 3.0) < 1e-9 && std::abs(tBounds.max.x - 5.0) < 1e-9);
    assert(std::abs(tBounds.min.y - 0.0) < 1e-9 && std::abs(tBounds.max.y - 1.0) < 1e-9);

    const auto mMirrored = geometry.createMirrorMesh3({.meshNode = mTransformed, .normal = Point3d{1.0, 0.0, 0.0}});
    geometry.evaluate();
    assertValidClosedMesh(geometry, mMirrored, "mirrorMesh3");
    const auto mBounds = meshBounds(geometry, mMirrored);
    assert(std::abs(mBounds.min.x - (-5.0)) < 1e-9 && std::abs(mBounds.max.x - (-3.0)) < 1e-9);

    const auto mBox2 = geometry.createBoxMesh3({.size = Point3d{2.0, 2.0, 2.0}, .centered = false});
    geometry.evaluate();
    const auto mTrimmed = geometry.createTrimMesh3({.meshNode = mBox2, .normal = Point3d{1.0, 0.0, 0.0}, .originOffset = 1.0});
    geometry.evaluate();
    assertValidClosedMesh(geometry, mTrimmed, "trimMesh3");
    const auto trimBounds = meshBounds(geometry, mTrimmed);
    assert(std::abs(trimBounds.min.x - 1.0) < 1e-9 && std::abs(trimBounds.max.x - 2.0) < 1e-9);
    assert(std::abs(trimBounds.min.y - 0.0) < 1e-9 && std::abs(trimBounds.max.y - 2.0) < 1e-9);

    const auto mShiftA = geometry.createTransformMesh3({.meshNode = mBox, .translation = Point3d{1.0, 0.0, 0.0}});
    const auto mShiftB = geometry.createTransformMesh3({.meshNode = mBox, .translation = Point3d{0.0, 1.0, 0.0}});
    const auto mLShape = geometry.createMeshBoolean3({.a = mShiftA, .b = mShiftB, .operation = BooleanOperation::Union, .mode = MeshBooleanMode::FastManifold});
    const auto mHull = geometry.createHullMesh3(mLShape);
    geometry.evaluate();
    assertValidClosedMesh(geometry, mHull, "hullMesh3");
    const auto hullBounds = meshBounds(geometry, mHull);
    assert(std::abs(hullBounds.min.x - 0.0) < 1e-9 && std::abs(hullBounds.max.x - 2.0) < 1e-9);
    assert(std::abs(hullBounds.min.y - 0.0) < 1e-9 && std::abs(hullBounds.max.y - 2.0) < 1e-9);

    const auto mRefined = geometry.createRefineMesh3({.meshNode = mBox, .maxEdgeLength = 0.25});
    geometry.evaluate();
    assertValidClosedMesh(geometry, mRefined, "refineMesh3");
    assert(geometry.assets().mesh3(geometry.node(mRefined).output).triangleCount >
           geometry.assets().mesh3(geometry.node(mBox).output).triangleCount);

    // CGAL remesh, smooth, repair.
    const auto mRemeshed = geometry.createRemesh3({.meshNode = mBox, .targetEdgeLength = 0.35, .iterations = 2});
    geometry.evaluate();
    assertValidClosedMesh(geometry, mRemeshed, "remesh3");
    assert(geometry.assets().mesh3(geometry.node(mRemeshed).output).triangleCount >
           geometry.assets().mesh3(geometry.node(mBox).output).triangleCount);

    const auto mSmoothed = geometry.createSmoothMesh3({.meshNode = mRemeshed, .timeStep = 0.01, .iterations = 2});
    geometry.evaluate();
    assertValidClosedMesh(geometry, mSmoothed, "smoothMesh3");
    assert(geometry.assets().mesh3(geometry.node(mSmoothed).output).triangleCount ==
           geometry.assets().mesh3(geometry.node(mRemeshed).output).triangleCount);

    const auto mSimplified = geometry.createSimplifyMesh3({.meshNode = mRemeshed, .targetRatio = 0.5});
    geometry.evaluate();
    assertValidClosedMesh(geometry, mSimplified, "simplifyMesh3");
    assert(geometry.assets().mesh3(geometry.node(mSimplified).output).triangleCount <
           geometry.assets().mesh3(geometry.node(mRemeshed).output).triangleCount);

    const auto mSmoothRefined = geometry.createSmoothRefineMesh3({.meshNode = mBox, .minSharpAngleDeg = 60.0, .minSmoothness = 0.25, .subdivisions = 2});
    geometry.evaluate();
    assertValidClosedMesh(geometry, mSmoothRefined, "smoothRefineMesh3");
    assert(geometry.assets().mesh3(geometry.node(mSmoothRefined).output).triangleCount >
           geometry.assets().mesh3(geometry.node(mBox).output).triangleCount);

    const auto mBoxMetricsNode = geometry.createMeasureMesh3(mBox2);
    geometry.evaluate();
    const auto mBoxMetrics = geometry.assets().metrics3(geometry.node(mBoxMetricsNode).output);
    assert(std::abs(mBoxMetrics.volume - 8.0) < 1e-9);
    assert(std::abs(mBoxMetrics.surfaceArea - 24.0) < 1e-9);

    // Open box (missing +Z face: 8 vertices, 10 triangles) -> FillHolesMesh3 -> closed 12-triangle box.
    const double openBoxPos[] = {
        0,0,0, 1,0,0, 1,1,0, 0,1,0,
        0,0,1, 1,0,1, 1,1,1, 0,1,1
    };
    const std::uint32_t openBoxIdx[] = {
        0,2,1, 0,3,2, // -Z
        0,1,5, 0,5,4, // -Y
        1,2,6, 1,6,5, // +X
        2,3,7, 2,7,6, // +Y
        3,0,4, 3,4,7  // -X
    };
    const auto openBox = geometry.createMesh3({.positions = openBoxPos, .vertexCount = 8, .indices = openBoxIdx, .triangleCount = 10});
    const auto openVal = geometry.createValidateMesh3(openBox);
    geometry.evaluate();
    assert(!geometry.assets().validation3(geometry.node(openVal).output).closed);
    const auto filledBox = geometry.createFillHolesMesh3(openBox);
    geometry.evaluate();
    assertValidClosedMesh(geometry, filledBox, "fillHolesMesh3");
    assert(geometry.assets().mesh3(geometry.node(filledBox).output).triangleCount == 12);

    // Disjoint two-component mesh -> KeepLargestMesh3 retains only the 2x2x2 box (volume == 8.0).
    const auto smallIsland = geometry.createBoxMesh3({.size = Point3d{0.2, 0.2, 0.2}, .centered = false});
    const auto shiftedIsland = geometry.createTransformMesh3({.meshNode = smallIsland, .translation = Point3d{5.0, 5.0, 5.0}});
    const auto twoIslands = geometry.createMeshBoolean3({.a = mBox2, .b = shiftedIsland, .operation = BooleanOperation::Union, .mode = MeshBooleanMode::FastManifold});
    const auto largestOnly = geometry.createKeepLargestMesh3(twoIslands);
    const auto largestMeasure = geometry.createMeasureMesh3(largestOnly);
    geometry.evaluate();
    assertValidClosedMesh(geometry, largestOnly, "keepLargestMesh3");
    assert(std::abs(geometry.assets().metrics3(geometry.node(largestMeasure).output).volume - 8.0) < 1e-9);

    // Un-welded triangle soup cube (24 vertices, 12 triangles): invalid/open before RepairMesh3, valid & closed after.
    const double soupPositions[] = {
        // -Z face
        0,0,0, 0,1,0, 1,1,0, 1,0,0,
        // +Z face
        0,0,1, 1,0,1, 1,1,1, 0,1,1,
        // -Y face
        0,0,0, 1,0,0, 1,0,1, 0,0,1,
        // +Y face
        0,1,0, 0,1,1, 1,1,1, 1,1,0,
        // -X face
        0,0,0, 0,0,1, 0,1,1, 0,1,0,
        // +X face
        1,0,0, 1,1,0, 1,1,1, 1,0,1
    };
    const std::uint32_t soupIndices[] = {
        0,1,2, 0,2,3,
        4,5,6, 4,6,7,
        8,9,10, 8,10,11,
        12,13,14, 12,14,15,
        16,17,18, 16,18,19,
        20,21,22, 20,22,23
    };
    const auto soupNode = geometry.createMesh3({.positions = soupPositions, .vertexCount = 24, .indices = soupIndices, .triangleCount = 12});
    const auto soupVal = geometry.createValidateMesh3(soupNode);
    geometry.evaluate();
    assert(!geometry.assets().validation3(geometry.node(soupVal).output).closed);
    const auto repaired = geometry.createRepairMesh3(soupNode);
    geometry.evaluate();
    assertValidClosedMesh(geometry, repaired, "repairMesh3");
    assert(geometry.assets().mesh3(geometry.node(repaired).output).positionCount == 8);
    assert(geometry.assets().mesh3(geometry.node(repaired).output).triangleCount == 12);

    // NaN / Inf / invalid input rejection with graph/asset count invariance.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createTransformMesh3({.meshNode = mBox, .translation = Point3d{nan, 0.0, 0.0}}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createTransformMesh3({.meshNode = mBox, .translation = Point3d{0.0, 0.0, 0.0}, .rotationDegrees = Point3d{0.0, 0.0, 0.0}, .scale = Point3d{0.0, 1.0, 1.0}}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createMirrorMesh3({.meshNode = mBox, .normal = Point3d{0.0, 0.0, 0.0}}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createTrimMesh3({.meshNode = mBox, .normal = Point3d{0.0, 0.0, 0.0}, .originOffset = 0.0}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createRefineMesh3({.meshNode = mBox, .maxEdgeLength = nan}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createRemesh3({.meshNode = mBox, .targetEdgeLength = 0.2, .iterations = 0}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createSmoothMesh3({.meshNode = mBox, .timeStep = -0.1, .iterations = 1}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createTorusBrep3({.origin = Point3d{0.0, 0.0, 0.0}, .majorRadius = 0.5, .minorRadius = 0.5}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createRevolveCircleBrep3({.circle = circle, .angleRadians = 1.0}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createShellBrep3({.brep = box, .faceIndex = 0, .thickness = -0.1}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createTransformBrep3({.brep = box, .translation = Point3d{0.0, 0.0, 0.0}, .rotationDegrees = Point3d{0.0, 0.0, 0.0}, .uniformScale = 0.0}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createMirrorBrep3({.brep = box, .planePoint = Point3d{0.0, 0.0, 0.0}, .planeNormal = Point3d{0.0, 0.0, 0.0}}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createTorusMesh3({.majorRadius = 0.4, .minorRadius = 0.5, .circularSegments = 16}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createSimplifyMesh3({.meshNode = mRemeshed, .targetRatio = 1.0}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createWedgeBrep3({.dx = 1.0, .dy = 1.0, .dz = 1.0, .ltx = 1.0}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createLoftCirclesBrep3({.circle0 = loftCircleA, .z0 = 1.0, .circle1 = loftCircleB, .z1 = 1.0}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createSmoothRefineMesh3({.meshNode = mBox, .minSharpAngleDeg = 60.0, .minSmoothness = 0.0, .subdivisions = 1}));
    });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createPoint2(Point2d{nan, 0.0})); });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createPoint3(Point3d{0.0, inf, 0.0})); });
    const auto pZero = geometry.createPoint2(Point2d{0.0, 0.0});
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createCircle2({.centerPointId = pZero, .radius = nan}));
    });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createSquare2({.center = Point2d{0.0, 0.0}, .side = inf})); });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createBrepPrimitive({.kind = GeometryNodeKind::SphereBrep3, .origin = Point3d{nan, 0.0, 0.0}, .a = 1.0}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createBrepPrimitive({.kind = GeometryNodeKind::SphereBrep3, .origin = Point3d{0.0, 0.0, 0.0}, .a = nan}));
    });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createExtrudeCircleBrep3({.circle = circle, .height = nan})); });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createExtrudeRectangleBrep3({.rectangle = rect, .height = inf})); });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createBrepEdgeFeature({.brep = box, .kind = GeometryNodeKind::FilletBrep3, .amount = nan}));
    });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createDraftBrep3({.brep = box, .faceIndex = 0, .angleRadians = nan, .neutralZ = 0.0})); });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createDraftBrep3({.brep = box, .faceIndex = 0, .angleRadians = 0.1, .neutralZ = inf})); });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createBoxBrep3({.minimum = Point3d{-inf, 0.0, 0.0}, .maximum = Point3d{1.0, 1.0, 1.0}}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createBoxBrep3({.minimum = Point3d{0.0, 0.0, 0.0}, .maximum = Point3d{1.0, 1.0, 1.0}, .tolerance = nan}));
    });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createTessellateBrep3({.brep = box, .linearTolerance = nan, .angularTolerance = 0.5})); });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createTessellateBrep3({.brep = box, .linearTolerance = 0.01, .angularTolerance = inf})); });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createBrepBoolean3({.a = box, .b = box2, .operation = static_cast<BooleanOperation>(9)}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createBrepBoolean3({.a = box, .b = box2, .operation = BooleanOperation::Union, .fuzzyTolerance = nan}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createMeshBoolean3({.a = tessellated, .b = tessellated2, .operation = BooleanOperation::Union, .mode = static_cast<MeshBooleanMode>(9)}));
    });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createBoxMesh3({.size = Point3d{nan, 1.0, 1.0}})); });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createSphereMesh3({.radius = 1.0, .circularSegments = -1})); });
    const double badPositions[] = {0.0, nan, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0};
    const std::uint32_t badIndices[] = {0, 1, 2};
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createMesh3({.positions = badPositions, .vertexCount = 3, .indices = badIndices, .triangleCount = 1})); });
    const double okPositions[] = {0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0};
    const std::uint32_t oobIndices[] = {0, 1, 9};
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createMesh3({.positions = okPositions, .vertexCount = 3, .indices = oobIndices, .triangleCount = 1})); });

    // Interleaved GeometryGraph creation and destruction for OCCT shape ownership.
    {
        GeometryGraph g1(4);
        const auto b1 = g1.createBoxBrep3({.minimum = Point3d{0.0, 0.0, 0.0}, .maximum = Point3d{1.0, 1.0, 1.0}});
        {
            GeometryGraph g2(4);
            const auto b2 = g2.createBoxBrep3({.minimum = Point3d{0.0, 0.0, 0.0}, .maximum = Point3d{2.0, 2.0, 2.0}});
            const auto t2 = g2.createTessellateBrep3({.brep = b2, .linearTolerance = 0.05});
            g2.evaluate();
            assertValidClosedMesh(g2, t2);
        }
        const auto t1 = g1.createTessellateBrep3({.brep = b1, .linearTolerance = 0.05});
        g1.evaluate();
        assertValidClosedMesh(g1, t1);
    }

    // File export utility tests (OFF, STL, OBJ, PLY for Mesh3d; BREP for Brep3d).
    {
        const auto exportDir = std::filesystem::temp_directory_path() / "stucanvas_export_test";
        std::filesystem::create_directories(exportDir);
        auto readText = [](const std::filesystem::path& p) {
            std::ifstream in(p, std::ios::binary);
            assert(in.good());
            return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
        };

        const auto offPath = exportDir / "box.off";
        const auto stlPath = exportDir / "box.stl";
        const auto objPath = exportDir / "box.obj";
        const auto plyPath = exportDir / "box.ply";
        const auto explicitObjPath = exportDir / "box_explicit.txt";
        const auto brepPath = exportDir / "box.brep";

        exportGeometryAsset(geometry, mBox, offPath.string());
        exportGeometryAsset(geometry, mBox, stlPath.string());
        exportGeometryAsset(geometry, mBox, objPath.string());
        exportGeometryAsset(geometry, mBox, plyPath.string());
        exportGeometryAsset(geometry, mBox, explicitObjPath.string(), GeometryExportFormat::Obj);
        exportGeometryAsset(geometry, box, brepPath.string());

        assert(readText(offPath).rfind("OFF", 0) == 0);
        assert(std::filesystem::file_size(stlPath) > 84);
        const auto objData = readText(objPath);
        assert(objData.find("\nv ") != std::string::npos || objData.rfind("v ", 0) == 0);
        assert(objData.find("\nf ") != std::string::npos);
        assert(readText(explicitObjPath) == objData);
        assert(readText(plyPath).rfind("ply", 0) == 0);
        assert(readText(brepPath).find("DBRep_DrawableShape") != std::string::npos);

        // Rejection tests for incompatible node kinds, unevaluated nodes, and unknown extensions.
        bool rejected = false;
        try { exportGeometryAsset(geometry, p2a, (exportDir / "bad.obj").string()); }
        catch (const std::invalid_argument&) { rejected = true; }
        assert(rejected);

        rejected = false;
        try { exportGeometryAsset(geometry, box, (exportDir / "bad.stl").string()); }
        catch (const std::invalid_argument&) { rejected = true; }
        assert(rejected);

        rejected = false;
        try { exportGeometryAsset(geometry, mBox, (exportDir / "bad.brep").string()); }
        catch (const std::invalid_argument&) { rejected = true; }
        assert(rejected);

        rejected = false;
        try { exportGeometryAsset(geometry, mBox, (exportDir / "bad.xyz").string()); }
        catch (const std::invalid_argument&) { rejected = true; }
        assert(rejected);

        const auto unevaluated = geometry.createBoxMesh3({.size = Point3d{1.0, 1.0, 1.0}});
        exportGeometryAsset(geometry, unevaluated, (exportDir / "dirty.obj").string());
        assert(!geometry.node(unevaluated).dirty);
        assert(std::filesystem::exists(exportDir / "dirty.obj"));

        std::filesystem::remove_all(exportDir);
    }

    // Animation without DAG nodes: RatingTrack + Track::onUpdateRating driving GeometryGraph mutations.
    {
        RatingTrack rTrack(OutOfBoundsMode::PingPong);
        rTrack.addKeyframe(0.0, 0.0, rating::linear)
              .addKeyframe(1.0, 10.0, rating::smooth)
              .addKeyframe(2.0, 20.0);
        assert(std::abs(rTrack.evaluate(0.5) - 5.0) < 1e-12);
        assert(std::abs(rTrack.evaluate(1.5) - 15.0) < 1e-12);
        assert(std::abs(rTrack.evaluate(2.5) - 15.0) < 1e-12); // PingPong back from 20 toward 10

        const auto bezier = rating::cubicBezier(0.42, 0.0, 0.58, 1.0);
        assert(std::abs(bezier(0.5, 0.0, 1.0, 0.0, 1.0) - 0.5) < 1e-6);

        GeometryGraph animGraph(4);
        const auto baseBox = animGraph.createBoxMesh3({.size = Point3d{1.0, 1.0, 1.0}});
        const auto movedBox = animGraph.createTransformMesh3({.meshNode = baseBox, .translation = Point3d{0.0, 0.0, 0.0}});
        const auto movedHull = animGraph.createHullMesh3(movedBox);
        animGraph.evaluate();

        Track track(60.0);
        bool activeSignal = false;
        auto clipA = track.append(11, rating::easeInOut, [&](double p) {
            animGraph.modifyTransformMesh3({.nodeId = movedBox, .translation = Point3d{p * 10.0, 0.0, 0.0}});
            animGraph.evaluate();
        });
        clipA.onActivity([&](bool isActive) { activeSignal = isActive; });
        track.resolve();
        assert(track.maxFrames() == 11);

        track.evaluate(0);
        assert(activeSignal);
        assert(std::abs(meshBounds(animGraph, movedHull).min.x - 0.0) < 1e-9);

        track.evaluate(5);
        assert(std::abs(meshBounds(animGraph, movedHull).min.x - 5.0) < 1e-9);

        track.evaluate(10);
        assert(std::abs(meshBounds(animGraph, movedHull).min.x - 10.0) < 1e-9);

        // Cycle detection in Track::resolve.
        Track cyclicTrack;
        auto c0 = cyclicTrack.addClip(5);
        auto c1 = cyclicTrack.addClip(5);
        c0.after(c1);
        c1.after(c0);
        bool trackCycleRejected = false;
        try { cyclicTrack.resolve(); }
        catch (const std::runtime_error&) { trackCycleRejected = true; }
        assert(trackCycleRejected);

        // Orthogonal TimeSpan + literals + appendTrack (zero geometry dependency).
        using namespace stucanvas::backend::literals;
        double scalarTrackValue = 0.0;
        Track subTrack(60.0);
        subTrack.append(0.5_s, rating::easeOut, [&](double p) { scalarTrackValue = 100.0 * p; });
        Track mainTrack(60.0);
        mainTrack.append(10_f);
        mainTrack.appendTrack(subTrack, 5_f);
        mainTrack.resolve();
        assert(mainTrack.maxFrames() == 10 + 5 + 30);
        mainTrack.evaluate(15);
        assert(std::abs(scalarTrackValue - 0.0) < 1e-9);
        mainTrack.evaluate(44);
        assert(std::abs(scalarTrackValue - 100.0) < 1e-9);

        Track selfTrack(60.0);
        selfTrack.append(4_f);
        selfTrack.append(6_f);
        selfTrack.appendTrack(selfTrack, 3_f);
        selfTrack.resolve();
        assert(selfTrack.maxFrames() == 23U);
    }

    // Export 10 validated geometries to exports/*.off for visual and topological inspection.
    {
        const std::filesystem::path outDir("/home/friendships666/StuCanvas-Reborn/exports");
        std::filesystem::create_directories(outDir);

        auto exportValidated = [&](std::uint32_t meshNode, const char* filename) {
            assertValidClosedMesh(geometry, meshNode, filename);
            const auto fullPath = outDir / filename;
            exportGeometryAsset(geometry, meshNode, fullPath.string(), GeometryExportFormat::Off);
            assert(std::filesystem::file_size(fullPath) > 0);
        };

        const auto filletPreview = geometry.createBrepEdgeFeature({.brep = box, .kind = GeometryNodeKind::FilletBrep3, .amount = 0.1});
        const auto filletPreviewMesh = geometry.createTessellateBrep3({.brep = filletPreview, .linearTolerance = 0.01});
        geometry.evaluate();
        exportValidated(filletPreviewMesh, "fillet_box.off");

        const auto chamferPreview = geometry.createBrepEdgeFeature({.brep = box, .kind = GeometryNodeKind::ChamferBrep3, .amount = 0.1});
        const auto chamferPreviewMesh = geometry.createTessellateBrep3({.brep = chamferPreview, .linearTolerance = 0.01});
        geometry.evaluate();
        exportValidated(chamferPreviewMesh, "chamfer_box.off");

        const auto shellPreview = geometry.createShellBrep3({.brep = box, .faceIndex = 0, .thickness = 0.08});
        const auto shellPreviewMesh = geometry.createTessellateBrep3({.brep = shellPreview, .linearTolerance = 0.01});
        geometry.evaluate();
        exportValidated(shellPreviewMesh, "shell_box.off");

        const auto diffPreviewMesh = geometry.createTessellateBrep3({.brep = boxDiff, .linearTolerance = 0.01});
        geometry.evaluate();
        exportValidated(diffPreviewMesh, "boolean_brep_diff.off");

        exportValidated(sweepMesh, "sweep_solid.off");
        exportValidated(torusBrepMesh, "torus_brep.off");
        exportValidated(revRectMesh, "revolve_rect_brep.off");

        const auto mTorusHi = geometry.createTorusMesh3({.majorRadius = 1.5, .minorRadius = 0.4, .circularSegments = 32});
        geometry.evaluate();
        exportValidated(mTorusHi, "manifold_torus.off");

        exportValidated(mTrimmed, "manifold_trim_box.off");

        const auto mSphereRemesh = geometry.createRemesh3({.meshNode = mSphere, .targetEdgeLength = 0.2, .iterations = 2});
        geometry.evaluate();
        exportValidated(mSphereRemesh, "cgal_remeshed_sphere.off");
    }

    // SvgX (usvg Rust FFI -> non-OOP nested C++ tree + Skia attributes, orthogonal to geometry).
    {
        assert(usvgBackendVersion() == 2);
        const char* svgSample = R"SVG(
            <svg xmlns="http://www.w3.org/2000/svg" width="800" height="600" viewBox="0 0 800 600">
              <defs>
                <linearGradient id="grad1" x1="0" y1="0" x2="1" y2="1">
                  <stop offset="0" stop-color="#ff3366"/>
                  <stop offset="1" stop-color="#3366ff" stop-opacity="0.5"/>
                </linearGradient>
                <radialGradient id="rad1" cx="0.5" cy="0.5" r="0.5" fx="0.3" fy="0.3" fr="0.1">
                  <stop offset="0" stop-color="#ffffff"/>
                  <stop offset="1" stop-color="#000000"/>
                </radialGradient>
                <clipPath id="clip1">
                  <rect x="10" y="10" width="200" height="200"/>
                </clipPath>
                <filter id="fx1" x="-10%" y="-10%" width="120%" height="120%">
                  <feGaussianBlur in="SourceAlpha" stdDeviation="3 4" result="blur"/>
                  <feOffset in="blur" dx="2" dy="5" result="off"/>
                  <feColorMatrix type="saturate" values="0.5" result="sat"/>
                  <feDropShadow dx="1" dy="2" stdDeviation="3" flood-color="#000000" flood-opacity="0.6"/>
                  <feMerge>
                    <feMergeNode in="off"/>
                    <feMergeNode in="SourceGraphic"/>
                  </feMerge>
                </filter>
              </defs>
              <g id="layer1" opacity="0.85" style="mix-blend-mode: multiply" clip-path="url(#clip1)" filter="url(#fx1)">
                <rect id="hero" x="20" y="30" width="160" height="90" rx="12"
                      fill="url(#grad1)" stroke="#112233" stroke-width="4" stroke-dasharray="6,3"/>
                <circle id="dot" cx="300" cy="200" r="25" fill="url(#rad1)" shape-rendering="crispEdges"/>
                <text id="title" x="40" y="300" font-family="sans-serif" font-size="24">
                  <tspan font-weight="700" font-style="italic" text-decoration="underline">Hello</tspan> SVG
                </text>
              </g>
            </svg>
        )SVG";

        SvgXDocument svg = parseSvgX(svgSample);
        assert(svg.width == 800.0 && svg.height == 600.0);
        assert(svg.root.kind() == SvgXNodeKind::Group);
        assert(countSvgXNodes(svg.root) >= 5);

        auto* layer = findSvgXNodeById(svg.root, "layer1");
        assert(layer != nullptr && layer->kind() == SvgXNodeKind::Group);
        const auto& layerGrp = layer->asGroup();
        assert(std::abs(layerGrp.opacity - 0.85) < 1e-5);
        assert(layerGrp.blendMode == SvgXBlendMode::Multiply);
        assert(layer->skia.blendMode == SvgXBlendMode::Multiply);
        assert(layer->skia.saveLayer);
        assert(layerGrp.clipPath.present);
        assert(!layerGrp.clipPath.root.empty());
        assert(layerGrp.filters.size() == 1);
        assert(layerGrp.filters[0].primitives.size() == 5);
        assert(layerGrp.filters[0].primitives[0].kind == SvgXFilterKind::GaussianBlur);
        assert(std::abs(layerGrp.filters[0].primitives[0].f0 - 3.0) < 1e-6);
        assert(std::abs(layerGrp.filters[0].primitives[0].f1 - 4.0) < 1e-6);
        assert(layerGrp.filters[0].primitives[4].kind == SvgXFilterKind::Merge);
        assert(layerGrp.filters[0].primitives[4].mergeInputs.size() == 2);

        auto* dot = findSvgXNodeById(svg.root, "dot");
        assert(dot != nullptr && dot->kind() == SvgXNodeKind::Path);
        const auto& dotPath = dot->asPath();
        assert(dotPath.renderingMode == SvgXShapeRendering::CrispEdges);
        assert(!dot->skia.antiAlias);
        assert(dotPath.fill.paint.kind == SvgXPaintKind::RadialGradient);
        assert(dotPath.fill.paint.fr > 0.0);

        auto hasAnyTextNode = [](auto& self, const SvgXNode& node) -> bool {
            if (node.kind() == SvgXNodeKind::Text) return true;
            if (const auto* g = node.tryGroup()) {
                for (const auto& c : g->children) {
                    if (self(self, c)) return true;
                }
            }
            return false;
        };
        assert(!hasAnyTextNode(hasAnyTextNode, svg.root));

        auto* title = findSvgXNodeById(svg.root, "title");
        assert(title != nullptr && title->kind() == SvgXNodeKind::Group);
        assert(!title->asGroup().children.empty());

        auto* hero = findSvgXNodeById(svg.root, "hero");
        assert(hero != nullptr && hero->kind() == SvgXNodeKind::Path);
        const auto& heroPath = hero->asPath();
        assert(!heroPath.segments.empty());
        assert(heroPath.fill.present);
        assert(heroPath.fill.paint.kind == SvgXPaintKind::LinearGradient);
        assert(heroPath.fill.paint.stops.size() == 2);
        assert(heroPath.stroke.present);
        assert(std::abs(heroPath.stroke.width - 4.0) < 1e-6);
        assert(heroPath.stroke.dasharray.size() == 2);

        // Attach Skia-specific attributes directly on SvgXNode and animate via Track (no DAG nodes).
        hero->skia.blurSigmaX = 0.0;
        hero->skia.blurSigmaY = 0.0;
        hero->skia.dropShadow = SvgXDropShadow{true, false, 4.0, 6.0, 8.0, 8.0, SvgXColor{0, 0, 0, 180}};
        hero->skia.customShader = SvgXSkiaAttrs::SvgXSkSLShader{
            .source = "half4 main(float2 p) { return half4(1,0,0,1); }",
        };

        Track svgTrack(60.0);
        svgTrack.append(11, rating::linear, [&](double p) {
            hero->skia.blurSigmaX = p * 12.0;
            hero->skia.blurSigmaY = p * 12.0;
        });
        svgTrack.resolve();
        svgTrack.evaluate(5);
        assert(std::abs(hero->skia.blurSigmaX - 6.0) < 1e-9);
        svgTrack.evaluate(10);
        assert(std::abs(hero->skia.blurSigmaX - 12.0) < 1e-9);

        bool badSvgRejected = false;
        try { static_cast<void>(parseSvgX("<not-valid-svg")); }
        catch (const std::runtime_error&) { badSvgRejected = true; }
        assert(badSvgRejected);
    }

    {
        // Orthogonal Physics Iteration Center tests (Jolt Physics 3D + Box2D v3 2D)
        using namespace stucanvas::physics;

        // 1. 3D Rigid Body (Jolt)
        PhysicsWorld3D world3d;
        const std::uint32_t floorId = world3d.addBody({
            .motionType = BodyMotionType::Static,
            .shape = {.kind = Shape3DKind::Box, .halfExtents = {10.0, 0.5, 10.0}},
            .position = {0.0, -0.5, 0.0},
        });
        const std::uint32_t ballId = world3d.addBody({
            .motionType = BodyMotionType::Dynamic,
            .shape = {.kind = Shape3DKind::Sphere, .radius = 0.5},
            .position = {0.0, 5.0, 0.0},
            .restitution = 0.4,
        });
        assert(floorId == 1 && ballId == 2);
        assert(world3d.bodyCount() == 2);

        const auto traj3d = world3d.simulateTrajectory(90);
        assert(traj3d.size() == 90);
        assert(traj3d.back().size() == 2);
        assert(traj3d[0][1].position[1] < 5.0);
        assert(traj3d.back()[1].position[1] >= 0.45 && traj3d.back()[1].position[1] < 2.0);
        assert(std::abs(traj3d.back()[0].position[1] - (-0.5)) < 1e-6);

        // 2. 2D Rigid Body (Box2D v3)
        PhysicsWorld2D world2d;
        const std::uint32_t ground2d = world2d.addBody({
            .motionType = BodyMotionType::Static,
            .shape = {.kind = Shape2DKind::Box, .halfWidth = 10.0, .halfHeight = 0.5},
            .position = {0.0, -0.5},
        });
        const std::uint32_t box2d = world2d.addBody({
            .motionType = BodyMotionType::Dynamic,
            .shape = {.kind = Shape2DKind::Box, .halfWidth = 0.5, .halfHeight = 0.5},
            .position = {0.0, 4.0},
            .restitution = 0.3,
        });
        assert(ground2d == 1 && box2d == 2);
        assert(world2d.bodyCount() == 2);

        const auto traj2d = world2d.simulateTrajectory(90);
        assert(traj2d.size() == 90);
        assert(traj2d.back().size() == 2);
        assert(traj2d[0][1].position[1] < 4.0);
        assert(traj2d.back()[1].position[1] >= 0.45 && traj2d.back()[1].position[1] < 1.5);
        assert(std::abs(traj2d.back()[0].position[1] - (-0.5)) < 1e-6);
    }

    {
        // Verify 1:1 symmetric B-Rep <-> Mesh counterpart geometry nodes (all library-backed via OCCT/CGAL/Manifold)
        GeometryGraph sg(64);
        const auto c0 = sg.createCircle2({.centerPointId = sg.createPoint2({0.0, 0.0}), .radius = 0.6});
        const auto c1 = sg.createCircle2({.centerPointId = sg.createPoint2({0.0, 0.0}), .radius = 0.35});
        const auto r0 = sg.createRectangle2({.minimum = {1.0, -0.5}, .maximum = {2.0, 0.5}});
        const auto r1 = sg.createRectangle2({.minimum = {0.5, -0.3}, .maximum = {1.2, 0.3}});
        const std::vector<Point2d> polyTri{{0.0, 0.0}, {1.2, 0.0}, {0.6, 1.0}};
        const std::vector<Point2d> polyQuad{{-0.6, -0.6}, {0.6, -0.6}, {0.6, 0.6}, {-0.6, 0.6}};

        // Primitives: ScrewBrep3, ConeMesh3, WedgeMesh3
        const auto sScrewBrep = sg.createScrewBrep3({.length = 1.8, .majorRadius = 0.45, .minorRadius = 0.30, .pitch = 0.45, .centered = true});
        const auto sConeMesh = sg.createConeMesh3({.radiusLow = 0.6, .radiusHigh = 0.2, .height = 1.4, .circularSegments = 24, .centered = true});
        const auto sWedgeMesh = sg.createWedgeMesh3({.dx = 1.2, .dy = 0.9, .dz = 1.0, .ltx = 0.5});

        // 2D-to-3D & Path counterparts
        const auto extPolyBrep = sg.createExtrudePolygon2Brep3({.polygon = polyTri, .height = 0.8, .centered = true});
        const auto morphPolyBrep = sg.createMorphPolygon2Brep3({.polyA = polyTri, .polyB = polyQuad, .t = 0.5, .extrudeHeight = 0.4, .resampleCount = 64, .centered = true});
        const auto sRevRectMesh = sg.createRevolveRectangleMesh3({.rectangle = r0, .revolveDegrees = 180.0, .circularSegments = 24});
        const auto sLoftCirclesMesh = sg.createLoftCirclesMesh3({.circle0 = c0, .z0 = 0.0, .circle1 = c1, .z1 = 1.2});
        const auto sLoftRectsMesh = sg.createLoftRectanglesMesh3({.rect0 = r0, .z0 = 0.0, .rect1 = r1, .z1 = 1.0});
        const auto sSweepMesh = sg.createSweepCircleMesh3({.circle = c1, .start = {0.0, 0.0, 0.0}, .end = {0.3, 0.4, 1.4}});
        const auto sPipeMesh = sg.createPipePathMesh3({.spinePoints = {{0.0, 0.0, 0.0}, {0.5, 0.3, 0.8}, {1.0, 0.0, 1.6}}, .radius = 0.2});

        // Modifications & Bidirectional B-Rep <-> Mesh Conversion
        const auto boxMesh = sg.createBoxMesh3({.size = {1.4, 1.4, 1.4}, .centered = true});
        const auto offsetMesh = sg.createOffsetMesh3({.meshNode = boxMesh, .offset = 0.12});
        const auto sShellMesh = sg.createShellMesh3({.meshNode = boxMesh, .thickness = 0.18});
        const auto sliceMesh = sg.createSliceMeshPlane3({.meshNode = boxMesh, .planePoint = {0.0, 0.0, 0.0}, .planeNormal = {0.0, 1.0, 0.0}});
        const auto sMeshToBrep = sg.createMeshToBrep3({.meshNode = boxMesh, .tolerance = 1e-4});
        const auto boxBrep = sg.createBoxBrep3({.minimum = {-0.6, -0.6, -0.6}, .maximum = {0.6, 0.6, 0.6}});
        const auto hullBrep = sg.createHullBrep3(boxBrep);

        const std::array<std::uint32_t, 15> allNodes{
            sScrewBrep, sConeMesh, sWedgeMesh, extPolyBrep, morphPolyBrep,
            sRevRectMesh, sLoftCirclesMesh, sLoftRectsMesh, sSweepMesh, sPipeMesh,
            offsetMesh, sShellMesh, sliceMesh, sMeshToBrep, hullBrep
        };
        for (const auto nid : allNodes) {
            sg.evaluate();
            const auto& rec = sg.assets().record(sg.node(nid).output);
            if (rec.kind == AssetKind::Brep3d) {
                const auto stats = sg.brepStats(sg.node(nid).output);
                assert(stats.faces > 0 && stats.edges > 0);
            } else {
                assert(rec.kind == AssetKind::Mesh3d);
                const auto& m = sg.assets().mesh3(sg.node(nid).output);
                assert(m.positionCount >= 4 && m.triangleCount >= 4);
            }
        }
    }

    {
        // StuPlot pure interval-arithmetic TBB point-cloud plotting nodes (Implicit 2D/3D + Parametric 2D/3D)
        GeometryGraph pg(16);
        const auto imp2 = pg.createImplicitPlot2({.func = [](const PlotInterval& x, const PlotInterval& y) {
                return x * x + y * y - 1.0;
            }, .xMin = -1.5, .xMax = 1.5, .yMin = -1.5, .yMax = 1.5, .samplingThreshold = 0.05, .maxDepth = 16});
        const auto imp3 = pg.createImplicitPlot3({.func = [](const PlotInterval& x, const PlotInterval& y, const PlotInterval& z) {
                return x * x + y * y + z * z - 1.0;
            }, .xMin = -1.5, .xMax = 1.5, .yMin = -1.5, .yMax = 1.5, .zMin = -1.5, .zMax = 1.5, .samplingThreshold = 0.25, .maxDepth = 10});
        const auto par2 = pg.createParametricPlot2({.xFunc = [](const PlotInterval& t) { return StuPlot::cos(t); }, .yFunc = [](const PlotInterval& t) { return StuPlot::sin(t); }, .tMin = 0.0, .tMax = 6.283185307179586, .xMin = -1.5, .xMax = 1.5, .yMin = -1.5, .yMax = 1.5, .pointSpacing = 0.08, .maxDepth = 10});
        const auto par3 = pg.createParametricPlot3({.xFunc = [](const PlotInterval& u, const PlotInterval& v) { return StuPlot::cos(u) * StuPlot::sin(v); }, .yFunc = [](const PlotInterval& u, const PlotInterval& v) { return StuPlot::sin(u) * StuPlot::sin(v); }, .zFunc = [](const PlotInterval&, const PlotInterval& v) { return StuPlot::cos(v); }, .uMin = 0.0, .uMax = 6.283185307179586, .vMin = 0.0, .vMax = 3.141592653589793, .xMin = -1.5, .xMax = 1.5, .yMin = -1.5, .yMax = 1.5, .zMin = -1.5, .zMax = 1.5, .pointSpacing = 0.2, .maxDepth = 5});

        pg.evaluate();
        pg.evaluate();
        pg.evaluate();
        pg.evaluate();

        const auto& cImp2 = pg.assets().pointCloud2(pg.node(imp2).output);
        const auto& cImp3 = pg.assets().pointCloud3(pg.node(imp3).output);
        const auto& cPar2 = pg.assets().pointCloud2(pg.node(par2).output);
        const auto& cPar3 = pg.assets().pointCloud3(pg.node(par3).output);
        assert(cImp2.count > 40);
        assert(cImp3.count > 40);
        assert(cPar2.count > 40);
        assert(cPar3.count > 40);

        for (std::uint32_t i = 0; i < cImp2.count; ++i) {
            const auto p = pg.assets().pointCloud2Points(cImp2)[i];
            assert(std::abs(std::hypot(p.x, p.y) - 1.0) < 0.1);
        }

        // Verify infinite-asymptote extension & origin-free singularity handling under interval arithmetic:
        // 1) y - tan(x) = 0: vertical asymptotes extend across y in [-50, 50]
        const auto tanNode = pg.createImplicitPlot2({.func = [](const PlotInterval& x, const PlotInterval& y) {
                return y - StuPlot::tan(x);
            }, .xMin = -2.0, .xMax = 2.0, .yMin = -50.0, .yMax = 50.0, .samplingThreshold = 0.08, .maxDepth = 20});
        pg.evaluate();
        const auto& cTan = pg.assets().pointCloud2(pg.node(tanNode).output);
        assert(cTan.count > 100);
        double tanMinY = 1e9, tanMaxY = -1e9;
        for (std::uint32_t i = 0; i < cTan.count; ++i) {
            const auto p = pg.assets().pointCloud2Points(cTan)[i];
            tanMinY = std::min(tanMinY, p.y);
            tanMaxY = std::max(tanMaxY, p.y);
        }
        assert(tanMinY < -45.0 && tanMaxY > 45.0);

        // 2) y - 1/x = 0: vertical asymptote extends across y in [-50, 50] AND draws zero spurious points near (0, 0)
        const auto invNode = pg.createImplicitPlot2({.func = [](const PlotInterval& x, const PlotInterval& y) {
                return y - (PlotInterval(1.0) / x);
            }, .xMin = -2.0, .xMax = 2.0, .yMin = -50.0, .yMax = 50.0, .samplingThreshold = 0.06, .maxDepth = 20});
        pg.evaluate();
        const auto& cInv = pg.assets().pointCloud2(pg.node(invNode).output);
        assert(cInv.count > 100);
        double invMinY = 1e9, invMaxY = -1e9;
        for (std::uint32_t i = 0; i < cInv.count; ++i) {
            const auto p = pg.assets().pointCloud2Points(cInv)[i];
            invMinY = std::min(invMinY, p.y);
            invMaxY = std::max(invMaxY, p.y);
            assert(!(std::abs(p.x) < 0.25 && std::abs(p.y) < 2.0));
        }
        assert(invMinY < -45.0 && invMaxY > 45.0);

        // 3) y - log(x) = 0: x -> 0+ asymptote extends down toward -20, and negative x domain is excluded
        const auto logNode = pg.createImplicitPlot2({.func = [](const PlotInterval& x, const PlotInterval& y) {
                return y - StuPlot::log(x);
            }, .xMin = -1.0, .xMax = 4.0, .yMin = -20.0, .yMax = 3.0, .samplingThreshold = 0.05, .maxDepth = 20});
        pg.evaluate();
        const auto& cLog = pg.assets().pointCloud2(pg.node(logNode).output);
        assert(cLog.count > 50);
        double logMinY = 1e9;
        for (std::uint32_t i = 0; i < cLog.count; ++i) {
            const auto p = pg.assets().pointCloud2Points(cLog)[i];
            logMinY = std::min(logMinY, p.y);
            assert(p.x > -0.05);
        }
        assert(logMinY < -15.0);
    }

    // -------------------------------------------------------------------------
    // PointCloud snapping, projection, intersection & strict cpptrace tag checks
    // -------------------------------------------------------------------------
    {
        GeometryGraph gg;
        const auto circleCloud2 = gg.createImplicitPlot2({.func = [](const PlotInterval& x, const PlotInterval& y) {
                return x * x + y * y - PlotInterval(1.0);
            }, .xMin = -1.5, .xMax = 1.5, .yMin = -1.5, .yMax = 1.5, .samplingThreshold = 0.02, .maxDepth = 16});
        gg.evaluate();
        assert(gg.node(circleCloud2).outputTag == AssetKind::PointCloud2d);
        assert(gg.assets().record(gg.node(circleCloud2).output).kind == AssetKind::PointCloud2d);

        // Snap on 2D point cloud
        const auto pSnap2 = gg.createPointOnObject2({.targetId = circleCloud2, .parameterT = 0.25});
        gg.evaluate();
        assert(gg.node(pSnap2).outputTag == AssetKind::Point2d);
        const auto snap2Pos = gg.assets().point2(gg.node(pSnap2).output);
        assert(std::abs(snap2Pos.x * snap2Pos.x + snap2Pos.y * snap2Pos.y - 1.0) < 0.15);

        // Project onto 2D point cloud
        const auto q2 = gg.createPoint2({2.0, 0.0});
        const auto pProj2 = gg.createProjectPointOnObject2({.pointId = q2, .targetId = circleCloud2});
        gg.evaluate();
        const auto proj2Pos = gg.assets().point2(gg.node(pProj2).output);
        assert(std::abs(proj2Pos.x - 1.0) < 0.1 && std::abs(proj2Pos.y) < 0.1);

        // Intersect 2D point cloud with Line2 (y = 0)
        const auto o2 = gg.createPoint2({0.0, 0.0});
        const auto x2 = gg.createPoint2({1.0, 0.0});
        const auto lineX = gg.createLine2({.pointA = o2, .pointB = x2});
        const auto pInter2 = gg.createIntersectPoint2({.objA = circleCloud2, .objB = lineX, .rootIndex = 0, .mode = SolveMode::Auto});
        gg.evaluate();
        const auto inter2Pos = gg.assets().point2(gg.node(pInter2).output);
        assert(std::abs(std::abs(inter2Pos.x) - 1.0) < 0.1 && std::abs(inter2Pos.y) < 0.1);

        // 3D point cloud snap, project, intersect (unit sphere x^2 + y^2 + z^2 - 1 = 0)
        const auto sphereCloud3 = gg.createImplicitPlot3({.func = [](const PlotInterval& x, const PlotInterval& y, const PlotInterval& z) {
                return x * x + y * y + z * z - PlotInterval(1.0);
            }, .xMin = -1.5, .xMax = 1.5, .yMin = -1.5, .yMax = 1.5, .zMin = -1.5, .zMax = 1.5, .samplingThreshold = 0.15, .maxDepth = 12});
        gg.evaluate();
        assert(gg.node(sphereCloud3).outputTag == AssetKind::PointCloud3d);

        const auto pSnap3 = gg.createPointOnObject3({.targetId = sphereCloud3, .u = 0.5});
        gg.evaluate();
        const auto snap3Pos = gg.assets().point3(gg.node(pSnap3).output);
        assert(std::abs(snap3Pos.x * snap3Pos.x + snap3Pos.y * snap3Pos.y + snap3Pos.z * snap3Pos.z - 1.0) < 0.25);

        const auto q3 = gg.createPoint3({2.0, 0.0, 0.0});
        const auto pProj3 = gg.createProjectPointOnObject3({.pointId = q3, .targetId = sphereCloud3});
        gg.evaluate();
        const auto proj3Pos = gg.assets().point3(gg.node(pProj3).output);
        assert(std::abs(proj3Pos.x - 1.0) < 0.2 && std::abs(proj3Pos.y) < 0.2 && std::abs(proj3Pos.z) < 0.2);

        const auto p3A = gg.createPoint3({0.0, 0.0, 0.0});
        const auto p3B = gg.createPoint3({0.0, 1.0, 0.0});
        const auto planeZ0 = gg.createPlane3({.p0Id = p3A, .p1Id = gg.createPoint3({1.0, 0.0, 0.0}), .p2Id = p3B});
        const auto pInter3 = gg.createIntersectPoint3({.objA = sphereCloud3, .objB = planeZ0, .rootIndex = 0, .mode = SolveMode::Auto});
        gg.evaluate();
        const auto inter3Pos = gg.assets().point3(gg.node(pInter3).output);
        assert(std::abs(inter3Pos.z) < 0.15);

        // Type mismatch throws cpptrace error
        const auto sBad = gg.createScalar(1.0);
        bool caughtTypeMismatch = false;
        try {
            (void)gg.createPointOnObject2({.targetId = sBad, .parameterT = 0.5});
        } catch (const std::runtime_error& e) {
            const std::string msg = e.what();
            caughtTypeMismatch = (msg.find("Stack Trace:") != std::string::npos &&
                                  msg.find("type tag mismatch") != std::string::npos);
        }
        assert(caughtTypeMismatch);

        // Analytic mode on PointCloud2d intersection throws cpptrace unsupported error
        static_cast<void>(gg.createIntersectPoint2({.objA = circleCloud2, .objB = lineX, .rootIndex = 0, .mode = SolveMode::Analytic}));
        bool caughtUnsupported = false;
        try {
            gg.evaluate();
        } catch (const std::runtime_error& e) {
            const std::string msg = e.what();
            caughtUnsupported = (msg.find("Stack Trace:") != std::string::npos &&
                                  (msg.find("Analytic") != std::string::npos ||
                                   msg.find("Unsupported") != std::string::npos));
        }
        assert(caughtUnsupported);
    }

    // PlatonicMesh3 & PlatonicBrep3 Parametric DAG nodes (faceCountScalar + centerPoint + radiusScalar)
    {
        GeometryGraph gg;
        const auto centerId = gg.createPoint3({1.0, -2.0, 3.0});
        const auto radiusId = gg.createScalar(1.5);
        const auto facesId = gg.createScalar(4.0); // Tetrahedron -> 4 triangles
        const auto pMesh = gg.createPlatonicMesh3FromFaceCount({.faceCountScalarId = facesId, .centerPointId = centerId, .radiusScalarId = radiusId});
        const auto pBrep = gg.createPlatonicBrep3FromFaceCount({.faceCountScalarId = facesId, .centerPointId = centerId, .radiusScalarId = radiusId});
        gg.evaluate();
        gg.evaluate();
        const auto& m0 = gg.assets().mesh3(gg.node(pMesh).output);
        assert(m0.triangleCount == 4);
        assert(gg.brepStats(gg.node(pBrep).output).faces == 4);

        // Mutate face count -> 20 (Icosahedron), center -> (0,0,0), radius -> 2.5
        gg.modifyScalar(facesId, 20.0);
        gg.modifyPoint3(centerId, {0.0, 0.0, 0.0});
        gg.modifyScalar(radiusId, 2.5);
        gg.evaluate();
        gg.evaluate();
        const auto& m1 = gg.assets().mesh3(gg.node(pMesh).output);
        assert(m1.triangleCount == 20);
        assert(gg.brepStats(gg.node(pBrep).output).faces == 20);

        // Jolt 3D Mesh3d Physics: Static TriangleMesh floor + Dynamic ConvexHull Icosahedron
        const auto floorBrep = gg.createBoxBrep3({.minimum = {-8.0, -0.5, -8.0}, .maximum = {8.0, 0.0, 8.0}});
        const auto floorMeshNode = gg.createTessellateBrep3({.brep = floorBrep, .linearTolerance = 0.05});
        gg.evaluate();
        const auto& floorMesh = gg.assets().mesh3(gg.node(floorMeshNode).output);
        const double* fPos = gg.assets().mesh3Positions(floorMesh);
        const std::uint32_t* fIdx = gg.assets().mesh3Indices(floorMesh);

        stucanvas::physics::PhysicsWorld3D world3d;
        stucanvas::physics::RigidBody3DDesc floorDesc{};
        floorDesc.motionType = stucanvas::physics::BodyMotionType::Static;
        floorDesc.shape.kind = stucanvas::physics::Shape3DKind::TriangleMesh;
        floorDesc.shape.meshPositions.assign(fPos, fPos + floorMesh.positionCount * 3U);
        floorDesc.shape.meshIndices.assign(fIdx, fIdx + floorMesh.triangleCount * 3U);
        const auto floorBodyId = world3d.addBody(floorDesc);
        (void)floorBodyId;

        const auto& icoMesh = gg.assets().mesh3(gg.node(pMesh).output);
        const double* icoPos = gg.assets().mesh3Positions(icoMesh);
        stucanvas::physics::RigidBody3DDesc icoDesc{};
        icoDesc.motionType = stucanvas::physics::BodyMotionType::Dynamic;
        icoDesc.shape.kind = stucanvas::physics::Shape3DKind::ConvexHull;
        icoDesc.shape.meshPositions.assign(icoPos, icoPos + icoMesh.positionCount * 3U);
        icoDesc.position = {0.0, 6.0, 0.0};
        const auto icoBodyId = world3d.addBody(icoDesc);

        const auto statesAfter = world3d.step(120U, 1.0 / 60.0);
        assert(statesAfter.size() == 2U);
        const double settledY = statesAfter[icoBodyId - 1U].position[1];
        assert(settledY > 1.5 && settledY < 3.2);
    }

    // SVGX ConicTo + SvgXWriteAnimationFactory (stroke first, then fill)
    {
        using namespace stucanvas::svgx;
        SvgXDocument conicDoc{};
        conicDoc.width = 256.0;
        conicDoc.height = 256.0;
        conicDoc.root.payload = SvgXGroup{};

        SvgXNode circleNode{};
        circleNode.id = "conic_circle";
        SvgXPath circlePath{};
        const double w = 0.7071067811865476;
        circlePath.segments = {
            {SvgXPathVerb::MoveTo, 208.0, 128.0},
            {SvgXPathVerb::ConicTo, 208.0, 208.0, 128.0, 208.0, 0.0, 0.0, w},
            {SvgXPathVerb::ConicTo, 48.0, 208.0, 48.0, 128.0, 0.0, 0.0, w},
            {SvgXPathVerb::ConicTo, 48.0, 48.0, 128.0, 48.0, 0.0, 0.0, w},
            {SvgXPathVerb::ConicTo, 208.0, 48.0, 208.0, 128.0, 0.0, 0.0, w},
            {SvgXPathVerb::Close},
        };
        circlePath.fill.present = true;
        circlePath.fill.paint.kind = SvgXPaintKind::Color;
        circlePath.fill.paint.color = {64, 196, 255, 255};
        circleNode.payload = std::move(circlePath);
        conicDoc.root.asGroup().children.push_back(std::move(circleNode));

        SvgXWriteAnimationConfig wcfg{};
        wcfg.strokeRatio = 0.65;
        wcfg.fillStartRatio = 0.65;
        wcfg.synthesizeStrokeIfMissing = true;
        wcfg.synthesizedStrokeWidth = 3.0;
        wcfg.fadeOutSynthesizedStrokeAfterFill = true;
        wcfg.enableStrokeGlow = true;

        stucanvas::geometry::GeoArtDag conicDag;
        const auto conicSrcNode = conicDag.createSvgX(conicDoc);
        const auto conicWriteNode = conicDag.createSvgXWrite({.svgxNodeId = conicSrcNode, .progress = 0.32, .config = wcfg});
        conicDag.evaluate();
        const auto& fStroke = conicDag.assets().svgx(conicDag.node(conicWriteNode).output);
        const auto& nStroke = fStroke.root.asGroup().children[0].asPath();
        assert(nStroke.stroke.present);
        assert(fStroke.root.asGroup().children[0].skia.trimPath.enabled);
        assert(fStroke.root.asGroup().children[0].skia.trimPath.strokeOnly);
        assert(!nStroke.fill.present);

        conicDag.modifySvgXWrite({.nodeId = conicWriteNode, .progress = 0.85});
        conicDag.evaluate();
        const auto& fFill = conicDag.assets().svgx(conicDag.node(conicWriteNode).output);
        const auto& nFill = fFill.root.asGroup().children[0].asPath();
        assert(nFill.fill.present);
        assert(nFill.fill.opacity > 0.1 && nFill.fill.opacity < 0.99);

        conicDag.modifySvgXWrite({.nodeId = conicWriteNode, .progress = 1.0});
        conicDag.evaluate();
        const auto fDone = conicDag.assets().svgx(conicDag.node(conicWriteNode).output);
        const auto& nDone = fDone.root.asGroup().children[0].asPath();
        assert(nDone.fill.present);
        assert(std::abs(nDone.fill.opacity - 1.0) < 1e-6);
        assert(!nDone.stroke.present);

        stucanvas::graphics::GraphicsHub svgHub;
        const auto imgDone = svgHub.cmdDraw({.width = 256, .height = 256, .dag = &conicDag, .items = {{.nodeId = conicWriteNode}}});
        (void)imgDone;

        // Unified GeoArtDag + GraphicsHub::draw(DrawRequest) Single-Engine Dispatch
        {
            using namespace stucanvas::art;
            using namespace stucanvas::geometry;
            using namespace stucanvas::graphics;

            GeoArtDag ug;
            const auto svgNode = ug.createSvgX(fStroke);
            ug.modifySvgX(svgNode, fDone);

            // 1. SvgX2d node in GeoArtDag (inline Art)
            const auto unifiedSvg = svgHub.cmdDraw(DrawRequest{
                .width = 256,
                .height = 256,
                .dag = &ug,
                .items = {{.nodeId = svgNode}},
            });
            (void)unifiedSvg;

            // 2. 3D nodes require Art mounted; missing Art throws; mixed engines in one draw() throw
            const auto uBox = ug.createPlatonicMesh3({.kind = PlatonicKind::Hexahedron, .radius = 1.0});
            const auto uLine = ug.createSegment3({.a = ug.createPoint3({-1.5, 0.0, 0.0}), .b = ug.createPoint3({1.5, 0.0, 0.0})});
            ug.evaluate();

            bool missingArtThrew = false;
            try {
                static_cast<void>(svgHub.cmdDraw(DrawRequest{
                    .width = 128,
                    .height = 128,
                    .dag = &ug,
                    .items = {{.nodeId = uBox}},
                }));
            } catch (const std::invalid_argument&) {
                missingArtThrew = true;
            }
            assert(missingArtThrew);

            const auto matId = ug.createArt(ArtPayload{makeCyclesPrincipled({
                .baseColor = {0.82f, 0.44f, 0.25f, 1.0f},
                .metallic = 0.85f,
                .roughness = 0.28f,
            })});
            const auto vecId = ug.createArt(ArtPayload{VectorArtNode{
                .primaryColor = {0.1f, 0.9f, 1.0f, 1.0f},
                .strokeWidthPx = 4.0f,
            }});
            ug.modifyArt(uBox, matId);
            ug.modifyArt(uLine, vecId);
            assert(ug.art().findArt(matId).has_value());
            assert(std::holds_alternative<CyclesMaterialNode>(*ug.art().findArt(matId)));
            assert(ug.art().findArt(vecId).has_value());

            bool mixedEngineThrew = false;
            try {
                static_cast<void>(svgHub.cmdDraw(DrawRequest{
                    .width = 320,
                    .height = 240,
                    .dag = &ug,
                    .items = {{.nodeId = uBox}, {.nodeId = uLine}},
                }));
            } catch (const std::invalid_argument&) {
                mixedEngineThrew = true;
            }
            assert(mixedEngineThrew);

            const auto unifiedCycles = svgHub.cmdDraw(DrawRequest{
                .width = 128,
                .height = 128,
                .dag = &ug,
                .items = {{.nodeId = uBox}},
                .camera = {.eye = {2.4, 1.8, 3.0}, .target = {0.0, 0.0, 0.0}},
                .rayTraceSamples = 4,
                .rayTraceMaxBounces = 2,
                .rayTraceDenoise = false,
            });
            (void)unifiedCycles;

            // 3. CustomShaderArtNode (Slang runtime compilation + memory/disk SPIR-V cache)
            const auto customId = ug.createArt(ArtPayload{CustomShaderArtNode{
                .slangSource = R"SLANG(
float4 shadeCustom(CustomFragIn input) {
    float3 N = normalize(input.worldNormal);
    float band = 0.5 + 0.5 * sin(input.worldPos.y * 8.0 + pc.timeSec * 2.0 + pc.params0.x);
    float3 col = lerp(pc.primaryColor.rgb, pc.secondaryColor.rgb, band);
    return float4(col * (0.45 + 0.55 * abs(N.y)), 1.0);
}
)SLANG",
                .params = {1.5f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                .primaryColor = {0.1f, 0.95f, 1.0f, 1.0f},
                .secondaryColor = {1.0f, 0.35f, 0.85f, 1.0f},
                .timeSec = 1.25f,
            }});
            ug.modifyArt(uBox, customId);
            assert(ug.art().findArt(customId).has_value());

            const auto customImg1 = svgHub.cmdDraw(DrawRequest{
                .width = 256,
                .height = 256,
                .dag = &ug,
                .items = {{.nodeId = uBox}},
                .camera = {.eye = {2.4, 1.8, 3.0}, .target = {0.0, 0.0, 0.0}},
            });
            // Second draw hits memory/disk SPIR-V cache
            const auto customImg2 = svgHub.cmdDraw(DrawRequest{
                .width = 256,
                .height = 256,
                .dag = &ug,
                .items = {{.nodeId = uBox}},
                .camera = {.eye = {2.4, 1.8, 3.0}, .target = {0.0, 0.0, 0.0}},
            });
            const auto customPx = svgHub.readbackRgba(customImg2);
            assert(customPx.size() == 256U * 256U * 4U);
            assert(customPx[(128U * 256U + 128U) * 4U + 3] > 200);
            (void)customImg1;

            // Cold GraphicsHub instance loads VkShaderEXT directly from disk .bin cache
            GraphicsHub warmBinHub(GraphicsHubConfig{
                .enableValidation = true,
            });
            const auto warmImg = warmBinHub.cmdDraw(DrawRequest{
                .width = 256,
                .height = 256,
                .dag = &ug,
                .items = {{.nodeId = uBox}},
                .camera = {.eye = {2.4, 1.8, 3.0}, .target = {0.0, 0.0, 0.0}},
            });
            const auto warmPx = warmBinHub.readbackRgba(warmImg);
            assert(warmPx.size() == 256U * 256U * 4U);
            assert(warmPx[(128U * 256U + 128U) * 4U + 3] > 200);
            warmBinHub.submitAndReclaim();
        }
        svgHub.submitAndReclaim();

        // Topological Function Plotting Nodes (Manifold LevelSet/Slice + OCCT BSpline/Tessellation)
        {
            using namespace stucanvas::graphics;
            GeoArtDag fg;
            const auto c2 = fg.createImplicitContour2({.func = [](double x, double y) { return x * x + y * y - 1.0; }, .xMin = -2.0, .xMax = 2.0, .yMin = -2.0, .yMax = 2.0, .edgeLength = 0.1, .isoLevel = 0.0});
            const auto s3 = fg.createImplicitSurfaceMesh3({.func = [](double x, double y, double z) { return x * x + y * y + z * z - 1.0; }, .xMin = -2.0, .xMax = 2.0, .yMin = -2.0, .yMax = 2.0, .zMin = -2.0, .zMax = 2.0, .edgeLength = 0.25, .isoLevel = 0.0});
            const auto p2 = fg.createParametricCurve2({.xFunc = [](double t) { return std::cos(t); }, .yFunc = [](double t) { return std::sin(t); }, .tMin = 0.0, .tMax = 6.283185307179586, .sampleCount = 64U, .deflection = 0.02});
            const auto p3Mesh = fg.createParametricSurfaceMesh3({.xFunc = [](double u, double) { return u; }, .yFunc = [](double, double v) { return v; }, .zFunc = [](double u, double v) { return 0.25 * (u * u - v * v); }, .uMin = -1.0, .uMax = 1.0, .vMin = -1.0, .vMax = 1.0, .uSamples = 16U, .vSamples = 16U, .deflection = 0.05});

            fg.evaluate();
            const auto c2Rec = fg.assets().lineSegments2(fg.node(c2).output);
            assert(c2Rec.count > 10);
            const auto s3Rec = fg.assets().mesh3(fg.node(s3).output);
            assert(s3Rec.positionCount > 20 && s3Rec.triangleCount > 20);
            const auto p2Rec = fg.assets().polyline3(fg.node(p2).output);
            assert(p2Rec.count > 10);
            const auto p3Rec = fg.assets().mesh3(fg.node(p3Mesh).output);
            assert(p3Rec.positionCount > 20 && p3Rec.triangleCount > 20);

            fg.modifyImplicitContour2({.nodeId = c2, .func = [](double x, double y) { return x * x + y * y - 2.25; }, .xMin = -2.5, .xMax = 2.5, .yMin = -2.5, .yMax = 2.5, .edgeLength = 0.1, .isoLevel = 0.0});
            fg.modifyImplicitSurfaceMesh3({.nodeId = s3, .func = [](double x, double y, double z) { return x * x + y * y + z * z - 2.25; }, .xMin = -2.5, .xMax = 2.5, .yMin = -2.5, .yMax = 2.5, .zMin = -2.5, .zMax = 2.5, .edgeLength = 0.25, .isoLevel = 0.0});
            fg.modifyParametricCurve2({.nodeId = p2, .xFunc = [](double t) { return 2.0 * std::cos(t); }, .yFunc = [](double t) { return std::sin(t); }, .tMin = 0.0, .tMax = 6.283185307179586, .sampleCount = 64U, .deflection = 0.02});
            fg.modifyParametricSurfaceMesh3({.nodeId = p3Mesh, .xFunc = [](double u, double) { return u; }, .yFunc = [](double, double v) { return v; }, .zFunc = [](double u, double v) { return 0.5 * std::sin(u) * std::cos(v); }, .uMin = -1.5, .uMax = 1.5, .vMin = -1.5, .vMax = 1.5, .uSamples = 16U, .vSamples = 16U, .deflection = 0.05});

            fg.evaluate();
            assert(fg.assets().lineSegments2(fg.node(c2).output).count > c2Rec.count);
            assert(fg.assets().mesh3(fg.node(s3).output).triangleCount > s3Rec.triangleCount);
            assert(fg.assets().polyline3(fg.node(p2).output).count >= 10);
            assert(fg.assets().mesh3(fg.node(p3Mesh).output).triangleCount > 20);

            const auto va = fg.createArt(stucanvas::art::ArtPayload{stucanvas::art::VectorArtNode{
                .primaryColor = {0.2f, 0.85f, 1.0f, 1.0f},
                .secondaryColor = {0.9f, 0.4f, 0.2f, 1.0f},
                .strokeWidthPx = 3.0f,
            }});
            fg.modifyArt(c2, va);
            fg.modifyArt(s3, va);
            const auto plotImg = svgHub.cmdDraw(DrawRequest{
                .width = 256,
                .height = 256,
                .dag = &fg,
                .items = {{.nodeId = c2}, {.nodeId = s3}},
                .camera = {.eye = {0.0, 0.0, 5.0}, .target = {0.0, 0.0, 0.0}},
            });
            const auto plotPx = svgHub.readbackRgba(plotImg);
            assert(plotPx.size() == 256U * 256U * 4U);
            svgHub.submitAndReclaim();
        }

        // Jolt SoftBody3D simulation (consistent with PhysicsWorld3D rigid body API)
        {
            using namespace stucanvas::physics;
            PhysicsWorld3D pw(PhysicsWorld3DConfig{
                .gravityMps2 = {0.0, -9.81, 0.0},
                .fixedTimeStepSeconds = 1.0 / 60.0,
                .collisionSteps = 2,
                .workerThreads = 2,
            });
            // Static floor
            (void)pw.addBody(RigidBody3DDesc{
                .motionType = BodyMotionType::Static,
                .shape = {.kind = Shape3DKind::Box, .halfExtents = {5.0, 0.5, 5.0}},
                .position = {0.0, -1.0, 0.0},
            });

            // 4x4 deformable soft sheet above floor with top-left & top-right corners pinned
            std::vector<double> sbPos;
            std::vector<double> sbInvMass;
            std::vector<std::uint32_t> sbIdx;
            constexpr int N = 4;
            for (int r = 0; r < N; ++r) {
                for (int c = 0; c < N; ++c) {
                    sbPos.push_back((c - 1.5) * 0.4);
                    sbPos.push_back(1.5);
                    sbPos.push_back(r * 0.35);
                    const bool pinned = (r == 0 && (c == 0 || c == N - 1));
                    sbInvMass.push_back(pinned ? 0.0 : 1.0);
                }
            }
            for (int r = 0; r + 1 < N; ++r) {
                for (int c = 0; c + 1 < N; ++c) {
                    const std::uint32_t i0 = static_cast<std::uint32_t>(r * N + c);
                    const std::uint32_t i1 = i0 + 1U;
                    const std::uint32_t i2 = i0 + static_cast<std::uint32_t>(N);
                    const std::uint32_t i3 = i2 + 1U;
                    sbIdx.insert(sbIdx.end(), {i0, i2, i1, i1, i2, i3});
                }
            }

            const auto sbId = pw.addSoftBody(SoftBody3DDesc{
                .meshPositions = std::move(sbPos),
                .meshIndices = std::move(sbIdx),
                .vertexInvMasses = std::move(sbInvMass),
                .compliance = 1e-4,
                .bendCompliance = 1e-3,
                .facesDoubleSided = true,
            });
            assert(sbId == 1U);
            assert(pw.softBodyCount() == 1U);

            const double yCorner0 = pw.softBodyStates()[0].vertexPositions[1];
            const double yBottom0 = pw.softBodyStates()[0].vertexPositions[(3U * 4U + 1U) * 3U + 1U];
            static_cast<void>(pw.step(20U));
            const auto sbStates = pw.softBodyStates();
            assert(sbStates.size() == 1U);
            assert(sbStates[0].vertexPositions.size() == 16U * 3U);
            const double yCorner1 = sbStates[0].vertexPositions[1];
            const double yBottom1 = sbStates[0].vertexPositions[(3U * 4U + 1U) * 3U + 1U];
            assert(std::abs(yCorner1 - yCorner0) < 1e-4); // pinned corner stays put
            assert(yBottom1 < yBottom0 - 0.05);          // free bottom sags under gravity
            assert(!pw.cacheDir().empty());

            // Second fresh PhysicsWorld3D with identical setup & soft body must hit disk cache
            PhysicsWorld3D pwCached(PhysicsWorld3DConfig{
                .gravityMps2 = {0.0, -9.81, 0.0},
                .fixedTimeStepSeconds = 1.0 / 60.0,
                .collisionSteps = 2,
                .workerThreads = 2,
            });
            (void)pwCached.addBody(RigidBody3DDesc{
                .motionType = BodyMotionType::Static,
                .shape = {.kind = Shape3DKind::Box, .halfExtents = {5.0, 0.5, 5.0}},
                .position = {0.0, -1.0, 0.0},
            });
            std::vector<double> sbPos2;
            std::vector<double> sbInvMass2;
            std::vector<std::uint32_t> sbIdx2;
            for (int r = 0; r < N; ++r) {
                for (int c = 0; c < N; ++c) {
                    sbPos2.push_back((c - 1.5) * 0.4);
                    sbPos2.push_back(1.5);
                    sbPos2.push_back(r * 0.35);
                    const bool pinned = (r == 0 && (c == 0 || c == N - 1));
                    sbInvMass2.push_back(pinned ? 0.0 : 1.0);
                }
            }
            for (int r = 0; r + 1 < N; ++r) {
                for (int c = 0; c + 1 < N; ++c) {
                    const std::uint32_t i0 = static_cast<std::uint32_t>(r * N + c);
                    const std::uint32_t i1 = i0 + 1U;
                    const std::uint32_t i2 = i0 + static_cast<std::uint32_t>(N);
                    const std::uint32_t i3 = i2 + 1U;
                    sbIdx2.insert(sbIdx2.end(), {i0, i2, i1, i1, i2, i3});
                }
            }
            (void)pwCached.addSoftBody(SoftBody3DDesc{
                .meshPositions = std::move(sbPos2),
                .meshIndices = std::move(sbIdx2),
                .vertexInvMasses = std::move(sbInvMass2),
                .compliance = 1e-4,
                .bendCompliance = 1e-3,
                .facesDoubleSided = true,
            });
            static_cast<void>(pwCached.step(20U));
            assert(pwCached.cacheHits() == 1U);
            assert(pwCached.cacheMisses() == 0U);
            assert(std::abs(pwCached.softBodyStates()[0].vertexPositions[(3U * 4U + 1U) * 3U + 1U] - yBottom1) < 1e-9);

            // PhysicsWorld2D persistent disk cache + invalidation check
            auto run2d = [](double gravityY) {
                PhysicsWorld2D w2(PhysicsWorld2DConfig{.gravityMps2 = {0.0, gravityY}});
                (void)w2.addBody(RigidBody2DDesc{
                    .motionType = BodyMotionType::Dynamic,
                    .shape = {.kind = Shape2DKind::Circle, .radius = 0.25},
                    .position = {0.0, 2.0},
                });
                static_cast<void>(w2.step(10U));
                return std::tuple{w2.cacheHits(), w2.cacheMisses(), w2.states()[0].position[1]};
            };
            const auto [h1, m1, y1] = run2d(-9.81);
            const auto [h2, m2, y2] = run2d(-9.81);
            (void)h1; (void)m1;
            assert(h2 == 1U && m2 == 0U);
            assert(std::abs(y2 - y1) < 1e-12);
            const double uniqueGrav = -19.62 - static_cast<double>(
                std::chrono::steady_clock::now().time_since_epoch().count() % 100000LL) * 1e-7;
            const auto [h3, m3, y3] = run2d(uniqueGrav);
            const auto [h4, m4, y4] = run2d(uniqueGrav);
            assert(h3 == 0U && m3 == 1U);
            assert(h4 == 1U && m4 == 0U);
            assert(std::abs(y4 - y3) < 1e-12);
            assert(y3 < y1 - 0.05);

            // IPC Toolkit exact Continuous Collision Detection check
            const std::vector<double> ipcV0 = {
                -1.0, 0.0, -1.0,   1.0, 0.0, -1.0,   0.0, 0.0, 1.0,   // tri 0 at y = 0
                -1.0, 0.5, -1.0,   1.0, 0.5, -1.0,   0.0, 0.5, 1.0    // tri 1 at y = +0.5
            };
            const std::vector<double> ipcV1Free = {
                -1.0, 0.0, -1.0,   1.0, 0.0, -1.0,   0.0, 0.0, 1.0,
                -1.0, 0.2, -1.0,   1.0, 0.2, -1.0,   0.0, 0.2, 1.0    // still above y = 0
            };
            const std::vector<double> ipcV1Collide = {
                -1.0, 0.0, -1.0,   1.0, 0.0, -1.0,   0.0, 0.0, 1.0,
                -1.0, -0.5, -1.0,  1.0, -0.5, -1.0,  0.0, -0.5, 1.0   // passes through tri 0
            };
            const std::vector<std::uint32_t> ipcIdx = {0, 1, 2, 3, 4, 5};
            assert(checkStepCollisionFreeIPC(ipcV0, ipcV1Free, ipcIdx, 0.0));
            assert(!checkStepCollisionFreeIPC(ipcV0, ipcV1Collide, ipcIdx, 0.0));

            // Zero iterations must not consume the target or set velocity for a later step.
            {
                PhysicsWorld3D kw(PhysicsWorld3DConfig{
                    .gravityMps2 = {0.0, 0.0, 0.0},
                    .fixedTimeStepSeconds = 1.0 / 60.0,
                    .enableCache = false,
                });
                const auto kId = kw.addBody(RigidBody3DDesc{
                    .motionType = BodyMotionType::Kinematic,
                    .shape = {.kind = Shape3DKind::Sphere, .radius = 0.5},
                    .position = {0.0, 0.0, 0.0},
                });
                kw.setKinematicTarget(kId, {3.0, 0.0, 0.0});
                const auto before = kw.step(0U, 1.0 / 60.0);
                assert(std::abs(before[0].position[0]) < 1e-4);
                assert(std::abs(before[0].linearVelocity[0]) < 1e-4);
                const auto after = kw.step(4U, 1.0 / 120.0);
                assert(std::abs(after[0].position[0] - 3.0) < 1e-4);
            }
        }
    }

    // Expanded Cycles ArtNodeGraph & CyclesMaterialNode tests (SSS, ThinFilm, Glass Dispersion, Procedural Textures, Bump)
    {
        using namespace stucanvas::art;
        ArtStore store;
        ArtNodeGraph ng;
        const auto noiseId = ng.addNode({
            .kind = ArtShaderNodeKind::NoiseTexture,
            .colorA = {0.2f, 0.3f, 0.4f, 1.0f},
            .colorB = {0.8f, 0.7f, 0.6f, 1.0f},
            .scalarA = 8.0f,
            .integerA = 4,
            .integerB = 7,
        });
        const auto voronoiId = ng.addNode({
            .kind = ArtShaderNodeKind::VoronoiTexture,
            .colorA = {0.1f, 0.1f, 0.1f, 1.0f},
            .colorB = {0.9f, 0.9f, 0.9f, 1.0f},
            .scalarA = 5.0f,
            .scalarB = 0.8f,
        });
        const auto waveId = ng.addNode({
            .kind = ArtShaderNodeKind::WaveTexture,
            .scalarA = 4.0f,
            .scalarB = 1.5f,
            .integerA = 1,
        });
        const auto brickId = ng.addNode({
            .kind = ArtShaderNodeKind::BrickTexture,
            .scalarA = 0.05f,
            .integerA = 6,
            .integerB = 4,
        });
        const auto invId = ng.addNode({.kind = ArtShaderNodeKind::InvertColor});
        const auto bcId = ng.addNode({.kind = ArtShaderNodeKind::BrightnessContrast, .scalarA = 0.2f, .scalarB = 0.05f});
        const auto bumpId = ng.addNode({.kind = ArtShaderNodeKind::BumpMap, .scalarA = 0.45f, .scalarB = 0.03f});
        const auto sssId = ng.addNode({
            .kind = ArtShaderNodeKind::SubsurfaceBSDF,
            .colorB = {0.9f, 0.35f, 0.2f, 1.0f},
            .scalarA = 0.8f,
            .scalarB = 0.04f,
        });
        const auto glassId = ng.addNode({
            .kind = ArtShaderNodeKind::GlassBSDF,
            .scalarA = 0.05f,
            .scalarB = 1.52f,
            .scalarC = 0.4f,
        });
        const auto thinId = ng.addNode({
            .kind = ArtShaderNodeKind::ThinFilmBSDF,
            .scalarA = 420.0f,
            .scalarB = 1.42f,
        });
        ng.connect(noiseId, ArtSocket::Output, invId, ArtSocket::ColorA);
        ng.connect(invId, ArtSocket::Output, bcId, ArtSocket::ColorA);
        ng.connect(bcId, ArtSocket::Output, sssId, ArtSocket::BaseColor);
        ng.connect(bumpId, ArtSocket::Output, sssId, ArtSocket::Bump);
        ng.connect(voronoiId, ArtSocket::Output, thinId, ArtSocket::BaseColor);
        ng.connect(waveId, ArtSocket::Output, glassId, ArtSocket::BaseColor);
        ng.connect(brickId, ArtSocket::Output, thinId, ArtSocket::Emissive);

        const std::uint32_t sssMatId = ng.compileToCyclesMaterial(store, sssId);
        const std::uint32_t glassMatId = ng.compileToCyclesMaterial(store, glassId);
        const std::uint32_t thinMatId = ng.compileToCyclesMaterial(store, thinId);
        const auto* cmSss = store.findCyclesMaterial(sssMatId);
        const auto* cmGlass = store.findCyclesMaterial(glassMatId);
        const auto* cmThin = store.findCyclesMaterial(thinMatId);
        assert(cmSss != nullptr && cmGlass != nullptr && cmThin != nullptr);
        const auto hasFloatInput = [](const CyclesMaterialNode& material, std::string_view displayName,
                                      std::string_view registeredName, float expected) {
            return std::ranges::any_of(material.graph.nodes, [&](const auto& node) {
                return std::ranges::any_of(node.inputs, [&](const auto& input) {
                    const auto* number = std::get_if<float>(&input.value);
                    return (input.socket == displayName || input.socket == registeredName) && number != nullptr &&
                           std::abs(*number - expected) < 1e-4f;
                });
            });
        };
        const auto hasLink = [](const CyclesMaterialNode& material, std::string_view sourceType,
                                std::string_view displayInput, std::string_view registeredInput) {
            return std::ranges::any_of(material.graph.links, [&](const auto& link) {
                return link.fromNode > 0U && link.fromNode <= material.graph.nodes.size() &&
                       material.graph.nodes[link.fromNode - 1U].type == sourceType &&
                       (link.input == displayInput || link.input == registeredInput);
            });
        };
        assert(hasFloatInput(*cmSss, "Scale", "scale", 0.04f) ||
               hasFloatInput(*cmSss, "Subsurface Scale", "subsurface_scale", 0.04f));
        assert(hasFloatInput(*cmSss, "Strength", "strength", 0.45f));
        assert(hasLink(*cmSss, "bump", "Normal", "normal"));
        assert(hasLink(*cmSss, "brightness_contrast", "Color", "color") ||
               hasLink(*cmSss, "brightness_contrast", "Base Color", "base_color"));
        assert(hasFloatInput(*cmGlass, "IOR", "ior", 1.52f));
        assert(hasLink(*cmGlass, "wave_texture", "Color", "color") ||
               hasLink(*cmGlass, "wave_texture", "Base Color", "base_color"));
        const auto dispersive = makeCyclesPrincipled({.transmissionWeight = 1.0f, .dispersionScale = 0.4f});
        assert(hasFloatInput(dispersive, "Transmission Weight", "transmission_weight", 1.0f));
        assert(hasFloatInput(dispersive, "Transmission Dispersion Scale", "transmission_dispersion_scale", 0.4f));
        assert(hasFloatInput(*cmThin, "Thin Film Thickness", "thin_film_thickness", 420.0f));
        assert(hasLink(*cmThin, "voronoi_texture", "Base Color", "base_color"));
        assert(hasLink(*cmThin, "brick_texture", "Emission Color", "emission_color"));

        // Verify cycle detection in ArtNodeGraph::compileToMaterial
        ArtNodeGraph cycGraph;
        const auto mA = cycGraph.addNode({.kind = ArtShaderNodeKind::MixColor});
        const auto mB = cycGraph.addNode({.kind = ArtShaderNodeKind::MixColor});
        const auto bsdfCyc = cycGraph.addNode({.kind = ArtShaderNodeKind::PrincipledBSDF});
        cycGraph.connect(mA, ArtSocket::Output, mB, ArtSocket::ColorA);
        cycGraph.connect(mB, ArtSocket::Output, mA, ArtSocket::ColorA);
        cycGraph.connect(mA, ArtSocket::Output, bsdfCyc, ArtSocket::BaseColor);
        bool caughtCycle = false;
        try {
            static_cast<void>(cycGraph.compileToMaterial(store, bsdfCyc, 16));
        } catch (const std::runtime_error&) {
            caughtCycle = true;
        }
        assert(caughtCycle);
    }

    // Verify SvgXNode / SvgXDocument member query/mutation APIs and GeoArtDag direct SvgX accessors
    {
        auto doc = stucanvas::svgx::parseSvgX(
            "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"200\" height=\"100\" viewBox=\"0 0 200 100\">"
            "<g id=\"layer_main\"><rect id=\"box_a\" x=\"10\" y=\"10\" width=\"50\" height=\"30\" fill=\"#ff0000\"/></g>"
            "</svg>");
        assert(doc.containsId("layer_main"));
        assert(doc.containsId("box_a"));
        assert(doc.findAllByKind(stucanvas::svgx::SvgXNodeKind::Path).size() == 1);
        assert(doc.findByIdPrefix("box_").size() == 1);
        assert(!doc.allIds().empty());

        assert(doc.setNodeFillColor("box_a", {10, 20, 30, 255}));
        assert(doc.setNodeStrokeWidth("box_a", 3.5));
        assert(doc.setNodeOpacity("box_a", 0.75));
        assert(doc.setNodeTrimPath("box_a", 0.1, 0.9, false));
        const auto& boxNode = doc.requireById("box_a");
        assert(boxNode.fillPaint() != nullptr);
        assert(boxNode.fillPaint()->color == (stucanvas::svgx::SvgXColor{10, 20, 30, 255}));
        assert(boxNode.stroke() != nullptr && std::abs(boxNode.stroke()->width - 3.5) < 1e-6);
        assert(boxNode.skia.trimPath.enabled && std::abs(boxNode.skia.trimPath.stopT - 0.9) < 1e-6);

        GeoArtDag svgDag;
        const std::uint32_t svgNode = svgDag.createSvgX(doc);
        const std::uint32_t writeNode = svgDag.createSvgXWrite({.svgxNodeId = svgNode, .progress = 0.5});

        // Direct read & COW handle on source and derived nodes
        assert(svgDag.svgx(svgNode).containsId("box_a"));
        assert(svgDag.svgxCow(svgNode)->nodeCount() == doc.nodeCount());
        assert(svgDag.svgx(writeNode).nodeCount() > 0);

        // Direct mutable reference on source node marks downstream dirty automatically
        auto& mutableDoc = svgDag.svgxMutable(svgNode);
        mutableDoc.requireById("box_a")
            .setFillColor({40, 50, 60, 255})
            .setCornerRadius(8.0)
            .clearTrimPath();
        assert(svgDag.svgx(svgNode).requireById("box_a").fillPaint()->color ==
               (stucanvas::svgx::SvgXColor{40, 50, 60, 255}));
        assert(svgDag.svgx(writeNode).nodeCount() > 0);
    }

    std::cout << "backend tests passed\n";
}
