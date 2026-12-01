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
    graph.evaluate(validation);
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
    geometry.evaluate(segment2);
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
    geometry.evaluate(mesh2);
    assert(geometry.assets().record(geometry.node(mesh2).output).kind == AssetKind::Mesh2d);
    const auto p3b = geometry.createPoint3(Point3d{2.0, 2.0, 3.0});
    const auto p3c = geometry.createPoint3(Point3d{1.0, 3.0, 3.0});
    const auto triangle3 = geometry.createTriangle3({.a = p3, .b = p3b, .c = p3c});
    const auto mesh3 = geometry.createTriangulate3(triangle3);
    geometry.evaluate(mesh3);
    assert(geometry.assets().record(geometry.node(mesh3).output).kind == AssetKind::Mesh3d);
    const auto circle = geometry.createCircle2({.centerPointId = geometry.createPoint2(Point2d{0.0, 0.0}), .radius = 0.25});
    const auto sweep = geometry.createSweepCircleBrep3({.circle = circle, .start = Point3d{2.0, 3.0, 0.0}, .end = Point3d{2.0, 3.0, 1.0}});
    geometry.evaluate(sweep);
    assert(geometry.assets().record(geometry.node(sweep).output).kind == AssetKind::Brep3d);
    const auto sweepStats = geometry.brepStats(geometry.node(sweep).output);
    assert(sweepStats.solids == 1);
    assert(sweepStats.faces >= 3);
    const auto sweepMesh = geometry.createTessellateBrep3({.brep = sweep, .linearTolerance = 0.01});
    geometry.evaluate(sweepMesh);
    assertValidClosedMesh(geometry, sweepMesh, "sweepMesh");

    const auto sphere = geometry.createBrepPrimitive({.kind = GeometryNodeKind::SphereBrep3, .origin = Point3d{0.0, 0.0, 0.0}, .a = 0.8});
    geometry.evaluate(sphere);
    assert(geometry.brepStats(geometry.node(sphere).output).solids == 1);
    const auto sphereMesh = geometry.createTessellateBrep3({.brep = sphere, .linearTolerance = 0.02});
    geometry.evaluate(sphereMesh);
    assertValidClosedMesh(geometry, sphereMesh, "sphereMesh");

    const auto cylinder = geometry.createBrepPrimitive({.kind = GeometryNodeKind::CylinderBrep3, .origin = Point3d{1.0, 0.0, 0.0}, .a = 0.5, .b = 1.5});
    geometry.evaluate(cylinder);
    assert(geometry.brepStats(geometry.node(cylinder).output).solids == 1);
    const auto cylinderMesh = geometry.createTessellateBrep3({.brep = cylinder, .linearTolerance = 0.02});
    geometry.evaluate(cylinderMesh);
    assertValidClosedMesh(geometry, cylinderMesh, "cylinderMesh");

    const auto cone = geometry.createBrepPrimitive({.kind = GeometryNodeKind::ConeBrep3, .origin = Point3d{-1.0, 0.0, 0.0}, .a = 0.6, .b = 0.2, .c = 1.2});
    geometry.evaluate(cone);
    assert(geometry.brepStats(geometry.node(cone).output).solids == 1);
    const auto coneMesh = geometry.createTessellateBrep3({.brep = cone, .linearTolerance = 0.02});
    geometry.evaluate(coneMesh);
    assertValidClosedMesh(geometry, coneMesh, "coneMesh");

    const auto torusBrep = geometry.createTorusBrep3({.origin = Point3d{0.0, 0.0, 0.0}, .majorRadius = 1.5, .minorRadius = 0.4});
    geometry.evaluate(torusBrep);
    assert(geometry.brepStats(geometry.node(torusBrep).output).solids == 1);
    const auto torusBrepMesh = geometry.createTessellateBrep3({.brep = torusBrep, .linearTolerance = 0.02});
    geometry.evaluate(torusBrepMesh);
    assertValidClosedMesh(geometry, torusBrepMesh, "torusBrepMesh");

    const auto revCircleProfile = geometry.createCircle2({.centerPointId = geometry.createPoint2(Point2d{2.0, 0.0}), .radius = 0.4});
    const auto revCircleBrep = geometry.createRevolveCircleBrep3({.circle = revCircleProfile, .angleRadians = 2.0 * 3.14159265358979323846});
    geometry.evaluate(revCircleBrep);
    assert(geometry.brepStats(geometry.node(revCircleBrep).output).solids == 1);
    const auto revRectProfile = geometry.createRectangle2({.minimum = Point2d{1.5, -0.5}, .maximum = Point2d{2.5, 0.5}});
    const auto revRectBrep = geometry.createRevolveRectangleBrep3({.rectangle = revRectProfile, .angleRadians = 3.14159265358979323846});
    geometry.evaluate(revRectBrep);
    assert(geometry.brepStats(geometry.node(revRectBrep).output).solids == 1);
    const auto revRectMesh = geometry.createTessellateBrep3({.brep = revRectBrep, .linearTolerance = 0.02});
    geometry.evaluate(revRectMesh);
    assertValidClosedMesh(geometry, revRectMesh, "revRectBrepMesh");

    const auto wedgeBrep = geometry.createWedgeBrep3({.dx = 2.0, .dy = 1.5, .dz = 1.0, .ltx = 0.8});
    geometry.evaluate(wedgeBrep);
    assert(geometry.brepStats(geometry.node(wedgeBrep).output).solids == 1);
    const auto wedgeMesh = geometry.createTessellateBrep3({.brep = wedgeBrep, .linearTolerance = 0.02});
    geometry.evaluate(wedgeMesh);
    assertValidClosedMesh(geometry, wedgeMesh, "wedgeBrepMesh");

    const auto loftCircleA = geometry.createCircle2({.centerPointId = geometry.createPoint2(Point2d{0.0, 0.0}), .radius = 0.8});
    const auto loftCircleB = geometry.createCircle2({.centerPointId = geometry.createPoint2(Point2d{0.0, 0.0}), .radius = 0.3});
    const auto loftCircles = geometry.createLoftCirclesBrep3({.circle0 = loftCircleA, .z0 = 0.0, .circle1 = loftCircleB, .z1 = 1.5});
    geometry.evaluate(loftCircles);
    assert(geometry.brepStats(geometry.node(loftCircles).output).solids == 1);
    const auto loftCirclesMesh = geometry.createTessellateBrep3({.brep = loftCircles, .linearTolerance = 0.02});
    geometry.evaluate(loftCirclesMesh);
    assertValidClosedMesh(geometry, loftCirclesMesh, "loftCirclesBrepMesh");

    const auto loftRectA = geometry.createRectangle2({.minimum = Point2d{0.0, 0.0}, .maximum = Point2d{2.0, 2.0}});
    const auto loftRectB = geometry.createRectangle2({.minimum = Point2d{0.5, 0.5}, .maximum = Point2d{1.5, 1.5}});
    const auto loftRects = geometry.createLoftRectanglesBrep3({.rect0 = loftRectA, .z0 = 0.0, .rect1 = loftRectB, .z1 = 1.5});
    geometry.evaluate(loftRects);
    assert(geometry.brepStats(geometry.node(loftRects).output).solids == 1);
    const auto loftRectsMesh = geometry.createTessellateBrep3({.brep = loftRects, .linearTolerance = 0.02});
    geometry.evaluate(loftRectsMesh);
    assertValidClosedMesh(geometry, loftRectsMesh, "loftRectsBrepMesh");

    const auto extrudeCircle = geometry.createExtrudeCircleBrep3({.circle = circle, .height = 1.5});
    geometry.evaluate(extrudeCircle);
    assert(geometry.brepStats(geometry.node(extrudeCircle).output).solids == 1);
    const auto rect = geometry.createRectangle2({.minimum = Point2d{0.0, 0.0}, .maximum = Point2d{1.0, 1.0}});
    const auto extrudeRect = geometry.createExtrudeRectangleBrep3({.rectangle = rect, .height = 2.0});
    geometry.evaluate(extrudeRect);
    assert(geometry.brepStats(geometry.node(extrudeRect).output).solids == 1);

    const auto box = geometry.createBoxBrep3({.minimum = Point3d{0.0, 0.0, 0.0}, .maximum = Point3d{1.0, 2.0, 3.0}});
    assert(geometry.assets().record(geometry.node(box).output).representation == Representation::Brep);
    const auto boxRecordBefore = geometry.assets().brep3(geometry.node(box).output);
    const auto boxStatsBefore = geometry.brepStats(geometry.node(box).output);
    assert(boxStatsBefore.solids == 1);
    assert(boxStatsBefore.faces == 6);
    assert(boxStatsBefore.edges == 12);

    const auto boxMetricsNode = geometry.createMeasureBrep3(box);
    geometry.evaluate(boxMetricsNode);
    const auto boxMetrics = geometry.assets().metrics3(geometry.node(boxMetricsNode).output);
    assert(std::abs(boxMetrics.volume - 6.0) < 1e-9);
    assert(std::abs(boxMetrics.surfaceArea - 22.0) < 1e-9);

    const auto chamfered = geometry.createBrepEdgeFeature({.brep = box, .kind = GeometryNodeKind::ChamferBrep3, .amount = 0.05});
    geometry.evaluate(chamfered);
    const auto chamferStats = geometry.brepStats(geometry.node(chamfered).output);
    assert(chamferStats.solids == 1);
    assert(chamferStats.faces > boxStatsBefore.faces);

    const auto filleted = geometry.createBrepEdgeFeature({.brep = box, .kind = GeometryNodeKind::FilletBrep3, .amount = 0.05});
    geometry.evaluate(filleted);
    const auto filletStats = geometry.brepStats(geometry.node(filleted).output);
    assert(filletStats.solids == 1);
    assert(filletStats.faces > boxStatsBefore.faces);
    const auto filletMesh = geometry.createTessellateBrep3({.brep = filleted, .linearTolerance = 0.01});
    geometry.evaluate(filletMesh);
    assertValidClosedMesh(geometry, filletMesh, "filletMesh");

    const auto drafted = geometry.createDraftBrep3({.brep = box, .faceIndex = 0, .angleRadians = 0.08, .neutralZ = 0.0});
    geometry.evaluate(drafted);
    assert(geometry.brepStats(geometry.node(drafted).output).solids == 1);

    const auto shelled = geometry.createShellBrep3({.brep = box, .faceIndex = 0, .thickness = 0.05});
    geometry.evaluate(shelled);
    const auto shellStats = geometry.brepStats(geometry.node(shelled).output);
    assert(shellStats.solids == 1);
    assert(shellStats.faces > boxStatsBefore.faces);
    const auto shellMesh = geometry.createTessellateBrep3({.brep = shelled, .linearTolerance = 0.02});
    geometry.evaluate(shellMesh);
    assertValidClosedMesh(geometry, shellMesh, "shellBrepMesh");

    const auto transformedBrep = geometry.createTransformBrep3({.brep = box, .translation = Point3d{2.0, 1.0, 0.0}, .rotationDegrees = Point3d{0.0, 0.0, 45.0}, .uniformScale = 1.5});
    geometry.evaluate(transformedBrep);
    assert(geometry.brepStats(geometry.node(transformedBrep).output).solids == 1);
    const auto mirroredBrep = geometry.createMirrorBrep3({.brep = box, .planePoint = Point3d{0.0, 0.0, 0.0}, .planeNormal = Point3d{1.0, 0.0, 0.0}});
    geometry.evaluate(mirroredBrep);
    assert(geometry.brepStats(geometry.node(mirroredBrep).output).solids == 1);
    const auto mirroredBrepMesh = geometry.createTessellateBrep3({.brep = mirroredBrep, .linearTolerance = 0.02});
    geometry.evaluate(mirroredBrepMesh);
    assertValidClosedMesh(geometry, mirroredBrepMesh, "mirroredBrepMesh");
    const auto badDraftFace = geometry.createDraftBrep3({.brep = box, .faceIndex = 99, .angleRadians = 0.08, .neutralZ = 0.0});
    bool draftBadFaceFailed = false;
    try { geometry.evaluate(badDraftFace); }
    catch (const std::runtime_error&) { draftBadFaceFailed = true; }
    assert(draftBadFaceFailed);

    const auto tessellated = geometry.createTessellateBrep3({.brep = box, .linearTolerance = 0.01});
    geometry.evaluate(tessellated);
    assert(geometry.assets().record(geometry.node(tessellated).output).kind == AssetKind::Mesh3d);
    assertValidClosedMesh(geometry, tessellated, "tessellatedBox");

    const auto box2 = geometry.createBoxBrep3({.minimum = Point3d{0.5, 0.5, 0.5}, .maximum = Point3d{1.5, 2.5, 3.5}});
    const auto boxUnion = geometry.createBrepBoolean3({.a = box, .b = box2, .operation = BooleanOperation::Union, .fuzzyTolerance = 1e-5});
    const auto boxDiff = geometry.createBrepBoolean3({.a = box, .b = box2, .operation = BooleanOperation::Difference, .fuzzyTolerance = 1e-5});
    const auto boxInter = geometry.createBrepBoolean3({.a = box, .b = box2, .operation = BooleanOperation::Intersection, .fuzzyTolerance = 1e-5});
    geometry.evaluate(boxUnion);
    geometry.evaluate(boxDiff);
    geometry.evaluate(boxInter);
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
    geometry.evaluate(tessellated2);
    for (const auto op : {BooleanOperation::Union, BooleanOperation::Difference, BooleanOperation::Intersection}) {
        const auto fastBool = geometry.createMeshBoolean3({.a = tessellated, .b = tessellated2, .operation = op, .mode = MeshBooleanMode::FastManifold});
        geometry.evaluate(fastBool);
        assert(geometry.assets().record(geometry.node(fastBool).output).kind == AssetKind::Mesh3d);
        assertValidClosedMesh(geometry, fastBool, "fastBool");

        const auto robustBool = geometry.createMeshBoolean3({.a = tessellated, .b = tessellated2, .operation = op, .mode = MeshBooleanMode::RobustCGAL});
        geometry.evaluate(robustBool);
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
        geometry.evaluate(nodeId);
        assert(geometry.assets().record(geometry.node(nodeId).output).kind == AssetKind::Mesh3d);
        assertValidClosedMesh(geometry, nodeId, "manifoldPrimitiveOrFeature");
    }

    // Manifold mesh transform, mirror, trim, hull, refine.
    const auto mTransformed = geometry.createTransformMesh3({.meshNode = mBox, .translation = Point3d{3.0, 0.0, 0.0}, .rotationDegrees = Point3d{0.0, 0.0, 0.0}, .scale = Point3d{2.0, 1.0, 1.0}});
    geometry.evaluate(mTransformed);
    assertValidClosedMesh(geometry, mTransformed, "transformMesh3");
    const auto tBounds = meshBounds(geometry, mTransformed);
    assert(std::abs(tBounds.min.x - 3.0) < 1e-9 && std::abs(tBounds.max.x - 5.0) < 1e-9);
    assert(std::abs(tBounds.min.y - 0.0) < 1e-9 && std::abs(tBounds.max.y - 1.0) < 1e-9);

    const auto mMirrored = geometry.createMirrorMesh3({.meshNode = mTransformed, .normal = Point3d{1.0, 0.0, 0.0}});
    geometry.evaluate(mMirrored);
    assertValidClosedMesh(geometry, mMirrored, "mirrorMesh3");
    const auto mBounds = meshBounds(geometry, mMirrored);
    assert(std::abs(mBounds.min.x - (-5.0)) < 1e-9 && std::abs(mBounds.max.x - (-3.0)) < 1e-9);

    const auto mBox2 = geometry.createBoxMesh3({.size = Point3d{2.0, 2.0, 2.0}, .centered = false});
    geometry.evaluate(mBox2);
    const auto mTrimmed = geometry.createTrimMesh3({.meshNode = mBox2, .normal = Point3d{1.0, 0.0, 0.0}, .originOffset = 1.0});
    geometry.evaluate(mTrimmed);
    assertValidClosedMesh(geometry, mTrimmed, "trimMesh3");
    const auto trimBounds = meshBounds(geometry, mTrimmed);
    assert(std::abs(trimBounds.min.x - 1.0) < 1e-9 && std::abs(trimBounds.max.x - 2.0) < 1e-9);
    assert(std::abs(trimBounds.min.y - 0.0) < 1e-9 && std::abs(trimBounds.max.y - 2.0) < 1e-9);

    const auto mShiftA = geometry.createTransformMesh3({.meshNode = mBox, .translation = Point3d{1.0, 0.0, 0.0}});
    const auto mShiftB = geometry.createTransformMesh3({.meshNode = mBox, .translation = Point3d{0.0, 1.0, 0.0}});
    const auto mLShape = geometry.createMeshBoolean3({.a = mShiftA, .b = mShiftB, .operation = BooleanOperation::Union, .mode = MeshBooleanMode::FastManifold});
    const auto mHull = geometry.createHullMesh3(mLShape);
    geometry.evaluate(mHull);
    assertValidClosedMesh(geometry, mHull, "hullMesh3");
    const auto hullBounds = meshBounds(geometry, mHull);
    assert(std::abs(hullBounds.min.x - 0.0) < 1e-9 && std::abs(hullBounds.max.x - 2.0) < 1e-9);
    assert(std::abs(hullBounds.min.y - 0.0) < 1e-9 && std::abs(hullBounds.max.y - 2.0) < 1e-9);

    const auto mRefined = geometry.createRefineMesh3({.meshNode = mBox, .maxEdgeLength = 0.25});
    geometry.evaluate(mRefined);
    assertValidClosedMesh(geometry, mRefined, "refineMesh3");
    assert(geometry.assets().mesh3(geometry.node(mRefined).output).triangleCount >
           geometry.assets().mesh3(geometry.node(mBox).output).triangleCount);

    // CGAL remesh, smooth, repair.
    const auto mRemeshed = geometry.createRemesh3({.meshNode = mBox, .targetEdgeLength = 0.35, .iterations = 2});
    geometry.evaluate(mRemeshed);
    assertValidClosedMesh(geometry, mRemeshed, "remesh3");
    assert(geometry.assets().mesh3(geometry.node(mRemeshed).output).triangleCount >
           geometry.assets().mesh3(geometry.node(mBox).output).triangleCount);

    const auto mSmoothed = geometry.createSmoothMesh3({.meshNode = mRemeshed, .timeStep = 0.01, .iterations = 2});
    geometry.evaluate(mSmoothed);
    assertValidClosedMesh(geometry, mSmoothed, "smoothMesh3");
    assert(geometry.assets().mesh3(geometry.node(mSmoothed).output).triangleCount ==
           geometry.assets().mesh3(geometry.node(mRemeshed).output).triangleCount);

    const auto mSimplified = geometry.createSimplifyMesh3({.meshNode = mRemeshed, .targetRatio = 0.5});
    geometry.evaluate(mSimplified);
    assertValidClosedMesh(geometry, mSimplified, "simplifyMesh3");
    assert(geometry.assets().mesh3(geometry.node(mSimplified).output).triangleCount <
           geometry.assets().mesh3(geometry.node(mRemeshed).output).triangleCount);

    const auto mSmoothRefined = geometry.createSmoothRefineMesh3({.meshNode = mBox, .minSharpAngleDeg = 60.0, .minSmoothness = 0.25, .subdivisions = 2});
    geometry.evaluate(mSmoothRefined);
    assertValidClosedMesh(geometry, mSmoothRefined, "smoothRefineMesh3");
    assert(geometry.assets().mesh3(geometry.node(mSmoothRefined).output).triangleCount >
           geometry.assets().mesh3(geometry.node(mBox).output).triangleCount);

    const auto mBoxMetricsNode = geometry.createMeasureMesh3(mBox2);
    geometry.evaluate(mBoxMetricsNode);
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
    geometry.evaluate(openVal);
    assert(!geometry.assets().validation3(geometry.node(openVal).output).closed);
    const auto filledBox = geometry.createFillHolesMesh3(openBox);
    geometry.evaluate(filledBox);
    assertValidClosedMesh(geometry, filledBox, "fillHolesMesh3");
    assert(geometry.assets().mesh3(geometry.node(filledBox).output).triangleCount == 12);

    // Disjoint two-component mesh -> KeepLargestMesh3 retains only the 2x2x2 box (volume == 8.0).
    const auto smallIsland = geometry.createBoxMesh3({.size = Point3d{0.2, 0.2, 0.2}, .centered = false});
    const auto shiftedIsland = geometry.createTransformMesh3({.meshNode = smallIsland, .translation = Point3d{5.0, 5.0, 5.0}});
    const auto twoIslands = geometry.createMeshBoolean3({.a = mBox2, .b = shiftedIsland, .operation = BooleanOperation::Union, .mode = MeshBooleanMode::FastManifold});
    const auto largestOnly = geometry.createKeepLargestMesh3(twoIslands);
    const auto largestMeasure = geometry.createMeasureMesh3(largestOnly);
    geometry.evaluate(largestMeasure);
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
    geometry.evaluate(soupVal);
    assert(!geometry.assets().validation3(geometry.node(soupVal).output).closed);
    const auto repaired = geometry.createRepairMesh3(soupNode);
    geometry.evaluate(repaired);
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
            g2.evaluate(t2);
            assertValidClosedMesh(g2, t2);
        }
        const auto t1 = g1.createTessellateBrep3({.brep = b1, .linearTolerance = 0.05});
        g1.evaluate(t1);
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
        animGraph.evaluate(movedHull);

        Track track(60.0);
        bool activeSignal = false;
        auto clipA = track.append(11, rating::easeInOut, [&](double p) {
            animGraph.modifyTransformMesh3({.nodeId = movedBox, .translation = Point3d{p * 10.0, 0.0, 0.0}});
            animGraph.evaluate(movedHull);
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
        geometry.evaluate(filletPreviewMesh);
        exportValidated(filletPreviewMesh, "fillet_box.off");

        const auto chamferPreview = geometry.createBrepEdgeFeature({.brep = box, .kind = GeometryNodeKind::ChamferBrep3, .amount = 0.1});
        const auto chamferPreviewMesh = geometry.createTessellateBrep3({.brep = chamferPreview, .linearTolerance = 0.01});
        geometry.evaluate(chamferPreviewMesh);
        exportValidated(chamferPreviewMesh, "chamfer_box.off");

        const auto shellPreview = geometry.createShellBrep3({.brep = box, .faceIndex = 0, .thickness = 0.08});
        const auto shellPreviewMesh = geometry.createTessellateBrep3({.brep = shellPreview, .linearTolerance = 0.01});
        geometry.evaluate(shellPreviewMesh);
        exportValidated(shellPreviewMesh, "shell_box.off");

        const auto diffPreviewMesh = geometry.createTessellateBrep3({.brep = boxDiff, .linearTolerance = 0.01});
        geometry.evaluate(diffPreviewMesh);
        exportValidated(diffPreviewMesh, "boolean_brep_diff.off");

        exportValidated(sweepMesh, "sweep_solid.off");
        exportValidated(torusBrepMesh, "torus_brep.off");
        exportValidated(revRectMesh, "revolve_rect_brep.off");

        const auto mTorusHi = geometry.createTorusMesh3({.majorRadius = 1.5, .minorRadius = 0.4, .circularSegments = 32});
        geometry.evaluate(mTorusHi);
        exportValidated(mTorusHi, "manifold_torus.off");

        exportValidated(mTrimmed, "manifold_trim_box.off");

        const auto mSphereRemesh = geometry.createRemesh3({.meshNode = mSphere, .targetEdgeLength = 0.2, .iterations = 2});
        geometry.evaluate(mSphereRemesh);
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
        using namespace stucanvas::graphics;
        using namespace stucanvas::svgx;

        GraphicsHub hub(GraphicsHubConfig{.enableValidation = true});
        assert(!hub.deviceName().empty());

        const VramStats baseline = hub.vramStats();
        assert(baseline.activeImages == 0);
        assert(baseline.activeBuffers == 0);

        const SvgXDocument renderDoc = parseSvgX(
            "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"128\" height=\"128\">"
            "<rect x=\"16\" y=\"16\" width=\"96\" height=\"96\" fill=\"#ff3366\"/>"
            "</svg>");
        const GpuImageHandle img = hub.renderSvgX(128, 128, renderDoc);
        const VramStats afterAlloc = hub.vramStats();
        assert(afterAlloc.activeImages >= 1);
        assert(afterAlloc.allocationBytes > baseline.allocationBytes);

        const auto pixels = hub.readbackRgba(img);
        assert(pixels.size() == 128U * 128U * 4U);

        // Center pixel (64, 64) should be #ff3366 opaque
        const std::size_t centerIdx = (64U * 128U + 64U) * 4U;
        assert(pixels[centerIdx + 0] > 200);
        assert(pixels[centerIdx + 3] > 200);
        // Corner pixel (0, 0) should remain transparent
        assert(pixels[3] == 0);

        hub.waitIdle();
        const VramStats afterFree = hub.vramStats();
        assert(afterFree.validationErrors == 0);

        // Test drawSvgX pseudo-3D 4x4 perspective matrix
        {
            Mat4d persp = Mat4d::identity();
            // Perspective foreshortening along Y (row 3, col 1 -> cols[7]) + slight X scale
            persp.cols[0] = 0.85;
            persp.cols[7] = 0.0018;
            persp.cols[12] = 10.0;
            const GpuImageHandle p3dImg = hub.drawSvgX(128, 128, renderDoc, persp);
            const auto p3dPx = hub.readbackRgba(p3dImg);
            assert(p3dPx.size() == 128U * 128U * 4U);
            assert(p3dPx[(64U * 128U + 64U) * 4U + 3] > 200);
            assert(hub.vramStats().validationErrors == 0);
        }

        // Test extended SvgXSkiaAttrs rendering (SweepGradient, CornerPathEffect, MaskBlur, DropShadow, ColorBlend)
        SvgXDocument skiaDoc = parseSvgX(
            "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"128\" height=\"128\">"
            "<rect id=\"card\" x=\"16\" y=\"16\" width=\"96\" height=\"96\" fill=\"#ffffff\"/>"
            "</svg>");
        auto* card = findSvgXNodeById(skiaDoc.root, "card");
        assert(card != nullptr);
        card->skia.cornerRadius = 12.0;
        card->skia.maskBlur = SvgXMaskBlur{true, SvgXMaskBlurStyle::Normal, 2.0, true};
        card->skia.customShader = SvgXSweepGradient{
            true,
            64.0,
            64.0,
            0.0,
            360.0,
            SvgXTileMode::Clamp,
            {
                SvgXGradientStop{0.0, SvgXColor{255, 64, 64, 255}},
                SvgXGradientStop{0.5, SvgXColor{64, 255, 128, 255}},
                SvgXGradientStop{1.0, SvgXColor{64, 128, 255, 255}},
            },
            SvgXTransform{},
        };
        card->skia.gradientColorSpace = SvgXGradientColorSpace::OKLab;
        card->skia.dropShadow = SvgXDropShadow{true, false, 2.0, 4.0, 4.0, 4.0, SvgXColor{0, 0, 0, 160}};
        const GpuImageHandle skiaImg = hub.renderSvgX(128, 128, skiaDoc);
        const auto skiaPixels = hub.readbackRgba(skiaImg);
        assert(skiaPixels.size() == 128U * 128U * 4U);
        assert(skiaPixels[(64U * 128U + 64U) * 4U + 3] > 200);

        const auto tmpPng = std::filesystem::temp_directory_path() / "stucanvas_test_export.png";
        hub.exportPng(skiaImg, tmpPng.string());
        assert(std::filesystem::exists(tmpPng));
        assert(std::filesystem::file_size(tmpPng) > 64);
        std::filesystem::remove(tmpPng);

        hub.waitIdle();
        assert(hub.vramStats().validationErrors == 0);

        // SCanvas Vector3D engine: VectorArt + DiscretizeCurve3/Surface3 + SDF points/lines + BDA + DynamicRendering
        {
            using namespace stucanvas::art;
            GeometryGraph vg;
            ArtStore va;
            const auto pbrMat = va.addMaterial(MaterialNode{});
            const auto vecLineArt = va.addVectorArt(VectorArtNode{
                .primaryColor = {0.15f, 0.90f, 1.0f, 1.0f},
                .secondaryColor = {1.0f, 0.35f, 0.85f, 1.0f},
                .colorMode = VectorColorMode::LinearGradientU,
                .strokeWidthPx = 5.0f,
                .aaFeatherPx = 1.5f,
                .glowIntensity = 0.45f,
            });
            const auto vecPtArt = va.addVectorArt(VectorArtNode{
                .primaryColor = {1.0f, 0.92f, 0.25f, 1.0f},
                .secondaryColor = {1.0f, 0.30f, 0.15f, 0.9f},
                .colorMode = VectorColorMode::RadialGradient,
                .strokeWidthPx = 7.0f,
                .aaFeatherPx = 1.5f,
                .glowIntensity = 0.35f,
            });
            const auto vecSurfArt = va.addVectorArt(VectorArtNode{
                .primaryColor = {0.20f, 0.65f, 0.98f, 0.78f},
                .secondaryColor = {0.65f, 0.28f, 0.95f, 0.78f},
                .colorMode = VectorColorMode::LinearGradientV,
                .enableLighting = true,
                .wireframeOverlay = true,
            });

            const auto cp0 = vg.createPoint3({1.4, 0.0, 0.0});
            const auto cp1 = vg.createPoint3({0.0, 0.0, 1.4});
            const auto cp2 = vg.createPoint3({-1.4, 0.0, 0.0});
            const auto c3 = vg.createCircle3({.p0Id = cp0, .p1Id = cp1, .p2Id = cp2});
            const auto brepBox = vg.createBoxBrep3({.minimum = {-0.6, -0.6, -0.6}, .maximum = {0.6, 0.6, 0.6}});
            const auto discCurve = vg.createDiscretizeCurve3({.curveNodeId = c3, .segments = 64});
            const auto discSurf = vg.createDiscretizeSurface3({.surfaceNodeId = brepBox, .tolerance = 0.02});
            const auto ptCenter = vg.createPoint3({0.0, 0.85, 0.0});
            const auto cloud3 = vg.createImplicitPlot3({.func = [](const PlotInterval& x, const PlotInterval& y, const PlotInterval& z) {
                    return x * x + y * y + z * z - PlotInterval(1.0);
                }, .xMin = -1.2, .xMax = 1.2, .yMin = -1.2, .yMax = 1.2, .zMin = -1.2, .zMax = 1.2, .samplingThreshold = 0.35, .maxDepth = 6});

            vg.modifyVectorArt(discCurve, vecLineArt);
            vg.modifyVectorArt(discSurf, vecSurfArt);
            vg.modifyVectorArt(ptCenter, vecPtArt);
            vg.modifyVectorArt(cloud3, vecPtArt);

            // Simple perspective VP looking at origin from (0, 2.2, 4.2)
            Mat4d vp = Mat4d::identity();
            // Build lookAt + perspective cleanly
            const double eyeX = 0.0, eyeY = 2.2, eyeZ = 4.2;
            const double fzX = -eyeX, fzY = -eyeY, fzZ = -eyeZ;
            const double fLen = std::sqrt(fzX * fzX + fzY * fzY + fzZ * fzZ);
            const double fx = fzX / fLen, fy = fzY / fLen, fz = fzZ / fLen;
            // right = normalize(cross(f, up(0,1,0)))
            double rx = fy * 0.0 - fz * 1.0, ry = fz * 0.0 - fx * 0.0, rz = fx * 1.0 - fy * 0.0;
            const double rLen = std::sqrt(rx * rx + ry * ry + rz * rz);
            rx /= rLen; ry /= rLen; rz /= rLen;
            const double ux = ry * fz - rz * fy, uy = rz * fx - rx * fz, uz = rx * fy - ry * fx;
            Mat4d view = Mat4d::identity();
            view.cols[0] = rx; view.cols[4] = ry; view.cols[8]  = rz; view.cols[12] = -(rx * eyeX + ry * eyeY + rz * eyeZ);
            view.cols[1] = ux; view.cols[5] = uy; view.cols[9]  = uz; view.cols[13] = -(ux * eyeX + uy * eyeY + uz * eyeZ);
            view.cols[2] = -fx; view.cols[6] = -fy; view.cols[10] = -fz; view.cols[14] = (fx * eyeX + fy * eyeY + fz * eyeZ);
            const double tanHalf = std::tan(40.0 * 3.14159265358979323846 / 360.0);
            const double n = 0.1, farP = 50.0;
            Mat4d proj{};
            proj.cols[0] = 1.0 / tanHalf;
            proj.cols[5] = -1.0 / tanHalf; // Vulkan Y-down clip
            proj.cols[10] = farP / (n - farP);
            proj.cols[11] = -1.0;
            proj.cols[14] = (n * farP) / (n - farP);
            Mat4d vpMat{};
            for (int col = 0; col < 4; ++col) {
                for (int row = 0; row < 4; ++row) {
                    double s = 0.0;
                    for (int k = 0; k < 4; ++k) s += proj.cols[k * 4 + row] * view.cols[col * 4 + k];
                    vpMat.cols[col * 4 + row] = s;
                }
            }

            // 1. Reject PBR MaterialNode in drawVector3D
            bool rejectedPbr = false;
            try { static_cast<void>(hub.drawVector3D(256, 256, vg, va, discCurve, vpMat, Mat4d::identity(), pbrMat)); }
            catch (const std::invalid_argument&) { rejectedPbr = true; }
            assert(rejectedPbr);

            // 2. Reject raw non-discrete curve/Brep in drawVector3D
            bool rejectedCurve = false;
            try { static_cast<void>(hub.drawVector3D(256, 256, vg, va, c3, vpMat, Mat4d::identity(), vecLineArt)); }
            catch (const std::invalid_argument&) { rejectedCurve = true; }
            assert(rejectedCurve);

            bool rejectedBrep = false;
            try { static_cast<void>(hub.drawVector3D(256, 256, vg, va, brepBox, vpMat, Mat4d::identity(), vecSurfArt)); }
            catch (const std::invalid_argument&) { rejectedBrep = true; }
            assert(rejectedBrep);

            // 3. Single-node drawVector3D + Multi-item drawVector3D
            const GpuImageHandle singleVec = hub.drawVector3D(256, 256, vg, va, discCurve, vpMat);
            assert(hub.readbackRgba(singleVec).size() == 256U * 256U * 4U);

            VectorScene3DConfig vcfg{};
            vcfg.viewProjectionMatrix = vpMat;
            vcfg.cameraPosition = {eyeX, eyeY, eyeZ};
            vcfg.items = {
                {.geometryNodeId = discSurf},
                {.geometryNodeId = discCurve},
                {.geometryNodeId = cloud3},
                {.geometryNodeId = ptCenter},
            };
            const GpuImageHandle vecImg = hub.drawVector3D(512, 512, vg, va, vcfg);
            hub.exportPng(vecImg, "export/scanvas_vector3d_test.png");
            const auto vpx = hub.readbackRgba(vecImg);
            assert(vpx.size() == 512U * 512U * 4U);
            assert(hub.vramStats().validationErrors == 0);
        }

        // Test Filament 3D rendering into pooled GpuImageHandle with MSAA=4 and f64->f32 global normalization
        Scene3DConfig scene{};
        scene.msaaSamples = 4;
        scene.clearColor = {0.0f, 0.0f, 0.0f, 0.0f};

        // Place cube at extreme f64 world coordinates (1e8, -2e8, 5e7) using column-major Mat4d
        Mat4d model = Mat4d::identity();
        model.set(0, 3, 1.0e8);
        model.set(1, 3, -2.0e8);
        model.set(2, 3, 5.0e7);

        scene.camera.projection = CameraProjection::Perspective;
        scene.camera.eye = {1.0e8 + 2.2, -2.0e8 + 1.8, 5.0e7 + 3.2};
        scene.camera.target = {1.0e8, -2.0e8, 5.0e7};
        scene.camera.up = {0.0, 1.0, 0.0};
        scene.camera.fovDegrees = 45.0;
        scene.camera.nearPlane = 0.05;
        scene.camera.farPlane = 100.0;

        Mesh3DInstance cube{};
        cube.positions = {
            -0.5, -0.5,  0.5,   0.5, -0.5,  0.5,   0.5,  0.5,  0.5,  -0.5,  0.5,  0.5,
            -0.5, -0.5, -0.5,  -0.5,  0.5, -0.5,   0.5,  0.5, -0.5,   0.5, -0.5, -0.5,
            -0.5,  0.5, -0.5,  -0.5,  0.5,  0.5,   0.5,  0.5,  0.5,   0.5,  0.5, -0.5,
            -0.5, -0.5, -0.5,   0.5, -0.5, -0.5,   0.5, -0.5,  0.5,  -0.5, -0.5,  0.5,
             0.5, -0.5, -0.5,   0.5,  0.5, -0.5,   0.5,  0.5,  0.5,   0.5, -0.5,  0.5,
            -0.5, -0.5, -0.5,  -0.5, -0.5,  0.5,  -0.5,  0.5,  0.5,  -0.5,  0.5, -0.5,
        };
        cube.indices = {
             0,  1,  2,   0,  2,  3,
             4,  5,  6,   4,  6,  7,
             8,  9, 10,   8, 10, 11,
            12, 13, 14,  12, 14, 15,
            16, 17, 18,  16, 18, 19,
            20, 21, 22,  20, 22, 23,
        };
        cube.modelMatrix = model;
        cube.baseColor = {0.25f, 0.65f, 0.95f, 1.0f};
        cube.metallic = 0.1f;
        cube.roughness = 0.35f;
        scene.meshes.push_back(std::move(cube));

        const GpuImageHandle img3d = hub.renderScene3D(256, 256, scene);

        const auto pixels3d = hub.readbackRgba(img3d);
        assert(pixels3d.size() == 256U * 256U * 4U);
        const std::size_t c3d = (128U * 256U + 128U) * 4U;
        assert(pixels3d[c3d + 3] > 200);
        assert(pixels3d[c3d + 2] > 20);

        const auto tmp3dPng = std::filesystem::temp_directory_path() / "stucanvas_test_filament3d.png";
        hub.exportPng(img3d, tmp3dPng.string());
        assert(std::filesystem::exists(tmp3dPng));
        assert(std::filesystem::file_size(tmp3dPng) > 128);
        std::filesystem::remove(tmp3dPng);

        hub.waitIdle();
        assert(hub.vramStats().validationErrors == 0);

        // Verify silent automatic f64->f32 similarity normalization at extreme 1e30, 1e40, 1e50 worlds (beyond f32 FLT_MAX ~3.4e38)
        for (const double worldScale : {1.0e30, 1.0e40, 1.0e50}) {
            for (const bool bakeIntoVertices : {false, true}) {
                Scene3DConfig hugeScene{};
                hugeScene.msaaSamples = 4;
                hugeScene.clearColor = {0.0f, 0.0f, 0.0f, 0.0f};
                hugeScene.camera.projection = CameraProjection::Perspective;
                hugeScene.camera.eye = {1.0 * worldScale + 2.2 * worldScale,
                                        -2.0 * worldScale + 1.8 * worldScale,
                                        0.5 * worldScale + 3.2 * worldScale};
                hugeScene.camera.target = {1.0 * worldScale, -2.0 * worldScale, 0.5 * worldScale};
                hugeScene.camera.up = {0.0, 1.0, 0.0};
                hugeScene.camera.fovDegrees = 45.0;
                hugeScene.camera.nearPlane = 0.05 * worldScale;
                hugeScene.camera.farPlane = 100.0 * worldScale;

                Mesh3DInstance hugeCube = scene.meshes[0];
                if (bakeIntoVertices) {
                    hugeCube.modelMatrix = Mat4d::identity();
                    for (std::size_t i = 0; i < hugeCube.positions.size(); i += 3) {
                        hugeCube.positions[i + 0] = hugeCube.positions[i + 0] * worldScale + 1.0 * worldScale;
                        hugeCube.positions[i + 1] = hugeCube.positions[i + 1] * worldScale - 2.0 * worldScale;
                        hugeCube.positions[i + 2] = hugeCube.positions[i + 2] * worldScale + 0.5 * worldScale;
                    }
                } else {
                    Mat4d hugeModel = Mat4d::identity();
                    hugeModel.set(0, 0, worldScale);
                    hugeModel.set(1, 1, worldScale);
                    hugeModel.set(2, 2, worldScale);
                    hugeModel.set(0, 3, 1.0 * worldScale);
                    hugeModel.set(1, 3, -2.0 * worldScale);
                    hugeModel.set(2, 3, 0.5 * worldScale);
                    hugeCube.modelMatrix = hugeModel;
                }
                hugeScene.meshes = {std::move(hugeCube)};

                const GpuImageHandle hugeImg = hub.renderScene3D(256, 256, hugeScene);
                const auto hugePixels = hub.readbackRgba(hugeImg);
                assert(hugePixels.size() == 256U * 256U * 4U);
                assert(hugePixels[c3d + 3] > 200);
                assert(hugePixels[c3d + 2] > 20);

                double diffSum = 0.0;
                for (std::size_t i = 0; i < hugePixels.size(); ++i) {
                    diffSum += std::abs(static_cast<double>(hugePixels[i]) - static_cast<double>(pixels3d[i]));
                }
                const double meanDiff = diffSum / static_cast<double>(hugePixels.size());
                assert(meanDiff < 1.0);
                hub.waitIdle();
                assert(hub.vramStats().validationErrors == 0);
            }
        }

        // Test VK_EXT_shader_object + ~/.StuCanvas/cache/*.bin + BDA Slang compute blend + Composite DAG reduction
        assert(hub.shaderObjectActive());
        assert(!hub.shaderCacheDir().empty());
        {
            bool foundBin = false;
            if (std::filesystem::exists(hub.shaderCacheDir())) {
                for (const auto& entry : std::filesystem::directory_iterator(hub.shaderCacheDir())) {
                    if (entry.path().extension() == ".bin" && std::filesystem::file_size(entry.path()) > 32) {
                        foundBin = true;
                        break;
                    }
                }
            }
            assert(foundBin);
        }

        // Verify second hub loads cached .bin cleanly
        {
            GraphicsHub cachedHub(GraphicsHubConfig{.enableValidation = true, .enableShaderBinaryCache = true});
            assert(cachedHub.shaderObjectActive());
        }

        // Cross-engine DAG: Skia 2D background + Filament 3D cube + Skia 2D badge -> reduceCompositeDag
        const SvgXDocument bgDoc = parseSvgX(
            "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"256\" height=\"256\">"
            "<rect x=\"0\" y=\"0\" width=\"256\" height=\"256\" fill=\"#223344\"/>"
            "</svg>");
        const GpuImageHandle bg2d = hub.renderSvgX(256, 256, bgDoc);
        const GpuImageHandle fg3d = hub.renderScene3D(128, 128, scene);
        const SvgXDocument badgeDoc = parseSvgX(
            "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"64\" height=\"64\">"
            "<circle cx=\"32\" cy=\"32\" r=\"28\" fill=\"#ff4466\"/>"
            "</svg>");
        const GpuImageHandle badge2d = hub.renderSvgX(64, 64, badgeDoc);

        std::vector<CompositeNode> dag;
        dag.push_back(CompositeNode{.nodeId = 1, .kind = CompositeOpKind::LeafImage, .leafImage = bg2d});
        dag.push_back(CompositeNode{.nodeId = 2, .kind = CompositeOpKind::LeafImage, .leafImage = fg3d});
        dag.push_back(CompositeNode{.nodeId = 3, .kind = CompositeOpKind::LeafImage, .leafImage = badge2d});

        BlendLayer layer3d{};
        layer3d.posX = 64.0f;
        layer3d.posY = 64.0f;
        layer3d.opacity = 1.0f;
        layer3d.blendMode = BlendMode::Normal;
        layer3d.borderRadius = 12.0f;
        layer3d.shadowColor = {0.0f, 0.0f, 0.0f, 0.5f};
        layer3d.shadowBlur = 4.0f;

        dag.push_back(CompositeNode{
            .nodeId = 4,
            .kind = CompositeOpKind::Blend,
            .backgroundNodeId = 1,
            .layerNodeIds = {2},
            .layerDescs = {layer3d},
        });

        BlendLayer layerBadge{};
        layerBadge.posX = 16.0f;
        layerBadge.posY = 16.0f;
        layerBadge.opacity = 0.9f;
        layerBadge.blendMode = BlendMode::Normal;

        dag.push_back(CompositeNode{
            .nodeId = 5,
            .kind = CompositeOpKind::Blend,
            .backgroundNodeId = 4,
            .layerNodeIds = {3},
            .layerDescs = {layerBadge},
        });

        const GpuImageHandle reduced = hub.reduceCompositeDag(dag, 5);
        assert(hub.pendingTaskCount() >= 5);
        const GpuTimelineSync dagSync = hub.submitAndReclaim();
        assert(hub.pendingTaskCount() == 0);
        hub.waitTimeline(dagSync.timelineValue);
        assert(hub.currentTimelineValue() >= 2);
        const auto dagPixels = hub.readbackRgba(reduced);
        assert(dagPixels.size() == 256U * 256U * 4U);
        // Center (128, 128) has the 3D cube composited over #223344
        assert(dagPixels[(128U * 256U + 128U) * 4U + 3] == 255);
        // Badge center (48, 48) has reddish #ff4466 composited over #223344
        assert(dagPixels[(48U * 256U + 48U) * 4U + 0] > 180);

        hub.waitIdle();
        assert(hub.vramStats().validationErrors == 0);

        // GeometryNode + ART pipeline test (procedural checkerboard baseColorMap + wavy normalMap + multi-lights + IBL)
        stucanvas::geometry::GeometryGraph artGeom(16);
        const std::uint32_t artBox = artGeom.createBoxMesh3({.size = {2.0, 2.0, 2.0}, .centered = true});
        artGeom.evaluate(artBox);

        stucanvas::art::ArtStore artStore;
        constexpr std::uint32_t texSize = 64;
        std::vector<std::uint8_t> checkerRgba(texSize * texSize * 4U, 255);
        std::vector<std::uint8_t> normalRgba(texSize * texSize * 4U, 255);
        for (std::uint32_t y = 0; y < texSize; ++y) {
            for (std::uint32_t x = 0; x < texSize; ++x) {
                const bool odd = (((x / 8U) + (y / 8U)) & 1U) != 0U;
                const std::size_t idx = (static_cast<std::size_t>(y) * texSize + x) * 4U;
                checkerRgba[idx + 0] = odd ? 235 : 35;
                checkerRgba[idx + 1] = odd ? 160 : 120;
                checkerRgba[idx + 2] = odd ? 45 : 220;
                checkerRgba[idx + 3] = 255;

                const float nx = 0.25f * std::sin(static_cast<float>(x) * 0.4f);
                const float ny = 0.25f * std::cos(static_cast<float>(y) * 0.4f);
                const float nz = std::sqrt(std::max(0.0f, 1.0f - nx * nx - ny * ny));
                normalRgba[idx + 0] = static_cast<std::uint8_t>((nx * 0.5f + 0.5f) * 255.0f);
                normalRgba[idx + 1] = static_cast<std::uint8_t>((ny * 0.5f + 0.5f) * 255.0f);
                normalRgba[idx + 2] = static_cast<std::uint8_t>((nz * 0.5f + 0.5f) * 255.0f);
                normalRgba[idx + 3] = 255;
            }
        }
        const std::uint32_t colorTexId = artStore.addTextureRgba8(texSize, texSize, std::move(checkerRgba), true);
        const std::uint32_t normalTexId = artStore.addTextureRgba8(texSize, texSize, std::move(normalRgba), false);

        stucanvas::art::MaterialNode pbrMat{};
        pbrMat.baseColor = {1.0f, 1.0f, 1.0f, 1.0f};
        pbrMat.metallic = 0.35f;
        pbrMat.roughness = 0.28f;
        pbrMat.normalScale = 1.25f;
        pbrMat.baseColorMapId = colorTexId;
        pbrMat.normalMapId = normalTexId;
        const std::uint32_t matId = artStore.addMaterial(pbrMat);
        artGeom.modifyMaterial(artBox, matId);
        assert(artGeom.node(artBox).artMaterialId == matId);

        stucanvas::art::LightNode keyLight{};
        keyLight.kind = stucanvas::art::LightKind::Directional;
        keyLight.direction = {-0.6, -1.0, -0.5};
        keyLight.color = {1.0f, 0.98f, 0.95f};
        keyLight.intensity = 110000.0f;
        static_cast<void>(artStore.addLight(keyLight));

        stucanvas::art::LightNode rimLight{};
        rimLight.kind = stucanvas::art::LightKind::Point;
        rimLight.position = {-2.5, 2.0, 2.5};
        rimLight.color = {0.35f, 0.7f, 1.0f};
        rimLight.intensity = 85000.0f;
        rimLight.falloff = 12.0;
        static_cast<void>(artStore.addLight(rimLight));

        stucanvas::art::EnvironmentNode env{};
        env.ambientColor = {0.35f, 0.40f, 0.48f};
        env.iblIntensity = 35000.0f;
        artStore.setEnvironment(env);

        ArtScene3DConfig artCfg{};
        artCfg.msaaSamples = 4;
        artCfg.clearColor = {0.0f, 0.0f, 0.0f, 0.0f};
        artCfg.camera.eye = {2.4, 2.0, 2.8};
        artCfg.camera.target = {0.0, 0.0, 0.0};
        artCfg.camera.fovDegrees = 40.0;
        artCfg.items.push_back(GeometryRenderItem{.geometryNodeId = artBox});

        const GpuImageHandle artImg = hub.renderGeometryScene3D(128, 128, artGeom, artStore, artCfg);
        assert(hub.pendingTaskCount() == 1);
        const GpuTimelineSync artSync = hub.submitAndReclaim();
        assert(hub.pendingTaskCount() == 0);
        hub.waitTimeline(artSync.timelineValue);

        const auto artPixels = hub.readbackRgba(artImg);
        assert(artPixels.size() == 128U * 128U * 4U);
        std::size_t nonZeroPixels = 0;
        for (std::size_t p = 0; p < artPixels.size(); p += 4) {
            if (artPixels[p + 3] > 0) {
                ++nonZeroPixels;
            }
        }
        assert(nonZeroPixels > 1000);

        hub.waitIdle();
        assert(hub.vramStats().validationErrors == 0);

        // Blender-style ArtNodeGraph + Presets + 3-Point Studio Lighting + ClearCoat/Anisotropy test
        stucanvas::art::ArtStore graphArt;
        stucanvas::art::applyThreePointStudioLighting(graphArt);
        assert(graphArt.lightCount() == 3);

        stucanvas::art::ArtNodeGraph shaderGraph;
        const std::uint32_t mapNode = shaderGraph.addNode(stucanvas::art::ArtShaderNode{
            .kind = stucanvas::art::ArtShaderNodeKind::Mapping,
            .uvScale = {2.0f, 2.0f},
            .uvOffset = {0.1f, 0.0f},
            .uvRotationRad = 0.35f,
        });
        const std::uint32_t checkerNode = shaderGraph.addNode(stucanvas::art::ArtShaderNode{
            .kind = stucanvas::art::ArtShaderNodeKind::CheckerTexture,
            .colorA = {0.95f, 0.35f, 0.15f, 1.0f},
            .colorB = {0.12f, 0.25f, 0.65f, 1.0f},
            .integerA = 8,
            .integerB = 8,
        });
        const std::uint32_t knurlNode = shaderGraph.addNode(stucanvas::art::ArtShaderNode{
            .kind = stucanvas::art::ArtShaderNodeKind::NormalMap,
            .scalarA = 1.1f,
            .scalarB = 0.28f,
            .scalarC = 6.0f,
            .normalPattern = stucanvas::art::NormalPatternKind::Knurled,
        });
        const std::uint32_t bsdfNode = shaderGraph.addNode(stucanvas::art::ArtShaderNode{
            .kind = stucanvas::art::ArtShaderNodeKind::PrincipledBSDF,
            .baseMaterial = stucanvas::art::makeCarPaint({1.0f, 1.0f, 1.0f, 1.0f}),
        });
        shaderGraph.connect(mapNode, stucanvas::art::ArtSocket::Output, checkerNode, stucanvas::art::ArtSocket::UV);
        shaderGraph.connect(checkerNode, stucanvas::art::ArtSocket::Output, bsdfNode, stucanvas::art::ArtSocket::BaseColor);
        shaderGraph.connect(knurlNode, stucanvas::art::ArtSocket::Output, bsdfNode, stucanvas::art::ArtSocket::Normal);

        const std::uint32_t compiledMatId = shaderGraph.compileToMaterial(graphArt, bsdfNode, 64);
        assert(compiledMatId != 0);
        const auto* compiledMat = graphArt.findMaterial(compiledMatId);
        assert(compiledMat != nullptr);
        assert(compiledMat->baseColorMapId != 0);
        assert(compiledMat->normalMapId != 0);
        assert(compiledMat->clearCoat > 0.9f);
        assert(compiledMat->uvRotationRad > 0.3f);

        artGeom.modifyMaterial(artBox, compiledMatId);
        const GpuImageHandle graphImg = hub.renderGeometryScene3D(128, 128, artGeom, graphArt, artCfg);
        const GpuTimelineSync graphSync = hub.submitAndReclaim();
        hub.waitTimeline(graphSync.timelineValue);

        const auto graphPixels = hub.readbackRgba(graphImg);
        std::size_t graphNonZero = 0;
        for (std::size_t p = 0; p < graphPixels.size(); p += 4) {
            if (graphPixels[p + 3] > 0) {
                ++graphNonZero;
            }
        }
        assert(graphNonZero > 1000);

        hub.waitIdle();
        assert(hub.vramStats().validationErrors == 0);

        // Unified DAG (DrawSvgX + DrawGeometry3D + Blend + Hardware Vulkan VideoEncode) test
        assert(hub.hardwareVideoEncodeActive());
        const std::filesystem::path videoOutPath = "export/test_vulkan_video.mp4";
        std::filesystem::create_directories(videoOutPath.parent_path());
        const VideoEncoderHandle vid = hub.createVideoEncoder(VideoEncodeConfig{
            .outputPath = videoOutPath.string(),
            .width = 256,
            .height = 256,
            .fps = 30,
            .bitrate = 4000000,
            .gopSize = 15,
            .codec = VideoCodecKind::H264,
        });

        constexpr int kFrameCount = 40;
        for (int f = 0; f < kFrameCount; ++f) {
            const double angle = static_cast<double>(f) * 0.15;
            ArtScene3DConfig frame3d = artCfg;
            frame3d.camera.eye = {3.2 * std::cos(angle), 2.0, 3.2 * std::sin(angle)};

            std::vector<CompositeNode> vdag;
            vdag.push_back(CompositeNode{
                .nodeId = 1,
                .kind = CompositeOpKind::DrawSvgX,
                .outputWidth = 256,
                .outputHeight = 256,
                .svgDoc = bgDoc,
            });
            vdag.push_back(CompositeNode{
                .nodeId = 2,
                .kind = CompositeOpKind::DrawGeometry3D,
                .outputMsaaSamples = 4,
                .outputWidth = 192,
                .outputHeight = 192,
                .geometry = &artGeom,
                .art = &graphArt,
                .scene3dConfig = frame3d,
            });
            BlendLayer l3d{};
            l3d.posX = 32.0f;
            l3d.posY = 32.0f;
            l3d.opacity = 1.0f;
            l3d.blendMode = BlendMode::Normal;
            vdag.push_back(CompositeNode{
                .nodeId = 3,
                .kind = CompositeOpKind::Blend,
                .backgroundNodeId = 1,
                .layerNodeIds = {2},
                .layerDescs = {l3d},
            });
            vdag.push_back(CompositeNode{
                .nodeId = 4,
                .kind = CompositeOpKind::VideoEncode,
                .backgroundNodeId = 3,
                .videoEncoder = vid,
                .videoPts = f,
            });

            const GpuImageHandle rootImg = hub.reduceCompositeDag(vdag, 4);
            assert(rootImg.slot == 0);
            static_cast<void>(hub.submitAndReclaim());
        }

        hub.finishVideoEncoder(vid);
        assert(hub.encodedVideoFrameCount(vid) == static_cast<std::uint64_t>(kFrameCount));
        assert(std::filesystem::exists(videoOutPath));
        assert(std::filesystem::file_size(videoOutPath) > 1024);

        // Verify ref-counted GpuImageHandle never dangles while held, and returns to reuse pool on drop
        {
            const SvgXDocument gcDoc = parseSvgX(
                "<svg viewBox='0 0 64 64'><rect width='64' height='64' fill='#22c55e'/></svg>");
            const VramStats beforeBlock = hub.vramStats();
            {
                const GpuImageHandle tempImg = hub.renderSvgX(64, 64, gcDoc);
                static_cast<void>(hub.submitAndReclaim());
                for (int e = 0; e < 10; ++e) {
                    static_cast<void>(hub.renderSvgX(32, 32, gcDoc));
                    static_cast<void>(hub.submitAndReclaim());
                }
                const auto rgba = hub.readbackRgba(tempImg);
                assert(rgba.size() == 64U * 64U * 4U);
                assert(rgba[(32U * 64U + 32U) * 4U + 1] > 180);
            }
            hub.waitIdle();
            const VramStats afterDrop = hub.vramStats();
            assert(afterDrop.activeImages == beforeBlock.activeImages);
            assert(afterDrop.pooledImages >= 1);
            const std::uint64_t bytesBeforeReuse = afterDrop.allocationBytes;
            const GpuImageHandle reusedImg = hub.renderSvgX(64, 64, gcDoc);
            assert(hub.vramStats().allocationBytes == bytesBeforeReuse);
            static_cast<void>(reusedImg);
        }

        hub.waitIdle();
        assert(hub.vramStats().validationErrors == 0);

        // Typst -> SVG in-memory string -> SVGX -> Skia GPU render (string, file, and online @preview package)
        const char* typstMathSrc = R"TYP(
#set page(width: 420pt, height: 220pt, margin: 18pt, fill: rgb("#0f172a"))
#set text(fill: rgb("#e2e8f0"), size: 13pt)
#rect(width: 100%, height: 100%, radius: 10pt, stroke: rgb("#38bdf8") + 1.5pt, inset: 14pt)[
  *StuCanvas Typst $->$ SVGX Engine*
  #v(8pt)
  Gaussian integral:
  $ integral_(-infinity)^(+infinity) e^(-x^2) dif x = sqrt(pi) $
  #v(6pt)
  Matrix norm: $norm(A x - b)_2 <= epsilon$
]
)TYP";
        const SvgXDocument typDoc = createSVGXFromTypst(typstMathSrc);
        assert(typDoc.width > 0.0 && typDoc.height > 0.0);
        assert(countSvgXNodes(typDoc.root) > 3);

        const GpuImageHandle typImg = hub.renderSvgX(560, 294, typDoc);
        static_cast<void>(hub.submitAndReclaim());
        hub.exportPng(typImg, "export/typst_formula.png");
        const auto typPixels = hub.readbackRgba(typImg);
        assert(typPixels.size() == 560U * 294U * 4U);
        assert(typPixels[3] == 255);

        // Typst from .typ file on disk
        const std::filesystem::path typFile = "export/test_doc.typ";
        {
            std::ofstream out(typFile, std::ios::binary | std::ios::trunc);
            out << "#set page(width: 240pt, height: 120pt, margin: 12pt)\n"
                << "= File Compilation\n"
                << "Compiled from `.typ` file via `createSVGXFromTypst`.\n";
        }
        const SvgXDocument typFileDoc = createSVGXFromTypst(typFile.string());
        assert(typFileDoc.width > 0.0 && typFileDoc.height > 0.0);
        assert(countSvgXNodes(typFileDoc.root) > 2);

        // Typst online @preview package download + render
        const char* typstPkgSrc = R"TYP(
#import "@preview/cetz:0.3.4": canvas, draw
#set page(width: auto, height: auto, margin: 10pt, fill: rgb("#0b1120"))
#canvas({
  import draw: *
  circle((0, 0), radius: 1.4, stroke: rgb("#38bdf8") + 2pt, fill: rgb("#1e293b"))
  line((-1.4, 0), (1.4, 0), stroke: rgb("#a855f7") + 1.5pt)
  rect((-0.7, -0.7), (0.7, 0.7), stroke: rgb("#10b981") + 1.5pt)
})
)TYP";
        const SvgXDocument pkgDoc = createSVGXFromTypst(typstPkgSrc);
        assert(pkgDoc.width > 0.0 && pkgDoc.height > 0.0);
        const GpuImageHandle pkgImg = hub.renderSvgX(256, 256, pkgDoc);
        static_cast<void>(hub.submitAndReclaim());
        hub.exportPng(pkgImg, "export/typst_cetz_preview.png");

        // Verify ArtNodeGraph::MixColor blends full-resolution textures pixel-by-pixel (not 1x1 stub)
        {
            stucanvas::art::ArtStore mixStore;
            stucanvas::art::ArtNodeGraph mixGraph;
            const auto tA = mixGraph.addNode(stucanvas::art::ArtShaderNode{
                .kind = stucanvas::art::ArtShaderNodeKind::CheckerTexture,
                .colorA = {1.0f, 0.0f, 0.0f, 1.0f},
                .colorB = {0.0f, 0.0f, 1.0f, 1.0f},
                .integerA = 4,
                .integerB = 4,
            });
            const auto tB = mixGraph.addNode(stucanvas::art::ArtShaderNode{
                .kind = stucanvas::art::ArtShaderNodeKind::GradientTexture,
                .colorA = {0.0f, 1.0f, 0.0f, 1.0f},
                .colorB = {1.0f, 1.0f, 1.0f, 1.0f},
            });
            const auto mixNode = mixGraph.addNode(stucanvas::art::ArtShaderNode{
                .kind = stucanvas::art::ArtShaderNodeKind::MixColor,
                .scalarA = 0.5f,
            });
            const auto bsdf = mixGraph.addNode(stucanvas::art::ArtShaderNode{
                .kind = stucanvas::art::ArtShaderNodeKind::PrincipledBSDF,
            });
            mixGraph.connect(tA, stucanvas::art::ArtSocket::Output, mixNode, stucanvas::art::ArtSocket::ColorA);
            mixGraph.connect(tB, stucanvas::art::ArtSocket::Output, mixNode, stucanvas::art::ArtSocket::ColorB);
            mixGraph.connect(mixNode, stucanvas::art::ArtSocket::Output, bsdf, stucanvas::art::ArtSocket::BaseColor);
            const std::uint32_t mixMatId = mixGraph.compileToMaterial(mixStore, bsdf, 64);
            const auto* mixMat = mixStore.findMaterial(mixMatId);
            assert(mixMat != nullptr);
            const auto* mixTex = mixStore.findTexture(mixMat->baseColorMapId);
            assert(mixTex != nullptr && mixTex->width == 64 && mixTex->height == 64);
        }

        // Verify stateless GeometryGraph create / modify / modifyParents / evaluate (Kahn + TBB)
        {
            stucanvas::geometry::GeometryGraph dag(16);
            const auto baseBox = dag.createBoxMesh3({.size = {1.0, 1.0, 1.0}, .centered = true});
            const auto altBox = dag.createBoxMesh3({.size = {2.0, 2.0, 2.0}, .centered = true});
            const auto xform = dag.createTransformMesh3({.meshNode = baseBox, .translation = {0.0, 0.0, 0.0}, .rotationDegrees = {0.0, 15.0, 0.0}});
            const auto sVal = dag.createScalar(2.0);
            const auto pA = dag.createPoint2({0.0, 0.0});
            const auto pB = dag.createPoint2({3.0, 4.0});
            const auto dist = dag.createDistanceScalar({.pointA = pA, .pointB = pB});
            dag.evaluate();
            assert(!dag.node(xform).dirty);
            assert(std::abs(dag.assets().scalar(dag.node(dist).output) - 5.0) < 1e-9);

            dag.modifyScalar(sVal, 7.5);
            dag.modifyPoint2(pB, {6.0, 8.0});
            dag.modifyTransformMesh3({.nodeId = xform, .translation = {1.0, 0.0, 0.0}, .rotationDegrees = {0.0, 30.0, 0.0}});
            dag.modifyParents(xform, {altBox});
            assert(dag.node(xform).dirty);
            assert(dag.node(dist).dirty);
            dag.evaluate();
            assert(!dag.node(xform).dirty);
            assert(!dag.node(dist).dirty);
            assert(std::abs(dag.assets().scalar(dag.node(sVal).output) - 7.5) < 1e-9);
            assert(std::abs(dag.assets().scalar(dag.node(dist).output) - 10.0) < 1e-9);
        }

        // Verify optical + geometric global normalization invariance (1x vs 1000x translated CAD part)
        {
            using namespace stucanvas::graphics;
            using namespace stucanvas::geometry;
            using namespace stucanvas::art;

            auto renderScaledStudio = [&](double scaleFactor, std::array<double, 3> offset) {
                GeometryGraph g(8);
                const std::uint32_t boxNode =
                    g.createBoxMesh3({.size = {2.0 * scaleFactor, 2.0 * scaleFactor, 2.0 * scaleFactor}, .centered = true});
                g.evaluate(boxNode);

                ArtStore a;
                applyThreePointStudioLighting(a);
                MaterialNode mat{};
                mat.baseColor = {0.85f, 0.45f, 0.25f, 1.0f};
                mat.metallic = 0.6f;
                mat.roughness = 0.3f;
                const std::uint32_t studioMatId = a.addMaterial(mat);
                g.modifyMaterial(boxNode, studioMatId);

                ArtScene3DConfig cfg{};
                cfg.msaaSamples = 4;
                cfg.clearColor = {0.0f, 0.0f, 0.0f, 1.0f};
                cfg.camera.eye = {
                    offset[0] + 2.4 * scaleFactor,
                    offset[1] + 2.0 * scaleFactor,
                    offset[2] + 2.8 * scaleFactor};
                cfg.camera.target = {offset[0], offset[1], offset[2]};
                cfg.camera.nearPlane = 0.05 * scaleFactor;
                cfg.camera.farPlane = 1000.0 * scaleFactor;
                cfg.camera.fovDegrees = 40.0;

                Mat4d xform = Mat4d::identity();
                xform.cols[12] = offset[0];
                xform.cols[13] = offset[1];
                xform.cols[14] = offset[2];
                cfg.items.push_back(GeometryRenderItem{
                    .geometryNodeId = boxNode,
                    .modelMatrix = xform,
                });

                const GpuImageHandle outImg = hub.renderGeometryScene3D(96, 96, g, a, cfg);
                return hub.readbackRgba(outImg);
            };

            const auto px1 = renderScaledStudio(1.0, {0.0, 0.0, 0.0});
            const auto px1000 = renderScaledStudio(1000.0, {5000.0, -2000.0, 1000.0});
            assert(px1.size() == px1000.size());
            const std::size_t centerIdx = (48U * 96U + 48U) * 4U;
            for (std::size_t c = 0; c < 3; ++c) {
                assert(std::abs(static_cast<int>(px1[centerIdx + c]) -
                                static_cast<int>(px1000[centerIdx + c])) <= 2);
            }

            // Also verify world-space Point light (studioSpace=false) inverse-square intensity scaling
            auto renderWorldPointLight = [&](double scaleFactor) {
                GeometryGraph g(8);
                const std::uint32_t boxNode =
                    g.createBoxMesh3({.size = {2.0 * scaleFactor, 2.0 * scaleFactor, 2.0 * scaleFactor}, .centered = true});
                g.evaluate(boxNode);

                ArtStore a;
                LightNode pt{};
                pt.kind = LightKind::Point;
                pt.position = {2.5 * scaleFactor, 2.2 * scaleFactor, 2.5 * scaleFactor};
                pt.color = {1.0f, 0.9f, 0.8f};
                pt.intensity = static_cast<float>(90000.0 * scaleFactor * scaleFactor);
                pt.falloff = 12.0 * scaleFactor;
                pt.studioSpace = false;
                static_cast<void>(a.addLight(pt));

                EnvironmentNode lightEnv{};
                lightEnv.iblIntensity = 15000.0f;
                a.setEnvironment(lightEnv);

                MaterialNode mat{};
                mat.baseColor = {0.8f, 0.8f, 0.85f, 1.0f};
                mat.roughness = 0.4f;
                g.modifyMaterial(boxNode, a.addMaterial(mat));

                ArtScene3DConfig cfg{};
                cfg.msaaSamples = 4;
                cfg.clearColor = {0.0f, 0.0f, 0.0f, 1.0f};
                cfg.camera.eye = {2.4 * scaleFactor, 2.0 * scaleFactor, 2.8 * scaleFactor};
                cfg.camera.target = {0.0, 0.0, 0.0};
                cfg.camera.nearPlane = 0.05 * scaleFactor;
                cfg.camera.farPlane = 1000.0 * scaleFactor;
                cfg.camera.fovDegrees = 40.0;
                cfg.items.push_back(GeometryRenderItem{.geometryNodeId = boxNode});
                const GpuImageHandle outImg = hub.renderGeometryScene3D(96, 96, g, a, cfg);
                return hub.readbackRgba(outImg);
            };

            const auto wpx1 = renderWorldPointLight(1.0);
            const auto wpx1000 = renderWorldPointLight(1000.0);
            for (std::size_t c = 0; c < 3; ++c) {
                assert(std::abs(static_cast<int>(wpx1[centerIdx + c]) -
                                static_cast<int>(wpx1000[centerIdx + c])) <= 2);
            }
            double sumWorldDiff = 0.0;
            for (std::size_t i = 0; i < wpx1.size(); ++i) {
                sumWorldDiff += std::abs(static_cast<int>(wpx1[i]) - static_cast<int>(wpx1000[i]));
            }
            const double meanWorldDiff = sumWorldDiff / static_cast<double>(wpx1.size());
            assert(meanWorldDiff < 0.5);
        }

        // Verify TextureFilter::Nearest + ExplicitUV + parseSvgX cache + SvgXNode mutation helpers
        {
            using namespace stucanvas::svgx;
            const char* svgRaw = "<svg viewBox='0 0 128 128'><rect id='bar' x='0' y='56' width='128' height='16' fill='#38bdf8'/></svg>";
            SvgXDocument d1 = parseSvgX(svgRaw);
            SvgXDocument d2 = parseSvgX(svgRaw); // cache hit
            assert(countSvgXNodes(d1.root) == countSvgXNodes(d2.root));
            SvgXNode* barNode = findSvgXNodeById(d2.root, "bar");
            assert(barNode != nullptr);
            setSvgXNodeOpacity(*barNode, 0.5);
            setSvgXNodeTrimPath(*barNode, 0.0, 0.5, false);
            setSvgXNodeTransform(*barNode, SvgXTransform{1.0, 0.0, 0.0, 1.0, 4.0, 0.0});

            stucanvas::art::ArtStore nearestArt;
            std::vector<std::uint8_t> px2x2{
                255, 0, 0, 255,    0, 255, 0, 255,
                0, 0, 255, 255,    255, 255, 0, 255,
            };
            const auto tid = nearestArt.addTextureRgba8(
                2, 2, std::move(px2x2), true,
                stucanvas::art::TextureWrap::ClampToEdge,
                stucanvas::art::TextureWrap::ClampToEdge,
                stucanvas::art::TextureFilter::Nearest,
                stucanvas::art::TextureFilter::Nearest);
            const auto* tAsset = nearestArt.findTexture(tid);
            assert(tAsset != nullptr && tAsset->minFilter == stucanvas::art::TextureFilter::Nearest);
            stucanvas::art::MaterialNode uMat{};
            uMat.baseColor = {1.0f, 1.0f, 1.0f, 1.0f};
            uMat.baseColorMapId = tid;
            uMat.mappingMode = stucanvas::art::TextureMappingMode::ExplicitUV;
            static_cast<void>(nearestArt.addMaterial(uMat));
        }

        // Verify ref-counted GpuImageHandle never dangles while held, and returns to reuse pool on drop
        {
            const SvgXDocument gcDoc = parseSvgX(
                "<svg viewBox='0 0 64 64'><rect width='64' height='64' fill='#22c55e'/></svg>");
            const VramStats beforeBlock = hub.vramStats();
            {
                const GpuImageHandle tempImg = hub.renderSvgX(64, 64, gcDoc);
                static_cast<void>(hub.submitAndReclaim());
                for (int e = 0; e < 10; ++e) {
                    static_cast<void>(hub.renderSvgX(32, 32, gcDoc));
                    static_cast<void>(hub.submitAndReclaim());
                }
                const auto rgba = hub.readbackRgba(tempImg);
                assert(rgba.size() == 64U * 64U * 4U);
                assert(rgba[(32U * 64U + 32U) * 4U + 1] > 180);
            }
            hub.waitIdle();
            const VramStats afterDrop = hub.vramStats();
            assert(afterDrop.activeImages == beforeBlock.activeImages);
            assert(afterDrop.pooledImages >= 1);
            const std::uint64_t bytesBeforeReuse = afterDrop.allocationBytes;
            const GpuImageHandle reusedImg = hub.renderSvgX(64, 64, gcDoc);
            assert(hub.vramStats().allocationBytes == bytesBeforeReuse);
            static_cast<void>(reusedImg);
        }

        hub.waitIdle();
        assert(hub.vramStats().validationErrors == 0);
    }

    // SDL3 Multi-Window Presentation DAG Test (runs when DISPLAY or WAYLAND_DISPLAY is present)
    if (std::getenv("DISPLAY") != nullptr || std::getenv("WAYLAND_DISPLAY") != nullptr) {
        using namespace stucanvas::graphics;
        using namespace stucanvas::svgx;

        GraphicsHub winHub(GraphicsHubConfig{
            .enableValidation = true,
            .enableShaderBinaryCache = true,
            .enableWindowPresentation = true,
        });
        assert(winHub.windowPresentationActive());

        const PresentWindowHandle wA = winHub.createPresentWindow(PresentWindowConfig{
            .title = "Test Window A",
            .width = 256,
            .height = 256,
            .resizable = false,
            .presentMode = WindowPresentMode::VSync,
        });
        const PresentWindowHandle wB = winHub.createPresentWindow(PresentWindowConfig{
            .title = "Test Window B",
            .width = 256,
            .height = 256,
            .resizable = false,
            .presentMode = WindowPresentMode::VSync,
        });
        assert(winHub.presentWindowAlive(wA));
        assert(winHub.presentWindowAlive(wB));

        const SvgXDocument docA = parseSvgX(
            "<svg viewBox='0 0 256 256'><rect width='256' height='256' fill='#1e293b'/>"
            "<circle cx='128' cy='128' r='64' fill='#38bdf8'/></svg>");
        const SvgXDocument docB = parseSvgX(
            "<svg viewBox='0 0 256 256'><rect width='256' height='256' fill='#31102f'/>"
            "<rect x='64' y='64' width='128' height='128' fill='#f472b6'/></svg>");

        for (int f = 0; f < 3; ++f) {
            static_cast<void>(winHub.pollWindowEvents());
            std::vector<CompositeNode> dagA{
                {.nodeId = 1, .kind = CompositeOpKind::DrawSvgX, .outputWidth = 256, .outputHeight = 256, .svgDoc = docA},
                {.nodeId = 2, .kind = CompositeOpKind::PresentWindow, .backgroundNodeId = 1, .presentWindow = wA},
            };
            std::vector<CompositeNode> dagB{
                {.nodeId = 1, .kind = CompositeOpKind::DrawSvgX, .outputWidth = 256, .outputHeight = 256, .svgDoc = docB},
                {.nodeId = 2, .kind = CompositeOpKind::PresentWindow, .backgroundNodeId = 1, .presentWindow = wB},
            };
            const GpuImageHandle resA = winHub.reduceCompositeDag(dagA, 2);
            const GpuImageHandle resB = winHub.reduceCompositeDag(dagB, 2);
            assert(resA.slot == 0);
            assert(resB.slot == 0);
            static_cast<void>(winHub.submitAndReclaim());
        }

        winHub.destroyPresentWindow(wB);
        winHub.destroyPresentWindow(wA);
        assert(!winHub.presentWindowAlive(wA));
        assert(!winHub.presentWindowAlive(wB));
        winHub.waitIdle();
        assert(winHub.vramStats().validationErrors == 0);
    } else {
        std::cout << "Skipping SDL3 live window test (no DISPLAY/WAYLAND_DISPLAY)\n";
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
        const auto screwBrep = sg.createScrewBrep3({.length = 1.8, .majorRadius = 0.45, .minorRadius = 0.30, .pitch = 0.45, .centered = true});
        const auto coneMesh = sg.createConeMesh3({.radiusLow = 0.6, .radiusHigh = 0.2, .height = 1.4, .circularSegments = 24, .centered = true});
        const auto wedgeMesh = sg.createWedgeMesh3({.dx = 1.2, .dy = 0.9, .dz = 1.0, .ltx = 0.5});

        // 2D-to-3D & Path counterparts
        const auto extPolyBrep = sg.createExtrudePolygon2Brep3({.polygon = polyTri, .height = 0.8, .centered = true});
        const auto morphPolyBrep = sg.createMorphPolygon2Brep3({.polyA = polyTri, .polyB = polyQuad, .t = 0.5, .extrudeHeight = 0.4, .resampleCount = 64, .centered = true});
        const auto revRectMesh = sg.createRevolveRectangleMesh3({.rectangle = r0, .revolveDegrees = 180.0, .circularSegments = 24});
        const auto loftCirclesMesh = sg.createLoftCirclesMesh3({.circle0 = c0, .z0 = 0.0, .circle1 = c1, .z1 = 1.2});
        const auto loftRectsMesh = sg.createLoftRectanglesMesh3({.rect0 = r0, .z0 = 0.0, .rect1 = r1, .z1 = 1.0});
        const auto sweepMesh = sg.createSweepCircleMesh3({.circle = c1, .start = {0.0, 0.0, 0.0}, .end = {0.3, 0.4, 1.4}});
        const auto pipeMesh = sg.createPipePathMesh3({.spinePoints = {{0.0, 0.0, 0.0}, {0.5, 0.3, 0.8}, {1.0, 0.0, 1.6}}, .radius = 0.2});

        // Modifications & Bidirectional B-Rep <-> Mesh Conversion
        const auto boxMesh = sg.createBoxMesh3({.size = {1.4, 1.4, 1.4}, .centered = true});
        const auto offsetMesh = sg.createOffsetMesh3({.meshNode = boxMesh, .offset = 0.12});
        const auto shellMesh = sg.createShellMesh3({.meshNode = boxMesh, .thickness = 0.18});
        const auto sliceMesh = sg.createSliceMeshPlane3({.meshNode = boxMesh, .planePoint = {0.0, 0.0, 0.0}, .planeNormal = {0.0, 1.0, 0.0}});
        const auto meshToBrep = sg.createMeshToBrep3({.meshNode = boxMesh, .tolerance = 1e-4});
        const auto boxBrep = sg.createBoxBrep3({.minimum = {-0.6, -0.6, -0.6}, .maximum = {0.6, 0.6, 0.6}});
        const auto hullBrep = sg.createHullBrep3(boxBrep);

        const std::array<std::uint32_t, 15> allNodes{
            screwBrep, coneMesh, wedgeMesh, extPolyBrep, morphPolyBrep,
            revRectMesh, loftCirclesMesh, loftRectsMesh, sweepMesh, pipeMesh,
            offsetMesh, shellMesh, sliceMesh, meshToBrep, hullBrep
        };
        for (const auto nid : allNodes) {
            sg.evaluate(nid);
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
        // GeoGebra-style Parametric DAG: Scalars, Free/Snapped/Intersect Points, Lines, Rays, Circles, Arcs,
        // Tangent Lines, Tangent Planes, Infinite Planes, Finite Patches, All 5 Platonic Solids, and Point/Line Art Styles
        GeometryGraph gg(64);
        const auto rScalar = gg.createScalar(2.0);
        const auto pOrigin = gg.createPoint2({0.0, 0.0});
        const auto pA = gg.createPoint2({4.0, 0.0});
        const auto pB = gg.createPoint2({0.0, 4.0});
        const auto cRadius = gg.createCircle2FromScalar({.centerPointId = pOrigin, .radiusScalarId = rScalar});
        const auto cThreePt = gg.createCircle2({.p0Id = pOrigin, .p1Id = pA, .p2Id = pB});
        const auto lineAB = gg.createLine2({.pointA = pA, .pointB = pB});
        const auto rayOA = gg.createRay2({.originPointId = pOrigin, .throughPointId = pA});
        const auto perpLine = gg.createPerpendicularLine2({.pointId = pOrigin, .lineOrRayOrSegId = lineAB});
        const auto arc2 = gg.createArc2ByThreePoints({.pStartId = gg.createPoint2({1.0, 0.0}), .pMidId = gg.createPoint2({0.0, 1.0}), .pEndId = gg.createPoint2({-1.0, 0.0})});

        // Snapped point & intersection points under Analytic, Discrete, and Iterative solvers
        const auto snapOnCirc = gg.createPointOnObject2({.targetId = cRadius, .parameterT = 0.25, .mode = SolveMode::Analytic});
        const auto interAnalytic = gg.createIntersectPoint2({.objA = perpLine, .objB = cRadius, .rootIndex = 0, .mode = SolveMode::Analytic});
        const auto interDiscrete = gg.createIntersectPoint2({.objA = perpLine, .objB = cRadius, .rootIndex = 0, .mode = SolveMode::Discrete});
        const auto interIterative = gg.createIntersectPoint2({.objA = perpLine, .objB = cRadius, .rootIndex = 0, .mode = SolveMode::Iterative});
        const auto tanLine = gg.createTangentLine2({.pointId = pA, .circleOrArcId = cRadius, .branchIndex = 0, .mode = SolveMode::Analytic});
        const auto distScalar = gg.createDistanceScalar({.pointA = pOrigin, .pointB = snapOnCirc});

        gg.evaluate(cThreePt);
        gg.evaluate(rayOA);
        gg.evaluate(arc2);
        gg.evaluate(interAnalytic);
        gg.evaluate(interDiscrete);
        gg.evaluate(interIterative);
        gg.evaluate(tanLine);
        gg.evaluate(distScalar);

        assert(std::abs(gg.assets().scalar(gg.node(distScalar).output) - 2.0) < 1e-9);
        const auto ia = gg.assets().point2(gg.node(interAnalytic).output);
        const auto ii = gg.assets().point2(gg.node(interIterative).output);
        assert(std::abs(std::hypot(ia.x, ia.y) - 2.0) < 1e-9);
        assert(std::abs(std::hypot(ii.x, ii.y) - 2.0) < 1e-4);

        // Drag scalar -> DAG propagates automatically!
        gg.modifyScalar(rScalar, 3.0);
        gg.evaluate(distScalar);
        gg.evaluate(interAnalytic);
        assert(std::abs(gg.assets().scalar(gg.node(distScalar).output) - 3.0) < 1e-9);
        const auto ia2 = gg.assets().point2(gg.node(interAnalytic).output);
        assert(std::abs(std::hypot(ia2.x, ia2.y) - 3.0) < 1e-9);

        // 3D Infinite Plane, Finite Patch, Tangent Plane (OCCT + CGAL), and all 5 Platonic Solids
        const auto p3_0 = gg.createPoint3({-1.0, 0.0, -1.0});
        const auto p3_1 = gg.createPoint3({1.0, 0.0, -1.0});
        const auto p3_2 = gg.createPoint3({1.0, 0.0, 1.0});
        const auto p3_3 = gg.createPoint3({-1.0, 0.0, 1.0});
        const auto infPlane = gg.createPlane3({.p0Id = p3_0, .p1Id = p3_1, .p2Id = p3_2});
        const auto finitePatch = gg.createPatch3({.p0Id = p3_0, .p1Id = p3_1, .p2Id = p3_2, .p3Id = p3_3});
        const auto patchMesh = gg.createPatchMesh3(finitePatch);
        const auto ray3 = gg.createRay3({.originPointId = gg.createPoint3({0.0, 3.0, 0.0}), .throughPointId = gg.createPoint3({0.0, 1.0, 0.0})});
        const auto hit3 = gg.createIntersectPoint3({.objA = ray3, .objB = infPlane});
        const auto sphereBrep = gg.createBrepPrimitive({.kind = GeometryNodeKind::SphereBrep3, .origin = Point3d{0.0, 0.0, 0.0}, .a = 1.0});
        const auto tanPlaneBrep = gg.createTangentPlane3({.pointId = gg.createPoint3({0.0, 2.0, 0.0}), .targetSurfaceId = sphereBrep});

        gg.evaluate(patchMesh);
        gg.evaluate(hit3);
        gg.evaluate(tanPlaneBrep);
        const auto hitP = gg.assets().point3(gg.node(hit3).output);
        assert(std::abs(hitP.y) < 1e-9);
        const auto tp = gg.assets().plane3(gg.node(tanPlaneBrep).output);
        assert(std::abs(tp.origin.y - 1.0) < 1e-4 && std::abs(tp.normal.y - 1.0) < 1e-4);

        for (const auto pk : {PlatonicKind::Tetrahedron, PlatonicKind::Hexahedron,
                              PlatonicKind::Octahedron, PlatonicKind::Dodecahedron,
                              PlatonicKind::Icosahedron}) {
            const auto pm = gg.createPlatonicMesh3({.kind = pk, .radius = 1.0, .center = {0.0, 0.0, 0.0}});
            const auto pb = gg.createPlatonicBrep3({.kind = pk, .radius = 1.0, .center = {0.0, 0.0, 0.0}});
            gg.evaluate(pm);
            gg.evaluate(pb);
            assert(gg.assets().mesh3(gg.node(pm).output).triangleCount >= 4);
            assert(gg.brepStats(gg.node(pb).output).faces >= 4);
        }

        // Render Point + Line + Infinite Plane with dedicated Art styles
        using namespace stucanvas::graphics;
        using namespace stucanvas::art;
        GraphicsHub hub{};
        ArtStore art;
        MaterialNode ptMat{};
        ptMat.pointStyle.shape = PointShape::HaloSphere;
        ptMat.pointStyle.radius = 0.14;
        ptMat.pointStyle.color = {1.0f, 0.25f, 0.2f, 1.0f};
        ptMat.pointStyle.useCustomColor = true;
        ptMat.pointStyle.glowIntensity = 2.0f;
        const auto ptMatId = art.addMaterial(ptMat);

        MaterialNode lineMat{};
        lineMat.baseColor = {0.2f, 0.85f, 1.0f, 1.0f};
        lineMat.curveStyle.pattern = CurvePattern::Dashed;
        lineMat.curveStyle.thickness = 0.04;
        lineMat.curveStyle.arrowHead = true;
        const auto lineMatId = art.addMaterial(lineMat);

        MaterialNode planeMat{};
        planeMat.baseColor = {0.3f, 0.5f, 0.9f, 1.0f};
        planeMat.planeStyle.halfExtent = 4.0;
        const auto planeMatId = art.addMaterial(planeMat);

        ArtScene3DConfig sc{};
        sc.msaaSamples = 4;
        sc.clearColor = {0.05f, 0.07f, 0.12f, 1.0f};
        sc.camera.eye = {4.0, 4.0, 6.0};
        sc.camera.target = {0.0, 0.0, 0.0};
        sc.items.push_back({.geometryNodeId = interAnalytic, .overrideMaterialId = ptMatId});
        sc.items.push_back({.geometryNodeId = rayOA, .overrideMaterialId = lineMatId});
        sc.items.push_back({.geometryNodeId = infPlane, .overrideMaterialId = planeMatId});
        const GpuImageHandle geoImg = hub.renderGeometryScene3D(128, 128, gg, art, sc);
        const auto geoPx = hub.readbackRgba(geoImg);
        assert(geoPx.size() == 128U * 128U * 4U);
        hub.waitIdle();
        assert(hub.vramStats().validationErrors == 0);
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

        pg.evaluate(imp2);
        pg.evaluate(imp3);
        pg.evaluate(par2);
        pg.evaluate(par3);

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

        // Render 2D & 3D point clouds with dedicated PointStyle
        using namespace stucanvas::graphics;
        using namespace stucanvas::art;
        GraphicsHub hub{};
        ArtStore art;
        MaterialNode cloudMat{};
        cloudMat.pointStyle.radius = 0.04;
        cloudMat.pointStyle.color = {0.2f, 0.9f, 1.0f, 1.0f};
        cloudMat.pointStyle.useCustomColor = true;
        cloudMat.pointStyle.glowIntensity = 1.5f;
        const auto cloudMatId = art.addMaterial(cloudMat);

        ArtScene3DConfig sc{};
        sc.msaaSamples = 4;
        sc.camera.eye = {2.5, 2.0, 3.5};
        sc.camera.target = {0.0, 0.0, 0.0};
        sc.items.push_back({.geometryNodeId = imp2, .overrideMaterialId = cloudMatId});
        sc.items.push_back({.geometryNodeId = par3, .overrideMaterialId = cloudMatId});
        const GpuImageHandle pcImg = hub.renderGeometryScene3D(128, 128, pg, art, sc);
        assert(hub.readbackRgba(pcImg).size() == 128U * 128U * 4U);
        hub.waitIdle();
        assert(hub.vramStats().validationErrors == 0);

        // Verify infinite-asymptote extension & origin-free singularity handling under interval arithmetic:
        // 1) y - tan(x) = 0: vertical asymptotes extend across y in [-50, 50]
        const auto tanNode = pg.createImplicitPlot2({.func = [](const PlotInterval& x, const PlotInterval& y) {
                return y - StuPlot::tan(x);
            }, .xMin = -2.0, .xMax = 2.0, .yMin = -50.0, .yMax = 50.0, .samplingThreshold = 0.08, .maxDepth = 20});
        pg.evaluate(tanNode);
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
        pg.evaluate(invNode);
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
        pg.evaluate(logNode);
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
        gg.evaluate(circleCloud2);
        assert(gg.node(circleCloud2).outputTag == AssetKind::PointCloud2d);
        assert(gg.assets().record(gg.node(circleCloud2).output).kind == AssetKind::PointCloud2d);

        // Snap on 2D point cloud
        const auto pSnap2 = gg.createPointOnObject2({.targetId = circleCloud2, .parameterT = 0.25});
        gg.evaluate(pSnap2);
        assert(gg.node(pSnap2).outputTag == AssetKind::Point2d);
        const auto snap2Pos = gg.assets().point2(gg.node(pSnap2).output);
        assert(std::abs(snap2Pos.x * snap2Pos.x + snap2Pos.y * snap2Pos.y - 1.0) < 0.15);

        // Project onto 2D point cloud
        const auto q2 = gg.createPoint2({2.0, 0.0});
        const auto pProj2 = gg.createProjectPointOnObject2({.pointId = q2, .targetId = circleCloud2});
        gg.evaluate(pProj2);
        const auto proj2Pos = gg.assets().point2(gg.node(pProj2).output);
        assert(std::abs(proj2Pos.x - 1.0) < 0.1 && std::abs(proj2Pos.y) < 0.1);

        // Intersect 2D point cloud with Line2 (y = 0)
        const auto o2 = gg.createPoint2({0.0, 0.0});
        const auto x2 = gg.createPoint2({1.0, 0.0});
        const auto lineX = gg.createLine2({.pointA = o2, .pointB = x2});
        const auto pInter2 = gg.createIntersectPoint2({.objA = circleCloud2, .objB = lineX, .rootIndex = 0, .mode = SolveMode::Auto});
        gg.evaluate(pInter2);
        const auto inter2Pos = gg.assets().point2(gg.node(pInter2).output);
        assert(std::abs(std::abs(inter2Pos.x) - 1.0) < 0.1 && std::abs(inter2Pos.y) < 0.1);

        // 3D point cloud snap, project, intersect (unit sphere x^2 + y^2 + z^2 - 1 = 0)
        const auto sphereCloud3 = gg.createImplicitPlot3({.func = [](const PlotInterval& x, const PlotInterval& y, const PlotInterval& z) {
                return x * x + y * y + z * z - PlotInterval(1.0);
            }, .xMin = -1.5, .xMax = 1.5, .yMin = -1.5, .yMax = 1.5, .zMin = -1.5, .zMax = 1.5, .samplingThreshold = 0.15, .maxDepth = 12});
        gg.evaluate(sphereCloud3);
        assert(gg.node(sphereCloud3).outputTag == AssetKind::PointCloud3d);

        const auto pSnap3 = gg.createPointOnObject3({.targetId = sphereCloud3, .u = 0.5});
        gg.evaluate(pSnap3);
        const auto snap3Pos = gg.assets().point3(gg.node(pSnap3).output);
        assert(std::abs(snap3Pos.x * snap3Pos.x + snap3Pos.y * snap3Pos.y + snap3Pos.z * snap3Pos.z - 1.0) < 0.25);

        const auto q3 = gg.createPoint3({2.0, 0.0, 0.0});
        const auto pProj3 = gg.createProjectPointOnObject3({.pointId = q3, .targetId = sphereCloud3});
        gg.evaluate(pProj3);
        const auto proj3Pos = gg.assets().point3(gg.node(pProj3).output);
        assert(std::abs(proj3Pos.x - 1.0) < 0.2 && std::abs(proj3Pos.y) < 0.2 && std::abs(proj3Pos.z) < 0.2);

        const auto p3A = gg.createPoint3({0.0, 0.0, 0.0});
        const auto p3B = gg.createPoint3({0.0, 1.0, 0.0});
        const auto planeZ0 = gg.createPlane3({.p0Id = p3A, .p1Id = gg.createPoint3({1.0, 0.0, 0.0}), .p2Id = p3B});
        const auto pInter3 = gg.createIntersectPoint3({.objA = sphereCloud3, .objB = planeZ0, .rootIndex = 0, .mode = SolveMode::Auto});
        gg.evaluate(pInter3);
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
        const auto pAnalyticBad = gg.createIntersectPoint2({.objA = circleCloud2, .objB = lineX, .rootIndex = 0, .mode = SolveMode::Analytic});
        bool caughtUnsupported = false;
        try {
            gg.evaluate(pAnalyticBad);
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
        gg.evaluate(pMesh);
        gg.evaluate(pBrep);
        const auto& m0 = gg.assets().mesh3(gg.node(pMesh).output);
        assert(m0.triangleCount == 4);
        assert(gg.brepStats(gg.node(pBrep).output).faces == 4);

        // Mutate face count -> 20 (Icosahedron), center -> (0,0,0), radius -> 2.5
        gg.modifyScalar(facesId, 20.0);
        gg.modifyPoint3(centerId, {0.0, 0.0, 0.0});
        gg.modifyScalar(radiusId, 2.5);
        gg.evaluate(pMesh);
        gg.evaluate(pBrep);
        const auto& m1 = gg.assets().mesh3(gg.node(pMesh).output);
        assert(m1.triangleCount == 20);
        assert(gg.brepStats(gg.node(pBrep).output).faces == 20);

        // Jolt 3D Mesh3d Physics: Static TriangleMesh floor + Dynamic ConvexHull Icosahedron
        const auto floorBrep = gg.createBoxBrep3({.minimum = {-8.0, -0.5, -8.0}, .maximum = {8.0, 0.0, 8.0}});
        const auto floorMeshNode = gg.createTessellateBrep3({.brep = floorBrep, .linearTolerance = 0.05});
        gg.evaluate(floorMeshNode);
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

        SvgXWriteAnimationFactory factory(conicDoc, wcfg);
        assert(factory.pathCount() == 1U);

        const auto fStroke = factory.sampleAt(0.32);
        const auto& nStroke = fStroke.root.asGroup().children[0].asPath();
        assert(nStroke.stroke.present);
        assert(fStroke.root.asGroup().children[0].skia.trimPath.enabled);
        assert(fStroke.root.asGroup().children[0].skia.trimPath.strokeOnly);
        assert(!nStroke.fill.present);

        const auto fFill = factory.sampleAt(0.85);
        const auto& nFill = fFill.root.asGroup().children[0].asPath();
        assert(nFill.fill.present);
        assert(nFill.fill.opacity > 0.1 && nFill.fill.opacity < 0.99);

        const auto fDone = factory.sampleAt(1.0);
        const auto& nDone = fDone.root.asGroup().children[0].asPath();
        assert(nDone.fill.present);
        assert(std::abs(nDone.fill.opacity - 1.0) < 1e-6);
        assert(!nDone.stroke.present);

        stucanvas::graphics::GraphicsHub svgHub;
        const auto imgStroke = svgHub.drawSvgX(256, 256, fStroke);
        const auto imgDone = svgHub.drawSvgX(256, 256, fDone);
        (void)imgStroke;
        (void)imgDone;

        // Unified GraphicsHub::draw(DrawRequest) Double-Dispatch (DrawDesc x ArtPayload)
        {
            using namespace stucanvas::art;
            using namespace stucanvas::geometry;
            using namespace stucanvas::graphics;

            // 1. First dispatch -> DrawSvgXDesc (inline Art)
            const auto unifiedSvg = svgHub.draw(DrawRequest{
                .width = 256,
                .height = 256,
                .desc = DrawSvgXDesc{.doc = fDone},
            });
            (void)unifiedSvg;

            // 2. First dispatch -> DrawGeometryDesc; Second dispatch -> ArtPayload(FilamentMaterialNode | CyclesMaterialNode | VectorArtNode)
            GeometryGraph ug;
            const auto uBox = ug.createPlatonicMesh3({.kind = PlatonicKind::Hexahedron, .radius = 1.0});
            const auto uLine = ug.createSegment3({.a = ug.createPoint3({-1.5, 0.0, 0.0}), .b = ug.createPoint3({1.5, 0.0, 0.0})});
            ug.evaluate(uBox);
            ug.evaluate(uLine);

            ArtStore uArt;
            const auto matId = uArt.addArt(ArtPayload{FilamentMaterialNode{
                .baseColor = {0.82f, 0.44f, 0.25f, 1.0f},
                .metallic = 0.85f,
                .roughness = 0.28f,
            }});
            const auto cyclesMatId = uArt.addArt(ArtPayload{CyclesMaterialNode{
                .baseColor = {0.82f, 0.44f, 0.25f, 1.0f},
                .metallic = 0.85f,
                .roughness = 0.28f,
            }});
            const auto vecId = uArt.addArt(ArtPayload{VectorArtNode{
                .primaryColor = {0.1f, 0.9f, 1.0f, 1.0f},
                .strokeWidthPx = 4.0f,
            }});
            ug.modifyArt(uBox, matId);
            ug.modifyArt(uLine, vecId);
            assert(uArt.findArt(matId).has_value());
            assert(std::holds_alternative<FilamentMaterialNode>(*uArt.findArt(matId)));
            assert(uArt.findArt(cyclesMatId).has_value());
            assert(std::holds_alternative<CyclesMaterialNode>(*uArt.findArt(cyclesMatId)));
            assert(uArt.findArt(vecId).has_value());

            const auto unifiedMixed = svgHub.draw(DrawRequest{
                .width = 320,
                .height = 240,
                .desc = DrawGeometryDesc{
                    .geometry = &ug,
                    .art = &uArt,
                    .items = {
                        {.geometryNodeId = uBox},
                        {.geometryNodeId = uLine},
                    },
                },
            });
            (void)unifiedMixed;

            // Switching only the Art type to CyclesMaterialNode routes the draw directly to Cycles
            const auto unifiedCycles = svgHub.draw(DrawRequest{
                .width = 128,
                .height = 128,
                .desc = DrawGeometryDesc{
                    .geometry = &ug,
                    .art = &uArt,
                    .items = {
                        {.geometryNodeId = uBox, .overrideArtId = cyclesMatId},
                    },
                    .camera = {.eye = {2.4, 1.8, 3.0}, .target = {0.0, 0.0, 0.0}},
                    .rayTraceSamples = 4,
                    .rayTraceMaxBounces = 2,
                    .rayTraceDenoise = false,
                },
            });
            (void)unifiedCycles;

            // Switching only the Art type to LuisaMaterialNode routes the draw directly to LuisaRender (Vulkan)
            const auto luisaMatId = uArt.addArt(ArtPayload{LuisaMaterialNode{
                .baseColor = {0.82f, 0.44f, 0.25f, 1.0f},
                .metallic = 0.85f,
                .roughness = 0.28f,
                .surfaceModel = LuisaSurfaceModel::Disney,
            }});
            assert(uArt.findArt(luisaMatId).has_value());
            assert(std::holds_alternative<LuisaMaterialNode>(*uArt.findArt(luisaMatId)));
            const auto unifiedLuisa = svgHub.draw(DrawRequest{
                .width = 128,
                .height = 128,
                .desc = DrawGeometryDesc{
                    .geometry = &ug,
                    .art = &uArt,
                    .items = {
                        {.geometryNodeId = uBox, .overrideArtId = luisaMatId},
                    },
                    .camera = {.eye = {2.4, 1.8, 3.0}, .target = {0.0, 0.0, 0.0}},
                    .clearColor = {0.15f, 0.22f, 0.35f, 1.0f},
                    .rayTraceSamples = 4,
                    .rayTraceMaxBounces = 2,
                },
            });
            const auto luisaPixels = svgHub.readbackRgba(unifiedLuisa);
            assert(luisaPixels.size() == 128U * 128U * 4U);

            // 3. CustomShaderArtNode (Slang runtime compilation + memory/disk SPIR-V cache)
            const auto customId = uArt.addArt(ArtPayload{CustomShaderArtNode{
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
            assert(uArt.findArt(customId).has_value());

            const auto customImg1 = svgHub.draw(DrawRequest{
                .width = 256,
                .height = 256,
                .desc = DrawGeometryDesc{
                    .geometry = &ug,
                    .art = &uArt,
                    .items = {{.geometryNodeId = uBox}},
                    .camera = {.eye = {2.4, 1.8, 3.0}, .target = {0.0, 0.0, 0.0}},
                },
            });
            // Second draw hits memory/disk SPIR-V cache
            const auto customImg2 = svgHub.draw(DrawRequest{
                .width = 256,
                .height = 256,
                .desc = DrawGeometryDesc{
                    .geometry = &ug,
                    .art = &uArt,
                    .items = {{.geometryNodeId = uBox}},
                    .camera = {.eye = {2.4, 1.8, 3.0}, .target = {0.0, 0.0, 0.0}},
                },
            });
            const auto customPx = svgHub.readbackRgba(customImg2);
            assert(customPx.size() == 256U * 256U * 4U);
            assert(customPx[(128U * 256U + 128U) * 4U + 3] > 200);
            assert(svgHub.vramStats().validationErrors == 0);
            (void)customImg1;

            // Verify VkShaderEXT driver binary (.bin) caches exist on disk for both built-in SCanvas and custom Slang shaders
            namespace fs = std::filesystem;
            const fs::path cacheDir(svgHub.shaderCacheDir());
            bool foundScanvasBin = false;
            bool foundCustomBin = false;
            for (const auto& entry : fs::directory_iterator(cacheDir)) {
                const auto fname = entry.path().filename().string();
                if (fname.rfind("scanvas_mesh_", 0) == 0 && entry.path().extension() == ".bin") {
                    foundScanvasBin = entry.file_size() > 0;
                } else if (fname.rfind("custom_", 0) == 0 && entry.path().extension() == ".bin") {
                    foundCustomBin = entry.file_size() > 0;
                }
            }
            assert(foundScanvasBin);
            assert(foundCustomBin);

            // Cold GraphicsHub instance loads VkShaderEXT directly from disk .bin cache
            GraphicsHub warmBinHub(GraphicsHubConfig{
                .enableValidation = true,
            });
            const auto warmImg = warmBinHub.draw(DrawRequest{
                .width = 256,
                .height = 256,
                .desc = DrawGeometryDesc{
                    .geometry = &ug,
                    .art = &uArt,
                    .items = {{.geometryNodeId = uBox}},
                    .camera = {.eye = {2.4, 1.8, 3.0}, .target = {0.0, 0.0, 0.0}},
                },
            });
            const auto warmPx = warmBinHub.readbackRgba(warmImg);
            assert(warmPx.size() == 256U * 256U * 4U);
            assert(warmPx[(128U * 256U + 128U) * 4U + 3] > 200);
            assert(warmBinHub.vramStats().validationErrors == 0);
            static_cast<void>(warmBinHub.submitAndReclaim());
        }
        static_cast<void>(svgHub.submitAndReclaim());

        // Topological Function Plotting Nodes (Manifold LevelSet/Slice + OCCT BSpline/Tessellation)
        {
            using namespace stucanvas::graphics;
            GeometryGraph fg;
            const auto c2 = fg.createImplicitContour2({.func = [](double x, double y) { return x * x + y * y - 1.0; }, .xMin = -2.0, .xMax = 2.0, .yMin = -2.0, .yMax = 2.0, .edgeLength = 0.1, .isoLevel = 0.0});
            const auto s3 = fg.createImplicitSurfaceMesh3({.func = [](double x, double y, double z) { return x * x + y * y + z * z - 1.0; }, .xMin = -2.0, .xMax = 2.0, .yMin = -2.0, .yMax = 2.0, .zMin = -2.0, .zMax = 2.0, .edgeLength = 0.25, .isoLevel = 0.0});
            const auto p2 = fg.createParametricCurve2({.xFunc = [](double t) { return std::cos(t); }, .yFunc = [](double t) { return std::sin(t); }, .tMin = 0.0, .tMax = 6.283185307179586, .sampleCount = 64U, .deflection = 0.02});
            const auto p3 = fg.createParametricSurfaceMesh3({.xFunc = [](double u, double v) { return u; }, .yFunc = [](double u, double v) { return v; }, .zFunc = [](double u, double v) { return 0.25 * (u * u - v * v); }, .uMin = -1.0, .uMax = 1.0, .vMin = -1.0, .vMax = 1.0, .uSamples = 16U, .vSamples = 16U, .deflection = 0.05});

            fg.evaluate(c2);
            fg.evaluate(s3);
            fg.evaluate(p2);
            fg.evaluate(p3);
            const auto c2Rec = fg.assets().lineSegments2(fg.node(c2).output);
            assert(c2Rec.count > 10);
            const auto s3Rec = fg.assets().mesh3(fg.node(s3).output);
            assert(s3Rec.positionCount > 20 && s3Rec.triangleCount > 20);
            const auto p2Rec = fg.assets().polyline3(fg.node(p2).output);
            assert(p2Rec.count > 10);
            const auto p3Rec = fg.assets().mesh3(fg.node(p3).output);
            assert(p3Rec.positionCount > 20 && p3Rec.triangleCount > 20);

            fg.modifyImplicitContour2({.nodeId = c2, .func = [](double x, double y) { return x * x + y * y - 2.25; }, .xMin = -2.5, .xMax = 2.5, .yMin = -2.5, .yMax = 2.5, .edgeLength = 0.1, .isoLevel = 0.0});
            fg.modifyImplicitSurfaceMesh3({.nodeId = s3, .func = [](double x, double y, double z) { return x * x + y * y + z * z - 2.25; }, .xMin = -2.5, .xMax = 2.5, .yMin = -2.5, .yMax = 2.5, .zMin = -2.5, .zMax = 2.5, .edgeLength = 0.25, .isoLevel = 0.0});
            fg.modifyParametricCurve2({.nodeId = p2, .xFunc = [](double t) { return 2.0 * std::cos(t); }, .yFunc = [](double t) { return std::sin(t); }, .tMin = 0.0, .tMax = 6.283185307179586, .sampleCount = 64U, .deflection = 0.02});
            fg.modifyParametricSurfaceMesh3({.nodeId = p3, .xFunc = [](double u, double v) { return u; }, .yFunc = [](double u, double v) { return v; }, .zFunc = [](double u, double v) { return 0.5 * std::sin(u) * std::cos(v); }, .uMin = -1.5, .uMax = 1.5, .vMin = -1.5, .vMax = 1.5, .uSamples = 16U, .vSamples = 16U, .deflection = 0.05});

            fg.evaluate(c2);
            fg.evaluate(s3);
            fg.evaluate(p2);
            fg.evaluate(p3);
            assert(fg.assets().lineSegments2(fg.node(c2).output).count > c2Rec.count);
            assert(fg.assets().mesh3(fg.node(s3).output).triangleCount > s3Rec.triangleCount);
            assert(fg.assets().polyline3(fg.node(p2).output).count >= 10);
            assert(fg.assets().mesh3(fg.node(p3).output).triangleCount > 20);

            stucanvas::art::ArtStore fArt;
            const auto va = fArt.addVectorArt(stucanvas::art::VectorArtNode{
                .primaryColor = {0.2f, 0.85f, 1.0f, 1.0f},
                .secondaryColor = {0.9f, 0.4f, 0.2f, 1.0f},
                .strokeWidthPx = 3.0f,
            });
            fg.modifyArt(c2, va);
            fg.modifyArt(s3, va);
            const auto plotImg = svgHub.draw(DrawRequest{
                .width = 256,
                .height = 256,
                .desc = DrawGeometryDesc{
                    .geometry = &fg,
                    .art = &fArt,
                    .items = {{.geometryNodeId = c2}, {.geometryNodeId = s3}},
                    .camera = {.eye = {0.0, 0.0, 5.0}, .target = {0.0, 0.0, 0.0}},
                },
            });
            const auto plotPx = svgHub.readbackRgba(plotImg);
            assert(plotPx.size() == 256U * 256U * 4U);
            assert(svgHub.vramStats().validationErrors == 0);
            static_cast<void>(svgHub.submitAndReclaim());
        }

        // Jolt SoftBody3D simulation (consistent with PhysicsWorld3D rigid body API)
        {
            using namespace stucanvas::physics;
            PhysicsWorld3D pw(PhysicsWorld3DConfig{
                .gravity = {0.0, -9.81, 0.0},
                .fixedTimeStep = 1.0 / 60.0,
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
                .gravity = {0.0, -9.81, 0.0},
                .fixedTimeStep = 1.0 / 60.0,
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
                PhysicsWorld2D w2(PhysicsWorld2DConfig{.gravity = {0.0, gravityY}});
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
        }
    }

    std::cout << "backend tests passed\n";
}
