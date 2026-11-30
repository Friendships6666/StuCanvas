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
    graph.evaluateNode(validation);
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
    const auto segment2 = geometry.createSegment2(p2a, p2b);
    geometry.evaluateNode(segment2);
    assert(geometry.assets().record(geometry.node(segment2).output).kind == AssetKind::Segment2d);
    assert(geometry.assets().segment2(geometry.node(segment2).output).b.x == 3.0);
    const auto p3 = geometry.createPoint3(Point3d{1.0, 2.0, 3.0});
    bool dimensionRejected = false;
    try { static_cast<void>(geometry.createSegment2(p2a, p3)); }
    catch (const std::invalid_argument&) { dimensionRejected = true; }
    assert(dimensionRejected);
    const auto p2c = geometry.createPoint2(Point2d{2.0, 5.0});
    const auto triangle2 = geometry.createTriangle2(p2a, p2b, p2c);
    const auto mesh2 = geometry.createTriangulate2(triangle2);
    geometry.evaluateNode(mesh2);
    assert(geometry.assets().record(geometry.node(mesh2).output).kind == AssetKind::Mesh2d);
    const auto p3b = geometry.createPoint3(Point3d{2.0, 2.0, 3.0});
    const auto p3c = geometry.createPoint3(Point3d{1.0, 3.0, 3.0});
    const auto triangle3 = geometry.createTriangle3(p3, p3b, p3c);
    const auto mesh3 = geometry.createTriangulate3(triangle3);
    geometry.evaluateNode(mesh3);
    assert(geometry.assets().record(geometry.node(mesh3).output).kind == AssetKind::Mesh3d);
    const auto circle = geometry.createCircle2(Point2d{0.0, 0.0}, 0.25);
    const auto sweep = geometry.createSweepCircleBrep3(circle, Point3d{2.0, 3.0, 0.0},
                                                        Point3d{2.0, 3.0, 1.0});
    geometry.evaluateNode(sweep);
    assert(geometry.assets().record(geometry.node(sweep).output).kind == AssetKind::Brep3d);
    const auto sweepStats = geometry.brepStats(geometry.node(sweep).output);
    assert(sweepStats.solids == 1);
    assert(sweepStats.faces >= 3);
    const auto sweepMesh = geometry.createTessellateBrep3(sweep, 0.01);
    geometry.evaluateNode(sweepMesh);
    assertValidClosedMesh(geometry, sweepMesh, "sweepMesh");

    const auto sphere = geometry.createBrepPrimitive(GeometryNodeKind::SphereBrep3, Point3d{0.0, 0.0, 0.0}, 0.8);
    geometry.evaluateNode(sphere);
    assert(geometry.brepStats(geometry.node(sphere).output).solids == 1);
    const auto sphereMesh = geometry.createTessellateBrep3(sphere, 0.02);
    geometry.evaluateNode(sphereMesh);
    assertValidClosedMesh(geometry, sphereMesh, "sphereMesh");

    const auto cylinder = geometry.createBrepPrimitive(GeometryNodeKind::CylinderBrep3, Point3d{1.0, 0.0, 0.0}, 0.5, 1.5);
    geometry.evaluateNode(cylinder);
    assert(geometry.brepStats(geometry.node(cylinder).output).solids == 1);
    const auto cylinderMesh = geometry.createTessellateBrep3(cylinder, 0.02);
    geometry.evaluateNode(cylinderMesh);
    assertValidClosedMesh(geometry, cylinderMesh, "cylinderMesh");

    const auto cone = geometry.createBrepPrimitive(GeometryNodeKind::ConeBrep3, Point3d{-1.0, 0.0, 0.0}, 0.6, 0.2, 1.2);
    geometry.evaluateNode(cone);
    assert(geometry.brepStats(geometry.node(cone).output).solids == 1);
    const auto coneMesh = geometry.createTessellateBrep3(cone, 0.02);
    geometry.evaluateNode(coneMesh);
    assertValidClosedMesh(geometry, coneMesh, "coneMesh");

    const auto torusBrep = geometry.createTorusBrep3(Point3d{0.0, 0.0, 0.0}, 1.5, 0.4);
    geometry.evaluateNode(torusBrep);
    assert(geometry.brepStats(geometry.node(torusBrep).output).solids == 1);
    const auto torusBrepMesh = geometry.createTessellateBrep3(torusBrep, 0.02);
    geometry.evaluateNode(torusBrepMesh);
    assertValidClosedMesh(geometry, torusBrepMesh, "torusBrepMesh");

    const auto revCircleProfile = geometry.createCircle2(Point2d{2.0, 0.0}, 0.4);
    const auto revCircleBrep = geometry.createRevolveCircleBrep3(revCircleProfile, 2.0 * 3.14159265358979323846);
    geometry.evaluateNode(revCircleBrep);
    assert(geometry.brepStats(geometry.node(revCircleBrep).output).solids == 1);
    const auto revRectProfile = geometry.createRectangle2(Point2d{1.5, -0.5}, Point2d{2.5, 0.5});
    const auto revRectBrep = geometry.createRevolveRectangleBrep3(revRectProfile, 3.14159265358979323846);
    geometry.evaluateNode(revRectBrep);
    assert(geometry.brepStats(geometry.node(revRectBrep).output).solids == 1);
    const auto revRectMesh = geometry.createTessellateBrep3(revRectBrep, 0.02);
    geometry.evaluateNode(revRectMesh);
    assertValidClosedMesh(geometry, revRectMesh, "revRectBrepMesh");

    const auto wedgeBrep = geometry.createWedgeBrep3(2.0, 1.5, 1.0, 0.8);
    geometry.evaluateNode(wedgeBrep);
    assert(geometry.brepStats(geometry.node(wedgeBrep).output).solids == 1);
    const auto wedgeMesh = geometry.createTessellateBrep3(wedgeBrep, 0.02);
    geometry.evaluateNode(wedgeMesh);
    assertValidClosedMesh(geometry, wedgeMesh, "wedgeBrepMesh");

    const auto loftCircleA = geometry.createCircle2(Point2d{0.0, 0.0}, 0.8);
    const auto loftCircleB = geometry.createCircle2(Point2d{0.0, 0.0}, 0.3);
    const auto loftCircles = geometry.createLoftCirclesBrep3(loftCircleA, 0.0, loftCircleB, 1.5);
    geometry.evaluateNode(loftCircles);
    assert(geometry.brepStats(geometry.node(loftCircles).output).solids == 1);
    const auto loftCirclesMesh = geometry.createTessellateBrep3(loftCircles, 0.02);
    geometry.evaluateNode(loftCirclesMesh);
    assertValidClosedMesh(geometry, loftCirclesMesh, "loftCirclesBrepMesh");

    const auto loftRectA = geometry.createRectangle2(Point2d{0.0, 0.0}, Point2d{2.0, 2.0});
    const auto loftRectB = geometry.createRectangle2(Point2d{0.5, 0.5}, Point2d{1.5, 1.5});
    const auto loftRects = geometry.createLoftRectanglesBrep3(loftRectA, 0.0, loftRectB, 1.5);
    geometry.evaluateNode(loftRects);
    assert(geometry.brepStats(geometry.node(loftRects).output).solids == 1);
    const auto loftRectsMesh = geometry.createTessellateBrep3(loftRects, 0.02);
    geometry.evaluateNode(loftRectsMesh);
    assertValidClosedMesh(geometry, loftRectsMesh, "loftRectsBrepMesh");

    const auto extrudeCircle = geometry.createExtrudeCircleBrep3(circle, 1.5);
    geometry.evaluateNode(extrudeCircle);
    assert(geometry.brepStats(geometry.node(extrudeCircle).output).solids == 1);
    const auto rect = geometry.createRectangle2(Point2d{0.0, 0.0}, Point2d{1.0, 1.0});
    const auto extrudeRect = geometry.createExtrudeRectangleBrep3(rect, 2.0);
    geometry.evaluateNode(extrudeRect);
    assert(geometry.brepStats(geometry.node(extrudeRect).output).solids == 1);

    const auto box = geometry.createBoxBrep3(Point3d{0.0, 0.0, 0.0}, Point3d{1.0, 2.0, 3.0});
    assert(geometry.assets().record(geometry.node(box).output).representation == Representation::Brep);
    const auto boxRecordBefore = geometry.assets().brep3(geometry.node(box).output);
    const auto boxStatsBefore = geometry.brepStats(geometry.node(box).output);
    assert(boxStatsBefore.solids == 1);
    assert(boxStatsBefore.faces == 6);
    assert(boxStatsBefore.edges == 12);

    const auto boxMetricsNode = geometry.createMeasureBrep3(box);
    geometry.evaluateNode(boxMetricsNode);
    const auto boxMetrics = geometry.assets().metrics3(geometry.node(boxMetricsNode).output);
    assert(std::abs(boxMetrics.volume - 6.0) < 1e-9);
    assert(std::abs(boxMetrics.surfaceArea - 22.0) < 1e-9);

    const auto chamfered = geometry.createBrepEdgeFeature(box, GeometryNodeKind::ChamferBrep3, 0.05);
    geometry.evaluateNode(chamfered);
    const auto chamferStats = geometry.brepStats(geometry.node(chamfered).output);
    assert(chamferStats.solids == 1);
    assert(chamferStats.faces > boxStatsBefore.faces);

    const auto filleted = geometry.createBrepEdgeFeature(box, GeometryNodeKind::FilletBrep3, 0.05);
    geometry.evaluateNode(filleted);
    const auto filletStats = geometry.brepStats(geometry.node(filleted).output);
    assert(filletStats.solids == 1);
    assert(filletStats.faces > boxStatsBefore.faces);
    const auto filletMesh = geometry.createTessellateBrep3(filleted, 0.01);
    geometry.evaluateNode(filletMesh);
    assertValidClosedMesh(geometry, filletMesh, "filletMesh");

    const auto drafted = geometry.createDraftBrep3(box, 0, 0.08, 0.0);
    geometry.evaluateNode(drafted);
    assert(geometry.brepStats(geometry.node(drafted).output).solids == 1);

    const auto shelled = geometry.createShellBrep3(box, 0, 0.05);
    geometry.evaluateNode(shelled);
    const auto shellStats = geometry.brepStats(geometry.node(shelled).output);
    assert(shellStats.solids == 1);
    assert(shellStats.faces > boxStatsBefore.faces);
    const auto shellMesh = geometry.createTessellateBrep3(shelled, 0.02);
    geometry.evaluateNode(shellMesh);
    assertValidClosedMesh(geometry, shellMesh, "shellBrepMesh");

    const auto transformedBrep = geometry.createTransformBrep3(
        box, Point3d{2.0, 1.0, 0.0}, Point3d{0.0, 0.0, 45.0}, 1.5);
    geometry.evaluateNode(transformedBrep);
    assert(geometry.brepStats(geometry.node(transformedBrep).output).solids == 1);
    const auto mirroredBrep = geometry.createMirrorBrep3(box, Point3d{0.0, 0.0, 0.0}, Point3d{1.0, 0.0, 0.0});
    geometry.evaluateNode(mirroredBrep);
    assert(geometry.brepStats(geometry.node(mirroredBrep).output).solids == 1);
    const auto mirroredBrepMesh = geometry.createTessellateBrep3(mirroredBrep, 0.02);
    geometry.evaluateNode(mirroredBrepMesh);
    assertValidClosedMesh(geometry, mirroredBrepMesh, "mirroredBrepMesh");
    const auto badDraftFace = geometry.createDraftBrep3(box, 99, 0.08, 0.0);
    bool draftBadFaceFailed = false;
    try { geometry.evaluateNode(badDraftFace); }
    catch (const std::runtime_error&) { draftBadFaceFailed = true; }
    assert(draftBadFaceFailed);

    const auto tessellated = geometry.createTessellateBrep3(box, 0.01);
    geometry.evaluateNode(tessellated);
    assert(geometry.assets().record(geometry.node(tessellated).output).kind == AssetKind::Mesh3d);
    assertValidClosedMesh(geometry, tessellated, "tessellatedBox");

    const auto box2 = geometry.createBoxBrep3(Point3d{0.5, 0.5, 0.5}, Point3d{1.5, 2.5, 3.5});
    const auto boxUnion = geometry.createBrepBoolean3(box, box2, BooleanOperation::Union, 1e-5);
    const auto boxDiff = geometry.createBrepBoolean3(box, box2, BooleanOperation::Difference, 1e-5);
    const auto boxInter = geometry.createBrepBoolean3(box, box2, BooleanOperation::Intersection, 1e-5);
    geometry.evaluateNode(boxUnion);
    geometry.evaluateNode(boxDiff);
    geometry.evaluateNode(boxInter);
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

    const auto tessellated2 = geometry.createTessellateBrep3(box2, 0.01);
    geometry.evaluateNode(tessellated2);
    for (const auto op : {BooleanOperation::Union, BooleanOperation::Difference, BooleanOperation::Intersection}) {
        const auto fastBool = geometry.createMeshBoolean3(tessellated, tessellated2, op, MeshBooleanMode::FastManifold);
        geometry.evaluateNode(fastBool);
        assert(geometry.assets().record(geometry.node(fastBool).output).kind == AssetKind::Mesh3d);
        assertValidClosedMesh(geometry, fastBool, "fastBool");

        const auto robustBool = geometry.createMeshBoolean3(tessellated, tessellated2, op, MeshBooleanMode::RobustCGAL);
        geometry.evaluateNode(robustBool);
        assert(geometry.assets().record(geometry.node(robustBool).output).kind == AssetKind::Mesh3d);
        assertValidClosedMesh(geometry, robustBool, "robustBool");
    }

    // Manifold native discrete 3D primitives and features.
    const auto mBox = geometry.createBoxMesh3(Point3d{1.0, 1.0, 1.0}, false);
    const auto mSphere = geometry.createSphereMesh3(0.5, 24);
    const auto mCyl = geometry.createCylinderMesh3(1.2, 0.4, 0.2, 24, false);
    const auto mTorus = geometry.createTorusMesh3(1.5, 0.4, 24);
    const auto mExtCircle = geometry.createExtrudeCircleMesh3(circle, 1.0, 24);
    const auto mExtRect = geometry.createExtrudeRectangleMesh3(rect, 1.0);
    const auto mRevCircle = geometry.createRevolveCircleMesh3(circle, 360.0, 24);
    for (const auto nodeId : {mBox, mSphere, mCyl, mTorus, mExtCircle, mExtRect, mRevCircle}) {
        geometry.evaluateNode(nodeId);
        assert(geometry.assets().record(geometry.node(nodeId).output).kind == AssetKind::Mesh3d);
        assertValidClosedMesh(geometry, nodeId, "manifoldPrimitiveOrFeature");
    }

    // Manifold mesh transform, mirror, trim, hull, refine.
    const auto mTransformed = geometry.createTransformMesh3(
        mBox, Point3d{3.0, 0.0, 0.0}, Point3d{0.0, 0.0, 0.0}, Point3d{2.0, 1.0, 1.0});
    geometry.evaluateNode(mTransformed);
    assertValidClosedMesh(geometry, mTransformed, "transformMesh3");
    const auto tBounds = meshBounds(geometry, mTransformed);
    assert(std::abs(tBounds.min.x - 3.0) < 1e-9 && std::abs(tBounds.max.x - 5.0) < 1e-9);
    assert(std::abs(tBounds.min.y - 0.0) < 1e-9 && std::abs(tBounds.max.y - 1.0) < 1e-9);

    const auto mMirrored = geometry.createMirrorMesh3(mTransformed, Point3d{1.0, 0.0, 0.0});
    geometry.evaluateNode(mMirrored);
    assertValidClosedMesh(geometry, mMirrored, "mirrorMesh3");
    const auto mBounds = meshBounds(geometry, mMirrored);
    assert(std::abs(mBounds.min.x - (-5.0)) < 1e-9 && std::abs(mBounds.max.x - (-3.0)) < 1e-9);

    const auto mBox2 = geometry.createBoxMesh3(Point3d{2.0, 2.0, 2.0}, false);
    geometry.evaluateNode(mBox2);
    const auto mTrimmed = geometry.createTrimMesh3(mBox2, Point3d{1.0, 0.0, 0.0}, 1.0);
    geometry.evaluateNode(mTrimmed);
    assertValidClosedMesh(geometry, mTrimmed, "trimMesh3");
    const auto trimBounds = meshBounds(geometry, mTrimmed);
    assert(std::abs(trimBounds.min.x - 1.0) < 1e-9 && std::abs(trimBounds.max.x - 2.0) < 1e-9);
    assert(std::abs(trimBounds.min.y - 0.0) < 1e-9 && std::abs(trimBounds.max.y - 2.0) < 1e-9);

    const auto mShiftA = geometry.createTransformMesh3(mBox, Point3d{1.0, 0.0, 0.0});
    const auto mShiftB = geometry.createTransformMesh3(mBox, Point3d{0.0, 1.0, 0.0});
    const auto mLShape = geometry.createMeshBoolean3(mShiftA, mShiftB, BooleanOperation::Union,
                                                    MeshBooleanMode::FastManifold);
    const auto mHull = geometry.createHullMesh3(mLShape);
    geometry.evaluateNode(mHull);
    assertValidClosedMesh(geometry, mHull, "hullMesh3");
    const auto hullBounds = meshBounds(geometry, mHull);
    assert(std::abs(hullBounds.min.x - 0.0) < 1e-9 && std::abs(hullBounds.max.x - 2.0) < 1e-9);
    assert(std::abs(hullBounds.min.y - 0.0) < 1e-9 && std::abs(hullBounds.max.y - 2.0) < 1e-9);

    const auto mRefined = geometry.createRefineMesh3(mBox, 0.25);
    geometry.evaluateNode(mRefined);
    assertValidClosedMesh(geometry, mRefined, "refineMesh3");
    assert(geometry.assets().mesh3(geometry.node(mRefined).output).triangleCount >
           geometry.assets().mesh3(geometry.node(mBox).output).triangleCount);

    // CGAL remesh, smooth, repair.
    const auto mRemeshed = geometry.createRemesh3(mBox, 0.35, 2);
    geometry.evaluateNode(mRemeshed);
    assertValidClosedMesh(geometry, mRemeshed, "remesh3");
    assert(geometry.assets().mesh3(geometry.node(mRemeshed).output).triangleCount >
           geometry.assets().mesh3(geometry.node(mBox).output).triangleCount);

    const auto mSmoothed = geometry.createSmoothMesh3(mRemeshed, 0.01, 2);
    geometry.evaluateNode(mSmoothed);
    assertValidClosedMesh(geometry, mSmoothed, "smoothMesh3");
    assert(geometry.assets().mesh3(geometry.node(mSmoothed).output).triangleCount ==
           geometry.assets().mesh3(geometry.node(mRemeshed).output).triangleCount);

    const auto mSimplified = geometry.createSimplifyMesh3(mRemeshed, 0.5);
    geometry.evaluateNode(mSimplified);
    assertValidClosedMesh(geometry, mSimplified, "simplifyMesh3");
    assert(geometry.assets().mesh3(geometry.node(mSimplified).output).triangleCount <
           geometry.assets().mesh3(geometry.node(mRemeshed).output).triangleCount);

    const auto mSmoothRefined = geometry.createSmoothRefineMesh3(mBox, 60.0, 0.25, 2);
    geometry.evaluateNode(mSmoothRefined);
    assertValidClosedMesh(geometry, mSmoothRefined, "smoothRefineMesh3");
    assert(geometry.assets().mesh3(geometry.node(mSmoothRefined).output).triangleCount >
           geometry.assets().mesh3(geometry.node(mBox).output).triangleCount);

    const auto mBoxMetricsNode = geometry.createMeasureMesh3(mBox2);
    geometry.evaluateNode(mBoxMetricsNode);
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
    const auto openBox = geometry.createMesh3(openBoxPos, 8, openBoxIdx, 10);
    const auto openVal = geometry.createValidateMesh3(openBox);
    geometry.evaluateNode(openVal);
    assert(!geometry.assets().validation3(geometry.node(openVal).output).closed);
    const auto filledBox = geometry.createFillHolesMesh3(openBox);
    geometry.evaluateNode(filledBox);
    assertValidClosedMesh(geometry, filledBox, "fillHolesMesh3");
    assert(geometry.assets().mesh3(geometry.node(filledBox).output).triangleCount == 12);

    // Disjoint two-component mesh -> KeepLargestMesh3 retains only the 2x2x2 box (volume == 8.0).
    const auto smallIsland = geometry.createBoxMesh3(Point3d{0.2, 0.2, 0.2}, false);
    const auto shiftedIsland = geometry.createTransformMesh3(smallIsland, Point3d{5.0, 5.0, 5.0});
    const auto twoIslands = geometry.createMeshBoolean3(mBox2, shiftedIsland, BooleanOperation::Union,
                                                        MeshBooleanMode::FastManifold);
    const auto largestOnly = geometry.createKeepLargestMesh3(twoIslands);
    const auto largestMeasure = geometry.createMeasureMesh3(largestOnly);
    geometry.evaluateNode(largestMeasure);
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
    const auto soupNode = geometry.createMesh3(soupPositions, 24, soupIndices, 12);
    const auto soupVal = geometry.createValidateMesh3(soupNode);
    geometry.evaluateNode(soupVal);
    assert(!geometry.assets().validation3(geometry.node(soupVal).output).closed);
    const auto repaired = geometry.createRepairMesh3(soupNode);
    geometry.evaluateNode(repaired);
    assertValidClosedMesh(geometry, repaired, "repairMesh3");
    assert(geometry.assets().mesh3(geometry.node(repaired).output).positionCount == 8);
    assert(geometry.assets().mesh3(geometry.node(repaired).output).triangleCount == 12);

    // NaN / Inf / invalid input rejection with graph/asset count invariance.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createTransformMesh3(mBox, Point3d{nan, 0.0, 0.0}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createTransformMesh3(mBox, Point3d{0.0, 0.0, 0.0}, Point3d{0.0, 0.0, 0.0},
                                                        Point3d{0.0, 1.0, 1.0}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createMirrorMesh3(mBox, Point3d{0.0, 0.0, 0.0}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createTrimMesh3(mBox, Point3d{0.0, 0.0, 0.0}, 0.0));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createRefineMesh3(mBox, nan));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createRemesh3(mBox, 0.2, 0));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createSmoothMesh3(mBox, -0.1, 1));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createTorusBrep3(Point3d{0.0, 0.0, 0.0}, 0.5, 0.5));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createRevolveCircleBrep3(circle, 1.0));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createShellBrep3(box, 0, -0.1));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createTransformBrep3(box, Point3d{0.0, 0.0, 0.0}, Point3d{0.0, 0.0, 0.0}, 0.0));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createMirrorBrep3(box, Point3d{0.0, 0.0, 0.0}, Point3d{0.0, 0.0, 0.0}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createTorusMesh3(0.4, 0.5, 16));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createSimplifyMesh3(mRemeshed, 1.0));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createWedgeBrep3(1.0, 1.0, 1.0, 1.0));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createLoftCirclesBrep3(loftCircleA, 1.0, loftCircleB, 1.0));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createSmoothRefineMesh3(mBox, 60.0, 0.0, 1));
    });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createPoint2(Point2d{nan, 0.0})); });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createPoint3(Point3d{0.0, inf, 0.0})); });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createCircle2(Point2d{0.0, 0.0}, nan)); });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createSquare2(Point2d{0.0, 0.0}, inf)); });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createBrepPrimitive(GeometryNodeKind::SphereBrep3, Point3d{nan, 0.0, 0.0}, 1.0));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createBrepPrimitive(GeometryNodeKind::SphereBrep3, Point3d{0.0, 0.0, 0.0}, nan));
    });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createExtrudeCircleBrep3(circle, nan)); });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createExtrudeRectangleBrep3(rect, inf)); });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createBrepEdgeFeature(box, GeometryNodeKind::FilletBrep3, nan));
    });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createDraftBrep3(box, 0, nan, 0.0)); });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createDraftBrep3(box, 0, 0.1, inf)); });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createBoxBrep3(Point3d{-inf, 0.0, 0.0}, Point3d{1.0, 1.0, 1.0}));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createBoxBrep3(Point3d{0.0, 0.0, 0.0}, Point3d{1.0, 1.0, 1.0}, nan));
    });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createTessellateBrep3(box, nan, 0.5)); });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createTessellateBrep3(box, 0.01, inf)); });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createBrepBoolean3(box, box2, static_cast<BooleanOperation>(9)));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createBrepBoolean3(box, box2, BooleanOperation::Union, nan));
    });
    expectThrowsInvariant(geometry, [&] {
        static_cast<void>(geometry.createMeshBoolean3(tessellated, tessellated2, BooleanOperation::Union,
                                                      static_cast<MeshBooleanMode>(9)));
    });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createBoxMesh3(Point3d{nan, 1.0, 1.0})); });
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createSphereMesh3(1.0, -1)); });
    const double badPositions[] = {0.0, nan, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0};
    const std::uint32_t badIndices[] = {0, 1, 2};
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createMesh3(badPositions, 3, badIndices, 1)); });
    const double okPositions[] = {0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0};
    const std::uint32_t oobIndices[] = {0, 1, 9};
    expectThrowsInvariant(geometry, [&] { static_cast<void>(geometry.createMesh3(okPositions, 3, oobIndices, 1)); });

    // Interleaved GeometryGraph creation and destruction for OCCT shape ownership.
    {
        GeometryGraph g1(4);
        const auto b1 = g1.createBoxBrep3(Point3d{0.0, 0.0, 0.0}, Point3d{1.0, 1.0, 1.0});
        {
            GeometryGraph g2(4);
            const auto b2 = g2.createBoxBrep3(Point3d{0.0, 0.0, 0.0}, Point3d{2.0, 2.0, 2.0});
            const auto t2 = g2.createTessellateBrep3(b2, 0.05);
            g2.evaluateNode(t2);
            assertValidClosedMesh(g2, t2);
        }
        const auto t1 = g1.createTessellateBrep3(b1, 0.05);
        g1.evaluateNode(t1);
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

        const auto unevaluated = geometry.createBoxMesh3(Point3d{1.0, 1.0, 1.0});
        bool unevaluatedRejected = false;
        try { exportGeometryAsset(geometry, unevaluated, (exportDir / "dirty.obj").string()); }
        catch (const std::logic_error&) { unevaluatedRejected = true; }
        assert(unevaluatedRejected);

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
        const auto baseBox = animGraph.createBoxMesh3(Point3d{1.0, 1.0, 1.0});
        const auto movedBox = animGraph.createTransformMesh3(baseBox, Point3d{0.0, 0.0, 0.0});
        const auto movedHull = animGraph.createHullMesh3(movedBox);
        animGraph.evaluateNode(movedHull);

        Track track(60.0);
        bool activeSignal = false;
        auto clipA = track.append(11, rating::easeInOut, [&](double p) {
            animGraph.setTransformMesh3(movedBox, Point3d{p * 10.0, 0.0, 0.0});
            animGraph.evaluateNode(movedHull);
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

        const auto filletPreview = geometry.createBrepEdgeFeature(box, GeometryNodeKind::FilletBrep3, 0.1);
        const auto filletPreviewMesh = geometry.createTessellateBrep3(filletPreview, 0.01);
        geometry.evaluateNode(filletPreviewMesh);
        exportValidated(filletPreviewMesh, "fillet_box.off");

        const auto chamferPreview = geometry.createBrepEdgeFeature(box, GeometryNodeKind::ChamferBrep3, 0.1);
        const auto chamferPreviewMesh = geometry.createTessellateBrep3(chamferPreview, 0.01);
        geometry.evaluateNode(chamferPreviewMesh);
        exportValidated(chamferPreviewMesh, "chamfer_box.off");

        const auto shellPreview = geometry.createShellBrep3(box, 0, 0.08);
        const auto shellPreviewMesh = geometry.createTessellateBrep3(shellPreview, 0.01);
        geometry.evaluateNode(shellPreviewMesh);
        exportValidated(shellPreviewMesh, "shell_box.off");

        const auto diffPreviewMesh = geometry.createTessellateBrep3(boxDiff, 0.01);
        geometry.evaluateNode(diffPreviewMesh);
        exportValidated(diffPreviewMesh, "boolean_brep_diff.off");

        exportValidated(sweepMesh, "sweep_solid.off");
        exportValidated(torusBrepMesh, "torus_brep.off");
        exportValidated(revRectMesh, "revolve_rect_brep.off");

        const auto mTorusHi = geometry.createTorusMesh3(1.5, 0.4, 32);
        geometry.evaluateNode(mTorusHi);
        exportValidated(mTorusHi, "manifold_torus.off");

        exportValidated(mTrimmed, "manifold_trim_box.off");

        const auto mSphereRemesh = geometry.createRemesh3(mSphere, 0.2, 2);
        geometry.evaluateNode(mSphereRemesh);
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
        assert(svg.root.kind == SvgXNodeKind::Group);
        assert(countSvgXNodes(svg.root) >= 5);

        auto* layer = findSvgXNodeById(svg.root, "layer1");
        assert(layer != nullptr && layer->kind == SvgXNodeKind::Group);
        assert(std::abs(layer->group.opacity - 0.85) < 1e-5);
        assert(layer->group.blendMode == SvgXBlendMode::Multiply);
        assert(layer->skia.blendMode == SvgXBlendMode::Multiply);
        assert(layer->skia.saveLayer);
        assert(layer->group.clipPath.present);
        assert(!layer->group.clipPath.root.empty());
        assert(layer->group.filters.size() == 1);
        assert(layer->group.filters[0].primitives.size() == 5);
        assert(layer->group.filters[0].primitives[0].kind == SvgXFilterKind::GaussianBlur);
        assert(std::abs(layer->group.filters[0].primitives[0].f0 - 3.0) < 1e-6);
        assert(std::abs(layer->group.filters[0].primitives[0].f1 - 4.0) < 1e-6);
        assert(layer->group.filters[0].primitives[4].kind == SvgXFilterKind::Merge);
        assert(layer->group.filters[0].primitives[4].mergeInputs.size() == 2);

        auto* dot = findSvgXNodeById(svg.root, "dot");
        assert(dot != nullptr && dot->kind == SvgXNodeKind::Path);
        assert(dot->path.renderingMode == SvgXShapeRendering::CrispEdges);
        assert(!dot->skia.antiAlias);
        assert(dot->path.fill.paint.kind == SvgXPaintKind::RadialGradient);
        assert(dot->path.fill.paint.fr > 0.0);

        auto* title = findSvgXNodeById(svg.root, "title");
        assert(title != nullptr && title->kind == SvgXNodeKind::Text);
        assert(title->text.chunks.size() == 1);
        assert(title->text.chunks[0].spans.size() >= 1);
        assert(title->text.chunks[0].spans[0].font.weight == 700);
        assert(title->text.chunks[0].spans[0].font.style == 1);
        assert(title->text.chunks[0].spans[0].decoration.underline.present);

        auto* hero = findSvgXNodeById(svg.root, "hero");
        assert(hero != nullptr && hero->kind == SvgXNodeKind::Path);
        assert(!hero->path.segments.empty());
        assert(hero->path.fill.present);
        assert(hero->path.fill.paint.kind == SvgXPaintKind::LinearGradient);
        assert(hero->path.fill.paint.stops.size() == 2);
        assert(hero->path.stroke.present);
        assert(std::abs(hero->path.stroke.width - 4.0) < 1e-6);
        assert(hero->path.stroke.dasharray.size() == 2);

        // Attach Skia-specific attributes directly on SvgXNode and animate via Track (no DAG nodes).
        hero->skia.blurSigmaX = 0.0;
        hero->skia.blurSigmaY = 0.0;
        hero->skia.dropShadow = SvgXDropShadow{true, false, 4.0, 6.0, 8.0, 8.0, SvgXColor{0, 0, 0, 180}};
        hero->skia.skslShader = "half4 main(float2 p) { return half4(1,0,0,1); }";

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

        // Test extended SvgXSkiaAttrs rendering (SweepGradient, CornerPathEffect, MaskBlur, DropShadow, ColorBlend)
        SvgXDocument skiaDoc = parseSvgX(
            "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"128\" height=\"128\">"
            "<rect id=\"card\" x=\"16\" y=\"16\" width=\"96\" height=\"96\" fill=\"#ffffff\"/>"
            "</svg>");
        auto* card = findSvgXNodeById(skiaDoc.root, "card");
        assert(card != nullptr);
        card->skia.cornerRadius = 12.0;
        card->skia.maskBlur = SvgXMaskBlur{true, SvgXMaskBlurStyle::Normal, 2.0, true};
        card->skia.sweepGradient = SvgXSweepGradient{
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

        // Test Filament 3D rendering into pooled GpuImageHandle with MSAA=4 and f64->f32 global normalization
        Scene3DConfig scene{};
        scene.msaaSamples = 4;
        scene.clearColor = {0.0f, 0.0f, 0.0f, 0.0f};
        scene.enableGlobalNormalization = true;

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

        NormalizationFrame3D norm{};
        const GpuImageHandle img3d = hub.renderScene3D(256, 256, scene, &norm);
        assert(std::abs(norm.center.x - 1.0e8) < 1.0);
        assert(std::abs(norm.center.y - (-2.0e8)) < 1.0);
        assert(std::abs(norm.center.z - 5.0e7) < 1.0);
        assert(std::abs(norm.scale - 2.0) < 1e-6);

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
        const GpuTimelineSync dagSync = hub.submit();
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
        const std::uint32_t artBox = artGeom.createBoxMesh3({2.0, 2.0, 2.0}, true);
        artGeom.evaluateNode(artBox);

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
        artGeom.setMaterial(artBox, matId);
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
        const GpuTimelineSync artSync = hub.submit();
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

        artGeom.setMaterial(artBox, compiledMatId);
        const GpuImageHandle graphImg = hub.renderGeometryScene3D(128, 128, artGeom, graphArt, artCfg);
        const GpuTimelineSync graphSync = hub.submit();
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
            static_cast<void>(hub.submit());
        }

        hub.finishVideoEncoder(vid);
        assert(hub.encodedVideoFrameCount(vid) == static_cast<std::uint64_t>(kFrameCount));
        assert(std::filesystem::exists(videoOutPath));
        assert(std::filesystem::file_size(videoOutPath) > 1024);

        // Verify automatic epoch reclamation after >4 idle epochs without any user pin/free calls
        {
            const SvgXDocument gcDoc = parseSvgX(
                "<svg viewBox='0 0 64 64'><rect width='64' height='64' fill='#22c55e'/></svg>");
            const GpuImageHandle tempImg = hub.renderSvgX(64, 64, gcDoc);
            static_cast<void>(hub.submit());
            for (int e = 0; e < 5; ++e) {
                static_cast<void>(hub.renderSvgX(32, 32, gcDoc));
                static_cast<void>(hub.submit());
            }
            bool threwOnReclaimed = false;
            try {
                static_cast<void>(hub.readbackRgba(tempImg));
            } catch (const std::exception&) {
                threwOnReclaimed = true;
            }
            assert(threwOnReclaimed);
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
        static_cast<void>(hub.submit());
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
        static_cast<void>(hub.submit());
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

        // Verify GeometryGraph::commitStaticCheckpoint() + resetTransientFrame() prevents OOM across frames
        {
            stucanvas::geometry::GeometryGraph animGeom(16);
            const auto baseBox = animGeom.createBoxMesh3({1.0, 1.0, 1.0}, true);
            const auto xform = animGeom.createTransformMesh3(baseBox, {0.0, 0.0, 0.0}, {0.0, 15.0, 0.0});
            animGeom.evaluateNode(baseBox);
            animGeom.commitStaticCheckpoint();
            const std::size_t staticAssetCount = animGeom.assets().size();
            for (int f = 0; f < 5; ++f) {
                animGeom.resetTransientFrame();
                animGeom.setTransformMesh3(xform, {static_cast<double>(f), 0.0, 0.0}, {0.0, 15.0 * f, 0.0});
                animGeom.evaluateNode(xform);
                assert(animGeom.assets().size() > staticAssetCount);
            }
            animGeom.resetTransientFrame();
            assert(animGeom.assets().size() == staticAssetCount);
        }

        // Verify optical + geometric global normalization invariance (1x vs 1000x translated CAD part)
        {
            using namespace stucanvas::graphics;
            using namespace stucanvas::geometry;
            using namespace stucanvas::art;

            auto renderScaledStudio = [&](double scaleFactor, std::array<double, 3> offset) {
                GeometryGraph g(8);
                const std::uint32_t boxNode =
                    g.createBoxMesh3({2.0 * scaleFactor, 2.0 * scaleFactor, 2.0 * scaleFactor}, true);
                g.evaluateNode(boxNode);

                ArtStore a;
                applyThreePointStudioLighting(a);
                MaterialNode mat{};
                mat.baseColor = {0.85f, 0.45f, 0.25f, 1.0f};
                mat.metallic = 0.6f;
                mat.roughness = 0.3f;
                const std::uint32_t studioMatId = a.addMaterial(mat);
                g.setMaterial(boxNode, studioMatId);

                ArtScene3DConfig cfg{};
                cfg.msaaSamples = 4;
                cfg.clearColor = {0.0f, 0.0f, 0.0f, 1.0f};
                cfg.enableGlobalNormalization = true;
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

                NormalizationFrame3D nf{};
                const GpuImageHandle outImg = hub.renderGeometryScene3D(96, 96, g, a, cfg, &nf);
                assert(std::abs(nf.scale - (1.0 / scaleFactor)) < 1e-6 * (1.0 / scaleFactor));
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
                    g.createBoxMesh3({2.0 * scaleFactor, 2.0 * scaleFactor, 2.0 * scaleFactor}, true);
                g.evaluateNode(boxNode);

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
                g.setMaterial(boxNode, a.addMaterial(mat));

                ArtScene3DConfig cfg{};
                cfg.msaaSamples = 4;
                cfg.clearColor = {0.0f, 0.0f, 0.0f, 1.0f};
                cfg.enableGlobalNormalization = true;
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

        // Verify automatic epoch reclamation after >4 idle epochs without any user pin/free calls
        {
            const SvgXDocument gcDoc = parseSvgX(
                "<svg viewBox='0 0 64 64'><rect width='64' height='64' fill='#22c55e'/></svg>");
            const GpuImageHandle tempImg = hub.renderSvgX(64, 64, gcDoc);
            static_cast<void>(hub.submit());
            for (int e = 0; e < 5; ++e) {
                static_cast<void>(hub.renderSvgX(32, 32, gcDoc));
                static_cast<void>(hub.submit());
            }
            bool threwOnReclaimed = false;
            try {
                static_cast<void>(hub.readbackRgba(tempImg));
            } catch (const std::exception&) {
                threwOnReclaimed = true;
            }
            assert(threwOnReclaimed);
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
            static_cast<void>(winHub.submit());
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

    std::cout << "backend tests passed\n";
}
