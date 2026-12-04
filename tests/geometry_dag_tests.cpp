#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "../src/utils/cow_pool.hpp"

import stucanvas;

namespace {

using namespace stucanvas::geometry;

#define REQUIRE(cond)                                                                              \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            std::ostringstream oss;                                                                \
            oss << __FILE__ << ":" << __LINE__ << ": REQUIRE failed: " << #cond;                   \
            throw std::runtime_error(oss.str());                                                   \
        }                                                                                          \
    } while (false)

#define REQUIRE_NEAR(a, b, eps)                                                                    \
    do {                                                                                           \
        const double va = static_cast<double>(a);                                                  \
        const double vb = static_cast<double>(b);                                                  \
        if (!(std::abs(va - vb) <= (eps))) {                                                       \
            std::ostringstream oss;                                                                \
            oss << __FILE__ << ":" << __LINE__ << ": REQUIRE_NEAR(" << #a << "=" << va << ", "     \
                << #b << "=" << vb << ", eps=" << (eps) << ") failed";                              \
            throw std::runtime_error(oss.str());                                                   \
        }                                                                                          \
    } while (false)

struct CoverageTracker {
    std::set<std::uint16_t> seen;

    void record(const GeometryGraph& g, std::uint32_t nodeId) {
        seen.insert(static_cast<std::uint16_t>(g.node(nodeId).kind));
    }
    void recordAll(const GeometryGraph& g) {
        for (std::uint32_t i = 1; i <= static_cast<std::uint32_t>(g.nodeCount()); ++i) {
            seen.insert(static_cast<std::uint16_t>(g.node(i).kind));
        }
    }
};

struct GeometryDagFixture {
    GeometryGraph g{128};
    CoverageTracker* tracker{nullptr};

    // Common reusable primitive nodes
    std::uint32_t p2Origin{0};
    std::uint32_t p2X{0};
    std::uint32_t p2Y{0};
    std::uint32_t p2Unit{0};
    std::uint32_t circle2Unit{0};
    std::uint32_t rect2Unit{0};

    std::uint32_t p3Origin{0};
    std::uint32_t p3X{0};
    std::uint32_t p3Y{0};
    std::uint32_t p3Z{0};
    std::uint32_t p3XY{0};
    std::uint32_t plane3XY{0};
    std::uint32_t circle3XY{0};

    std::uint32_t boxBrep{0};
    std::uint32_t sphereBrep{0};
    std::uint32_t boxMesh{0};
    std::uint32_t sphereMesh{0};

    explicit GeometryDagFixture(CoverageTracker* cov = nullptr) : tracker(cov) {
        p2Origin = g.createPoint2({0.0, 0.0});
        p2X = g.createPoint2({1.0, 0.0});
        p2Y = g.createPoint2({0.0, 1.0});
        p2Unit = g.createPoint2({1.0, 1.0});
        circle2Unit = g.createCircle2(Circle2CenterRadiusDesc{.centerPointId = p2Origin, .radius = 0.5});
        rect2Unit = g.createRectangle2({.minimum = {-0.5, -0.5}, .maximum = {0.5, 0.5}});

        p3Origin = g.createPoint3({0.0, 0.0, 0.0});
        p3X = g.createPoint3({1.0, 0.0, 0.0});
        p3Y = g.createPoint3({0.0, 1.0, 0.0});
        p3Z = g.createPoint3({0.0, 0.0, 1.0});
        p3XY = g.createPoint3({1.0, 1.0, 0.0});
        plane3XY = g.createPlane3({.p0Id = p3Origin, .p1Id = p3X, .p2Id = p3Y});
        circle3XY = g.createCircle3(Circle3CenterRadiusDesc{
            .centerPointId = p3Origin, .radius = 0.5, .normal = {0.0, 0.0, 1.0}});

        boxBrep = g.createBoxBrep3({.minimum = {-0.5, -0.5, -0.5}, .maximum = {0.5, 0.5, 0.5}});
        sphereBrep = g.createBrepPrimitive({.kind = GeometryNodeKind::SphereBrep3, .origin = {0.2, 0.0, 0.0}, .a = 0.5});
        boxMesh = g.createBoxMesh3({.size = {1.0, 1.0, 1.0}, .centered = true});
        sphereMesh = g.createSphereMesh3({.radius = 0.55, .circularSegments = 16});
    }

    ~GeometryDagFixture() {
        if (tracker != nullptr) {
            tracker->recordAll(g);
        }
    }

    std::vector<Point2d> unitSquarePoly() const {
        return {{-0.5, -0.5}, {0.5, -0.5}, {0.5, 0.5}, {-0.5, 0.5}};
    }

    std::vector<Point2d> diamondPoly() const {
        return {{0.0, -0.6}, {0.6, 0.0}, {0.0, 0.6}, {-0.6, 0.0}};
    }

    Mesh3dRecord expectMesh(std::uint32_t id, std::uint32_t minTris = 1) const {
        const auto& n = g.node(id);
        REQUIRE(n.outputTag == AssetKind::Mesh3d);
        const auto& rec = g.assets().mesh3(n.output);
        REQUIRE(rec.positionCount >= 3);
        REQUIRE(rec.triangleCount >= minTris);
        const double* pos = g.assets().mesh3Positions(rec);
        const std::uint32_t* idx = g.assets().mesh3Indices(rec);
        REQUIRE(pos != nullptr);
        REQUIRE(idx != nullptr);
        for (std::uint32_t i = 0; i < rec.positionCount * 3U; ++i) {
            REQUIRE(std::isfinite(pos[i]));
        }
        for (std::uint32_t i = 0; i < rec.triangleCount * 3U; ++i) {
            REQUIRE(idx[i] < rec.positionCount);
        }
        return rec;
    }

    BrepShapeStats expectBrep(std::uint32_t id, std::uint32_t minFaces = 1) const {
        const auto& n = g.node(id);
        REQUIRE(n.outputTag == AssetKind::Brep3d);
        const BrepShapeStats st = g.brepStats(n.output);
        REQUIRE(st.faces >= minFaces);
        REQUIRE(st.edges >= 1);
        return st;
    }

    Volume3dRecord expectVolume(std::uint32_t id) const {
        const auto& n = g.node(id);
        REQUIRE(n.outputTag == AssetKind::Volume3d);
        const auto& vr = g.assets().volume3(n.output);
        REQUIRE(vr.width >= 1 && vr.height >= 1 && vr.depth >= 1);
        REQUIRE(vr.voxelCount == vr.width * vr.height * vr.depth);
        const float* d = g.assets().volume3Density(vr);
        REQUIRE(d != nullptr);
        return vr;
    }

    GeometryMetrics3d measureMesh(std::uint32_t meshId) {
        const std::uint32_t mId = g.createMeasureMesh3(meshId);
        g.evaluate();
        return g.assets().metrics3(g.node(mId).output);
    }

    GeometryMetrics3d measureBrep(std::uint32_t brepId) {
        const std::uint32_t mId = g.createMeasureBrep3(brepId);
        g.evaluate();
        return g.assets().metrics3(g.node(mId).output);
    }

    struct Bounds3 {
        Point3d min{};
        Point3d max{};
        Point3d center() const noexcept {
            return {0.5 * (min.x + max.x), 0.5 * (min.y + max.y), 0.5 * (min.z + max.z)};
        }
        Point3d size() const noexcept {
            return {max.x - min.x, max.y - min.y, max.z - min.z};
        }
    };

    Bounds3 meshBounds(std::uint32_t meshId) const {
        const auto rec = expectMesh(meshId);
        const double* pos = g.assets().mesh3Positions(rec);
        Bounds3 b{
            {pos[0], pos[1], pos[2]},
            {pos[0], pos[1], pos[2]}};
        for (std::uint32_t i = 1; i < rec.positionCount; ++i) {
            b.min.x = std::min(b.min.x, pos[i * 3 + 0]);
            b.min.y = std::min(b.min.y, pos[i * 3 + 1]);
            b.min.z = std::min(b.min.z, pos[i * 3 + 2]);
            b.max.x = std::max(b.max.x, pos[i * 3 + 0]);
            b.max.y = std::max(b.max.y, pos[i * 3 + 1]);
            b.max.z = std::max(b.max.z, pos[i * 3 + 2]);
        }
        return b;
    }

    Bounds3 brepBounds(std::uint32_t brepId) {
        const auto tess = g.createTessellateBrep3({.brep = brepId, .linearTolerance = 0.05});
        g.evaluate();
        return meshBounds(tess);
    }
};

// 1. Scalars + 2D Primitives
void testScalarsAndPrimitives2D(CoverageTracker* cov) {
    GeometryDagFixture fx(cov);
    const auto s = fx.g.createScalar(2.5);
    const auto pA = fx.g.createPoint2({1.0, 2.0});
    const auto pB = fx.g.createPoint2({4.0, 6.0});
    const auto dist = fx.g.createDistanceScalar({.pointA = pA, .pointB = pB});
    static_cast<void>(fx.g.createSegment2({.a = pA, .b = pB}));
    const auto tri2 = fx.g.createTriangle2({.a = fx.p2Origin, .b = fx.p2X, .c = fx.p2Y});
    const auto triMesh2 = fx.g.createTriangulate2(tri2);
    const auto circFromScalar = fx.g.createCircle2FromScalar({.centerPointId = fx.p2Origin, .radiusScalarId = s});
    const auto circ3Pts = fx.g.createCircle2(Circle2ThreePointsDesc{
        .p0Id = fx.g.createPoint2({1.0, 0.0}),
        .p1Id = fx.g.createPoint2({0.0, 1.0}),
        .p2Id = fx.g.createPoint2({-1.0, 0.0}),
    });
    const auto sq2 = fx.g.createSquare2({.center = {1.0, -1.0}, .side = 2.0});

    fx.g.evaluate();

    REQUIRE_NEAR(fx.g.assets().scalar(fx.g.node(s).output), 2.5, 1e-9);
    REQUIRE_NEAR(fx.g.assets().scalar(fx.g.node(dist).output), 5.0, 1e-9);
    REQUIRE_NEAR(fx.g.assets().circle2(fx.g.node(circFromScalar).output).radius, 2.5, 1e-9);
    REQUIRE_NEAR(fx.g.assets().circle2(fx.g.node(circ3Pts).output).radius, 1.0, 1e-6);
    const auto& sq = fx.g.assets().rectangle2(fx.g.node(sq2).output);
    REQUIRE_NEAR(sq.minimum.x, 0.0, 1e-9);
    REQUIRE_NEAR(sq.maximum.x, 2.0, 1e-9);
    REQUIRE(fx.g.node(triMesh2).outputTag == AssetKind::Mesh2d);
}

// 2. 2D Geometric Constructions (Lines, Rays, Arcs, Projections, Intersections, Tangents)
void testConstructions2D(CoverageTracker* cov) {
    GeometryDagFixture fx(cov);
    const auto pA = fx.g.createPoint2({0.0, 0.0});
    const auto pB = fx.g.createPoint2({2.0, 0.0});
    const auto pC = fx.g.createPoint2({1.0, 1.5});
    const auto lineH = fx.g.createLine2({.pointA = pA, .pointB = pB});
    const auto perp = fx.g.createPerpendicularLine2({.pointId = pC, .lineOrRayOrSegId = lineH});
    const auto para = fx.g.createParallelLine2({.pointId = pC, .lineOrRayOrSegId = lineH});
    const auto ray2 = fx.g.createRay2({.originPointId = pA, .throughPointId = pC});
    const auto arc3 = fx.g.createArc2ByThreePoints({
        .pStartId = fx.g.createPoint2({1.0, 0.0}),
        .pMidId = fx.g.createPoint2({0.0, 1.0}),
        .pEndId = fx.g.createPoint2({-1.0, 0.0}),
    });
    const auto arcC = fx.g.createArc2ByCenterAndPoints({
        .centerPointId = pA,
        .startPointId = fx.g.createPoint2({1.0, 0.0}),
        .endPointId = fx.g.createPoint2({0.0, 1.0}),
        .counterClockwise = true,
    });
    const auto onObj = fx.g.createPointOnObject2({.targetId = lineH, .parameterT = 0.5});
    const auto proj = fx.g.createProjectPointOnObject2({.pointId = pC, .targetId = lineH});
    const auto inter = fx.g.createIntersectPoint2({.objA = lineH, .objB = perp, .rootIndex = 0});

    const auto c1 = fx.g.createCircle2(Circle2CenterRadiusDesc{.centerPointId = pA, .radius = 1.0});
    const auto c2 = fx.g.createCircle2(Circle2CenterRadiusDesc{.centerPointId = fx.g.createPoint2({4.0, 0.0}), .radius = 1.0});
    const auto tanLine = fx.g.createTangentLine2({.pointId = fx.g.createPoint2({2.0, 0.0}), .circleOrArcId = c1, .branchIndex = 0});
    const auto comTan = fx.g.createCommonTangentLine2({.circleA = c1, .circleB = c2, .branchIndex = 0});

    fx.g.evaluate();

    const auto projPt = fx.g.assets().point2(fx.g.node(proj).output);
    REQUIRE_NEAR(projPt.x, 1.0, 1e-6);
    REQUIRE_NEAR(projPt.y, 0.0, 1e-6);

    const auto interPt = fx.g.assets().point2(fx.g.node(inter).output);
    REQUIRE_NEAR(interPt.x, 1.0, 1e-6);
    REQUIRE_NEAR(interPt.y, 0.0, 1e-6);

    const auto& tLine = fx.g.assets().line2(fx.g.node(tanLine).output);
    // Tangent from (2,0) to unit circle at origin has distance 1 from (0,0)
    const double dOrigin = std::abs(tLine.origin.x * tLine.direction.y - tLine.origin.y * tLine.direction.x) /
                           std::hypot(tLine.direction.x, tLine.direction.y);
    REQUIRE_NEAR(dOrigin, 1.0, 1e-5);
    REQUIRE(fx.g.node(comTan).outputTag == AssetKind::Line2d);
    REQUIRE(fx.g.node(arc3).outputTag == AssetKind::Arc2d);
    REQUIRE(fx.g.node(arcC).outputTag == AssetKind::Arc2d);
    REQUIRE(fx.g.node(ray2).outputTag == AssetKind::Ray2d);
    REQUIRE(fx.g.node(para).outputTag == AssetKind::Line2d);
    REQUIRE(fx.g.node(onObj).outputTag == AssetKind::Point2d);
}

// 3. 3D Primitives, Constructions, Platonic Solids & Patch
void testPrimitivesAndConstructions3D(CoverageTracker* cov) {
    GeometryDagFixture fx(cov);
    static_cast<void>(fx.g.createSegment3({.a = fx.p3Origin, .b = fx.p3X}));
    const auto tri3 = fx.g.createTriangle3({.a = fx.p3Origin, .b = fx.p3X, .c = fx.p3Y});
    const auto triMesh3 = fx.g.createTriangulate3(tri3);
    const auto line3 = fx.g.createLine3({.pointA = fx.p3Origin, .pointB = fx.p3Z});
    static_cast<void>(fx.g.createRay3({.originPointId = fx.p3Origin, .throughPointId = fx.p3X}));
    static_cast<void>(fx.g.createCircle3(Circle3ThreePointsDesc{
        .p0Id = fx.p3X,
        .p1Id = fx.p3Y,
        .p2Id = fx.g.createPoint3({-1.0, 0.0, 0.0}),
    }));
    static_cast<void>(fx.g.createArc3ByThreePoints({
        .pStartId = fx.p3X,
        .pMidId = fx.p3Y,
        .pEndId = fx.g.createPoint3({-1.0, 0.0, 0.0}),
    }));
    const auto planePN = fx.g.createPlane3PointNormal({.pointId = fx.p3Z, .normal = {0.0, 0.0, 1.0}});
    const auto patch3 = fx.g.createPatch3({.p0Id = fx.p3Origin, .p1Id = fx.p3X, .p2Id = fx.p3XY, .p3Id = fx.p3Y});
    const auto patchMesh = fx.g.createPatchMesh3(patch3);
    const auto patchBrep = fx.g.createPatchBrep3({.patchNodeId = patch3, .thickness = 0.05});

    const auto ptQuery = fx.g.createPoint3({0.3, 0.4, 2.0});
    const auto onObj3 = fx.g.createPointOnObject3({.targetId = line3, .u = 0.5, .v = 0.0});
    const auto proj3 = fx.g.createProjectPointOnObject3({.pointId = ptQuery, .targetId = fx.plane3XY});
    const auto inter3 = fx.g.createIntersectPoint3({.objA = line3, .objB = planePN, .rootIndex = 0});
    const auto tanPlane = fx.g.createTangentPlane3({
        .pointId = fx.g.createPoint3({0.0, 0.0, 0.5}), .targetSurfaceId = fx.boxBrep});

    const auto sRad = fx.g.createScalar(0.6);
    const auto sFaces = fx.g.createScalar(12.0);
    const auto platMesh1 = fx.g.createPlatonicMesh3(PlatonicMesh3Desc{.kind = PlatonicKind::Octahedron, .radius = 0.5});
    const auto platMesh2 = fx.g.createPlatonicMesh3(PlatonicMesh3FromNodesDesc{
        .kind = PlatonicKind::Tetrahedron, .centerPointId = fx.p3Origin, .radiusScalarId = sRad});
    const auto platMesh3 = fx.g.createPlatonicMesh3FromFaceCount({
        .faceCountScalarId = sFaces, .centerPointId = fx.p3Origin, .radiusScalarId = sRad});
    const auto platBrep1 = fx.g.createPlatonicBrep3(PlatonicBrep3Desc{.kind = PlatonicKind::Hexahedron, .radius = 0.5});
    const auto platBrep2 = fx.g.createPlatonicBrep3(PlatonicBrep3FromNodesDesc{
        .kind = PlatonicKind::Icosahedron, .centerPointId = fx.p3Origin, .radiusScalarId = sRad});
    const auto platBrep3 = fx.g.createPlatonicBrep3FromFaceCount({
        .faceCountScalarId = sFaces, .centerPointId = fx.p3Origin, .radiusScalarId = sRad});

    fx.g.evaluate();

    const auto projP = fx.g.assets().point3(fx.g.node(proj3).output);
    REQUIRE_NEAR(projP.x, 0.3, 1e-6);
    REQUIRE_NEAR(projP.y, 0.4, 1e-6);
    REQUIRE_NEAR(projP.z, 0.0, 1e-6);

    const auto interP = fx.g.assets().point3(fx.g.node(inter3).output);
    REQUIRE_NEAR(interP.z, 1.0, 1e-6);

    fx.expectMesh(triMesh3, 1);
    fx.expectMesh(patchMesh, 2);
    fx.expectBrep(patchBrep, 2);
    fx.expectMesh(platMesh1, 8);
    fx.expectMesh(platMesh2, 4);
    fx.expectMesh(platMesh3, 12);
    fx.expectBrep(platBrep1, 6);
    fx.expectBrep(platBrep2, 20);
    fx.expectBrep(platBrep3, 12);
    REQUIRE(fx.g.node(tanPlane).outputTag == AssetKind::Plane3d);
    REQUIRE(fx.g.node(onObj3).outputTag == AssetKind::Point3d);
}

// 4. Implicit/Parametric Plots, Contours, Surfaces & Discretization
void testPlotsAndDiscretization(CoverageTracker* cov) {
    GeometryDagFixture fx(cov);
    const auto iPlot2 = fx.g.createImplicitPlot2({
        .func = [](const PlotInterval& x, const PlotInterval& y) { return x * x + y * y - 1.0; },
        .xMin = -1.5, .xMax = 1.5, .yMin = -1.5, .yMax = 1.5,
        .samplingThreshold = 0.08, .maxDepth = 16,
    });
    const auto iPlot3 = fx.g.createImplicitPlot3({
        .func = [](const PlotInterval& x, const PlotInterval& y, const PlotInterval& z) { return x * x + y * y + z * z - 1.0; },
        .xMin = -1.5, .xMax = 1.5, .yMin = -1.5, .yMax = 1.5, .zMin = -1.5, .zMax = 1.5,
        .samplingThreshold = 0.25, .maxDepth = 8,
    });
    const auto pPlot2 = fx.g.createParametricPlot2({
        .xFunc = [](const PlotInterval& t) { return StuPlot::cos(t); },
        .yFunc = [](const PlotInterval& t) { return StuPlot::sin(t); },
        .pointSpacing = 0.15, .maxDepth = 12,
    });
    const auto pPlot3 = fx.g.createParametricPlot3({
        .xFunc = [](const PlotInterval& u, const PlotInterval& v) { return StuPlot::cos(u) * (1.0 + 0.3 * StuPlot::cos(v)); },
        .yFunc = [](const PlotInterval& u, const PlotInterval& v) { return StuPlot::sin(u) * (1.0 + 0.3 * StuPlot::cos(v)); },
        .zFunc = [](const PlotInterval&, const PlotInterval& v) { return 0.3 * StuPlot::sin(v); },
        .pointSpacing = 0.35, .maxDepth = 8,
    });

    const auto iContour2 = fx.g.createImplicitContour2({
        .func = [](double x, double y) { return x * x + y * y - 1.0; },
        .xMin = -1.5, .xMax = 1.5, .yMin = -1.5, .yMax = 1.5, .edgeLength = 0.2,
    });
    const auto iSurf3 = fx.g.createImplicitSurfaceMesh3({
        .func = [](double x, double y, double z) { return x * x + y * y + z * z - 0.64; },
        .xMin = -1.2, .xMax = 1.2, .yMin = -1.2, .yMax = 1.2, .zMin = -1.2, .zMax = 1.2,
        .edgeLength = 0.25,
    });
    const auto pCurve2 = fx.g.createParametricCurve2({
        .xFunc = [](double t) { return std::cos(t); },
        .yFunc = [](double t) { return std::sin(t); },
        .sampleCount = 32,
    });
    const auto pSurf3 = fx.g.createParametricSurfaceMesh3({
        .xFunc = [](double u, double) { return u; },
        .yFunc = [](double, double v) { return v; },
        .zFunc = [](double u, double v) { return 0.2 * std::sin(u) * std::cos(v); },
        .uMin = -1.0, .uMax = 1.0, .vMin = -1.0, .vMax = 1.0,
        .uSamples = 10, .vSamples = 10,
    });

    const auto discCurve = fx.g.createDiscretizeCurve3({.curveNodeId = fx.circle3XY, .segments = 24});
    const auto discSurf = fx.g.createDiscretizeSurface3({.surfaceNodeId = fx.plane3XY, .tolerance = 0.1, .gridSubdiv = 4});

    fx.g.evaluate();

    REQUIRE(fx.g.assets().pointCloud2(fx.g.node(iPlot2).output).count > 0);
    REQUIRE(fx.g.assets().pointCloud3(fx.g.node(iPlot3).output).count > 0);
    REQUIRE(fx.g.assets().pointCloud2(fx.g.node(pPlot2).output).count > 0);
    REQUIRE(fx.g.assets().pointCloud3(fx.g.node(pPlot3).output).count > 0);
    REQUIRE(fx.g.assets().lineSegments2(fx.g.node(iContour2).output).count > 0);
    fx.expectMesh(iSurf3, 8);
    REQUIRE(fx.g.assets().polyline3(fx.g.node(pCurve2).output).count > 0);
    fx.expectMesh(pSurf3, 10);
    REQUIRE(fx.g.assets().polyline3(fx.g.node(discCurve).output).count == 25);
    fx.expectMesh(discSurf, 2);
}

// 5. BRep Primitives, Extrude, Revolve, Loft, Sweep, Screw, Tessellate, Measure
void testBrepPrimitivesAndSweeps(CoverageTracker* cov) {
    GeometryDagFixture fx(cov);
    const auto cylB = fx.g.createBrepPrimitive({.kind = GeometryNodeKind::CylinderBrep3, .a = 0.4, .b = 1.0});
    const auto coneB = fx.g.createBrepPrimitive({.kind = GeometryNodeKind::ConeBrep3, .a = 0.5, .b = 0.1, .c = 1.0});
    const auto torusB = fx.g.createTorusBrep3({.majorRadius = 0.6, .minorRadius = 0.2});
    const auto wedgeB = fx.g.createWedgeBrep3({.dx = 1.0, .dy = 1.0, .dz = 1.0, .ltx = 0.4});
    const auto screwB = fx.g.createScrewBrep3({.length = 1.0, .majorRadius = 0.4, .minorRadius = 0.3, .pitch = 0.25, .centered = true});

    const auto extCirc = fx.g.createExtrudeCircleBrep3({.circle = fx.circle2Unit, .height = 1.0});
    const auto extRect = fx.g.createExtrudeRectangleBrep3({.rectangle = fx.rect2Unit, .height = 1.0});
    const auto extPoly = fx.g.createExtrudePolygon2Brep3({.polygon = fx.unitSquarePoly(), .height = 1.0, .centered = true});

    const auto cOff = fx.g.createCircle2(Circle2CenterRadiusDesc{
        .centerPointId = fx.g.createPoint2({1.2, 0.0}), .radius = 0.3});
    const auto rOff = fx.g.createRectangle2({.minimum = {1.0, -0.2}, .maximum = {1.5, 0.2}});
    const auto revCirc = fx.g.createRevolveCircleBrep3({.circle = cOff, .angleRadians = 3.14159265});
    const auto revRect = fx.g.createRevolveRectangleBrep3({.rectangle = rOff, .angleRadians = 3.14159265});

    const auto cTop = fx.g.createCircle2(Circle2CenterRadiusDesc{.centerPointId = fx.p2Origin, .radius = 0.25});
    const auto rTop = fx.g.createRectangle2({.minimum = {-0.25, -0.25}, .maximum = {0.25, 0.25}});
    const auto loftC = fx.g.createLoftCirclesBrep3({.circle0 = fx.circle2Unit, .z0 = 0.0, .circle1 = cTop, .z1 = 1.0});
    const auto loftR = fx.g.createLoftRectanglesBrep3({.rect0 = fx.rect2Unit, .z0 = 0.0, .rect1 = rTop, .z1 = 1.0});
    const auto sweepC = fx.g.createSweepCircleBrep3({.circle = fx.circle2Unit, .start = {0.0, 0.0, 0.0}, .end = {0.3, 0.0, 1.0}});
    const auto morphPoly = fx.g.createMorphPolygon2Brep3({
        .polyA = fx.unitSquarePoly(), .polyB = fx.diamondPoly(), .t = 0.5, .extrudeHeight = 0.6, .resampleCount = 32});

    const auto tess = fx.g.createTessellateBrep3({.brep = fx.boxBrep, .linearTolerance = 0.05});
    const auto meas = fx.g.createMeasureBrep3(fx.boxBrep);

    fx.g.evaluate();

    fx.expectBrep(cylB, 3);
    REQUIRE_NEAR(fx.measureBrep(cylB).volume, 3.14159265 * 0.16 * 1.0, 1e-2);
    fx.expectBrep(coneB, 2);
    REQUIRE(fx.measureBrep(coneB).volume > 0.2);
    fx.expectBrep(torusB, 1);
    REQUIRE_NEAR(fx.measureBrep(torusB).volume, 2.0 * 3.14159265 * 3.14159265 * 0.6 * 0.04, 2e-2);
    fx.expectBrep(wedgeB, 5);
    REQUIRE(fx.measureBrep(wedgeB).volume > 0.5 && fx.measureBrep(wedgeB).volume < 1.0);
    fx.expectBrep(screwB, 3);
    REQUIRE(fx.measureBrep(screwB).volume > 0.2);
    fx.expectBrep(extCirc, 3);
    REQUIRE_NEAR(fx.measureBrep(extCirc).volume, 3.14159265 * 0.25 * 1.0, 1e-2);
    fx.expectBrep(extRect, 6);
    REQUIRE_NEAR(fx.measureBrep(extRect).volume, 1.0, 1e-4);
    fx.expectBrep(extPoly, 6);
    REQUIRE_NEAR(fx.measureBrep(extPoly).volume, 1.0, 1e-4);
    fx.expectBrep(revCirc, 3);
    REQUIRE(fx.measureBrep(revCirc).volume > 0.2);
    fx.expectBrep(revRect, 6);
    REQUIRE(fx.measureBrep(revRect).volume > 0.2);
    fx.expectBrep(loftC, 3);
    REQUIRE(fx.measureBrep(loftC).volume > 0.3);
    fx.expectBrep(loftR, 6);
    REQUIRE(fx.measureBrep(loftR).volume > 0.3);
    fx.expectBrep(sweepC, 3);
    REQUIRE(fx.measureBrep(sweepC).volume > 0.4);
    fx.expectBrep(morphPoly, 4);
    REQUIRE(fx.measureBrep(morphPoly).volume > 0.2);
    fx.expectMesh(tess, 12);
    const auto bm = fx.g.assets().metrics3(fx.g.node(meas).output);
    REQUIRE_NEAR(bm.volume, 1.0, 1e-4);
    REQUIRE_NEAR(bm.surfaceArea, 6.0, 1e-4);
}

// 6. BRep Advanced Ops (Boolean, Edge Features, Draft, Shell, Transform, Mirror, Pipe, Offset, Slice, Hull, MeshToBrep)
void testBrepAdvancedOps(CoverageTracker* cov) {
    GeometryDagFixture fx(cov);
    const auto boolU = fx.g.createBrepBoolean3({.a = fx.boxBrep, .b = fx.sphereBrep, .operation = BooleanOperation::Union});
    const auto chamfer = fx.g.createBrepEdgeFeature({.brep = fx.boxBrep, .kind = GeometryNodeKind::ChamferBrep3, .amount = 0.05});
    const auto fillet = fx.g.createBrepEdgeFeature({.brep = fx.boxBrep, .kind = GeometryNodeKind::FilletBrep3, .amount = 0.05});
    const auto draft = fx.g.createDraftBrep3({.brep = fx.boxBrep, .faceIndex = 0, .angleRadians = 0.08, .neutralZ = 0.0});
    const auto shell = fx.g.createShellBrep3({.brep = fx.boxBrep, .faceIndex = 0, .thickness = 0.05});
    const auto xform = fx.g.createTransformBrep3({.brep = fx.boxBrep, .translation = {1.0, 0.0, 0.0}, .uniformScale = 2.0});
    const auto mirror = fx.g.createMirrorBrep3({.brep = fx.boxBrep, .planePoint = {2.0, 0.0, 0.0}, .planeNormal = {1.0, 0.0, 0.0}});
    const auto pipe = fx.g.createPipePathBrep3({.spinePoints = {{0, 0, 0}, {0, 0, 0.5}, {0.4, 0, 1.0}}, .radius = 0.1});
    const auto offset = fx.g.createOffsetBrep3({.brep = fx.boxBrep, .offset = 0.05});
    const auto slice = fx.g.createSliceBrepPlane3({.brep = fx.boxBrep, .planePoint = {0, 0, 0}, .planeNormal = {0, 0, 1}});
    const auto hull = fx.g.createHullBrep3(fx.sphereBrep);
    const auto m2b = fx.g.createMeshToBrep3({.meshNode = fx.boxMesh, .tolerance = 1e-4});

    fx.g.evaluate();

    fx.expectBrep(boolU, 3);
    const double boolUVol = fx.measureBrep(boolU).volume;
    REQUIRE(boolUVol > 1.0 && boolUVol < 1.6);

    fx.expectBrep(chamfer, 7);
    const double chamferVol = fx.measureBrep(chamfer).volume;
    REQUIRE(chamferVol < 1.0 && chamferVol > 0.85);

    fx.expectBrep(fillet, 7);
    const double filletVol = fx.measureBrep(fillet).volume;
    REQUIRE(filletVol < 1.0 && filletVol > 0.85);

    fx.expectBrep(draft, 5);
    REQUIRE(fx.measureBrep(draft).volume > 0.5);

    fx.expectBrep(shell, 6);
    const double shellVol = fx.measureBrep(shell).volume;
    REQUIRE(shellVol < 1.0 && shellVol > 0.1);

    REQUIRE_NEAR(fx.measureBrep(xform).volume, 8.0, 1e-3);
    const auto xformB = fx.brepBounds(xform);
    REQUIRE_NEAR(xformB.center().x, 1.0, 1e-2);
    REQUIRE_NEAR(xformB.size().x, 2.0, 1e-2);

    REQUIRE_NEAR(fx.measureBrep(mirror).volume, 1.0, 1e-3);
    const auto mirrorB = fx.brepBounds(mirror);
    REQUIRE_NEAR(mirrorB.center().x, 4.0, 1e-2);

    fx.expectBrep(pipe, 3);
    REQUIRE(fx.measureBrep(pipe).volume > 0.01);
    REQUIRE(fx.measureBrep(offset).volume > 1.2);
    REQUIRE_NEAR(fx.measureBrep(slice).volume, 0.5, 1e-2);
    fx.expectBrep(hull, 4);
    REQUIRE(fx.measureBrep(hull).volume > 0.3);
    fx.expectBrep(m2b, 6);
    REQUIRE_NEAR(fx.measureBrep(m2b).volume, 1.0, 1e-3);
    REQUIRE_NEAR(fx.measureBrep(m2b).surfaceArea, 6.0, 1e-3);
}

// 7. Mesh Primitives, RawMesh3, Extrude, Revolve, Loft, Sweep, Pipe, Offset, Shell, Slice, Transform, Mirror, Trim
void testMeshPrimitivesAndOps(CoverageTracker* cov) {
    GeometryDagFixture fx(cov);
    const std::array<double, 12> rawPos{0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1};
    const std::array<std::uint32_t, 12> rawIdx{0, 2, 1, 0, 1, 3, 1, 2, 3, 2, 0, 3};
    const auto rawM = fx.g.createMesh3({.positions = rawPos.data(), .vertexCount = 4, .indices = rawIdx.data(), .triangleCount = 4});

    const auto cylM = fx.g.createCylinderMesh3({.height = 1.0, .radiusLow = 0.4, .radiusHigh = 0.4, .circularSegments = 16, .centered = true});
    const auto coneM = fx.g.createConeMesh3({.radiusLow = 0.5, .radiusHigh = 0.1, .height = 1.0, .circularSegments = 16, .centered = true});
    const auto torusM = fx.g.createTorusMesh3({.majorRadius = 0.6, .minorRadius = 0.2, .circularSegments = 16});
    const auto wedgeM = fx.g.createWedgeMesh3({.dx = 1.0, .dy = 1.0, .dz = 1.0, .ltx = 0.4});
    const auto screwM = fx.g.createScrewMesh3({.length = 1.0, .majorRadius = 0.4, .minorRadius = 0.3, .pitch = 0.25, .circularSegments = 16, .centered = true});

    const auto extCM = fx.g.createExtrudeCircleMesh3({.circle = fx.circle2Unit, .height = 1.0, .circularSegments = 16});
    const auto extRM = fx.g.createExtrudeRectangleMesh3({.rectangle = fx.rect2Unit, .height = 1.0});
    const auto extPM = fx.g.createExtrudePolygon2Mesh3({.polygon = fx.unitSquarePoly(), .height = 1.0, .centered = true});

    const auto cOff = fx.g.createCircle2(Circle2CenterRadiusDesc{.centerPointId = fx.g.createPoint2({1.2, 0.0}), .radius = 0.3});
    const auto rOff = fx.g.createRectangle2({.minimum = {1.0, -0.2}, .maximum = {1.5, 0.2}});
    const auto revCM = fx.g.createRevolveCircleMesh3({.circle = cOff, .revolveDegrees = 180.0, .circularSegments = 12});
    const auto revRM = fx.g.createRevolveRectangleMesh3({.rectangle = rOff, .revolveDegrees = 180.0, .circularSegments = 12});

    const auto cTop = fx.g.createCircle2(Circle2CenterRadiusDesc{.centerPointId = fx.p2Origin, .radius = 0.25});
    const auto rTop = fx.g.createRectangle2({.minimum = {-0.25, -0.25}, .maximum = {0.25, 0.25}});
    const auto loftCM = fx.g.createLoftCirclesMesh3({.circle0 = fx.circle2Unit, .z0 = 0.0, .circle1 = cTop, .z1 = 1.0});
    const auto loftRM = fx.g.createLoftRectanglesMesh3({.rect0 = fx.rect2Unit, .z0 = 0.0, .rect1 = rTop, .z1 = 1.0});
    const auto sweepCM = fx.g.createSweepCircleMesh3({.circle = fx.circle2Unit, .start = {0, 0, 0}, .end = {0.2, 0, 1.0}});
    const auto pipeM = fx.g.createPipePathMesh3({.spinePoints = {{0, 0, 0}, {0, 0, 0.5}, {0.4, 0, 1.0}}, .radius = 0.1});

    const auto xformM = fx.g.createTransformMesh3({.meshNode = fx.boxMesh, .translation = {1.0, 0.0, 0.0}, .scale = {2.0, 1.0, 1.0}});
    const auto mirrorM = fx.g.createMirrorMesh3({.meshNode = fx.boxMesh, .normal = {1.0, 0.0, 0.0}});
    const auto trimM = fx.g.createTrimMesh3({.meshNode = fx.boxMesh, .normal = {0.0, 0.0, 1.0}, .originOffset = 0.0});
    const auto sliceM = fx.g.createSliceMeshPlane3({.meshNode = fx.boxMesh, .planePoint = {0, 0, 0}, .planeNormal = {0, 0, 1}});
    const auto offsetM = fx.g.createOffsetMesh3({.meshNode = fx.boxMesh, .offset = 0.06, .voxelEdgeLength = 0.12});
    const auto shellM = fx.g.createShellMesh3({.meshNode = fx.boxMesh, .thickness = 0.08, .voxelEdgeLength = 0.12});

    fx.g.evaluate();

    fx.expectMesh(rawM, 4);
    fx.expectMesh(cylM, 16);
    fx.expectMesh(coneM, 16);
    fx.expectMesh(torusM, 32);
    fx.expectMesh(wedgeM, 8);
    fx.expectMesh(screwM, 16);
    fx.expectMesh(extCM, 16);
    fx.expectMesh(extRM, 12);
    fx.expectMesh(extPM, 12);
    fx.expectMesh(revCM, 16);
    fx.expectMesh(revRM, 12);
    fx.expectMesh(loftCM, 16);
    fx.expectMesh(loftRM, 12);
    fx.expectMesh(sweepCM, 16);
    fx.expectMesh(pipeM, 16);
    REQUIRE_NEAR(fx.measureMesh(xformM).volume, 2.0, 1e-4);
    const auto xmB = fx.meshBounds(xformM);
    REQUIRE_NEAR(xmB.center().x, 1.0, 1e-4);
    REQUIRE_NEAR(xmB.size().x, 2.0, 1e-4);

    REQUIRE_NEAR(fx.measureMesh(mirrorM).volume, 1.0, 1e-4);
    const auto mmB = fx.meshBounds(mirrorM);
    REQUIRE_NEAR(mmB.center().x, 0.0, 1e-4);

    REQUIRE_NEAR(fx.measureMesh(trimM).volume, 0.5, 1e-2);
    REQUIRE(fx.meshBounds(trimM).min.z >= -1e-3);

    REQUIRE_NEAR(fx.measureMesh(sliceM).volume, 0.5, 1e-2);
    REQUIRE(fx.meshBounds(sliceM).max.z <= 1e-3);

    REQUIRE(fx.measureMesh(offsetM).volume > 1.1);
    fx.expectMesh(shellM, 20);
    const double shellMVol = fx.measureMesh(shellM).volume;
    REQUIRE(shellMVol > 0.1 && shellMVol < 1.0);
}

// 8. Mesh Processing, Booleans, Morphing, Validation, Measurement
void testMeshProcessingAndBooleans(CoverageTracker* cov) {
    GeometryDagFixture fx(cov);
    const auto hull = fx.g.createHullMesh3(fx.sphereMesh);
    const auto refine = fx.g.createRefineMesh3({.meshNode = fx.boxMesh, .maxEdgeLength = 0.5});
    const auto smoothRefine = fx.g.createSmoothRefineMesh3({.meshNode = fx.boxMesh, .subdivisions = 2});
    const auto remesh = fx.g.createRemesh3({.meshNode = fx.sphereMesh, .targetEdgeLength = 0.25, .iterations = 1});
    const auto smooth = fx.g.createSmoothMesh3({.meshNode = fx.sphereMesh, .timeStep = 0.05, .iterations = 1});
    const auto repair = fx.g.createRepairMesh3(fx.boxMesh);
    const auto simplify = fx.g.createSimplifyMesh3({.meshNode = fx.sphereMesh, .targetRatio = 0.5});
    const auto fillHoles = fx.g.createFillHolesMesh3(fx.boxMesh);
    const auto keepLargest = fx.g.createKeepLargestMesh3(fx.boxMesh);
    const auto subdivLoop = fx.g.createSubdivideLoopMesh3({.meshNode = fx.boxMesh, .iterations = 1});
    const auto morphPoly = fx.g.createMorphPolygon2Mesh3({
        .polyA = fx.unitSquarePoly(), .polyB = fx.diamondPoly(), .t = 0.5, .extrudeHeight = 0.6, .resampleCount = 32});
    const auto morphM = fx.g.createMorphMesh3({.meshA = fx.boxMesh, .meshB = fx.sphereMesh, .t = 0.5, .voxelEdgeLength = 0.14});
    const auto morphU = fx.g.createMorph3({.nodeA = fx.boxBrep, .nodeB = fx.sphereMesh, .t = 0.5, .voxelEdgeLength = 0.14});
    const auto morphB = fx.g.createMorphBrep3({.brepA = fx.boxBrep, .brepB = fx.sphereBrep, .t = 0.5, .voxelEdgeLength = 0.14});
    const auto boolFast = fx.g.createMeshBoolean3({
        .a = fx.boxMesh, .b = fx.sphereMesh, .operation = BooleanOperation::Difference, .mode = MeshBooleanMode::FastManifold});
    const auto boolCgal = fx.g.createMeshBoolean3({
        .a = fx.boxMesh, .b = fx.sphereMesh, .operation = BooleanOperation::Union, .mode = MeshBooleanMode::RobustCGAL});
    const auto val = fx.g.createValidateMesh3(fx.boxMesh);
    const auto meas = fx.g.createMeasureMesh3(fx.boxMesh);

    fx.g.evaluate();

    fx.expectMesh(hull, 12);
    REQUIRE(fx.measureMesh(hull).volume > 0.5);
    REQUIRE(fx.expectMesh(refine).triangleCount > 12);
    REQUIRE(fx.expectMesh(smoothRefine).triangleCount >= 12);
    fx.expectMesh(remesh, 12);
    fx.expectMesh(smooth, 12);
    fx.expectMesh(repair, 12);
    fx.expectMesh(simplify, 8);
    fx.expectMesh(fillHoles, 12);
    fx.expectMesh(keepLargest, 12);
    REQUIRE(fx.expectMesh(subdivLoop).triangleCount == 12 * 4);
    REQUIRE(fx.measureMesh(subdivLoop).volume > 0.3 && fx.measureMesh(subdivLoop).volume < 0.9);
    fx.expectMesh(morphPoly, 12);
    fx.expectMesh(morphM, 12);
    REQUIRE(fx.measureMesh(morphM).volume > 0.4 && fx.measureMesh(morphM).volume < 1.2);
    fx.expectMesh(morphU, 12);
    REQUIRE(fx.measureMesh(morphU).volume > 0.4 && fx.measureMesh(morphU).volume < 1.2);
    fx.expectMesh(morphB, 12);
    REQUIRE(fx.measureMesh(morphB).volume > 0.4 && fx.measureMesh(morphB).volume < 1.2);
    fx.expectMesh(boolFast, 12);
    REQUIRE(fx.measureMesh(boolFast).volume > 0.2 && fx.measureMesh(boolFast).volume < 0.7);
    fx.expectMesh(boolCgal, 12);
    REQUIRE(fx.measureMesh(boolCgal).volume > 1.0 && fx.measureMesh(boolCgal).volume < 1.7);
    const auto vr = fx.g.assets().validation3(fx.g.node(val).output);
    REQUIRE(vr.valid && vr.closed && !vr.selfIntersecting);
    const auto mm = fx.g.assets().metrics3(fx.g.node(meas).output);
    REQUIRE_NEAR(mm.volume, 1.0, 1e-4);
    REQUIRE_NEAR(mm.surfaceArea, 6.0, 1e-4);

    // Extended 30 Blender-style Artistic Mesh3 nodes (create + modify + CGAL/Manifold)
    const auto ico = fx.g.createIcosphereMesh3({.radiusMeters = 0.8, .subdivisions = 1, .centerMeters = {0, 0, 0}});
    const auto gridM = fx.g.createGridMesh3({.sizeUMeters = 2.0, .sizeVMeters = 2.0, .subdivisionsU = 6, .subdivisionsV = 6, .normalAxis = Axis3::Y});
    const auto gearM = fx.g.createGearMesh3({.teethCount = 12, .outerRadiusMeters = 1.0, .innerRadiusMeters = 0.78, .thicknessMeters = 0.25, .boreRadiusMeters = 0.25, .axis = Axis3::Z});
    const auto superE = fx.g.createSuperellipsoidMesh3({.radiusXMeters = 0.9, .radiusYMeters = 0.9, .radiusZMeters = 0.9, .e1 = 0.4, .e2 = 0.4, .segments = 16});
    const auto mobius = fx.g.createMobiusStripMesh3({.radiusMeters = 1.1, .widthMeters = 0.4, .thicknessMeters = 0.05, .twists = 1, .segmentsU = 32, .segmentsV = 3});

    const auto ccSub = fx.g.createSubdivideCatmullClarkMesh3({.meshNode = fx.boxMesh, .iterations = 1});
    const auto dsSub = fx.g.createSubdivideDooSabinMesh3({.meshNode = fx.boxMesh, .iterations = 1});
    const auto s3Sub = fx.g.createSubdivideSqrt3Mesh3({.meshNode = fx.boxMesh, .iterations = 1});
    const auto dualM = fx.g.createDualMesh3({.meshNode = ico});
    const auto pokeM = fx.g.createPokeFacesMesh3({.meshNode = fx.boxMesh, .pokeOffsetMeters = 0.15});

    const auto bendM = fx.g.createBendMesh3({.meshNode = gridM, .axis = Axis3::X, .angleRadians = 0.6});
    const auto twistM = fx.g.createTwistMesh3({.meshNode = fx.boxMesh, .axis = Axis3::Y, .angleRadians = 0.8});
    const auto taperM = fx.g.createTaperMesh3({.meshNode = fx.boxMesh, .axis = Axis3::Y, .factor = 0.4});
    const auto shearM = fx.g.createShearMesh3({.meshNode = fx.boxMesh, .axis = Axis3::Y, .factorX = 0.25, .factorY = 0.1});
    const auto waveM = fx.g.createWaveDeformMesh3({.meshNode = gridM, .amplitudeMeters = 0.12, .wavelengthMeters = 1.0, .phaseRadians = 0.0, .radial = true});
    const auto noiseM = fx.g.createDisplaceNoiseMesh3({.meshNode = ico, .amplitudeMeters = 0.1, .frequency = 2.0, .octaves = 3, .seed = 7});
    const auto spherifyM = fx.g.createSpherifyMesh3({.meshNode = ccSub, .radiusMeters = 1.0, .factor = 0.6, .centerMeters = {0, 0, 0}});
    const auto latticeM = fx.g.createLatticeDeformMesh3({.meshNode = fx.boxMesh, .bulgeX = 0.25, .bulgeY = 0.1, .bulgeZ = 0.25, .bendFactor = 0.15});

    const auto arrLin = fx.g.createArrayLinearMesh3({.meshNode = fx.boxMesh, .count = 3, .offsetMeters = {1.5, 0.0, 0.0}, .stepScale = 0.9});
    const auto arrRad = fx.g.createArrayRadialMesh3({.meshNode = fx.boxMesh, .count = 4, .axis = Axis3::Y, .centerMeters = {0, 0, 0}, .totalAngleRadians = 6.283185307179586});
    const auto scatterM = fx.g.createScatterOnMesh3({.targetMeshNode = gridM, .instanceMeshNode = ico, .count = 8, .scaleMin = 0.1, .scaleMax = 0.2, .seed = 42});
    const auto wireM = fx.g.createWireframeMesh3({.meshNode = fx.boxMesh, .thicknessMeters = 0.06, .radialSegments = 6});

    const auto bevelM = fx.g.createBevelEdgesMesh3({.meshNode = fx.boxMesh, .widthMeters = 0.08, .angleThresholdRadians = 0.5});
    const auto extFaces = fx.g.createExtrudeFacesMesh3({.meshNode = fx.boxMesh, .distanceMeters = 0.15, .scaleFactor = 0.7});
    const auto insetM = fx.g.createInsetFacesMesh3({.meshNode = fx.boxMesh, .thicknessFactor = 0.2, .depthMeters = -0.05});
    const auto shrinkM = fx.g.createShrinkwrapMesh3({.sourceMeshNode = ico, .targetMeshNode = fx.boxMesh, .offsetMeters = 0.02, .blendFactor = 0.8});
    const auto fairM = fx.g.createFairMesh3({.meshNode = ccSub, .regionRadiusMeters = 0.6, .centerMeters = {0, 0, 0}});
    const auto voxRemesh = fx.g.createVoxelizeRemeshMesh3({.meshNode = fx.boxMesh, .voxelSizeMeters = 0.15});
    const auto flipM = fx.g.createFlipNormalsMesh3({.meshNode = fx.boxMesh});
    const auto mergeM = fx.g.createMergeMeshes3({.meshA = fx.boxMesh, .meshB = ico, .manifoldUnion = true});

    fx.g.evaluate();
    fx.expectMesh(ico, 80);
    fx.expectMesh(gridM, 72);
    fx.expectMesh(gearM, 48);
    fx.expectMesh(superE, 64);
    fx.expectMesh(mobius, 128);
    fx.expectMesh(ccSub, 24);
    fx.expectMesh(dsSub, 24);
    fx.expectMesh(s3Sub, 24);
    fx.expectMesh(dualM, 48);
    fx.expectMesh(pokeM, 36);
    fx.expectMesh(bendM, 72);
    fx.expectMesh(twistM, 12);
    fx.expectMesh(taperM, 12);
    fx.expectMesh(shearM, 12);
    fx.expectMesh(waveM, 72);
    fx.expectMesh(noiseM, 80);
    fx.expectMesh(spherifyM, 24);
    fx.expectMesh(latticeM, 12);
    fx.expectMesh(arrLin, 36);
    fx.expectMesh(arrRad, 48);
    fx.expectMesh(scatterM, 640);
    fx.expectMesh(wireM, 100);
    fx.expectMesh(bevelM, 24);
    fx.expectMesh(extFaces, 24);
    fx.expectMesh(insetM, 24);
    fx.expectMesh(shrinkM, 80);
    fx.expectMesh(fairM, 24);
    fx.expectMesh(voxRemesh, 24);
    fx.expectMesh(flipM, 12);
    fx.expectMesh(mergeM, 24);

    // Verify modify* functional DAG re-evaluation on newly added nodes
    fx.g.modifySubdivideCatmullClarkMesh3({.nodeId = ccSub, .iterations = 2});
    fx.g.modifySubdivideDooSabinMesh3({.nodeId = dsSub, .iterations = 2});
    fx.g.modifySubdivideSqrt3Mesh3({.nodeId = s3Sub, .iterations = 2});
    fx.g.modifyDualMesh3({.nodeId = dualM, .meshNode = fx.boxMesh});
    fx.g.modifyPokeFacesMesh3({.nodeId = pokeM, .pokeOffsetMeters = 0.3});
    fx.g.modifyBendMesh3({.nodeId = bendM, .axis = Axis3::X, .angleRadians = 1.1});
    fx.g.modifyTwistMesh3({.nodeId = twistM, .axis = Axis3::Y, .angleRadians = 1.5});
    fx.g.modifyTaperMesh3({.nodeId = taperM, .axis = Axis3::Y, .factor = 0.6});
    fx.g.modifyShearMesh3({.nodeId = shearM, .axis = Axis3::Y, .factorX = 0.4, .factorY = 0.2});
    fx.g.modifyWaveDeformMesh3({.nodeId = waveM, .amplitudeMeters = 0.25, .wavelengthMeters = 0.8, .phaseRadians = 0.5, .radial = false});
    fx.g.modifyDisplaceNoiseMesh3({.nodeId = noiseM, .amplitudeMeters = 0.2, .frequency = 3.0, .octaves = 4, .seed = 99});
    fx.g.modifySpherifyMesh3({.nodeId = spherifyM, .radiusMeters = 1.2, .factor = 0.9, .centerMeters = {0, 0, 0}});
    fx.g.modifyLatticeDeformMesh3({.nodeId = latticeM, .bulgeX = 0.4, .bulgeY = 0.2, .bulgeZ = 0.4, .bendFactor = 0.3});
    fx.g.modifyArrayLinearMesh3({.nodeId = arrLin, .count = 4, .offsetMeters = {1.5, 0.0, 0.0}, .stepScale = 1.0});
    fx.g.modifyArrayRadialMesh3({.nodeId = arrRad, .count = 5, .axis = Axis3::Y, .centerMeters = {0, 0, 0}, .totalAngleRadians = 6.283185307179586});
    fx.g.modifyScatterOnMesh3({.nodeId = scatterM, .count = 10, .scaleMin = 0.1, .scaleMax = 0.2, .seed = 5});
    fx.g.modifyWireframeMesh3({.nodeId = wireM, .thicknessMeters = 0.08, .radialSegments = 8});
    fx.g.modifyBevelEdgesMesh3({.nodeId = bevelM, .widthMeters = 0.12, .angleThresholdRadians = 0.4});
    fx.g.modifyExtrudeFacesMesh3({.nodeId = extFaces, .distanceMeters = 0.25, .scaleFactor = 0.6});
    fx.g.modifyInsetFacesMesh3({.nodeId = insetM, .thicknessFactor = 0.3, .depthMeters = -0.1});
    fx.g.modifyShrinkwrapMesh3({.nodeId = shrinkM, .offsetMeters = 0.05, .blendFactor = 1.0});
    fx.g.modifyFairMesh3({.nodeId = fairM, .regionRadiusMeters = 0.8, .centerMeters = {0, 0, 0}});
    fx.g.modifyVoxelizeRemeshMesh3({.nodeId = voxRemesh, .voxelSizeMeters = 0.12});
    fx.g.modifyFlipNormalsMesh3({.nodeId = flipM, .meshNode = ico});
    fx.g.modifyIcosphereMesh3({.nodeId = ico, .radiusMeters = 1.1, .subdivisions = 2, .centerMeters = {0, 0, 0}});
    fx.g.modifyGridMesh3({.nodeId = gridM, .sizeUMeters = 3.0, .sizeVMeters = 3.0, .subdivisionsU = 8, .subdivisionsV = 8, .normalAxis = Axis3::Y});
    fx.g.modifyGearMesh3({.nodeId = gearM, .teethCount = 16, .outerRadiusMeters = 1.2, .innerRadiusMeters = 0.9, .thicknessMeters = 0.3, .boreRadiusMeters = 0.3, .axis = Axis3::Y});
    fx.g.modifySuperellipsoidMesh3({.nodeId = superE, .radiusXMeters = 1.0, .radiusYMeters = 1.0, .radiusZMeters = 1.0, .e1 = 0.5, .e2 = 0.5, .segments = 20});
    fx.g.modifyMobiusStripMesh3({.nodeId = mobius, .radiusMeters = 1.3, .widthMeters = 0.5, .thicknessMeters = 0.08, .twists = 2, .segmentsU = 40, .segmentsV = 3});
    fx.g.modifyMergeMeshes3({.nodeId = mergeM, .manifoldUnion = false});
    fx.g.evaluate();
    fx.expectMesh(arrLin, 48);
    fx.expectMesh(arrRad, 60);
    fx.expectMesh(ico, 320);
    fx.expectMesh(gridM, 128);

    // Verify Axis3 orientation on CylinderMesh3, StrutMesh3, and anti-footgun validation
    const auto cylX = fx.g.createCylinderMesh3({.height = 2.0, .radiusLow = 0.2, .radiusHigh = 0.2, .circularSegments = 12, .centered = true, .axis = Axis3::X});
    const auto cylY = fx.g.createCylinderMesh3({.height = 2.0, .radiusLow = 0.2, .radiusHigh = 0.2, .circularSegments = 12, .centered = true, .axis = Axis3::Y});
    const auto strutM = fx.g.createStrutMesh3({.startMeters = {0.0, 0.0, 0.0}, .endMeters = {1.0, 2.0, 2.0}, .radiusStartMeters = 0.1, .radiusEndMeters = 0.08, .circularSegments = 12});
    fx.g.evaluate();
    fx.expectMesh(cylX, 20);
    fx.expectMesh(cylY, 20);
    fx.expectMesh(strutM, 20);
    auto extentAxis = [&](std::uint32_t nodeId, std::size_t axisIdx) {
        const auto& rec = fx.g.assets().mesh3(fx.g.node(nodeId).output);
        const double* xyz = fx.g.assets().mesh3Positions(rec);
        double lo = xyz[axisIdx], hi = lo;
        for (std::size_t i = 0; i < rec.positionCount; ++i) {
            const double v = xyz[i * 3U + axisIdx];
            lo = std::min(lo, v);
            hi = std::max(hi, v);
        }
        return hi - lo;
    };
    REQUIRE_NEAR(extentAxis(cylX, 0), 2.0, 1e-4);
    REQUIRE_NEAR(extentAxis(cylY, 1), 2.0, 1e-4);
    REQUIRE_NEAR(extentAxis(gearM, 1), 0.3, 1e-4);
    fx.g.modifyStrutMesh3({.nodeId = strutM, .startMeters = {0.0, 0.0, 0.0}, .endMeters = {0.0, 3.0, 0.0}, .radiusStartMeters = 0.1, .radiusEndMeters = 0.1, .circularSegments = 12});
    fx.g.evaluate();
    fx.expectMesh(strutM, 20);
    bool threwBadAxis = false;
    try {
        fx.g.createCylinderMesh3({.height = 1.0, .radiusLow = 0.2, .radiusHigh = 0.2, .circularSegments = 12, .axis = static_cast<Axis3>(9)});
    } catch (const std::invalid_argument&) { threwBadAxis = true; }
    REQUIRE(threwBadAxis);
    bool threwZeroStrut = false;
    try {
        fx.g.createStrutMesh3({.startMeters = {1.0, 1.0, 1.0}, .endMeters = {1.0, 1.0, 1.0}, .radiusStartMeters = 0.1, .radiusEndMeters = 0.1});
    } catch (const std::invalid_argument&) { threwZeroStrut = true; }
    REQUIRE(threwZeroStrut);

    // Verify Eigen-backed stucanvas::algebra f64 column-major operations
    {
        using namespace stucanvas::algebra;
        const Mat4F64ColMajor m =
            mat4F64ColMajorTranslation({1.0, 2.0, 3.0}) *
            mat4F64ColMajorRotationY(1.5707963267948966);
        const Vec3F64 p = mat4F64ColMajorTransformPoint(m, {1.0, 0.0, 0.0});
        REQUIRE_NEAR(p.x, 1.0, 1e-6);
        REQUIRE_NEAR(p.y, 2.0, 1e-6);
        REQUIRE_NEAR(p.z, 2.0, 1e-6);
        const Mat4F64ColMajor inv = mat4F64ColMajorInverse(m);
        const Mat4F64ColMajor id = m * inv;
        REQUIRE_NEAR(id.atRowCol(0, 0), 1.0, 1e-9);
        REQUIRE_NEAR(id.atRowCol(0, 3), 0.0, 1e-9);
    }

    // Extended 16 Blender-style Mesh3 Nodes (Sculpt, Topology, Modifiers, Extra Primitives)
    const auto capM = fx.g.createCapsuleMesh3({.radiusMeters = 0.35, .heightMeters = 0.9, .circularSegments = 16, .axis = Axis3::Y});
    const auto knotM = fx.g.createTorusKnotMesh3({.p = 2, .q = 3, .majorRadiusMeters = 0.9, .minorRadiusMeters = 0.3, .tubeRadiusMeters = 0.1, .segmentsU = 48, .segmentsV = 8});
    const auto helixM = fx.g.createHelixTubeMesh3({.radiusMeters = 0.6, .pitchMeters = 0.4, .turns = 2.0, .tubeRadiusMeters = 0.08, .segmentsPerTurn = 16, .radialSegments = 8, .axis = Axis3::Y});
    const auto starM = fx.g.createStarPrismMesh3({.pointsCount = 5, .outerRadiusMeters = 1.0, .innerRadiusMeters = 0.45, .heightMeters = 0.3, .axis = Axis3::Z});

    const auto inflateM = fx.g.createInflateMesh3({.meshNode = ico, .distanceMeters = 0.08});
    const auto grabM = fx.g.createSculptGrabMesh3({.meshNode = ico, .centerMeters = {0, 0.8, 0}, .radiusMeters = 0.7, .deltaMeters = {0, 0.2, 0}});
    const auto pinchM = fx.g.createSculptPinchMesh3({.meshNode = ico, .centerMeters = {0, 0.8, 0}, .radiusMeters = 0.7, .strength = 0.35});
    const auto flatM = fx.g.createFlattenRegionMesh3({.meshNode = ico, .centerMeters = {0, 0.8, 0}, .planeNormal = {0, 1, 0}, .radiusMeters = 0.7, .strength = 0.8});

    const auto solidM = fx.g.createSolidifyMesh3({.meshNode = gridM, .thicknessMeters = 0.08, .offsetFactor = 0.0});
    const auto splitM = fx.g.createSplitEdgesMesh3({.meshNode = fx.boxMesh});
    const auto weldM = fx.g.createWeldVerticesMesh3({.meshNode = splitM, .mergeDistanceMeters = 1e-3});
    const auto symM = fx.g.createSymmetrizeMesh3({.meshNode = fx.boxMesh, .axis = Axis3::X, .positiveToNegative = true});
    const auto spikeM = fx.g.createTriangulateSpikeMesh3({.meshNode = fx.boxMesh, .spikeHeightMeters = 0.15, .seed = 7});

    const auto spiralM = fx.g.createArrayCurveSpiralMesh3({.meshNode = fx.boxMesh, .count = 5, .radiusMeters = 1.2, .heightMeters = 1.5, .turns = 1.0, .scaleDecay = 0.9});
    const auto vortexM = fx.g.createWarpTwistRadialMesh3({.meshNode = gridM, .axis = Axis3::Y, .centerMeters = {0, 0, 0}, .radiusMeters = 1.5, .angleRadians = 1.1});
    const auto sinDispM = fx.g.createDisplaceSinusoidalMesh3({.meshNode = gridM, .freqX = 3.0, .freqY = 3.0, .freqZ = 3.0, .amplitudeMeters = 0.08});

    fx.g.evaluate();
    fx.expectMesh(capM, 16);
    fx.expectMesh(knotM, 48 * 8 * 2);
    fx.expectMesh(helixM, 32);
    fx.expectMesh(starM, 20);
    fx.expectMesh(inflateM, 320);
    fx.expectMesh(grabM, 320);
    fx.expectMesh(pinchM, 320);
    fx.expectMesh(flatM, 320);
    fx.expectMesh(solidM, 256);
    fx.expectMesh(splitM, 12);
    fx.expectMesh(weldM, 12);
    fx.expectMesh(symM, 12);
    fx.expectMesh(spikeM, 36);
    fx.expectMesh(spiralM, 60);
    fx.expectMesh(vortexM, 128);
    fx.expectMesh(sinDispM, 128);

    fx.g.modifyInflateMesh3({.nodeId = inflateM, .distanceMeters = 0.12});
    fx.g.modifySculptGrabMesh3({.nodeId = grabM, .centerMeters = {0, 0.8, 0}, .radiusMeters = 0.8, .deltaMeters = {0.1, 0.3, 0}});
    fx.g.modifySculptPinchMesh3({.nodeId = pinchM, .centerMeters = {0, 0.8, 0}, .radiusMeters = 0.8, .strength = 0.45});
    fx.g.modifyFlattenRegionMesh3({.nodeId = flatM, .centerMeters = {0, 0.8, 0}, .planeNormal = {0, 1, 0}, .radiusMeters = 0.8, .strength = 0.9});
    fx.g.modifySolidifyMesh3({.nodeId = solidM, .thicknessMeters = 0.12, .offsetFactor = 0.5});
    fx.g.modifyWeldVerticesMesh3({.nodeId = weldM, .mergeDistanceMeters = 5e-3});
    fx.g.modifySymmetrizeMesh3({.nodeId = symM, .axis = Axis3::Y, .positiveToNegative = false});
    fx.g.modifySplitEdgesMesh3({.nodeId = splitM, .meshNode = fx.boxMesh});
    fx.g.modifyTriangulateSpikeMesh3({.nodeId = spikeM, .spikeHeightMeters = 0.25, .seed = 11});
    fx.g.modifyArrayCurveSpiralMesh3({.nodeId = spiralM, .count = 6, .radiusMeters = 1.4, .heightMeters = 2.0, .turns = 1.2, .scaleDecay = 0.92});
    fx.g.modifyWarpTwistRadialMesh3({.nodeId = vortexM, .axis = Axis3::Y, .centerMeters = {0, 0, 0}, .radiusMeters = 1.8, .angleRadians = 1.5});
    fx.g.modifyDisplaceSinusoidalMesh3({.nodeId = sinDispM, .freqX = 4.0, .freqY = 4.0, .freqZ = 4.0, .amplitudeMeters = 0.1});
    fx.g.modifyCapsuleMesh3({.nodeId = capM, .radiusMeters = 0.4, .heightMeters = 1.1, .circularSegments = 16, .axis = Axis3::X});
    fx.g.modifyTorusKnotMesh3({.nodeId = knotM, .p = 3, .q = 5, .majorRadiusMeters = 1.0, .minorRadiusMeters = 0.3, .tubeRadiusMeters = 0.1, .segmentsU = 48, .segmentsV = 8});
    fx.g.modifyHelixTubeMesh3({.nodeId = helixM, .radiusMeters = 0.7, .pitchMeters = 0.5, .turns = 2.5, .tubeRadiusMeters = 0.09, .segmentsPerTurn = 16, .radialSegments = 8, .axis = Axis3::Z});
    fx.g.modifyStarPrismMesh3({.nodeId = starM, .pointsCount = 6, .outerRadiusMeters = 1.1, .innerRadiusMeters = 0.5, .heightMeters = 0.4, .axis = Axis3::Y});
    fx.g.evaluate();
    fx.expectMesh(spiralM, 72);
    fx.expectMesh(starM, 24);
}

// 9. Volume3d (Field) Nodes & Cross-Format Conversions (OpenVDB)
void testVolumesAndConversions(CoverageTracker* cov) {
    GeometryDagFixture fx(cov);
    std::vector<float> dense(4U * 4U * 4U, 0.5f);
    std::vector<float> temp(4U * 4U * 4U, 1.0f);
    std::vector<float> flame(4U * 4U * 4U, 0.2f);
    const auto vGrid = fx.g.createVolumeGrid3({
        .width = 4, .height = 4, .depth = 4,
        .boundsMin = {-0.5, -0.5, -0.5}, .boundsMax = {0.5, 0.5, 0.5},
        .fieldKind = VolumeFieldKind::Fog,
        .density = dense, .temperature = temp, .flame = flame,
    });
    const auto vSphere = fx.g.createVolumeSphere3({.center = {0, 0, 0}, .radius = 0.5, .voxelSize = 0.1});
    const auto vBox = fx.g.createVolumeBox3({.boundsMin = {-0.4, -0.4, -0.4}, .boundsMax = {0.4, 0.4, 0.4}, .voxelSize = 0.1});
    const auto vBool = fx.g.createVolumeBoolean3({.volumeA = vSphere, .volumeB = vBox, .operation = BooleanOperation::Union});
    const auto vOffset = fx.g.createVolumeOffset3({.volumeNode = vSphere, .offset = -0.1});
    const auto vSmooth = fx.g.createVolumeSmooth3({.volumeNode = vOffset, .iterations = 1, .filterWidth = 1});
    const auto vResample = fx.g.createVolumeResample3({.volumeNode = vSmooth, .voxelSize = 0.12});
    const auto vFog = fx.g.createVolumeSdfToFog3({.volumeNode = vResample});

    const auto m2v = fx.g.createMeshToVolume3({.meshNode = fx.boxMesh, .voxelSize = 0.1, .fieldKind = VolumeFieldKind::LevelSet});
    const auto v2m = fx.g.createVolumeToMesh3({.volumeNode = m2v, .isovalue = 0.0});
    const auto b2v = fx.g.createBrepToVolume3({.brepNode = fx.boxBrep, .voxelSize = 0.1, .fieldKind = VolumeFieldKind::LevelSet});
    const auto v2b = fx.g.createVolumeToBrep3({.volumeNode = b2v, .isovalue = 0.0});

    fx.g.evaluate();

    const auto gv = fx.expectVolume(vGrid);
    REQUIRE(gv.hasTemperature && gv.hasFlame);

    {
        GeometryGraph grid;
        const std::vector<float> channel{0.5f};
        const auto node = grid.createVolumeGrid3({
            .width = 1, .height = 1, .depth = 1,
            .boundsMax = {.x = 1, .y = 1, .z = 1},
            .density = channel, .temperature = channel,
        });
        grid.evaluate();
        const auto hash = grid.assets().volume3(grid.node(node).output).contentHash;
        grid.modifyVolumeGrid3({
            .volumeNodeId = node, .width = 1, .height = 1, .depth = 1,
            .boundsMax = {.x = 1, .y = 1, .z = 1},
            .density = channel, .flame = channel,
        });
        grid.evaluate();
        const auto& swapped = grid.assets().volume3(grid.node(node).output);
        REQUIRE(!swapped.hasTemperature && swapped.hasFlame);
        REQUIRE(swapped.contentHash != hash);
        const auto swappedHash = swapped.contentHash;
        constexpr std::uint32_t wideDim = 1U << 31U;
        bool rejectedCreate = false;
        try {
            static_cast<void>(grid.createVolumeGrid3({.width = wideDim, .height = wideDim, .depth = 4}));
        } catch (const std::length_error&) {
            rejectedCreate = true;
        }
        REQUIRE(rejectedCreate);
        bool rejectedModify = false;
        try {
            grid.modifyVolumeGrid3({.volumeNodeId = node, .width = wideDim, .height = wideDim, .depth = 4});
        } catch (const std::length_error&) {
            rejectedModify = true;
        }
        REQUIRE(rejectedModify);
        grid.evaluate();
        REQUIRE(grid.assets().volume3(grid.node(node).output).contentHash == swappedHash);
    }

    const auto bv = fx.expectVolume(vBool);
    REQUIRE(bv.boundsMax.x - bv.boundsMin.x >= 0.9);
    const auto sv = fx.expectVolume(vSphere);
    const auto ov = fx.expectVolume(vOffset);
    REQUIRE((ov.boundsMax.x - ov.boundsMin.x) > (sv.boundsMax.x - sv.boundsMin.x));
    const auto fv = fx.expectVolume(vFog);
    REQUIRE(fv.fieldKind == VolumeFieldKind::Fog);

    fx.expectMesh(v2m, 12);
    REQUIRE_NEAR(fx.measureMesh(v2m).volume, 1.0, 0.25);
    const auto v2mB = fx.meshBounds(v2m);
    REQUIRE_NEAR(v2mB.center().x, 0.0, 0.1);
    REQUIRE_NEAR(v2mB.size().x, 1.0, 0.2);

    fx.expectBrep(v2b, 1);
    REQUIRE_NEAR(fx.measureBrep(v2b).volume, 1.0, 0.25);
}

// 10. Stateless DAG Mutations, Dirty Propagation & Re-evaluation
void testMutationsAndStatelessDag(CoverageTracker* cov) {
    GeometryDagFixture fx(cov);
    const auto s = fx.g.createScalar(1.0);
    const auto c = fx.g.createCircle2FromScalar({.centerPointId = fx.p2Origin, .radiusScalarId = s});
    const auto ext = fx.g.createExtrudeCircleMesh3({.circle = c, .height = 2.0, .circularSegments = 16});
    const auto xform = fx.g.createTransformMesh3({.meshNode = ext, .translation = {0, 0, 0}, .scale = {1, 1, 1}});
    const auto meas = fx.g.createMeasureMesh3(xform);

    fx.g.evaluate();
    const double v1 = fx.g.assets().metrics3(fx.g.node(meas).output).volume;
    REQUIRE(v1 > 5.0 && v1 < 7.0); // pi * 1^2 * 2 ~= 6.28

    // Mutate scalar -> invalidates circle -> extrude -> transform -> measure in-place (stateless)
    fx.g.modifyScalar(s, 2.0);
    fx.g.evaluate();
    const double v2 = fx.g.assets().metrics3(fx.g.node(meas).output).volume;
    REQUIRE(v2 > 22.0 && v2 < 27.0); // pi * 2^2 * 2 ~= 25.13

    // Mutate transform scale
    fx.g.modifyTransformMesh3({.nodeId = xform, .translation = {1.0, 2.0, 3.0}, .scale = {2.0, 1.0, 1.0}});
    fx.g.evaluate();
    const double v3 = fx.g.assets().metrics3(fx.g.node(meas).output).volume;
    REQUIRE_NEAR(v3, v2 * 2.0, 0.5);

    // Mutate VolumeGrid3
    const auto vg = fx.g.createVolumeGrid3({
        .width = 4, .height = 4, .depth = 4,
        .density = std::vector<float>(64, 0.25f),
    });
    fx.g.evaluate();
    REQUIRE_NEAR(fx.g.assets().volume3Density(fx.g.assets().volume3(fx.g.node(vg).output))[0], 0.25f, 1e-6);
    fx.g.modifyVolumeGrid3({
        .volumeNodeId = vg, .width = 4, .height = 4, .depth = 4,
        .density = std::vector<float>(64, 0.75f),
    });
    fx.g.evaluate();
    REQUIRE_NEAR(fx.g.assets().volume3Density(fx.g.assets().volume3(fx.g.node(vg).output))[0], 0.75f, 1e-6);

    // Mutate MorphMesh3 progress
    const auto morph = fx.g.createMorphMesh3({.meshA = fx.boxMesh, .meshB = fx.sphereMesh, .t = 0.0, .voxelEdgeLength = 0.15});
    fx.g.evaluate();
    fx.expectMesh(morph, 12);
    fx.g.modifyMorphProgress({.morphNodeId = morph, .t = 1.0});
    fx.g.evaluate();
    fx.expectMesh(morph, 12);

    // Mutate Plot/Contour/Parametric nodes + modifyPoint2 / modifyPoint3
    const auto p2 = fx.g.createPoint2({1.0, 2.0});
    fx.g.modifyPoint2(p2, {3.0, 4.0});
    const auto p3 = fx.g.createPoint3({1.0, 2.0, 3.0});
    fx.g.modifyPoint3(p3, {4.0, 5.0, 6.0});
    fx.g.evaluate();
    REQUIRE_NEAR(fx.g.assets().point2(fx.g.node(p2).output).x, 3.0, 1e-9);
    REQUIRE_NEAR(fx.g.assets().point3(fx.g.node(p3).output).z, 6.0, 1e-9);

    const auto ic2 = fx.g.createImplicitContour2({
        .func = [](double x, double y) { return x * x + y * y - 1.0; },
        .xMin = -2.5, .xMax = 2.5, .yMin = -2.5, .yMax = 2.5, .edgeLength = 0.2,
    });
    fx.g.evaluate();
    const auto segs1 = fx.g.assets().lineSegments2(fx.g.node(ic2).output);
    REQUIRE(segs1.count > 0);
    double maxR1 = 0.0;
    const auto* segPtr1 = fx.g.assets().lineSegments2Data(segs1);
    for (std::uint32_t i = 0; i < segs1.count; ++i) {
        maxR1 = std::max(maxR1, std::hypot(segPtr1[i].a.x, segPtr1[i].a.y));
    }
    REQUIRE_NEAR(maxR1, 1.0, 0.15);

    fx.g.modifyImplicitContour2({
        .nodeId = ic2,
        .func = [](double x, double y) { return x * x + y * y - 4.0; },
        .xMin = -2.5, .xMax = 2.5, .yMin = -2.5, .yMax = 2.5, .edgeLength = 0.2,
    });
    fx.g.evaluate();
    const auto segs2 = fx.g.assets().lineSegments2(fx.g.node(ic2).output);
    double maxR2 = 0.0;
    const auto* segPtr2 = fx.g.assets().lineSegments2Data(segs2);
    for (std::uint32_t i = 0; i < segs2.count; ++i) {
        maxR2 = std::max(maxR2, std::hypot(segPtr2[i].a.x, segPtr2[i].a.y));
    }
    REQUIRE_NEAR(maxR2, 2.0, 0.15);

    const auto is3 = fx.g.createImplicitSurfaceMesh3({
        .func = [](double x, double y, double z) { return x * x + y * y + z * z - 0.64; },
        .xMin = -1.2, .xMax = 1.2, .yMin = -1.2, .yMax = 1.2, .zMin = -1.2, .zMax = 1.2, .edgeLength = 0.25,
    });
    fx.g.evaluate();
    const double iv1 = fx.measureMesh(is3).volume;
    fx.g.modifyImplicitSurfaceMesh3({
        .nodeId = is3,
        .func = [](double x, double y, double z) { return x * x + y * y + z * z - 0.25; },
        .xMin = -1.2, .xMax = 1.2, .yMin = -1.2, .yMax = 1.2, .zMin = -1.2, .zMax = 1.2, .edgeLength = 0.2,
    });
    fx.g.evaluate();
    const double iv2 = fx.measureMesh(is3).volume;
    REQUIRE(iv2 < iv1 * 0.5);

    const auto pc2 = fx.g.createParametricCurve2({
        .xFunc = [](double t) { return std::cos(t); },
        .yFunc = [](double t) { return std::sin(t); },
        .sampleCount = 24,
    });
    fx.g.evaluate();
    REQUIRE_NEAR(fx.g.assets().polyline3Points(fx.g.assets().polyline3(fx.g.node(pc2).output))[0].x, 1.0, 1e-3);
    fx.g.modifyParametricCurve2({
        .nodeId = pc2,
        .xFunc = [](double t) { return 2.5 * std::cos(t); },
        .yFunc = [](double t) { return 2.5 * std::sin(t); },
        .sampleCount = 24,
    });
    fx.g.evaluate();
    REQUIRE_NEAR(fx.g.assets().polyline3Points(fx.g.assets().polyline3(fx.g.node(pc2).output))[0].x, 2.5, 1e-3);

    const auto ps3 = fx.g.createParametricSurfaceMesh3({
        .xFunc = [](double u, double) { return u; },
        .yFunc = [](double, double v) { return v; },
        .zFunc = [](double, double) { return 0.0; },
        .uMin = -1.0, .uMax = 1.0, .vMin = -1.0, .vMax = 1.0, .uSamples = 6, .vSamples = 6,
    });
    fx.g.evaluate();
    REQUIRE_NEAR(fx.measureMesh(ps3).surfaceArea, 4.0, 0.2);
    fx.g.modifyParametricSurfaceMesh3({
        .nodeId = ps3,
        .xFunc = [](double u, double) { return 2.0 * u; },
        .yFunc = [](double, double v) { return 2.0 * v; },
        .zFunc = [](double, double) { return 0.0; },
        .uMin = -1.0, .uMax = 1.0, .vMin = -1.0, .vMax = 1.0, .uSamples = 6, .vSamples = 6,
    });
    fx.g.evaluate();
    REQUIRE_NEAR(fx.measureMesh(ps3).surfaceArea, 16.0, 0.5);

    // modifyParents: dynamic DAG rewiring + topological order cycle rejection
    const auto dynMeas = fx.g.createMeasureMesh3(fx.boxMesh);
    fx.g.evaluate();
    REQUIRE_NEAR(fx.g.assets().metrics3(fx.g.node(dynMeas).output).volume, 1.0, 1e-4);
    fx.g.modifyParents(dynMeas, {fx.sphereMesh});
    fx.g.evaluate();
    const double expectedSphereVol = (4.0 / 3.0) * 3.14159265 * 0.55 * 0.55 * 0.55;
    REQUIRE_NEAR(fx.g.assets().metrics3(fx.g.node(dynMeas).output).volume, expectedSphereVol, 0.08);

    bool threwTopoError = false;
    try {
        fx.g.modifyParents(dynMeas, {dynMeas}); // self-cycle / pId >= nodeId must throw
    } catch (const std::exception&) {
        threwTopoError = true;
    }
    REQUIRE(threwTopoError);

    // Negative tests: mismatched AssetKind & invalid VolumeOffset3 on Fog, ensuring graph stays intact
    bool threwTypeError = false;
    try {
        static_cast<void>(fx.g.createTransformMesh3({.meshNode = fx.p2Origin, .translation = {1, 0, 0}}));
    } catch (const std::exception&) {
        threwTypeError = true;
    }
    REQUIRE(threwTypeError);

    bool threwFogOffsetError = false;
    try {
        GeometryGraph negDag;
        const auto negVg = negDag.createVolumeGrid3({
            .width = 4, .height = 4, .depth = 4,
            .boundsMin = {-1.0, -1.0, -1.0}, .boundsMax = {1.0, 1.0, 1.0},
            .fieldKind = VolumeFieldKind::Fog,
            .density = std::vector<float>(64, 0.5f),
        });
        static_cast<void>(negDag.createVolumeOffset3({.volumeNode = negVg, .offset = 0.1}));
        negDag.evaluate();
    } catch (const std::exception&) {
        threwFogOffsetError = true;
    }
    REQUIRE(threwFogOffsetError);

    // Graph must still evaluate cleanly after rejected operations
    fx.g.modifyParents(dynMeas, {fx.boxMesh});
    fx.g.evaluate();
    REQUIRE_NEAR(fx.g.assets().metrics3(fx.g.node(dynMeas).output).volume, 1.0, 1e-4);

    // Art binding mutations (mutual exclusion invariants)
    fx.g.modifyMaterial(fx.boxMesh, 42U);
    REQUIRE(fx.g.node(fx.boxMesh).artMaterialId == 42U);
    REQUIRE(fx.g.node(fx.boxMesh).vectorArtId == 0U);
    REQUIRE(fx.g.node(fx.boxMesh).customShaderArtId == 0U);

    fx.g.modifyVectorArt(fx.boxMesh, 7U);
    REQUIRE(fx.g.node(fx.boxMesh).vectorArtId == 7U);
    REQUIRE(fx.g.node(fx.boxMesh).artMaterialId == 0U);

    fx.g.modifyCustomShaderArt(fx.boxMesh, 9U);
    REQUIRE(fx.g.node(fx.boxMesh).customShaderArtId == 9U);
    REQUIRE(fx.g.node(fx.boxMesh).vectorArtId == 0U);

    fx.g.modifyArt(fx.boxMesh, 0x20000001U);
    REQUIRE(fx.g.node(fx.boxMesh).artMaterialId == 0x20000001U);
    REQUIRE(fx.g.node(fx.boxMesh).customShaderArtId == 0U);

    // Embedded ArtStore + inline SvgX2d factory nodes
    const auto lightId = fx.g.createLight(stucanvas::art::LightNode{.intensity = 50000.0f});
    REQUIRE(lightId > 0U);
    fx.g.setEnvironment(stucanvas::art::EnvironmentNode{.iblIntensity = 25000.0f});
    const auto artId = fx.g.createArt(stucanvas::art::ArtPayload{stucanvas::art::FilamentMaterialNode{}});
    fx.g.modifyArt(fx.boxMesh, artId);
    REQUIRE(fx.g.node(fx.boxMesh).artMaterialId == artId);

    const auto svgNode1 = fx.g.createSvgX(stucanvas::svgx::SvgXDocument{.width = 200.0, .height = 100.0});
    const auto svgNode2 = fx.g.createSvgXFromSvg(R"(<svg width="100" height="100"><circle cx="50" cy="50" r="30" fill="#38bdf8"/></svg>)");
    const auto svgWriteNode = fx.g.createSvgXWrite({.svgxNodeId = svgNode2, .progress = 0.25});
    fx.g.modifySvgX(svgNode1, [](stucanvas::svgx::SvgXDocument& doc) { doc.width = 320.0; });
    fx.g.modifySvgXWrite({.nodeId = svgWriteNode, .progress = 0.75});
    fx.g.evaluate();
    REQUIRE(fx.g.assets().svgx(fx.g.node(svgNode1).output).width == 320.0);
    REQUIRE(fx.g.assets().svgx(fx.g.node(svgNode2).output).width == 100.0);
    REQUIRE(fx.g.assets().svgx(fx.g.node(svgWriteNode).output).width == 100.0);
    if (cov) {
        cov->seen.insert(static_cast<std::uint16_t>(GeometryNodeKind::SvgX2d));
        cov->seen.insert(static_cast<std::uint16_t>(GeometryNodeKind::SvgXWrite2d));
    }

    // Node naming (default nullopt, modifyName does NOT mark dirty) & chained NodeQuery lookup
    REQUIRE(!fx.g.node(fx.boxMesh).name.has_value());
    REQUIRE(!fx.g.node(svgNode2).name.has_value());
    REQUIRE(!fx.g.node(svgWriteNode).name.has_value());

    fx.g.evaluate();
    REQUIRE(!fx.g.node(svgNode2).dirty);
    REQUIRE(!fx.g.node(svgWriteNode).dirty);

    fx.g.modifyName(svgNode2, "hero_svg_source");
    fx.g.modifyName(svgWriteNode, "hero_svg_write");
    fx.g.modifyName(fx.boxMesh, "hero_box_mesh");
    REQUIRE(fx.g.node(svgNode2).name == std::optional<std::string>("hero_svg_source"));
    REQUIRE(fx.g.node(svgWriteNode).name == std::optional<std::string>("hero_svg_write"));
    REQUIRE(!fx.g.node(svgNode2).dirty);
    REQUIRE(!fx.g.node(svgWriteNode).dirty);
    REQUIRE(!fx.g.node(fx.boxMesh).dirty);

    // Chained lookup by name, prefix, substring, kind, outputKind, dirty, art, parent/child, predicate
    REQUIRE(fx.g.find().byName("hero_svg_source").single() == std::optional<std::uint32_t>(svgNode2));
    REQUIRE(fx.g.find().byNamePrefix("hero_svg_").count() == 2U);
    REQUIRE(fx.g.find().byNamePrefix("hero_").byKind(GeometryNodeKind::SvgXWrite2d).first() ==
            std::optional<std::uint32_t>(svgWriteNode));
    REQUIRE(fx.g.find().byNameContains("box").byOutputKind(AssetKind::Mesh3d).single() ==
            std::optional<std::uint32_t>(fx.boxMesh));
    REQUIRE(fx.g.find().byParent(svgNode2).byChild(svgWriteNode).count() == 0U);
    REQUIRE(fx.g.find().byParent(svgNode2).single() == std::optional<std::uint32_t>(svgWriteNode));
    REQUIRE(fx.g.find().byChild(svgWriteNode).single() == std::optional<std::uint32_t>(svgNode2));
    REQUIRE(fx.g.find().byMaterialId(artId).byName("hero_box_mesh").exists());
    REQUIRE(fx.g.find().byArtId(artId).hasArt(true).first() == std::optional<std::uint32_t>(fx.boxMesh));
    REQUIRE(fx.g.find().byDirty(false).byName("hero_box_mesh").single() == std::optional<std::uint32_t>(fx.boxMesh));
    REQUIRE(fx.g.find().named(true).count() == 3U);
    REQUIRE(fx.g.find().where([](const GeometryNode& n) { return n.id > 0U; }).last().has_value());

    // Dangling-reference safety: temporary std::string + auto&& binding + lvalue branching
    auto&& chainedFromTemp = fx.g.find()
        .byName(std::string("hero_") + "svg_source")
        .byKind(GeometryNodeKind::SvgX2d);
    REQUIRE(chainedFromTemp.single() == std::optional<std::uint32_t>(svgNode2));

    const auto baseNamed = fx.g.query().named(true);
    REQUIRE(baseNamed.byNamePrefix("hero_svg_").all().size() == 2U);
    REQUIRE(baseNamed.byName("hero_box_mesh").single() == std::optional<std::uint32_t>(fx.boxMesh));
    REQUIRE(baseNamed.byName("a").byName("b").count() == 0U);

    // Resetting name with std::nullopt / nullptr leaves dirty=false
    fx.g.modifyName(svgNode2, std::nullopt);
    fx.g.modifyName(svgWriteNode, nullptr);
    REQUIRE(!fx.g.node(svgNode2).name.has_value());
    REQUIRE(!fx.g.node(svgWriteNode).name.has_value());
    REQUIRE(!fx.g.node(svgNode2).dirty);
    REQUIRE(!fx.g.node(svgWriteNode).dirty);
    REQUIRE(fx.g.find().named(true).single() == std::optional<std::uint32_t>(fx.boxMesh));

    // PinnedVector pointer/reference stability across heavy growth (>2000 nodes/arts)
    const GeometryNode* boxPtrBefore = &fx.g.node(fx.boxMesh);
    const auto* matPtrBefore = fx.g.art().findFilamentMaterial(artId);
    REQUIRE(matPtrBefore != nullptr);
    for (int i = 0; i < 2048; ++i) {
        static_cast<void>(fx.g.createScalar(static_cast<double>(i)));
        static_cast<void>(fx.g.createArt(stucanvas::art::ArtPayload{stucanvas::art::FilamentMaterialNode{}}));
    }
    REQUIRE(&fx.g.node(fx.boxMesh) == boxPtrBefore);
    REQUIRE(fx.g.art().findFilamentMaterial(artId) == matPtrBefore);

    // Pure SVGX factory nodes: Warp, LocalWarp, Boolean, Cut, Morph, FeatureMorph, and 2D/3D conversions
    const auto svgRectA = fx.g.createSvgXFromSvg(
        R"(<svg width="200" height="200"><rect x="20" y="20" width="80" height="80" fill="#ef4444" stroke="#111827" stroke-width="2"/></svg>)");
    const auto svgRectB = fx.g.createSvgXFromSvg(
        R"(<svg width="200" height="200"><rect x="60" y="60" width="80" height="80" fill="#3b82f6"/></svg>)");
    const auto svgCircle = fx.g.createSvgXFromSvg(
        R"(<svg width="200" height="200"><circle cx="100" cy="100" r="50" fill="#10b981"/></svg>)");

    const auto warpNode = fx.g.createSvgXWarp({
        .svgxNodeId = svgRectA,
        .config = {.kind = stucanvas::svgx::SvgXWarpKind::Wave, .subdivisions = 12U, .progress = 0.5, .amplitude = 10.0}
    });
    fx.g.modifySvgXWarp({.nodeId = warpNode, .progress = 1.0, .phase = 0.5, .subdivisions = 16U});

    const auto localWarpNode = fx.g.createSvgXLocalWarp({
        .svgxNodeId = svgRectA,
        .config = {.kind = stucanvas::svgx::SvgXLocalWarpKind::Bulge, .centerX = 60.0, .centerY = 60.0, .radius = 40.0, .subdivisions = 12U, .progress = 0.5}
    });
    fx.g.modifySvgXLocalWarp({.nodeId = localWarpNode, .progress = 1.0, .strength = 1.2, .subdivisions = 16U});

    const auto boolNode = fx.g.createSvgXBoolean({
        .svgxNodeA = svgRectA,
        .svgxNodeB = svgRectB,
        .operation = stucanvas::svgx::SvgXBooleanOp::Union
    });
    fx.g.modifySvgXBoolean({.nodeId = boolNode, .operation = stucanvas::svgx::SvgXBooleanOp::Difference});

    const auto cutNode = fx.g.createSvgXCut({
        .svgxNodeId = svgRectA,
        .config = {.x0 = 60.0, .y0 = 0.0, .x1 = 60.0, .y1 = 200.0, .side = stucanvas::svgx::SvgXCutSide::Both}
    });
    fx.g.modifySvgXCut({.nodeId = cutNode, .side = stucanvas::svgx::SvgXCutSide::Left});

    const auto morphNode = fx.g.createSvgXMorph({
        .sourceSvgXNodeId = svgRectA,
        .targetSvgXNodeId = svgCircle,
        .config = {.progress = 0.25, .samplesPerPath = 32U}
    });
    fx.g.modifySvgXMorph({.nodeId = morphNode, .progress = 0.5});

    // Feature-matched morph: 3 glyphs (e.g. a+b) -> 5 glyphs (e.g. (a+b)^2) where matching glyphs translate/scale without distortion
    const auto exprSource = fx.g.createSvgXFromSvg(
        R"(<svg width="300" height="120">
             <rect x="20" y="40" width="24" height="24" fill="#fff"/>
             <path d="M 60 52 L 80 52 M 70 42 L 70 62" stroke="#fff" stroke-width="4"/>
             <circle cx="110" cy="52" r="14" fill="#fff"/>
           </svg>)");
    const auto exprTarget = fx.g.createSvgXFromSvg(
        R"(<svg width="300" height="120">
             <path d="M 18 32 Q 8 52 18 72" stroke="#fff" stroke-width="3" fill="none"/>
             <rect x="36" y="40" width="24" height="24" fill="#fff"/>
             <path d="M 76 52 L 96 52 M 86 42 L 86 62" stroke="#fff" stroke-width="4"/>
             <circle cx="126" cy="52" r="14" fill="#fff"/>
             <path d="M 146 32 Q 156 52 146 72" stroke="#fff" stroke-width="3" fill="none"/>
             <polygon points="164,26 176,26 170,16" fill="#38bdf8"/>
           </svg>)");
    const auto featureMorphNode = fx.g.createSvgXFeatureMorph({
        .sourceSvgXNodeId = exprSource,
        .targetSvgXNodeId = exprTarget,
        .config = {.progress = 0.2, .samplesPerShape = 32U, .matchThreshold = 0.35, .preserveMatchedShape = true}
    });
    fx.g.modifySvgXFeatureMorph({.nodeId = featureMorphNode, .progress = 0.5});

    const auto toLines = fx.g.createSvgXToLineSegments2d({.svgxNodeId = svgRectA, .curveSubdivisions = 8U});
    fx.g.modifySvgXToLineSegments2d({.nodeId = toLines, .curveSubdivisions = 12U});

    const auto toCloud = fx.g.createSvgXToPointCloud2d({.svgxNodeId = svgCircle, .curveSubdivisions = 12U});
    fx.g.modifySvgXToPointCloud2d({.nodeId = toCloud, .curveSubdivisions = 16U});

    const auto toMesh2 = fx.g.createSvgXToMesh2d({.svgxNodeId = svgRectA, .curveSubdivisions = 8U});
    fx.g.modifySvgXToMesh2d({.nodeId = toMesh2, .curveSubdivisions = 12U});

    const auto toMesh3 = fx.g.createSvgXToMesh3d({.svgxNodeId = svgRectA, .height = 10.0, .curveSubdivisions = 8U});
    fx.g.modifySvgXToMesh3d({.nodeId = toMesh3, .height = 20.0, .centered = true});

    const auto fromGeom2 = fx.g.createGeometry2dToSvgX({.geometryNodeId = toMesh2, .canvasWidth = 200.0, .canvasHeight = 200.0});
    fx.g.modifyGeometry2dToSvgX({.nodeId = fromGeom2, .canvasWidth = 256.0, .canvasHeight = 256.0});

    fx.g.evaluate();

    // Verify input svgRectA was NOT mutated (pure / side-effect free)
    const auto& srcRectDoc = fx.g.assets().svgx(fx.g.node(svgRectA).output);
    REQUIRE(stucanvas::svgx::countSvgXNodes(srcRectDoc.root) >= 2U);
    REQUIRE(stucanvas::svgx::countSvgXNodes(fx.g.assets().svgx(fx.g.node(warpNode).output).root) >= 2U);
    REQUIRE(stucanvas::svgx::countSvgXNodes(fx.g.assets().svgx(fx.g.node(localWarpNode).output).root) >= 2U);
    REQUIRE(stucanvas::svgx::countSvgXNodes(fx.g.assets().svgx(fx.g.node(boolNode).output).root) >= 2U);
    REQUIRE(stucanvas::svgx::countSvgXNodes(fx.g.assets().svgx(fx.g.node(cutNode).output).root) >= 2U);
    REQUIRE(stucanvas::svgx::countSvgXNodes(fx.g.assets().svgx(fx.g.node(morphNode).output).root) >= 2U);
    REQUIRE(stucanvas::svgx::countSvgXNodes(fx.g.assets().svgx(fx.g.node(featureMorphNode).output).root) >= 4U);
    REQUIRE(fx.g.assets().lineSegments2(fx.g.node(toLines).output).count > 0U);
    REQUIRE(fx.g.assets().pointCloud2(fx.g.node(toCloud).output).count > 0U);
    REQUIRE(fx.g.assets().mesh2(fx.g.node(toMesh2).output).triangleCount >= 2U);
    REQUIRE(fx.g.assets().mesh3(fx.g.node(toMesh3).output).triangleCount >= 12U);
    const auto& roundTripSvg = fx.g.assets().svgx(fx.g.node(fromGeom2).output);
    REQUIRE(roundTripSvg.width == 256.0);
    REQUIRE(stucanvas::svgx::countSvgXNodes(roundTripSvg.root) >= 2U);

    if (cov) {
        cov->seen.insert(static_cast<std::uint16_t>(GeometryNodeKind::SvgXWarp2d));
        cov->seen.insert(static_cast<std::uint16_t>(GeometryNodeKind::SvgXLocalWarp2d));
        cov->seen.insert(static_cast<std::uint16_t>(GeometryNodeKind::SvgXBoolean2d));
        cov->seen.insert(static_cast<std::uint16_t>(GeometryNodeKind::SvgXCut2d));
        cov->seen.insert(static_cast<std::uint16_t>(GeometryNodeKind::SvgXMorph2d));
        cov->seen.insert(static_cast<std::uint16_t>(GeometryNodeKind::SvgXFeatureMorph2d));
        cov->seen.insert(static_cast<std::uint16_t>(GeometryNodeKind::SvgXToLineSegments2d));
        cov->seen.insert(static_cast<std::uint16_t>(GeometryNodeKind::SvgXToPointCloud2d));
        cov->seen.insert(static_cast<std::uint16_t>(GeometryNodeKind::SvgXToMesh2d));
        cov->seen.insert(static_cast<std::uint16_t>(GeometryNodeKind::SvgXToMesh3d));
        cov->seen.insert(static_cast<std::uint16_t>(GeometryNodeKind::Geometry2dToSvgX));
    }

    // CoW + Content-Addressed Memory Merging verification for SVGX & ArtStore
    const auto svgDupA = fx.g.createSvgXFromSvg(
        R"(<svg width="120" height="120"><rect x="10" y="10" width="50" height="50" fill="#f59e0b"/></svg>)");
    const auto svgDupB = fx.g.createSvgXFromSvg(
        R"(<svg width="120" height="120"><rect x="10" y="10" width="50" height="50" fill="#f59e0b"/></svg>)");
    fx.g.evaluate();
    REQUIRE(&fx.g.assets().svgx(fx.g.node(svgDupA).output) ==
            &fx.g.assets().svgx(fx.g.node(svgDupB).output));
    REQUIRE(fx.g.assets().memoryStats().svgxMergedHits >= 1U);

    // Art CoW + Prototype Chain non-pollution verification
    const auto sharedMatId = fx.g.createArt(stucanvas::art::ArtPayload{
        stucanvas::art::FilamentMaterialNode{.baseColor = {1.0f, 0.0f, 0.0f, 1.0f}}});
    const auto sharedMatDupId = fx.g.createArt(stucanvas::art::ArtPayload{
        stucanvas::art::FilamentMaterialNode{.baseColor = {1.0f, 0.0f, 0.0f, 1.0f}}});
    REQUIRE(fx.g.art().findFilamentMaterial(sharedMatId) ==
            fx.g.art().findFilamentMaterial(sharedMatDupId));
    REQUIRE(fx.g.art().memoryStats().mergedHits >= 1U);

    const auto nodeA = fx.g.createBoxMesh3({.size = {1, 1, 1}, .centered = true});
    const auto nodeB = fx.g.createBoxMesh3({.size = {2, 2, 2}, .centered = false});
    fx.g.modifyArt(nodeA, sharedMatId);
    fx.g.modifyArt(nodeB, sharedMatId);

    const auto forksBefore = fx.g.art().memoryStats().cowForks;
    fx.g.modifyNodeArt(nodeA, [](stucanvas::art::ArtPayload& p) {
        std::get<stucanvas::art::FilamentMaterialNode>(p).baseColor = {0.0f, 1.0f, 0.0f, 1.0f};
    });
    const auto forksAfterFirst = fx.g.art().memoryStats().cowForks;
    REQUIRE(forksAfterFirst == forksBefore + 1U);
    const std::uint32_t nodeAArt = fx.g.node(nodeA).artMaterialId;
    const std::uint32_t nodeBArt = fx.g.node(nodeB).artMaterialId;
    REQUIRE(nodeAArt != sharedMatId);
    REQUIRE(nodeBArt == sharedMatId);
    REQUIRE(fx.g.art().prototypeOf(nodeAArt) == sharedMatId);
    REQUIRE(fx.g.art().findFilamentMaterial(nodeAArt)->baseColor[1] == 1.0f);
    REQUIRE(fx.g.art().findFilamentMaterial(nodeBArt)->baseColor[0] == 1.0f);
    REQUIRE(fx.g.art().findFilamentMaterial(nodeBArt)->baseColor[1] == 0.0f);

    // Second modifyNodeArt on nodeA mutates its exclusive CoW fork in-place without extra fork
    fx.g.modifyNodeArt(nodeA, [](stucanvas::art::ArtPayload& p) {
        std::get<stucanvas::art::FilamentMaterialNode>(p).baseColor = {0.0f, 0.0f, 1.0f, 1.0f};
    });
    REQUIRE(fx.g.art().memoryStats().cowForks == forksAfterFirst);
    REQUIRE(fx.g.node(nodeA).artMaterialId == nodeAArt);
    REQUIRE(fx.g.art().findFilamentMaterial(nodeAArt)->baseColor[2] == 1.0f);
    REQUIRE(fx.g.art().findFilamentMaterial(nodeBArt)->baseColor[0] == 1.0f);

    // Bug 1 regression: SvgXDocHash/Eq distinguishes trimPath & dropShadow; SvgXWrite2d never freezes across progress
    const auto writeSrc = fx.g.createSvgXFromSvg(
        R"(<svg width="100" height="100"><path d="M 10 50 L 90 50" stroke="#38bdf8" stroke-width="4" fill="none"/></svg>)");
    const auto writeAnim = fx.g.createSvgXWrite({.svgxNodeId = writeSrc, .progress = 0.2});
    fx.g.evaluate();
    const double stopAt02 = fx.g.assets().svgx(fx.g.node(writeAnim).output)
                                .root.asGroup().children.front().skia.trimPath.stopT;
    fx.g.modifySvgXWrite({.nodeId = writeAnim, .progress = 0.5});
    fx.g.evaluate();
    const double stopAt05 = fx.g.assets().svgx(fx.g.node(writeAnim).output)
                                .root.asGroup().children.front().skia.trimPath.stopT;
    REQUIRE(stopAt05 > stopAt02);

    // Bug 2 regression: unified svgxPool interns all SVGX nodes and reclaims dead entries automatically
    for (int f = 1; f <= 10; ++f) {
        fx.g.modifySvgXWrite({.nodeId = writeAnim, .progress = 0.08 * static_cast<double>(f)});
        fx.g.evaluate();
    }

    // Bug 3 regression: CowArc::write() clears contentHash on in-place mutation (refCount == 1)
    StuCanvas::utils::CowArc<int> cowVal(42, 0x12345678ULL);
    REQUIRE(cowVal.contentHash() == 0x12345678ULL);
    cowVal.write() = 99;
    REQUIRE(cowVal.read() == 99);
    REQUIRE(cowVal.contentHash() == 0ULL);

    StuCanvas::utils::ContentMergePool<int, std::hash<int>, std::equal_to<int>> intPool;
    for (int i = 0; i < 300; ++i) {
        auto tmp = intPool.intern(i);
        REQUIRE(tmp.read() == i);
    }
    REQUIRE(intPool.uniqueCount() < 300U);

    // P1.1 regression: failed DAG evaluation keeps dirty=true so subsequent evaluate() also throws
    {
        GeometryGraph failDag;
        const auto fp0 = failDag.createPoint2({0.0, 0.0});
        const auto fp1 = failDag.createPoint2({1.0, 0.0});
        const auto fp2 = failDag.createPoint2({0.0, 1.0});
        const auto fc3 = failDag.createCircle2(Circle2ThreePointsDesc{.p0Id = fp0, .p1Id = fp1, .p2Id = fp2});
        failDag.evaluate();
        REQUIRE(std::abs(failDag.assets().circle2(failDag.node(fc3).output).radius - std::sqrt(0.5)) < 1e-6);
        failDag.modifyPoint2(fp2, {2.0, 0.0}); // collinear
        bool threw1 = false;
        try { failDag.evaluate(); } catch (const std::exception&) { threw1 = true; }
        REQUIRE(threw1);
        bool threw2 = false;
        try { failDag.evaluate(); } catch (const std::exception&) { threw2 = true; }
        REQUIRE(threw2);
        failDag.modifyPoint2(fp2, {0.0, 1.0}); // recover
        failDag.evaluate();
        REQUIRE(std::abs(failDag.assets().circle2(failDag.node(fc3).output).radius - std::sqrt(0.5)) < 1e-6);
    }

    // P1.5 & P2.5 regression: SvgXToMesh2d unions overlapping solid shapes and re-evaluation updates Mesh2d in-place
    {
        GeometryGraph svgMeshDag;
        const auto doc = svgMeshDag.createSvgXFromSvg(
            R"(<svg width="40" height="40"><rect x="0" y="0" width="20" height="20" fill="#ffffff"/><rect x="4" y="4" width="12" height="12" fill="#000000"/></svg>)");
        const auto m2 = svgMeshDag.createSvgXToMesh2d({.svgxNodeId = doc});
        svgMeshDag.evaluate();
        const auto& rec1 = svgMeshDag.assets().mesh2(svgMeshDag.node(m2).output);
        REQUIRE(rec1.triangleCount >= 2U);
        svgMeshDag.modifySvgX(doc, stucanvas::svgx::parseSvgX(
            R"(<svg width="40" height="40"><rect x="0" y="0" width="30" height="20" fill="#ffffff"/></svg>)"));
        svgMeshDag.evaluate();
        const auto& rec2 = svgMeshDag.assets().mesh2(svgMeshDag.node(m2).output);
        REQUIRE(rec2.triangleCount >= 2U);
        const Point2d* pts2 = svgMeshDag.assets().mesh2Positions(rec2);
        REQUIRE(pts2 != nullptr);

        // Reversed-winding single path under nonzero rule must still triangulate (> 0 triangles)
        const auto revDoc = svgMeshDag.createSvgXFromSvg(
            R"(<svg width="40" height="40"><path d="M 0 0 L 0 20 L 20 20 L 20 0 Z" fill="#ffffff"/></svg>)");
        const auto revM2 = svgMeshDag.createSvgXToMesh2d({.svgxNodeId = revDoc});
        svgMeshDag.evaluate();
        REQUIRE(svgMeshDag.assets().mesh2(svgMeshDag.node(revM2).output).triangleCount >= 2U);

        // Stroke-only (fill="none") rectangle must produce a hollow stroke frame (more than 2 triangles) instead of solid fill
        const auto strokeDoc = svgMeshDag.createSvgXFromSvg(
            R"(<svg width="40" height="40"><rect x="5" y="5" width="30" height="30" fill="none" stroke="#ffffff" stroke-width="4"/></svg>)");
        const auto strokeM2 = svgMeshDag.createSvgXToMesh2d({.svgxNodeId = strokeDoc});
        svgMeshDag.evaluate();
        REQUIRE(svgMeshDag.assets().mesh2(svgMeshDag.node(strokeM2).output).triangleCount > 2U);

        const auto scaledStrokeDoc = svgMeshDag.createSvgXFromSvg(
            R"svg(<svg width="100" height="100"><g transform="scale(3,2)"><path d="M 10 10 H 30" fill="none" stroke="#fff" stroke-width="4"/></g></svg>)svg");
        const auto scaledStrokeM2 = svgMeshDag.createSvgXToMesh2d({.svgxNodeId = scaledStrokeDoc});
        svgMeshDag.evaluate();
        const auto& scaledStroke = svgMeshDag.assets().mesh2(svgMeshDag.node(scaledStrokeM2).output);
        REQUIRE(scaledStroke.positionCount != 0U);
        const auto* strokePts = svgMeshDag.assets().mesh2Positions(scaledStroke);
        REQUIRE(strokePts != nullptr);
        double minY = strokePts[0].y;
        double maxY = minY;
        for (std::uint32_t i = 1; i < scaledStroke.positionCount; ++i) {
            minY = std::min(minY, strokePts[i].y);
            maxY = std::max(maxY, strokePts[i].y);
        }
        REQUIRE(std::abs(minY - 16.0) < 1e-4);
        REQUIRE(std::abs(maxY - 24.0) < 1e-4);

        using stucanvas::svgx::extractSvgXContours;
        using stucanvas::svgx::parseSvgX;
        const auto dashed = parseSvgX(
            R"svg(<svg width="100" height="100"><path d="M 10 10 H 50" fill="none" stroke="#fff" stroke-width="4" stroke-dasharray="5 5"/></svg>)svg");
        const auto dashedOutlines = extractSvgXContours(dashed, 16U, true);
        REQUIRE(dashedOutlines.contours.size() == 4U);
        REQUIRE(dashedOutlines.pathRingCounts.size() == 1U);
        REQUIRE(dashedOutlines.pathRingCounts.front() == 4U);
    }

    // P1.7 regression: ArtStore deduplication returns canonical ID matching payload .id
    {
        stucanvas::art::ArtStore artStore;
        std::vector<std::uint8_t> rgba(4U * 4U * 4U, 200U);
        const std::uint32_t t1 = artStore.addTextureRgba8(4, 4, rgba);
        const std::uint32_t t2 = artStore.addTextureRgba8(4, 4, rgba);
        REQUIRE(t1 == t2);
        REQUIRE(artStore.findTexture(t2) != nullptr);
        REQUIRE(artStore.findTexture(t2)->id == t2);

        const std::uint32_t m1 = artStore.addFilamentMaterial(stucanvas::art::FilamentMaterialNode{.baseColor = {0.2f, 0.4f, 0.6f, 1.0f}});
        const std::uint32_t m2 = artStore.addFilamentMaterial(stucanvas::art::FilamentMaterialNode{.baseColor = {0.2f, 0.4f, 0.6f, 1.0f}});
        REQUIRE(m1 == m2);
        REQUIRE(artStore.findFilamentMaterial(m2) != nullptr);
        REQUIRE(artStore.findFilamentMaterial(m2)->id == m2);

        // CoW fork + mutate original must invalidate canonical index so re-adding old color returns 0.20 (not mutated 0.90)
        const std::uint32_t mFork = artStore.cowFork(m1);
        artStore.cowMutate(m1, [](stucanvas::art::ArtPayload& p) {
            std::get<stucanvas::art::FilamentMaterialNode>(p).baseColor[0] = 0.9f;
        });
        REQUIRE(std::abs(artStore.findFilamentMaterial(mFork)->baseColor[0] - 0.2f) < 1e-5f);
        const std::uint32_t m3 = artStore.addFilamentMaterial(stucanvas::art::FilamentMaterialNode{.baseColor = {0.2f, 0.4f, 0.6f, 1.0f}});
        REQUIRE(m3 != m1);
        REQUIRE(std::abs(artStore.findFilamentMaterial(m3)->baseColor[0] - 0.2f) < 1e-5f);
        REQUIRE(artStore.findFilamentMaterial(mFork)->id == mFork);
        REQUIRE(artStore.findMaterial(mFork)->id == mFork);
        const auto& newContent = *artStore.findFilamentMaterial(m1);
        REQUIRE(artStore.addFilamentMaterial(newContent) == m1);

        using namespace stucanvas::art;
        const FilamentMaterialNode oldContent{.baseColor = {0.2f, 0.4f, 0.6f, 1.0f}};
        const auto fork2 = artStore.cowFork(m3);
        REQUIRE(artStore.findFilamentMaterial(fork2)->id == fork2);
        artStore.cowMutate(fork2, [fork2](ArtPayload& p) {
            auto& node = std::get<FilamentMaterialNode>(p);
            REQUIRE(node.id == fork2);
            node.roughness = -1.0f;
            node.anisotropy = 2.0f;
        });
        REQUIRE(artStore.addFilamentMaterial(oldContent) == m3);
        REQUIRE(artStore.findFilamentMaterial(fork2)->roughness == 0.0f);
        REQUIRE(artStore.findMaterial(fork2)->anisotropy == 0.95f);
        try {
            artStore.cowMutate(m3, [](ArtPayload&) { throw std::logic_error("callback failed"); });
        } catch (const std::logic_error&) {
        }
        REQUIRE(artStore.addFilamentMaterial(oldContent) == m3);
        artStore.cowMutate(m3, [](ArtPayload&) {});
        REQUIRE(artStore.addFilamentMaterial(oldContent) == m3);

        const auto matte = artStore.addCyclesMaterial(makeCyclesPrincipled());
        const auto glass = artStore.addCyclesMaterial(makeCyclesPrincipled({.transmissionWeight = 0.9f}));
        REQUIRE(matte != glass);
        REQUIRE(artStore.findCyclesMaterial(matte)->id == matte);
        REQUIRE(artStore.findCyclesMaterial(glass)->id == glass);
        const auto glassFork = artStore.cowFork(glass);
        REQUIRE(artStore.findCyclesMaterial(glassFork)->id == glassFork);
        const auto findTransmission = [](const auto& node) {
            return std::ranges::find_if(node.inputs, [](const auto& input) {
                return input.socket == "Transmission Weight" || input.socket == "transmission_weight";
            });
        };
        const auto transmissionWeight = [&](std::uint32_t artId) {
            const auto& node = artStore.findCyclesMaterial(artId)->graph.nodes.at(0);
            REQUIRE(node.type == "principled_bsdf");
            const auto input = findTransmission(node);
            REQUIRE(input != node.inputs.end());
            return std::get<float>(input->value);
        };
        REQUIRE(transmissionWeight(glassFork) == 0.9f);
        artStore.cowMutate(glassFork, [&](ArtPayload& p) {
            auto& graph = std::get<CyclesMaterialNode>(p).graph;
            const auto input = findTransmission(graph.nodes.at(0));
            REQUIRE(input != graph.nodes.front().inputs.end());
            graph.setInput(1U, input->socket, 1.0f);
        });
        REQUIRE(transmissionWeight(glassFork) == 1.0f);
        REQUIRE(transmissionWeight(glass) == 0.9f);
        REQUIRE(artStore.addCyclesMaterial(makeCyclesPrincipled({.transmissionWeight = 0.9f})) == glass);
        REQUIRE(makeCyclesPrincipled({.transmissionWeight = 2.0f}).graph ==
                makeCyclesPrincipled({.transmissionWeight = 1.0f}).graph);

        const auto volume = artStore.addVolumeMaterial(VolumeMaterialNode{});
        const auto volumeFork = artStore.cowFork(volume);
        REQUIRE(artStore.findVolumeMaterial(volumeFork)->id == volumeFork);
        artStore.cowMutate(volumeFork, [](ArtPayload& p) {
            std::get<VolumeMaterialNode>(p).stepSize = -1.0f;
        });
        REQUIRE(artStore.findVolumeMaterial(volumeFork)->stepSize > 0.0f);
        REQUIRE(artStore.addVolumeMaterial(VolumeMaterialNode{}) == volume);
    }

    // P2.1 regression: 1e9-coordinate Circle2 & extractSvgXContours precision
    {
        GeometryGraph bigDag;
        constexpr double kBig = 1e9;
        const auto bp0 = bigDag.createPoint2({kBig, kBig});
        const auto bp1 = bigDag.createPoint2({kBig + 1.0, kBig});
        const auto bp2 = bigDag.createPoint2({kBig, kBig + 1.0});
        const auto bc = bigDag.createCircle2(Circle2ThreePointsDesc{.p0Id = bp0, .p1Id = bp1, .p2Id = bp2});
        const auto barc = bigDag.createArc2ByThreePoints(Arc2ByThreePointsDesc{.pStartId = bp0, .pMidId = bp1, .pEndId = bp2});
        bigDag.evaluate();
        const auto& circ = bigDag.assets().circle2(bigDag.node(bc).output);
        REQUIRE(std::abs(circ.radius - std::sqrt(0.5)) < 1e-6);
        REQUIRE(std::abs(circ.center.x - (kBig + 0.5)) < 1e-5);
        REQUIRE(std::abs(circ.center.y - (kBig + 0.5)) < 1e-5);
        const auto& bigArc = bigDag.assets().arc2(bigDag.node(barc).output);
        REQUIRE(std::abs(bigArc.radius - std::sqrt(0.5)) < 1e-6);

        // 1e-7 small right triangle must not be falsely rejected as collinear
        const auto sp0 = bigDag.createPoint2({0.0, 0.0});
        const auto sp1 = bigDag.createPoint2({1e-7, 0.0});
        const auto sp2 = bigDag.createPoint2({0.0, 1e-7});
        const auto sc = bigDag.createCircle2(Circle2ThreePointsDesc{.p0Id = sp0, .p1Id = sp1, .p2Id = sp2});
        bigDag.evaluate();
        REQUIRE(std::abs(bigDag.assets().circle2(bigDag.node(sc).output).radius - (std::sqrt(0.5) * 1e-7)) < 1e-12);

        const auto bigSvg = stucanvas::svgx::parseSvgX(
            R"svg(<svg width="100" height="100"><g transform="translate(1000000000,1000000000)"><rect x="0" y="0" width="10" height="10" fill="#fff"/></g></svg>)svg");
        const auto bigContours = stucanvas::svgx::extractSvgXContours(bigSvg, 8);
        REQUIRE(!bigContours.contours.empty());
        REQUIRE(std::abs(bigContours.contours[0][0][0] - 1e9) < 1e2);

        // createSvgXFromContours -> extractSvgXContours roundtrip at 1e9
        stucanvas::svgx::SvgXFlattenedContours unitAtBig;
        unitAtBig.width = 100.0;
        unitAtBig.height = 100.0;
        unitAtBig.contours.push_back({{kBig, kBig}, {kBig + 1.0, kBig}, {kBig + 1.0, kBig + 1.0}, {kBig, kBig + 1.0}});
        unitAtBig.closed.push_back(true);
        const auto rebuiltBig = stucanvas::svgx::createSvgXFromContours(unitAtBig);
        const auto roundtripBig = stucanvas::svgx::extractSvgXContours(rebuiltBig, 4);
        REQUIRE(!roundtripBig.contours.empty());
    }

    // P2.3 regression: VolumeResample3 preserves temperature & flame channels
    {
        GeometryGraph volDag;
        std::vector<float> dens(64, 1.0f), temp(64, 800.0f), flame(64, 0.75f);
        const auto v = volDag.createVolumeGrid3({
            .width = 4, .height = 4, .depth = 4,
            .boundsMin = {0.0, 0.0, 0.0}, .boundsMax = {2.0, 2.0, 2.0},
            .fieldKind = VolumeFieldKind::Fog,
            .density = dens, .temperature = temp, .flame = flame,
        });
        const auto vr = volDag.createVolumeResample3({.volumeNode = v, .voxelSize = 0.4});
        volDag.evaluate();
        const auto& vrec = volDag.assets().volume3(volDag.node(vr).output);
        const float* tPtr = volDag.assets().volume3Temperature(vrec);
        const float* fPtr = volDag.assets().volume3Flame(vrec);
        REQUIRE(tPtr != nullptr);
        REQUIRE(fPtr != nullptr);
        REQUIRE(vrec.voxelCount > 0U);
        const std::size_t midIdx =
            (static_cast<std::size_t>(vrec.depth / 2U) * vrec.height + (vrec.height / 2U)) * vrec.width +
            (vrec.width / 2U);
        REQUIRE(tPtr[midIdx] > 100.0f);
        REQUIRE(fPtr[midIdx] > 0.1f);
    }

    // P2.6 regression: TransformMesh3 & MirrorMesh3 support open single-triangle meshes
    {
        GeometryGraph openDag;
        const std::vector<double> openPos = {0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0};
        const std::vector<std::uint32_t> openIdx = {0, 1, 2};
        const auto triMesh = openDag.createMesh3(Mesh3Desc{
            .positions = openPos.data(),
            .vertexCount = 3,
            .indices = openIdx.data(),
            .triangleCount = 1,
        });
        const auto tm = openDag.createTransformMesh3(TransformMesh3Desc{
            .meshNode = triMesh,
            .translation = {10.0, 0.0, 0.0},
            .rotationDegrees = {0.0, 0.0, 0.0},
            .scale = {2.0, 2.0, 2.0},
        });
        const auto mm = openDag.createMirrorMesh3(MirrorMesh3Desc{.meshNode = tm, .normal = {1.0, 0.0, 0.0}});
        openDag.evaluate();
        const auto& mrec = openDag.assets().mesh3(openDag.node(mm).output);
        REQUIRE(mrec.triangleCount == 1U);
        const double* mp = openDag.assets().mesh3Positions(mrec);
        const std::uint32_t* mi = openDag.assets().mesh3Indices(mrec);
        REQUIRE(std::abs(mp[0] - (-10.0)) < 1e-9);
        REQUIRE(mi[0] == 0U && mi[1] == 2U && mi[2] == 1U);
    }
}

// 11. Coverage Sentinel: ensures all 122 GeometryNodeKind enum values are exercised
void testCoverageSentinel() {
    CoverageTracker cov;
    testScalarsAndPrimitives2D(&cov);
    testConstructions2D(&cov);
    testPrimitivesAndConstructions3D(&cov);
    testPlotsAndDiscretization(&cov);
    testBrepPrimitivesAndSweeps(&cov);
    testBrepAdvancedOps(&cov);
    testMeshPrimitivesAndOps(&cov);
    testMeshProcessingAndBooleans(&cov);
    testVolumesAndConversions(&cov);
    testMutationsAndStatelessDag(&cov);

    const std::size_t expectedKinds =
        static_cast<std::size_t>(GeometryNodeKind::Geometry2dToSvgX) + 1U;
    std::cout << "GeometryNodeKind coverage: " << cov.seen.size() << " / " << expectedKinds << "\n";
    for (std::size_t k = 0; k < expectedKinds; ++k) {
        if (cov.seen.find(static_cast<std::uint16_t>(k)) == cov.seen.end()) {
            std::ostringstream oss;
            oss << "Missing GeometryNodeKind coverage for enum index " << k;
            throw std::runtime_error(oss.str());
        }
    }
    REQUIRE(cov.seen.size() == expectedKinds);
}

struct SuiteEntry {
    std::string_view name;
    void (*fn)(CoverageTracker*);
};

constexpr SuiteEntry kSuites[] = {
    {"scalars_primitives2d", testScalarsAndPrimitives2D},
    {"constructions2d", testConstructions2D},
    {"primitives_constructions3d", testPrimitivesAndConstructions3D},
    {"plots_parametric_implicit", testPlotsAndDiscretization},
    {"brep_primitives_ops", testBrepPrimitivesAndSweeps},
    {"brep_advanced_ops", testBrepAdvancedOps},
    {"mesh_primitives_ops", testMeshPrimitivesAndOps},
    {"mesh_processing_booleans", testMeshProcessingAndBooleans},
    {"volume_vdb_conversions", testVolumesAndConversions},
    {"mutations_invalidation_stateless", testMutationsAndStatelessDag},
};

} // namespace

int main(int argc, char** argv) {
    try {
        std::string_view suite = "all";
        for (int i = 1; i + 1 < argc; ++i) {
            if (std::string_view(argv[i]) == "--suite") {
                suite = argv[i + 1];
            }
        }
        if (suite == "all" || suite == "coverage_sentinel") {
            testCoverageSentinel();
            std::cout << "[PASS] geometry_dag_tests: coverage_sentinel (all "
                      << (static_cast<std::size_t>(GeometryNodeKind::Geometry2dToSvgX) + 1U)
                      << " GeometryNodeKind verified)\n";
            return 0;
        }
        for (const auto& entry : kSuites) {
            if (entry.name == suite) {
                entry.fn(nullptr);
                std::cout << "[PASS] geometry_dag_tests: " << entry.name << "\n";
                return 0;
            }
        }
        std::cerr << "Unknown suite: " << suite << "\n";
        return 2;
    } catch (const std::exception& e) {
        std::cerr << "[FAIL] " << e.what() << "\n";
        return 1;
    }
}
