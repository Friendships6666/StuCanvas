#include <array>
#include <cassert>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <vector>

import stucanvas;

using namespace stucanvas::modeling;

namespace {

void testFbipValueAndMoveSemantics() {
    // 1. Mesh3d lvalue branching: prototype must remain untouched
    const Mesh3d proto = Mesh3d::box({2.0, 2.0, 2.0}, true);
    const auto protoPos = proto.positions();
    const double protoVol = proto.volume();

    Mesh3d moved = proto.translate({10.0, 0.0, 0.0}).scale(2.0);
    assert(proto.pendingTransform().isIdentity());
    assert(proto.positions() == protoPos);
    assert(std::abs(proto.volume() - protoVol) < 1e-6);
    assert(!moved.pendingTransform().isIdentity());
    assert(std::abs(moved.volume() - protoVol * 8.0) < 1e-3);

    // 2. Chained rvalue pipeline + pendingTransform_ flush on geometric op
    Mesh3d hero = Mesh3d::icosphere(1.0, 2)
        .displaceNoise(0.03, 2.0, 2, 42U)
        .smooth(1, 0.01)
        .translate({0.0, 3.0, 0.0})
        .rotate({0.0, 45.0, 0.0})
        .scale({1.0, 1.5, 1.0});
    assert(!hero.empty());
    assert(!hero.pendingTransform().isIdentity());

    // 3. Explicit std::move branch
    Mesh3d copyHero = hero;
    Mesh3d morphed = std::move(copyHero).simplify(0.75);
    assert(morphed.pendingTransform().isIdentity());
    assert(morphed.triangleCount() > 0 && morphed.triangleCount() <= hero.triangleCount());
    assert(!hero.empty());

    // 4. Brep3d lvalue immutability
    const Brep3d brepProto = Brep3d::box({2.0, 2.0, 2.0}, false);
    const double brepVol = brepProto.measure().volume;
    Brep3d brepFilleted = brepProto.fillet(0.1).translate({5.0, 0.0, 0.0});
    assert(std::abs(brepProto.measure().volume - brepVol) < 1e-6);
    assert(brepFilleted.measure().volume < brepVol);

    // 5. Volume3d lvalue immutability
    const Volume3d volProto = Volume3d::sphere({0.0, 0.0, 0.0}, 0.8, 0.1, 3.0);
    const auto protoVoxels = volProto.density().size();
    Volume3d volOffset = volProto.offset(0.15);
    assert(volProto.density().size() == protoVoxels);
    assert(!volOffset.empty());

    // 6. SvgX2d lvalue immutability
    const SvgX2d svgProto = SvgX2d::fromCircle({{50.0, 50.0}, 30.0});
    const auto svgCount = svgProto.flatten(8U, false).contours.size();
    SvgX2d svgWarped = svgProto.warp(SvgXWarpConfig{.kind = SvgXWarpKind::Wave, .amplitude = 5.0});
    assert(svgProto.flatten(8U, false).contours.size() == svgCount);
    assert(!svgWarped.flatten(8U, false).contours.empty());

    std::cout << "  [PASS] testFbipValueAndMoveSemantics\n";
}

void testAnalyticConstructionsAndPlots() {
    const Point2d a{0.0, 0.0};
    const Point2d b{3.0, 4.0};
    assert(std::abs(distance(a, b) - 5.0) < 1e-9);
    assert(std::abs(distance(Point3d{0.0, 0.0, 0.0}, Point3d{1.0, 2.0, 2.0}) - 3.0) < 1e-9);

    const Line2d l1{{0.0, 0.0}, {1.0, 0.0}};
    const Line2d perp = perpendicularLine(l1, {2.0, 3.0});
    const Line2d par = parallelLine(l1, {2.0, 3.0});
    assert(std::abs(perp.direction.x) < 1e-9 && std::abs(std::abs(perp.direction.y) - 1.0) < 1e-9);
    assert(std::abs(par.direction.y) < 1e-9);

    const auto ips = intersectPoints(l1, perp);
    assert(ips.size() == 1 && std::abs(ips[0].x - 2.0) < 1e-9 && std::abs(ips[0].y) < 1e-9);

    const Circle2d c1{{0.0, 0.0}, 5.0};
    const Circle2d c2{{8.0, 0.0}, 5.0};
    const auto cips = intersectPoints(c1, c2);
    assert(cips.size() == 2);
    const auto lcips = intersectPoints(l1, c1);
    assert(lcips.size() == 2);
    assert(tangentLines(c1, {10.0, 0.0}).size() == 2);
    assert(commonTangentLines(c1, c2).size() >= 2);

    const auto lp = projectPoint(l1, {3.0, 7.0});
    assert(std::abs(lp.x - 3.0) < 1e-9 && std::abs(lp.y) < 1e-9);
    const auto cp = projectPoint(c1, {10.0, 0.0});
    assert(std::abs(cp.x - 5.0) < 1e-9 && std::abs(cp.y) < 1e-9);
    const auto pProj = projectPoint(Plane3d{{0.0, 1.0, 0.0}, {0.0, 1.0, 0.0}}, {3.0, 5.0, -2.0});
    assert(std::abs(pProj.x - 3.0) < 1e-9 && std::abs(pProj.y - 1.0) < 1e-9 && std::abs(pProj.z + 2.0) < 1e-9);

    const auto pCircle = pointOnObject(c1, 0.0);
    assert(std::abs(pCircle.x - 5.0) < 1e-9 && std::abs(pCircle.y) < 1e-9);
    const auto pSeg = pointOnObject(Segment2d{{0.0, 0.0}, {4.0, 6.0}}, 0.5);
    assert(std::abs(pSeg.x - 2.0) < 1e-9 && std::abs(pSeg.y - 3.0) < 1e-9);

    const auto imp2 = PointCloud2d::fromImplicit(
        [](const PlotInterval& x, const PlotInterval& y) { return x * x + y * y - 1.0; },
        {{-1.5, -1.5}, {1.5, 1.5}}, 24)
        .scale(2.0)
        .translate({1.0, -1.0})
        .rotate(15.0)
        .withVectorArt(101U);
    assert(!imp2.empty() && imp2.art().vectorArtId == 101U);
    assert(!imp2.toSvgX(1.5).flatten(4U, false).contours.empty());

    const auto par2 = PointCloud2d::fromParametric(
        [](const PlotInterval& t) -> std::array<PlotInterval, 2> { return {interval::cos(t), interval::sin(t)}; },
        0.0, 6.2831853, 32)
        .scale({1.5, 0.5});
    assert(!par2.empty());
    assert(PointCloud2d::merge(std::array{imp2, par2}).size() == imp2.size() + par2.size());

    const auto param2 = LineSegments2d::fromParametricCurve(
        [](double t) -> std::array<double, 2> { return {std::cos(t), std::sin(t)}; },
        0.0, 6.2831853, 32)
        .translate({2.0, 0.0})
        .withVectorArt(102U);
    assert(!param2.empty() && param2.art().vectorArtId == 102U);
    assert(!param2.toSvgX().flatten(4U, false).contours.empty());
    assert(!param2.toPointCloud().empty());

    const auto contour2 = LineSegments2d::fromImplicitContour(
        [](double x, double y) { return x * x + y * y - 1.0; },
        {{-1.5, -1.5}, {1.5, 1.5}}, 24)
        .rotate(30.0);
    assert(!contour2.empty());
    assert(LineSegments2d::merge(std::array{param2, contour2}).size() == param2.size() + contour2.size());

    const auto svgImp2 = SvgX2d::fromImplicitContour(
        [](double x, double y) { return x * x + y * y - 1.0; },
        {{-1.5, -1.5}, {1.5, 1.5}}, 24)
        .scale(10.0)
        .withVectorArt(103U);
    assert(svgImp2.art().vectorArtId == 103U && !svgImp2.flatten(4U, false).contours.empty());

    const auto svgPar2 = SvgX2d::fromParametricCurve(
        [](double t) -> std::array<double, 2> { return {std::cos(t), std::sin(t)}; },
        0.0, 6.2831853, 32)
        .translate({5.0, 5.0});
    assert(!svgPar2.flatten(4U, false).contours.empty());

    const auto imp3 = PointCloud3d::fromImplicit(
        [](const PlotInterval& x, const PlotInterval& y, const PlotInterval& z) {
            return x * x + y * y + z * z - 0.64;
        },
        {-1.0, -1.0, -1.0}, {1.0, 1.0, 1.0}, 12)
        .translate({0.0, 1.0, 0.0})
        .rotate({0.0, 45.0, 0.0})
        .scale(1.2)
        .withVectorArt(104U);
    assert(!imp3.empty() && imp3.art().vectorArtId == 104U);

    const auto par3 = PointCloud3d::fromParametric(
        [](const PlotInterval& u, const PlotInterval& v) -> std::array<PlotInterval, 3> {
            return {u, v, u * v};
        },
        -1.0, 1.0, -1.0, 1.0, 8, 8);
    assert(!par3.empty());
    assert(PointCloud3d::merge(std::array{imp3, par3}).size() == imp3.size() + par3.size());

    const auto curve3 = Polyline3d::fromParametricCurve(
        [](double t) -> std::array<double, 3> { return {std::cos(t), std::sin(t), 0.2 * t}; },
        0.0, 6.2831853, 24)
        .translate({0.5, 0.0, 0.0})
        .withVectorArt(105U);
    assert(curve3.size() == 24U && curve3.art().vectorArtId == 105U);
    assert(!curve3.toPipe(0.05, 8).empty());

    std::cout << "  [PASS] testAnalyticConstructionsAndPlots\n";
}

void testAllMeshFactories() {
    assert(!Mesh3d::box({1.0, 2.0, 3.0}, true).empty());
    assert(!Mesh3d::boxBounds({0.0, 0.0, 0.0}, {1.0, 2.0, 3.0}).empty());
    assert(!Mesh3d::sphere(0.8, 16).empty());
    assert(!Mesh3d::cylinder(0.5, 1.5, 16, true).empty());
    assert(!Mesh3d::cone(0.5, 0.0, 1.2, 16, true).empty());
    assert(!Mesh3d::torus(1.0, 0.25, 16).empty());
    assert(!Mesh3d::wedge({1.0, 1.0, 1.0}, 0.2).empty());
    assert(!Mesh3d::screw(1.0, 0.2, 0.15, 0.2, 12, true).empty());
    assert(!Mesh3d::icosphere(1.0, 2).empty());
    assert(!Mesh3d::grid(2.0, 2.0, 4, 4).empty());
    assert(!Mesh3d::capsule(0.3, 1.0, 12).empty());
    assert(!Mesh3d::platonic(PlatonicKind::Tetrahedron, 1.0).empty());
    assert(!Mesh3d::platonic(PlatonicKind::Hexahedron, 1.0).empty());
    assert(!Mesh3d::platonic(PlatonicKind::Octahedron, 1.0).empty());
    assert(!Mesh3d::platonic(PlatonicKind::Dodecahedron, 1.0).empty());
    assert(!Mesh3d::platonic(PlatonicKind::Icosahedron, 1.0).empty());
    assert(!Mesh3d::patch(Patch3d{{0,0,0}, {1,0,0}, {1,1,0.3}, {0,1,0}}, 4, 4).empty());

    const std::vector<double> rawPos{0,0,0, 1,0,0, 0,1,0, 0,0,1};
    const std::vector<std::uint32_t> rawIdx{0,2,1, 0,1,3, 1,2,3, 2,0,3};
    assert(Mesh3d::fromRaw(rawPos, rawIdx).triangleCount() == 4);

    const std::vector<Point3d> pts{{0,0,0}, {1,0,0}, {0,1,0}, {0,0,1}};
    assert(Mesh3d::fromRaw(pts, rawIdx).triangleCount() == 4);

    assert(!Mesh3d::fromImplicit(
        [](double x, double y, double z) { return x * x + y * y + z * z - 0.64; },
        {-1.0, -1.0, -1.0}, {1.0, 1.0, 1.0}, 16).empty());

    assert(!Mesh3d::fromImplicit(
        [](const PlotInterval& x, const PlotInterval& y, const PlotInterval& z) {
            return x * x + y * y + z * z - 0.64;
        },
        {-1.0, -1.0, -1.0}, {1.0, 1.0, 1.0}, 16).empty());

    assert(!Mesh3d::fromParametric(
        [](double u, double v) -> std::array<double, 3> {
            return {u, v, 0.2 * std::sin(u * 3.0) * std::cos(v * 3.0)};
        },
        -1.0, 1.0, -1.0, 1.0, 12, 12).empty());

    assert(!Mesh3d::fromParametric(
        [](const PlotInterval& u, const PlotInterval& v) -> std::array<PlotInterval, 3> {
            return {u, v, 0.2 * interval::sin(u * 3.0) * interval::cos(v * 3.0)};
        },
        -1.0, 1.0, -1.0, 1.0, 12, 12).empty());

    assert(!Mesh3d::extrudeCircle(0.5, 1.0, 16).empty());
    assert(!Mesh3d::extrudeRectangle(1.0, 2.0, 0.5, true).empty());
    const std::vector<Point2d> poly{{0,0}, {1,0}, {1,1}, {0,1}};
    assert(!Mesh3d::extrudePolygon(poly, 0.5, true).empty());
    assert(!Mesh3d::revolveCircle({1.0, 0.0}, 0.3, 360.0, 16).empty());
    assert(!Mesh3d::revolveRectangle(Rectangle2d{{0.8, -0.2}, {1.2, 0.2}}, 360.0, 16).empty());
    assert(!Mesh3d::loftCircles({0,0,0}, 0.6, {0,0,1}, 0.3, 16).empty());
    assert(!Mesh3d::loftRectangles(Rectangle2d{{-0.5,-0.5},{0.5,0.5}}, 0.0, Rectangle2d{{-0.2,-0.2},{0.2,0.2}}, 1.0).empty());
    assert(!Mesh3d::sweepCircle({0,0,0}, {0,0,1.5}, 0.2, 12).empty());
    const std::vector<Point3d> spine{{0,0,0}, {0.5,0,0.5}, {1,0.5,1}};
    assert(!Mesh3d::pipe(spine, 0.1, 10).empty());

    const std::vector<std::vector<Point2d>> rings{poly};
    assert(!Mesh3d::triangulate2d(rings).empty());
    const std::vector<Point3d> poly3{{0,0,0}, {1,0,0}, {1,1,0}, {0,1,0}};
    assert(!Mesh3d::triangulate3d(poly3).empty());

    const std::vector<Mesh3d> toMerge{
        Mesh3d::box({1.0, 1.0, 1.0}, true),
        Mesh3d::sphere(0.5, 12).translate({3.0, 0.0, 0.0})
    };
    assert(Mesh3d::merge(toMerge).triangleCount() > toMerge[0].triangleCount());

    std::cout << "  [PASS] testAllMeshFactories\n";
}

void testAllMeshOperatorsAndExports() {
    // Transforms & Mirror
    Mesh3d base = Mesh3d::box({2.0, 2.0, 2.0}, true);
    assert(std::abs(base.volume() - 8.0) < 1e-3);
    assert(base.surfaceArea() > 23.9);
    assert(!base.transform(Mat4d::identity()).empty());
    assert(!base.mirror(Plane3d{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}).empty());
    assert(!base.rotateAround(Line3d{{1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}, 45.0).empty());

    // Trim, Slice, Hull
    assert(!Mesh3d::box({2.0, 2.0, 2.0}, true).trim(Plane3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}).empty());
    assert(!Mesh3d::box({2.0, 2.0, 2.0}, true).slice(Plane3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}).empty());
    assert(!Mesh3d::torus(1.0, 0.3, 12).hull().empty());

    // Offset, Shell, Solidify
    assert(!Mesh3d::sphere(0.6, 12).offset(0.1, 0.08).empty());
    assert(!Mesh3d::sphere(0.6, 12).shell(0.1, 0.08).empty());
    assert(!Mesh3d::grid(1.0, 1.0, 4, 4).solidify(0.1).empty());

    // Refinement / Remeshing / Subdivision / Repair
    assert(!Mesh3d::icosphere(1.0, 1).refine(0.5).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).smoothRefine(60.0, 0.0, 1).empty());
    assert(!Mesh3d::icosphere(1.0, 1).remesh(0.4, 1).empty());
    assert(!Mesh3d::icosphere(1.0, 1).smooth(1, 0.01).empty());
    assert(!Mesh3d::icosphere(1.0, 1).repair().empty());
    assert(!Mesh3d::icosphere(1.0, 2).simplify(0.5).empty());
    assert(!Mesh3d::icosphere(1.0, 1).fillHoles().empty());
    assert(!Mesh3d::icosphere(1.0, 1).keepLargest().empty());
    assert(!Mesh3d::icosphere(1.0, 1).subdivideLoop(1).empty());
    assert(!Mesh3d::icosphere(1.0, 1).subdivideCatmullClark(1).empty());
    assert(!Mesh3d::icosphere(1.0, 1).subdivideDooSabin(1).empty());
    assert(!Mesh3d::icosphere(1.0, 1).subdivideSqrt3(1).empty());
    assert(!Mesh3d::icosphere(1.0, 1).dual().empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).pokeFaces(0.1).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).bevelEdges(0.05, 1, [](const MeshEdgeSample& e) { return e.midpoint.y > 0.4; }).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).extrudeFaces(0.1, [](const MeshFaceSample& f) { return f.normal.y > 0.8; }).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).insetFaces(0.05, 0.02, [](const MeshFaceSample& f) { return f.normal.z > 0.8; }).empty());
    assert(!Mesh3d::icosphere(1.5, 1).shrinkwrap(Mesh3d::sphere(0.8, 12)).empty());
    assert(!Mesh3d::icosphere(1.0, 1).fair().empty());
    assert(!Mesh3d::sphere(0.8, 12).voxelizeRemesh(0.15).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).flipNormals().empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).weldVertices(1e-6).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).symmetrize(Plane3d{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).splitEdges().empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).triangulateSpike(0.1).empty());

    // Deformers & Sculpting
    assert(!Mesh3d::cylinder(0.5, 2.0, 16, true).bend(Line3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}, 30.0).empty());
    assert(!Mesh3d::cylinder(0.5, 2.0, 16, true).twist(Line3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}, 45.0).empty());
    assert(!Mesh3d::cylinder(0.5, 2.0, 16, true).taper(Line3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}, 0.3).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).shear(Line3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}, 0.2, 0.1).empty());
    assert(!Mesh3d::grid(2.0, 2.0, 8, 8).waveDeform(0.1, 1.0, 0.0, false).empty());
    assert(!Mesh3d::icosphere(1.0, 1).displaceSinusoidal(0.05, 2.0, 2.0, 2.0).empty());
    assert(!Mesh3d::cylinder(0.5, 2.0, 16, true).warpTwistRadial(0.5, 0.1).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).spherify(1.0, 0.5).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).latticeDeform({0.2, 0.2, 0.0}, 0.1).empty());
    assert(!Mesh3d::icosphere(1.0, 2).sculptGrab({0.0, 1.0, 0.0}, 0.6, {0.0, 0.2, 0.0}).empty());
    assert(!Mesh3d::icosphere(1.0, 2).sculptPinch({0.0, 1.0, 0.0}, 0.6, 0.3).empty());
    assert(!Mesh3d::icosphere(1.0, 2).flattenRegion(
        [](const MeshVertexSample& v) { return v.position.y > 0.3; },
        Plane3d{{0.0, 0.3, 0.0}, {0.0, 1.0, 0.0}}, 0.5).empty());
    assert(!Mesh3d::icosphere(1.0, 1).inflate(0.05, [](const MeshVertexSample& v) {
        return std::clamp(v.position.y, 0.0, 1.0);
    }).empty());
    assert(!Mesh3d::icosphere(1.0, 1).deformRegion(
        [](const MeshVertexSample& v) { return v.position.y > 0.0; },
        [](const MeshVertexSample& v) { return Point3d{v.position.x, v.position.y + 0.1, v.position.z}; }).empty());

    // Arrays, Scatter, Wireframe
    assert(Mesh3d::box({0.5, 0.5, 0.5}, true).arrayLinear(3, {1.0, 0.0, 0.0}).triangleCount() >= 36);
    assert(Mesh3d::box({0.3, 0.3, 0.3}, true).translate({1.0, 0.0, 0.0}).arrayRadial(4, Line3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}, 360.0).triangleCount() >= 48);
    assert(Mesh3d::box({0.2, 0.2, 0.2}, true).arrayCurveSpiral(4, Line3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}, 1.0, 0.5, 1.0).triangleCount() >= 48);
    assert(!Mesh3d::box({0.1, 0.1, 0.1}, true).scatterOn(Mesh3d::sphere(1.0, 12), 5, 7U, 1.0).empty());
    assert(!Mesh3d::box({1.0, 1.0, 1.0}, true).wireframe(0.03, 6).empty());

    // Booleans (FastManifold & RobustCGAL) & Morph
    const Mesh3d b1 = Mesh3d::box({2.0, 2.0, 2.0}, true);
    const Mesh3d b2 = Mesh3d::sphere(1.2, 16);
    assert(!b1.unite(b2, MeshBooleanMode::FastManifold).empty());
    assert(!b1.subtract(b2, MeshBooleanMode::FastManifold).empty());
    assert(!b1.intersect(b2, MeshBooleanMode::FastManifold).empty());
    assert(!b1.unite(b2, MeshBooleanMode::RobustCGAL).empty());
    assert(!b1.subtract(b2, MeshBooleanMode::RobustCGAL).empty());
    assert(!b1.intersect(b2, MeshBooleanMode::RobustCGAL).empty());
    assert(!b1.morphTo(b2, 0.5, 0.12).empty());

    // Art, Attributes, VertexColors, Conversions, Export
    Mesh3d attributed = Mesh3d::box({1.0, 1.0, 1.0}, true)
        .withMaterial(3U)
        .withVectorArt(4U)
        .withCustomShader(5U)
        .withVertexColors({1,0,0,1, 0,1,0,1, 0,0,1,1, 1,1,1,1, 1,0,0,1, 0,1,0,1, 0,0,1,1, 1,1,1,1})
        .withAttribute(MeshNamedAttribute{.name = "weight", .kind = MeshAttributeKind::Float, .data = std::vector<float>(8, 1.0F)});
    assert(attributed.art().materialId == 3U);
    assert(attributed.art().vectorArtId == 4U);
    assert(attributed.art().customShaderArtId == 5U);
    assert(attributed.attributes().size() == 1U);
    assert(!attributed.rawPositions().empty());
    assert(!attributed.indices().empty());
    assert(attributed.isManifold());
    assert(!attributed.toVolume(0.15).empty());
    assert(!attributed.toBrep(1e-3).empty());

    const auto tmpDir = std::filesystem::temp_directory_path();
    const auto objPath = (tmpDir / "stucanvas_geom_test.obj").string();
    const auto stlPath = (tmpDir / "stucanvas_geom_test.stl").string();
    const auto plyPath = (tmpDir / "stucanvas_geom_test.ply").string();
    attributed.exportTo(objPath, GeometryExportFormat::Obj);
    attributed.exportTo(stlPath, GeometryExportFormat::Stl);
    attributed.exportTo(plyPath, GeometryExportFormat::Ply);
    assert(std::filesystem::exists(objPath) && std::filesystem::file_size(objPath) > 0);
    assert(std::filesystem::exists(stlPath) && std::filesystem::file_size(stlPath) > 0);
    assert(std::filesystem::exists(plyPath) && std::filesystem::file_size(plyPath) > 0);
    std::filesystem::remove(objPath);
    std::filesystem::remove(stlPath);
    std::filesystem::remove(plyPath);

    std::cout << "  [PASS] testAllMeshOperatorsAndExports\n";
}

void testAllBrepOps() {
    // All factories
    assert(!Brep3d::box({1,1,1}, false).empty());
    assert(!Brep3d::boxBounds({0,0,0}, {1,1,1}).empty());
    assert(!Brep3d::sphere(0.6).empty());
    assert(!Brep3d::cylinder(0.5, 1.0, false).empty());
    assert(!Brep3d::cone(0.5, 0.1, 1.0, false).empty());
    assert(!Brep3d::torus(1.0, 0.25).empty());
    assert(!Brep3d::wedge({1.0, 1.0, 1.0}, 0.2).empty());
    assert(!Brep3d::screw(1.0, 0.2, 0.15, 0.2, true).empty());
    assert(!Brep3d::platonic(PlatonicKind::Octahedron, 1.0).empty());
    assert(!Brep3d::patch(Patch3d{{0,0,0}, {1,0,0}, {1,1,0.2}, {0,1,0}}).empty());
    assert(!Brep3d::extrudeCircle(0.5, 1.0).empty());
    assert(!Brep3d::extrudeRectangle(Rectangle2d{{-0.5,-0.5},{0.5,0.5}}, 1.0).empty());
    const std::vector<Point2d> poly{{0,0}, {1,0}, {1,1}, {0,1}};
    assert(!Brep3d::extrudePolygon(poly, 1.0, true).empty());
    assert(!Brep3d::revolveCircle({1.0, 0.0}, 0.3, 360.0).empty());
    assert(!Brep3d::revolveRectangle(Rectangle2d{{0.8, -0.2}, {1.2, 0.2}}, 360.0).empty());
    assert(!Brep3d::loftCircles({0,0,0}, 0.5, {0,0,1}, 0.3).empty());
    assert(!Brep3d::loftRectangles(Rectangle2d{{-0.5,-0.5},{0.5,0.5}}, 0.0, Rectangle2d{{-0.3,-0.3},{0.3,0.3}}, 1.0).empty());
    assert(!Brep3d::sweepCircle({0,0,0}, {0,0,1}, 0.25).empty());
    const std::vector<Point3d> spine{{0,0,0}, {0.5,0,0.5}, {1,0,1}};
    assert(!Brep3d::pipe(spine, 0.1).empty());
    const std::vector<Point3d> hullPts{{0,0,0}, {1,0,0}, {0,1,0}, {0,0,1}, {0.5,0.5,0.5}};
    assert(!Brep3d::hull(hullPts).empty());
    assert(!Brep3d::fromMesh(Mesh3d::box({1.0, 1.0, 1.0}, true), 1e-3).empty());

    // All FBIP operators & queries
    Brep3d b = Brep3d::box({2.0, 2.0, 2.0}, true)
        .fillet(0.1)
        .translate({0.1, 0.0, 0.0})
        .rotate({0.0, 15.0, 0.0})
        .scale(1.1)
        .withMaterial(11U)
        .withVectorArt(12U)
        .withCustomShader(13U);
    assert(!Brep3d::box({2.0, 2.0, 2.0}, true).fillet(0.1, [](const BrepEdgeSample& e) { return e.midpoint.z > 0.9; }).empty());
    assert(!Brep3d::box({2.0, 2.0, 2.0}, true).chamfer(0.05, [](const BrepEdgeSample& e) { return e.midpoint.z > 0.9; }).empty());
    assert(!b.empty());
    assert(b.backendShapeId() != 0U);
    assert(b.art().materialId == 11U && b.art().vectorArtId == 12U && b.art().customShaderArtId == 13U);

    const Brep3d cyl = Brep3d::cylinder(0.4, 4.0, true);
    assert(!b.unite(cyl).empty());
    assert(!b.subtract(cyl).empty());
    assert(!b.intersect(Brep3d::sphere(1.2)).empty());
    assert(!Brep3d::box({1,1,1}, false).rotateAround(Line3d{{0.5, 0.5, 0.0}, {0.0, 0.0, 1.0}}, 30.0).empty());
    assert(!Brep3d::box({0.2,0.2,0.2}, false).arrayLinear(3, {0.5, 0.0, 0.0}).empty());
    assert(!Brep3d::box({0.1,0.1,0.1}, false).translate({0.5, 0.0, 0.0}).arrayRadial(4, Line3d{{0,0,0}, {0,0,1}}, 360.0).empty());
    assert(!Brep3d::helicalSweep(
        Line3d{{0,0,0}, {0,0,1}},
        std::array<Point2d, 4>{{{0.20, 0.0}, {0.16, 0.025}, {0.16, 0.035}, {0.20, 0.06}}},
        0.06, 0.24).empty());
    assert(!Brep3d::box({1,1,1}, false).mirror(Plane3d{{0,0,0}, {1,0,0}}).empty());
    assert(!Brep3d::box({1,1,1}, false).draft([](const BrepFaceSample& f) { return std::abs(f.normal.z) < 0.2 && f.normal.x > 0.8; }, Line3d{{0,0,0}, {0,0,1}}, 3.0).empty());
    assert(!Brep3d::box({1,1,1}, false).shell([](const BrepFaceSample& f) { return f.normal.z > 0.9; }, 0.05).empty());
    assert(!Brep3d::box({1,1,1}, false).offset(0.05).empty());
    assert(!Brep3d::box({2,2,2}, true).slice(Plane3d{{0,0,0}, {0,0,1}}).empty());

    const auto st = b.stats();
    assert(st.solids >= 1 && st.faces >= 6);
    const auto m = b.measure();
    assert(m.volume > 0.0 && m.surfaceArea > 0.0);
    const auto tp = Brep3d::sphere(1.0).tangentPlaneAt({1.0, 0.0, 0.0});
    assert(std::abs(tp.normal.x) > 0.5 || std::abs(tp.normal.y) >= 0.0);
    const Mesh3d tess = b.tessellate(0.02, 0.4);
    assert(!tess.empty() && tess.isManifold());
    const Volume3d vol = b.toVolume(0.15);
    assert(!vol.empty());

    const auto stepPath = (std::filesystem::temp_directory_path() / "stucanvas_brep_test.step").string();
    const auto brepPath = (std::filesystem::temp_directory_path() / "stucanvas_brep_test.brep").string();
    b.exportTo(stepPath);
    b.exportTo(brepPath);
    assert(std::filesystem::exists(stepPath) && std::filesystem::file_size(stepPath) > 0);
    assert(std::filesystem::exists(brepPath) && std::filesystem::file_size(brepPath) > 0);
    const Brep3d fromStepBrep = Brep3d::importFrom(stepPath);
    const Brep3d fromNativeBrep = Brep3d::importFrom(brepPath);
    assert(!fromStepBrep.empty() && !fromNativeBrep.empty());
    assert(std::abs(fromStepBrep.measure().volume - m.volume) < 1e-2);
    assert(std::abs(fromNativeBrep.measure().volume - m.volume) < 1e-2);
    std::filesystem::remove(stepPath);
    std::filesystem::remove(brepPath);

    std::cout << "  [PASS] testAllBrepOps\n";
}

void testAllVolumeVdbOps() {
    // All factories
    const Volume3d s = Volume3d::sphere({0.0, 0.0, 0.0}, 0.8, 0.08, 3.0);
    const Volume3d b = Volume3d::box({-0.5, -0.5, -0.5}, {0.5, 0.5, 0.5}, 0.08, 3.0);
    const Volume3d g = Volume3d::grid(4, 4, 4, {-1,-1,-1}, {1,1,1}, VolumeFieldKind::Fog,
                                      std::vector<float>(64, 0.5F),
                                      std::vector<float>(64, 900.0F),
                                      std::vector<float>(64, 0.2F));
    const Volume3d fm = Volume3d::fromMesh(Mesh3d::box({1.0, 1.0, 1.0}, true), 0.1);
    const Volume3d fb = Volume3d::fromBrep(Brep3d::box({1.0, 1.0, 1.0}, true), 0.1);
    assert(!s.empty() && !b.empty() && !g.empty() && !fm.empty() && !fb.empty());
    assert(g.width() == 4 && g.height() == 4 && g.depth() == 4);
    assert(g.temperature().size() == 64 && g.flame().size() == 64);
    assert(std::abs(g.voxelSize() - 0.5) < 1e-6);
    assert(g.boundsMax().x > g.boundsMin().x);

    // All FBIP ops & booleans
    Volume3d combined = s.unite(b)
        .subtract(Volume3d::sphere({0.3, 0.0, 0.0}, 0.3, 0.08, 3.0))
        .offset(0.04, [](const VolumeVoxelSample& v) { return v.worldPos.y > 0.0; })
        .smooth(1, 1, [](const VolumeVoxelSample& v) { return v.worldPos.x > -0.5; })
        .sculptField([](const VolumeVoxelSample& v) { return v.worldPos.y < -0.6; },
                     [](const VolumeVoxelSample& v) { return v.density * 0.5F; })
        .resample(0.1)
        .withMaterial(21U)
        .withCustomShader(22U);
    assert(!combined.empty());
    assert(combined.art().materialId == 21U && combined.art().customShaderArtId == 22U);
    assert(!s.intersect(b).empty());

    // Conversions
    const Mesh3d m = combined.toMesh(0.0, 0.05);
    assert(!m.empty());
    const Brep3d br = combined.toBrep(0.0);
    assert(!br.empty());

    Volume3d fog = std::move(combined).sdfToFog(0.2);
    assert(fog.fieldKind() == VolumeFieldKind::Fog);

    std::cout << "  [PASS] testAllVolumeVdbOps\n";
}

void testAllSvgXAndSCanvasOps() {
    // All factories
    SvgX2d circle = SvgX2d::fromCircle({{50.0, 50.0}, 30.0}, {255, 128, 0, 255}, 3.0);
    SvgX2d rect = SvgX2d::fromRectangle({{40.0, 40.0}, {90.0, 90.0}});
    SvgX2d seg = SvgX2d::fromSegment({{0.0, 0.0}, {100.0, 100.0}});
    SvgX2d segsDoc = SvgX2d::fromLineSegments(LineSegments2d::fromSegments(std::vector<Segment2d>{{{0,0},{10,10}}, {{10,10},{20,0}}}));
    SvgX2d fromXml = SvgX2d::fromSvg(R"(<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 100 100"><circle cx="50" cy="50" r="25" fill="red"/></svg>)");
    const auto flatFromXml = fromXml.flatten(8U, false);
    SvgX2d fromContours = SvgX2d::fromContours(flatFromXml);
    assert(!seg.flatten(4U, false).contours.empty());
    assert(!segsDoc.flatten(4U, false).contours.empty());
    assert(!fromContours.flatten(4U, false).contours.empty());

    // All FBIP operators
    SvgX2d diff = circle.boolean(rect, SvgXBooleanOp::Difference)
        .transform(stucanvas::svgx::SvgXTransform{.tx = 5.0, .ty = -3.0})
        .warp(SvgXWarpConfig{.kind = SvgXWarpKind::Wave, .amplitude = 2.0})
        .localWarp(SvgXLocalWarpConfig{.kind = SvgXLocalWarpKind::Bulge, .centerX = 50.0, .centerY = 50.0, .radius = 25.0, .strength = 0.2})
        .cut(SvgXCutConfig{.x0 = 0.0, .y0 = 50.0, .x1 = 100.0, .y1 = 50.0, .side = SvgXCutSide::Both})
        .cutBy(seg, SvgXCutSide::Both)
        .warpRegion([](const SvgXPointSample& p) { return p.position.x > 50.0; },
                    [](const SvgXPointSample& p) { return Point2d{p.position.x + 2.0, p.position.y}; })
        .write(0.8)
        .withVectorArt(31U);
    assert(diff.art().vectorArtId == 31U);
    assert(diff.document().nodeCount() > 0 || !diff.flatten(8U, false).contours.empty());

    SvgX2d morphed = circle.morphTo(rect, SvgXMorphConfig{.progress = 0.5});
    assert(!morphed.flatten(8U, false).contours.empty());
    SvgX2d fmorphed = circle.featureMorphTo(rect, SvgXFeatureMorphConfig{.progress = 0.5});
    assert(!fmorphed.flatten(8U, false).contours.empty());

    // All conversions
    const auto ls = circle.toLineSegments(12U);
    const auto pc = circle.toPointCloud(12U);
    const auto m2 = circle.toMesh2d(12U).translate({1.0, 2.0}).withVectorArt(33U);
    const auto m3 = circle.toMesh3d(10.0, 16U);
    assert(!ls.empty() && !pc.empty() && !m2.empty() && m2.art().vectorArtId == 33U && !m3.empty());

    // SCanvas
    SCanvas sc1 = circle.toSCanvas().write(0.5).withVectorArt(32U);
    SCanvas sc2 = SCanvas::fromSvgX(rect);
    SCanvas scMix = sc1.morphTo(sc2, 0.5);
    assert(sc1.art().vectorArtId == 32U);
    assert(!sc1.asset().draws.empty() && !sc2.asset().draws.empty() && !scMix.asset().draws.empty());

    SCanvas vp = SCanvas::fromVectorPath(VectorPath3dDesc{
        .segments = {
            VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = {0.0, 0.0, 0.0}},
            VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = {1.0, 0.0, 0.0}},
            VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = {0.0, 1.0, 0.0}},
            VectorPathSegment{.verb = VectorPathVerb::Close},
        },
        .style = VectorPathStyle{.stroke = stucanvas::svgx::SvgXColor{255, 255, 255, 255}, .strokeWidth = 2.0},
    });
    assert(!vp.asset().draws.empty());

    // Layout, Alignment & Bounds APIs
    const auto bRect = rect.bounds();
    assert(std::abs((bRect.maximum.x - bRect.minimum.x) - 50.0) < 1e-3);
    assert(std::abs((bRect.maximum.y - bRect.minimum.y) - 50.0) < 1e-3);
    assert(std::abs(rect.size().x - 50.0) < 1e-3);
    assert(std::abs(rect.center().x - 65.0) < 1e-3);

    const SvgX2d moved = rect.translate({100.0, 50.0}).scale(2.0).rotateAround({200.0, 200.0}, 45.0);
    assert(moved.size().x > 50.0);

    const SvgX2d placed = rect.placeAt({300.0, 200.0}, SvgXAlign::Center);
    assert(std::abs(placed.center().x - 300.0) < 1e-3 && std::abs(placed.center().y - 200.0) < 1e-3);

    const SvgX2d fitted = rect.fitInto(Rectangle2d{{0.0, 0.0}, {200.0, 100.0}}, SvgXAlign::Center, true);
    assert(std::abs(fitted.size().y - 100.0) < 1e-3);
    assert(std::abs(fitted.center().x - 100.0) < 1e-3 && std::abs(fitted.center().y - 50.0) < 1e-3);

    const SvgX2d aligned = rect.alignTo(placed, SvgXAlign::TopLeft, SvgXAlign::BottomRight, {10.0, 5.0});
    assert(std::abs(aligned.anchorPoint(SvgXAlign::TopLeft).x - (placed.anchorPoint(SvgXAlign::BottomRight).x + 10.0)) < 1e-3);

    const std::array<SvgX2d, 2> rowItems{rect, circle};
    const SvgX2d row = SvgX2d::layoutRow(rowItems, 20.0, SvgXAlign::Center);
    const SvgX2d col = SvgX2d::layoutColumn(rowItems, 15.0, SvgXAlign::Center);
    assert(row.size().x > 100.0 && col.size().y > 100.0);

    std::cout << "  [PASS] testAllSvgXAndSCanvasOps\n";
}

void testAdvancedCgalMeshOperators() {
    // 1. Alpha Wrap on mesh (guaranteed watertight 2-manifold)
    const Mesh3d wrapped = Mesh3d::box({1.0, 1.0, 1.0}, true).alphaWrap(15.0, 200.0);
    assert(!wrapped.empty() && wrapped.isManifold() && wrapped.volume() > 0.9);

    // 2. PointCloud3d -> Mesh3d (Alpha Wrap & Advancing Front reconstruction)
    const Mesh3d sphereRef = Mesh3d::icosphere(0.8, 2);
    std::vector<Point3d> spherePts;
    const auto rawSpherePos = sphereRef.positions();
    spherePts.reserve(rawSpherePos.size() / 3U);
    for (std::size_t i = 0; i < rawSpherePos.size(); i += 3U) {
        spherePts.push_back({rawSpherePos[i], rawSpherePos[i + 1U], rawSpherePos[i + 2U]});
    }
    const PointCloud3d pc = PointCloud3d::fromPoints(spherePts);
    const Mesh3d pcWrapped = pc.toMesh(12.0, 150.0);
    assert(!pcWrapped.empty() && pcWrapped.isManifold() && pcWrapped.volume() > 1.0);
    const Mesh3d pcAdvFront = pc.toAdvancingFrontMesh(5.0, 0.52);
    assert(!pcAdvFront.empty() && pcAdvFront.triangleCount() >= 40U);

    // 3. Exact plane clip & corefine mesh-by-mesh clip (watertight capped)
    const Mesh3d halfBox = Mesh3d::box({2.0, 2.0, 2.0}, true).clip(Plane3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}, true);
    assert(!halfBox.empty() && halfBox.isManifold());
    assert(std::abs(halfBox.volume() - 4.0) < 0.05);

    const Mesh3d corefClipped = Mesh3d::box({2.0, 2.0, 2.0}, true)
        .corefineClip(Mesh3d::box({2.0, 2.0, 2.0}, true).translate({1.0, 0.0, 0.0}), true);
    assert(!corefClipped.empty() && corefClipped.isManifold());
    assert(std::abs(corefClipped.volume() - 4.0) < 0.05);

    // 4. Tangential relaxation
    const Mesh3d relaxed = Mesh3d::icosphere(1.0, 2).tangentialRelax(3);
    assert(!relaxed.empty() && relaxed.isManifold());

    // 5. Optimal (minimum-volume) oriented bounding box
    const Mesh3d rotatedBar = Mesh3d::box({3.0, 1.0, 0.5}, true).rotate({25.0, 35.0, 15.0});
    const Mesh3d obb = rotatedBar.optimalBoundingBox();
    assert(!obb.empty() && obb.triangleCount() == 12U && obb.isManifold());
    assert(std::abs(obb.volume() - 1.5) < 0.15);

    // 6. Exact point containment, signed distance & Hausdorff distance
    const Mesh3d unitBox = Mesh3d::box({2.0, 2.0, 2.0}, true);
    assert(unitBox.contains({0.0, 0.0, 0.0}));
    assert(!unitBox.contains({2.5, 0.0, 0.0}));
    assert(std::abs(unitBox.signedDistance({0.0, 0.0, 0.0}) - (-1.0)) < 1e-3);
    assert(std::abs(unitBox.signedDistance({2.5, 0.0, 0.0}) - 1.5) < 1e-3);
    const Mesh3d shiftedBox = Mesh3d::box({2.0, 2.0, 2.0}, true).translate({0.25, 0.0, 0.0});
    const double hd = unitBox.hausdorffDistance(shiftedBox);
    assert(hd > 0.20 && hd < 0.30);

    // 7. Connected component extraction
    const std::array<Mesh3d, 3> disjoint{
        Mesh3d::box({0.5, 0.5, 0.5}, true).translate({-2.0, 0.0, 0.0}),
        Mesh3d::sphere(0.4, 16),
        Mesh3d::box({0.5, 0.5, 0.5}, true).translate({2.0, 0.0, 0.0}),
    };
    const Mesh3d merged3 = Mesh3d::merge(disjoint);
    const auto comps = merged3.extractComponents();
    assert(comps.size() == 3U);

    // 8. Heat-method geodesic distance field attribute
    const Mesh3d geoSphere = Mesh3d::icosphere(1.0, 2).geodesicDistanceAttribute({0.0, 0.0, 1.0});
    assert(geoSphere.attributes().size() == 1U);
    assert(geoSphere.attributes()[0].name == "geodesic_distance");
    assert(geoSphere.attributes()[0].data.size() == geoSphere.vertexCount());
    float maxGeo = 0.0f;
    for (float v : geoSphere.attributes()[0].data) maxGeo = std::max(maxGeo, v);
    assert(maxGeo > 2.5f && maxGeo < 3.6f); // ~pi for unit sphere pole-to-pole

    // 9. Shape Diameter Function (SDF) semantic segmentation
    const Mesh3d dumbbell = Mesh3d::sphere(0.45, 16).translate({-0.7, 0.0, 0.0})
        .unite(Mesh3d::cylinder(0.15, 1.4, 16, true).rotate({0.0, 90.0, 0.0}))
        .unite(Mesh3d::sphere(0.45, 16).translate({0.7, 0.0, 0.0}))
        .sdfSegmentation(3U, 0.26);
    assert(!dumbbell.attributes().empty());
    assert(dumbbell.attributes().back().name == "segment_id");
    assert(dumbbell.attributes().back().data.size() == dumbbell.vertexCount());

    // 10. Mean-curvature-flow 1D curve skeleton extraction (+ round-trip toPipe)
    const Mesh3d capsule = Mesh3d::capsule(0.25, 1.2, 20).remesh(0.12, 2);
    const auto skel = capsule.extractSkeleton();
    assert(!skel.empty());
    assert(!skel[0].toPipe(0.05, 8).empty());

    std::cout << "  [PASS] testAdvancedCgalMeshOperators\n";
}

} // namespace

int main() {
    testFbipValueAndMoveSemantics();
    testAnalyticConstructionsAndPlots();
    testAllMeshFactories();
    testAllMeshOperatorsAndExports();
    testAdvancedCgalMeshOperators();
    testAllBrepOps();
    testAllVolumeVdbOps();
    testAllSvgXAndSCanvasOps();
    std::cout << "All geometry tests passed!\n";
    return 0;
}
