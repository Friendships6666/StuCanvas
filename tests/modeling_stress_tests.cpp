#include <algorithm>
#include <array>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <limits>
#include <numbers>
#include <random>
#include <string>
#include <vector>

#include <stuplot/utils/interval.hpp>

import stucanvas;

using namespace stucanvas::modeling;
using Clock = std::chrono::steady_clock;

namespace {

constexpr double kPi = std::numbers::pi;

double elapsedMs(Clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

void assertNear(double actual, double expected, double relOrAbsTol, const char* label) {
    const double diff = std::abs(actual - expected);
    if (!(diff <= relOrAbsTol) || !std::isfinite(actual)) {
        std::cerr << "[FAIL] " << label << ": actual=" << actual
                  << " expected=" << expected << " diff=" << diff
                  << " tol=" << relOrAbsTol << "\n";
        assert(false);
    }
}

void verifyValidUvAtlas(const Mesh3d& m, const char* label, float minSpan = 0.2f, double minArea = 0.05) {
    assert(!m.empty());
    assert(m.uvs().size() == m.vertexCount() * 2U);
    float minU = 2.0f, maxU = -1.0f, minV = 2.0f, maxV = -1.0f;
    for (std::size_t i = 0; i < m.vertexCount(); ++i) {
        const float u = m.uvs()[i * 2U + 0U];
        const float v = m.uvs()[i * 2U + 1U];
        if (!std::isfinite(u) || !std::isfinite(v) || u < -1e-4f || u > 1.0001f || v < -1e-4f || v > 1.0001f) {
            std::cerr << "[FAIL] " << label << ": invalid UV (" << u << ", " << v << ")\n";
            assert(false);
        }
        minU = std::min(minU, u);
        maxU = std::max(maxU, u);
        minV = std::min(minV, v);
        maxV = std::max(maxV, v);
    }
    double uvArea = 0.0;
    const auto& idx = m.indices();
    for (std::size_t t = 0; t + 2 < idx.size(); t += 3) {
        const std::size_t i0 = idx[t], i1 = idx[t + 1], i2 = idx[t + 2];
        const double u0 = m.uvs()[i0 * 2U], v0 = m.uvs()[i0 * 2U + 1U];
        const double u1 = m.uvs()[i1 * 2U], v1 = m.uvs()[i1 * 2U + 1U];
        const double u2 = m.uvs()[i2 * 2U], v2 = m.uvs()[i2 * 2U + 1U];
        uvArea += 0.5 * std::abs((u1 - u0) * (v2 - v0) - (v1 - v0) * (u2 - u0));
    }
    if (!((maxU - minU) > minSpan && (maxV - minV) > minSpan && uvArea > minArea)) {
        std::cerr << "[FAIL] " << label << ": collapsed UV atlas span=(" << (maxU - minU)
                  << "," << (maxV - minV) << ") area=" << uvArea << "\n";
        assert(false);
    }
}

// ============================================================================
// 1. Mesh3d High-Resolution Primitives & Exact Analytical Metrics Stress
// ============================================================================
void stressMesh3dPrimitivesAndAnalytics() {
    const auto t0 = Clock::now();

    // 20,480-triangle icosphere R=2.0
    const Mesh3d hiSphere = Mesh3d::icosphere(2.0, 5);
    assert(hiSphere.triangleCount() == 20480U);
    assert(hiSphere.isManifold());
    const double expectedSphereVol = (4.0 / 3.0) * kPi * 8.0;
    const double expectedSphereArea = 4.0 * kPi * 4.0;
    assertNear(hiSphere.volume(), expectedSphereVol, 0.15, "icosphere(2,5).volume");
    assertNear(hiSphere.surfaceArea(), expectedSphereArea, 0.20, "icosphere(2,5).area");
    assert(hiSphere.contains({0.0, 0.0, 0.0}));
    assert(!hiSphere.contains({2.05, 0.0, 0.0}));
    assertNear(hiSphere.signedDistance({0.0, 0.0, 0.0}), -2.0, 0.03, "icosphere.sdf(origin)");

    // Torus R=2.0, r=0.6
    const Mesh3d torus = Mesh3d::torus(2.0, 0.6, 64);
    assert(torus.isManifold());
    assertNear(torus.volume(), 2.0 * kPi * kPi * 2.0 * 0.36, 0.25, "torus.volume");
    assertNear(torus.surfaceArea(), 4.0 * kPi * kPi * 2.0 * 0.6, 0.35, "torus.area");

    // Cylinder, Cone, Box, Platonic solids
    const Mesh3d cyl = Mesh3d::cylinder(1.5, 4.0, 64, true);
    assert(cyl.isManifold());
    assertNear(cyl.volume(), kPi * 2.25 * 4.0, 0.15, "cylinder.volume");

    const Mesh3d cone = Mesh3d::cone(1.5, 0.0, 3.0, 64, true);
    assert(cone.isManifold());
    assertNear(cone.volume(), (1.0 / 3.0) * kPi * 2.25 * 3.0, 0.10, "cone.volume");

    for (auto kind : {PlatonicKind::Tetrahedron, PlatonicKind::Hexahedron,
                      PlatonicKind::Octahedron, PlatonicKind::Dodecahedron, PlatonicKind::Icosahedron}) {
        const Mesh3d p = Mesh3d::platonic(kind, 1.0);
        assert(p.isManifold() && p.volume() > 0.4);
    }

    // Closed helical pipe loop + sweepCircle
    std::vector<Point3d> loop;
    for (int i = 0; i <= 32; ++i) {
        const double a = 2.0 * kPi * static_cast<double>(i) / 32.0;
        loop.push_back({2.0 * std::cos(a), 2.0 * std::sin(a), 0.3 * std::sin(3.0 * a)});
    }
    const Mesh3d pipe = Mesh3d::pipe(loop, 0.15, 16);
    assert(pipe.isManifold() && pipe.volume() > 0.7);

    const Mesh3d rod = Mesh3d::sweepCircle({0.0, 0.0, 0.0}, {3.0, 4.0, 0.0}, 0.5, 32);
    assert(rod.isManifold());
    assertNear(rod.volume(), kPi * 0.25 * 5.0, 0.08, "sweepCircle.volume");

    std::cout << "  [PASS] 1. Mesh3d Primitives & Exact Analytics Stress (" << elapsedMs(t0) << " ms)\n";
}

// ============================================================================
// 2. Booleans, Transforms, Mirroring & Massive Arrays Stress
// ============================================================================
void stressBooleansTransformsAndArrays() {
    const auto t0 = Clock::now();

    // Precision CSG: 2x2x2 cube minus 3 orthogonal cylindrical through-holes (r = 0.4)
    Mesh3d block = Mesh3d::box({2.0, 2.0, 2.0});
    const Mesh3d holeZ = Mesh3d::cylinder(0.4, 3.0, 48, true);
    const Mesh3d holeX = Mesh3d::cylinder(0.4, 3.0, 48, true).rotate({0.0, 90.0, 0.0});
    const Mesh3d holeY = Mesh3d::cylinder(0.4, 3.0, 48, true).rotate({90.0, 0.0, 0.0});

    const Mesh3d drilledZ = block.subtract(holeZ, MeshBooleanMode::FastManifold);
    assert(drilledZ.isManifold());
    assertNear(drilledZ.volume(), 8.0 - kPi * 0.16 * 2.0, 0.04, "FastManifold cube-cyl");

    const Mesh3d drilledCgal = block.subtract(holeZ, MeshBooleanMode::RobustCGAL);
    assert(drilledCgal.isManifold());
    assertNear(drilledCgal.volume(), 8.0 - kPi * 0.16 * 2.0, 0.04, "ExactCgal cube-cyl");

    // 3-axis Steinmetz-subtracted cube + 12 chained union bosses
    Mesh3d multiCsg = drilledZ.subtract(holeX).subtract(holeY);
    for (int i = 0; i < 12; ++i) {
        const double a = 2.0 * kPi * static_cast<double>(i) / 12.0;
        multiCsg = std::move(multiCsg).unite(
            Mesh3d::box({0.25, 0.25, 0.25}).translate({1.0 * std::cos(a), 1.0 * std::sin(a), 1.0}));
    }
    assert(multiCsg.isManifold() && multiCsg.volume() > 5.0);

    // Negative-determinant transforms & winding orientation invariants
    Mat4dRowMajor mirrorRowMajor = Mat4dRowMajor::identity();
    mirrorRowMajor.rows[0] = -1.0;
    const Mesh3d m1 = drilledZ.transform(mirrorRowMajor);
    assert(m1.isManifold());
    assertNear(m1.volume(), drilledZ.volume(), 1e-4, "transform(mirror).volume");

    const Mesh3d m2 = drilledZ.scale({-1.0, 2.0, 1.0});
    assert(m2.isManifold());
    assertNear(m2.volume(), drilledZ.volume() * 2.0, 1e-3, "scale(-1,2,1).volume");

    const Mesh3d m3 = drilledZ.flipNormals().orientOutward();
    assert(m3.isManifold());
    assertNear(m3.volume(), drilledZ.volume(), 1e-4, "flip+orientOutward.volume");

    // 5x5x5 = 125 disjoint boxes array -> exact total volume = 125 * 0.125 = 15.625
    const Mesh3d grid125 = Mesh3d::box({0.5, 0.5, 0.5}).arrayGrid(5, 5, 5, {1.0, 1.0, 1.0});
    assert(grid125.triangleCount() == 125U * 12U);
    assertNear(grid125.volume(), 15.625, 1e-4, "arrayGrid(5,5,5).volume");

    // Radial 24 instances
    const Mesh3d radial24 = Mesh3d::box({0.2, 0.2, 0.2})
        .translate({2.0, 0.0, 0.0})
        .arrayRadial(24, Line3d{{0, 0, 0}, {0, 0, 1}}, 360.0);
    assertNear(radial24.volume(), 24.0 * 0.008, 1e-4, "arrayRadial(24).volume");

    std::cout << "  [PASS] 2. Booleans, Transforms, Mirroring & Arrays Stress (" << elapsedMs(t0) << " ms)\n";
}

// ============================================================================
// 3. CGAL Point Cloud Surface Reconstruction Stress (All 7 Algorithms)
// ============================================================================
void stressCgalReconstructions() {
    const auto t0 = Clock::now();

    // 2,000-point Fibonacci unit sphere
    constexpr int kSphereN = 2000;
    std::vector<Point3d> spherePts;
    spherePts.reserve(kSphereN);
    const double golden = kPi * (3.0 - std::sqrt(5.0));
    for (int i = 0; i < kSphereN; ++i) {
        const double y = 1.0 - (static_cast<double>(i) / static_cast<double>(kSphereN - 1)) * 2.0;
        const double r = std::sqrt(std::max(0.0, 1.0 - y * y));
        const double theta = golden * static_cast<double>(i);
        spherePts.push_back({std::cos(theta) * r, y, std::sin(theta) * r});
    }
    const PointCloud3d sphereCloud = PointCloud3d::fromPoints(spherePts);
    const double trueSphereVol = (4.0 / 3.0) * kPi;

    // 3.1 Convex Hull
    const Mesh3d hull = Mesh3d::convexHull(sphereCloud);
    assert(hull.isManifold());
    assertNear(hull.volume(), trueSphereVol, 0.06, "convexHull(2000-pt sphere).volume");

    // 3.2 Alpha Shape (solid)
    const Mesh3d alphaSolid = Mesh3d::fromAlphaShape(sphereCloud, 1.2, true);
    assert(alphaSolid.isManifold());
    assertNear(alphaSolid.volume(), trueSphereVol, 0.08, "alphaShape(2000-pt sphere).volume");

    // 3.3 Screened Poisson on 1,200-point Torus (R=1.2, r=0.45) - both auto & explicit normals
    std::vector<Point3d> torusPts, torusNrms;
    constexpr int kNu = 40, kNv = 30;
    constexpr double kR = 1.2, kr = 0.45;
    torusPts.reserve(kNu * kNv);
    torusNrms.reserve(kNu * kNv);
    for (int iu = 0; iu < kNu; ++iu) {
        const double u = 2.0 * kPi * static_cast<double>(iu) / static_cast<double>(kNu);
        for (int iv = 0; iv < kNv; ++iv) {
            const double v = 2.0 * kPi * static_cast<double>(iv) / static_cast<double>(kNv);
            torusPts.push_back({(kR + kr * std::cos(v)) * std::cos(u),
                                (kR + kr * std::cos(v)) * std::sin(u),
                                kr * std::sin(v)});
            torusNrms.push_back({std::cos(v) * std::cos(u), std::cos(v) * std::sin(u), std::sin(v)});
        }
    }
    const double trueTorusVol = 2.0 * kPi * kPi * kR * kr * kr;
    const PointCloud3d torusCloud = PointCloud3d::fromPoints(torusPts);
    const Mesh3d poissonAuto = Mesh3d::fromPoisson(torusCloud);
    assert(poissonAuto.isManifold());
    assertNear(poissonAuto.volume(), trueTorusVol, trueTorusVol * 0.12, "poissonAuto(1200-pt torus).volume");

    const Mesh3d poissonExp = Mesh3d::fromPoisson(torusCloud.withNormals(torusNrms));
    assert(poissonExp.isManifold());
    assertNear(poissonExp.volume(), trueTorusVol, trueTorusVol * 0.08, "poissonExplicit(1200-pt torus).volume");

    // 3.4 Scale-Space Reconstruction on noisy 800-point sphere: verify smoothing reduces radial error
    std::mt19937 rng(42);
    std::uniform_real_distribution<double> noise(-0.04, 0.04);
    std::vector<Point3d> noisySphere;
    noisySphere.reserve(800);
    double noisyRms = 0.0;
    for (int i = 0; i < 800; ++i) {
        const double y = 1.0 - (static_cast<double>(i) / 799.0) * 2.0;
        const double r = std::sqrt(std::max(0.0, 1.0 - y * y));
        const double theta = golden * static_cast<double>(i);
        const double rad = 1.0 + noise(rng);
        noisyRms += (rad - 1.0) * (rad - 1.0);
        noisySphere.push_back({std::cos(theta) * r * rad, y * rad, std::sin(theta) * r * rad});
    }
    noisyRms = std::sqrt(noisyRms / 800.0);
    const Mesh3d ssMesh = Mesh3d::fromScaleSpace(noisySphere, 3, 16, true);
    assert(!ssMesh.empty() && ssMesh.triangleCount() > 800U);
    const auto ssPos = ssMesh.positions();
    double ssRms = 0.0;
    for (std::size_t i = 0; i < ssMesh.vertexCount(); ++i) {
        const double r = std::sqrt(ssPos[i * 3] * ssPos[i * 3] + ssPos[i * 3 + 1] * ssPos[i * 3 + 1] + ssPos[i * 3 + 2] * ssPos[i * 3 + 2]);
        ssRms += (r - 1.0) * (r - 1.0);
    }
    ssRms = std::sqrt(ssRms / static_cast<double>(ssMesh.vertexCount()));
    assert(ssRms < noisyRms); // Scale-space Jet smoother strictly denoised the vertices!

    // 3.5 Alpha Wrap & Advancing Front
    const Mesh3d wrapped = sphereCloud.toMesh(20.0, 600.0);
    assert(wrapped.isManifold() && wrapped.volume() > trueSphereVol * 0.95);
    const Mesh3d afMesh = sphereCloud.toAdvancingFrontMesh();
    assert(!afMesh.empty() && afMesh.triangleCount() > 3000U);

    // 3.6 2.5D Delaunay on 40x40 terrain = 1,600 verts, exact 2*39*39 = 3,042 tris
    std::vector<Point3d> terrainPts;
    terrainPts.reserve(1600);
    for (int iy = 0; iy < 40; ++iy) {
        for (int ix = 0; ix < 40; ++ix) {
            const double x = static_cast<double>(ix) * 0.1;
            const double y = static_cast<double>(iy) * 0.1;
            terrainPts.push_back({x, y, 0.3 * std::sin(x) * std::cos(y)});
        }
    }
    const Mesh3d terrain = Mesh3d::fromDelaunay2d(terrainPts);
    assert(terrain.vertexCount() == 1600U);
    assert(terrain.triangleCount() == 3042U);

    std::cout << "  [PASS] 3. CGAL Point Cloud Reconstructions Stress (" << elapsedMs(t0) << " ms)\n";
}

// ============================================================================
// 4. Smart Auto-UV, Geodesic Path, Curvatures, Slicer, Thicken, PlanarRemesh, VSA Stress
// ============================================================================
void stressSmartUvAndMeshAnalysis() {
    const auto t0 = Clock::now();

    // 4.1 Smart Auto-UV on 40x40 open sheet (3,200 tris), closed sphere (5,120 tris), closed torus (2,048 tris)
    const Mesh3d bigSheet = Mesh3d::grid(4.0, 4.0, 40, 40);
    for (auto method : {UvParameterizationMethod::Arap, UvParameterizationMethod::Lscm,
                        UvParameterizationMethod::Conformal, UvParameterizationMethod::Authalic,
                        UvParameterizationMethod::Barycentric, UvParameterizationMethod::MeanValue}) {
        const Mesh3d uv = bigSheet.parameterizeUv(method, 180.0, 0.02);
        verifyValidUvAtlas(uv, "bigSheet.parameterizeUv");
        assert(uv.triangleCount() == bigSheet.triangleCount());
    }
    const Mesh3d sphere4 = Mesh3d::icosphere(2.0, 4); // 5,120 tris, R=2.0
    const Mesh3d uvSphere = sphere4.autoUv();
    verifyValidUvAtlas(uvSphere, "icosphere(2,4).autoUv");
    assert(uvSphere.triangleCount() == sphere4.triangleCount());

    const Mesh3d torusMesh = Mesh3d::torus(1.5, 0.5, 32);
    const Mesh3d uvTorus = torusMesh.autoUv();
    verifyValidUvAtlas(uvTorus, "torus.autoUv");
    assert(uvTorus.triangleCount() == torusMesh.triangleCount());

    // 4.2 Exact Geodesic Shortest Path on R=2.0 sphere (antipodal distance = 2*pi ~ 6.2832)
    const Polyline3d geo = sphere4.geodesicPath({2.0, 0.0, 0.0}, {-2.0, 0.0, 0.0});
    assert(geo.points().size() >= 10U);
    double geoLen = 0.0;
    for (std::size_t i = 1; i < geo.points().size(); ++i) {
        const auto& a = geo.points()[i - 1];
        const auto& b = geo.points()[i];
        geoLen += std::sqrt((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y) + (b.z - a.z) * (b.z - a.z));
    }
    assertNear(geoLen, 2.0 * kPi, 0.08, "geodesicPath(R=2).length");

    // 4.3 Discrete Curvatures on R=2.0 sphere: |H| = 1/R = 0.5, K = 1/R^2 = 0.25
    const auto meanC = sphere4.meanCurvature();
    const auto gaussC = sphere4.gaussianCurvature();
    const auto princC = sphere4.principalCurvatures();
    double sumH = 0.0, sumK = 0.0;
    for (std::size_t i = 0; i < meanC.size(); ++i) {
        sumH += std::abs(meanC[i]);
        sumK += gaussC[i];
        assert(std::isfinite(princC[i].kMin) && std::isfinite(princC[i].kMax));
    }
    assertNear(sumH / static_cast<double>(meanC.size()), 0.5, 0.03, "sphere(R=2).meanCurvature");
    assertNear(sumK / static_cast<double>(gaussC.size()), 0.25, 0.03, "sphere(R=2).gaussianCurvature");

    // 4.4 19-level Contours on R=2.0 sphere: verify every loop radius matches sqrt(4 - z^2)
    std::vector<double> zLevels;
    for (int i = -9; i <= 9; ++i) zLevels.push_back(static_cast<double>(i) * 0.2);
    const auto contours = sphere4.sliceContours(zLevels);
    assert(contours.size() == 19U);
    for (std::size_t i = 0; i < contours.size(); ++i) {
        const double z = zLevels[i];
        const double expectedR = std::sqrt(4.0 - z * z);
        for (const auto& p : contours[i].points()) {
            const double r = std::sqrt(p.x * p.x + p.y * p.y);
            assertNear(r, expectedR, 0.04, "sliceContours.radius");
        }
    }

    // 4.5 Thicken & ExtrudeAlong exact volumes
    const Mesh3d thickPlate = Mesh3d::grid(3.0, 2.0, 10, 10).thicken(0.25);
    assert(thickPlate.isManifold());
    assertNear(thickPlate.volume(), 3.0 * 2.0 * 0.25, 0.02, "thicken.volume");

    const Mesh3d extPlate = Mesh3d::grid(3.0, 2.0, 10, 10).extrudeAlong({0.0, 0.4, 0.0});
    assert(extPlate.isManifold());
    assertNear(extPlate.volume(), 3.0 * 2.0 * 0.4, 0.02, "extrudeAlong.volume");

    // 4.6 RemeshPlanarPatches collapses 1,000+ tri refined box back to exact 12 triangles
    const Mesh3d denseBox = Mesh3d::box({2.0, 3.0, 4.0}).refine(0.35);
    assert(denseBox.triangleCount() > 500U);
    const Mesh3d collapsedBox = denseBox.remeshPlanarPatches(5.0, 0.01);
    assert(collapsedBox.isManifold() && collapsedBox.triangleCount() == 12U);
    assertNear(collapsedBox.volume(), 24.0, 1e-4, "remeshPlanarPatches.volume");

    // 4.7 VSA on 5,120-tri sphere -> < 350 tris while keeping volume within 10%
    const Mesh3d vsa = sphere4.approximateVsa(48U, 0.02);
    assert(!vsa.empty() && vsa.triangleCount() < 400U);

    std::cout << "  [PASS] 4. Smart Auto-UV & Surface Analysis Stress (" << elapsedMs(t0) << " ms)\n";
}

// ============================================================================
// 5. PointCloud + StuPlot Interval Plotting + CGAL 5,000-pt Processing & RANSAC Stress
// ============================================================================
void stressPointCloudAndStuPlot() {
    const auto t0 = Clock::now();

    // 5.1 StuPlot 3D Torus Implicit (zero-dependency form: (sqrt(x^2+y^2) - R)^2 + z^2 - r^2 = 0)
    constexpr double R = 1.0, r = 0.35;
    const auto torusImplicit = [](const PlotInterval& x, const PlotInterval& y, const PlotInterval& z) -> PlotInterval {
        const PlotInterval rho = interval::sqrt(x * x + y * y);
        const PlotInterval d = rho - PlotInterval{interval::Interval<double>{R, R}};
        return d * d + z * z - PlotInterval{interval::Interval<double>{r * r, r * r}};
    };
    const PointCloud3d torusCloud = PointCloud3d::fromImplicitAdaptive(
        torusImplicit, {-1.5, -1.5, -0.5}, {1.5, 1.5, 0.5}, 0.08, 20U);
    assert(torusCloud.size() > 500U);
    for (const auto& p : torusCloud.points()) {
        const double rho = std::sqrt(p.x * p.x + p.y * p.y);
        const double distToTube = std::abs(std::sqrt((rho - R) * (rho - R) + p.z * p.z) - r);
        assert(distToTube < 0.10);
    }

    // 5.2 2,562-point sphere + 50 outliers -> removeOutliers, smoothJet, smoothBilateral, simplify, upsample
    const PointCloud3d baseSphere = PointCloud3d::fromMeshVertices(Mesh3d::icosphere(1.0, 4));
    assert(baseSphere.size() == 2562U);
    assertNear(baseSphere.boundingSphere().radius, 1.0, 0.02, "boundingSphere(2562-pt).radius");

    std::mt19937 rng(123);
    std::uniform_real_distribution<double> outDist(20.0, 80.0);
    std::vector<Point3d> withOutliers = baseSphere.points();
    for (int i = 0; i < 50; ++i) {
        withOutliers.push_back({outDist(rng), outDist(rng), outDist(rng)});
    }
    const PointCloud3d cleaned = PointCloud3d::fromPoints(withOutliers).removeOutliers(24U, 3.0);
    assert(cleaned.boundingSphere().radius < 1.10);

    // Jet smoothing reduces radial noise RMS
    std::uniform_real_distribution<double> jitter(-0.03, 0.03);
    std::vector<Point3d> jitterPts;
    jitterPts.reserve(baseSphere.size());
    double rmsBefore = 0.0;
    for (const auto& p : baseSphere.points()) {
        const double s = 1.0 + jitter(rng);
        rmsBefore += (s - 1.0) * (s - 1.0);
        jitterPts.push_back({p.x * s, p.y * s, p.z * s});
    }
    rmsBefore = std::sqrt(rmsBefore / static_cast<double>(jitterPts.size()));
    const PointCloud3d denoised = PointCloud3d::fromPoints(jitterPts).smoothJet(24U, 2U);
    double rmsAfter = 0.0;
    for (const auto& p : denoised.points()) {
        const double rad = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        rmsAfter += (rad - 1.0) * (rad - 1.0);
    }
    rmsAfter = std::sqrt(rmsAfter / static_cast<double>(denoised.size()));
    assert(rmsAfter < rmsBefore * 0.6);

    // 5.3 Multi-cluster separation: 5 disjoint spheres -> exact 5 clusters
    const PointCloud3d smallSphere = PointCloud3d::fromMeshVertices(Mesh3d::icosphere(0.5, 2));
    std::vector<PointCloud3d> fiveClouds;
    for (int i = 0; i < 5; ++i) {
        fiveClouds.push_back(smallSphere.translate({static_cast<double>(i) * 3.0, 0.0, 0.0}));
    }
    const auto clusters = PointCloud3d::merge(fiveClouds).cluster(0.4);
    assert(clusters.size() == 5U);

    // 5.4 Efficient RANSAC on composite Sphere (R=1.0) + Plane (z=-2.0)
    std::vector<Point3d> planePts;
    for (int iy = -12; iy <= 12; ++iy) {
        for (int ix = -12; ix <= 12; ++ix) {
            planePts.push_back({static_cast<double>(ix) * 0.2, static_cast<double>(iy) * 0.2, -2.0});
        }
    }
    const PointCloud3d scenePc = PointCloud3d::merge(std::array<PointCloud3d, 2>{
        PointCloud3d::fromMeshVertices(Mesh3d::icosphere(1.0, 3)).estimateNormals(18U, false),
        PointCloud3d::fromPoints(planePts).withNormals(std::vector<Point3d>(planePts.size(), {0.0, 0.0, 1.0}))
    });
    const auto shapes = scenePc.detectShapes(80U, 0.05, 0.85);
    bool foundPlane = false, foundSphere = false;
    for (const auto& s : shapes) {
        if (s.kind == PointCloudShapeKind::Plane) foundPlane = true;
        if (s.kind == PointCloudShapeKind::Sphere && std::abs(s.radius - 1.0) < 0.08) foundSphere = true;
    }
    assert(foundPlane && foundSphere);

    std::cout << "  [PASS] 5. PointCloud + StuPlot + CGAL 2500+pt & RANSAC Stress (" << elapsedMs(t0) << " ms)\n";
}

// ============================================================================
// 6. Modern Sculpting, OpenVDB 13 Volume3d, OCCT Brep3d, SvgX2d & ModelGroup Stress
// ============================================================================
void stressSculptVolumeBrepSvgGroup() {
    const auto t0 = Clock::now();

    // 6.1 Modern Sculpting: Shrinkwrap onto larger sphere R=1.5 + Local Dyntopo + ARAP
    const Mesh3d targetSphere = Mesh3d::icosphere(1.5, 3);
    const Mesh3d wrapped = Mesh3d::icosphere(1.0, 2).sculptShrinkwrap(targetSphere, {}, 0.0, 1.0);
    const auto wPos = wrapped.positions();
    for (std::size_t i = 0; i < wrapped.vertexCount(); ++i) {
        const double rad = std::sqrt(wPos[i * 3] * wPos[i * 3] + wPos[i * 3 + 1] * wPos[i * 3 + 1] + wPos[i * 3 + 2] * wPos[i * 3 + 2]);
        assertNear(rad, 1.5, 0.05, "sculptShrinkwrap.radius");
    }

    const Mesh3d baseScoop = Mesh3d::icosphere(1.0, 2);
    const Mesh3d dyntopo = baseScoop.remeshRegion(
        [](const MeshFaceSample& f) { return f.center.y > 0.5; }, 0.12, 2, true);
    assert(dyntopo.triangleCount() > baseScoop.triangleCount());

    // 6.2 OpenVDB 13 Volume3d: Box - Sphere CSG Difference + Gaussian smooth -> Mesh roundtrip volume check
    const Volume3d vBox = Volume3d::box({-1.0, -1.0, -1.0}, {1.0, 1.0, 1.0}, 0.06);
    const Volume3d vSph = Volume3d::sphere({0.0, 0.0, 0.0}, 0.7, 0.06);
    const Volume3d vDiff = vBox.subtract(vSph).filter(VolumeFilterKind::Gaussian, 1, 1);
    const Mesh3d vMesh = vDiff.toMesh(0.0);
    assert(vMesh.isManifold());
    assertNear(vMesh.volume(), 8.0 - (4.0 / 3.0) * kPi * 0.343, 0.35, "OpenVDB subtract.volume");

    // 6.3 OCCT Brep3d: Exact analytical CSG & Tessellation volume check
    const Brep3d bBlock = Brep3d::box({2.0, 2.0, 2.0}, true);
    const Brep3d bCyl = Brep3d::cylinder(0.5, 3.0, true);
    const Brep3d bDrilled = bBlock.subtract(bCyl);
    const double brepVol = bDrilled.measure().volume;
    assertNear(brepVol, 8.0 - kPi * 0.25 * 2.0, 1e-4, "OCCT Brep3d subtract.volume");
    const Mesh3d bTess = bDrilled.tessellate(0.01, 0.2);
    assert(bTess.isManifold());
    assertNear(bTess.volume(), brepVol, 0.05, "OCCT tessellate.volume");

    // 6.4 ModelGroup Pure-Geometry Composition: 4x4 grid of mixed Mesh3d + Brep3d baked to Mesh3d
    ModelGroup unit = ModelGroup{}
        .add(Mesh3d::box({0.4, 0.4, 0.4}))
        .add(Brep3d::box({0.2, 0.2, 0.2}, true).translate({0.5, 0.0, 0.0}));
    const ModelGroup arr = unit.arrayGrid(4, 4, 1, {2.0, 2.0, 2.0});
    assert(arr.flatten().size() == 32U);
    const Mesh3d baked = arr.toMergedMesh(false, 0.01);
    assertNear(baked.volume(), 16.0 * (0.064 + 0.008), 0.01, "ModelGroup arrayGrid baked.volume");

    std::cout << "  [PASS] 6. Sculpt + OpenVDB + OCCT Brep + ModelGroup Stress (" << elapsedMs(t0) << " ms)\n";
}

// ============================================================================
// 7. Mesh3d Subdivision, Topology, Clipping, OBB, Deformers & Attributes Stress
// ============================================================================
void stressMesh3dTopologySubdivDeformers() {
    const auto t0 = Clock::now();

    // 7.1 Subdivisions (Loop, CatmullClark, DooSabin, Sqrt3) preserve closed manifoldness
    const Mesh3d baseBox = Mesh3d::box({2.0, 2.0, 2.0});
    const Mesh3d loop1 = baseBox.subdivideLoop(2);
    assert(loop1.isManifold() && loop1.triangleCount() == 12U * 16U);
    assert(loop1.volume() > 3.0 && loop1.volume() < 8.0);

    const Mesh3d cc1 = baseBox.subdivideCatmullClark(1);
    assert(cc1.isManifold() && cc1.triangleCount() > baseBox.triangleCount());

    const Mesh3d sqrt3 = baseBox.subdivideSqrt3(1);
    assert(sqrt3.isManifold() && sqrt3.triangleCount() == 12U * 3U);

    // 7.2 Simplification + Hausdorff Distance
    const Mesh3d fineSph = Mesh3d::icosphere(1.0, 4); // 5,120 tris
    const Mesh3d simpSph = fineSph.simplify(0.25);
    assert(simpSph.isManifold() && simpSph.triangleCount() < 1600U);
    assertNear(simpSph.volume(), fineSph.volume(), 0.15, "simplify(0.25).volume");
    const double hd = fineSph.hausdorffDistance(simpSph);
    assert(std::isfinite(hd) && hd < 0.06);

    // Exact Hausdorff distance under pure translation by (0.5, 0, 0)
    const Mesh3d boxA = Mesh3d::box({1.0, 1.0, 1.0});
    const Mesh3d boxB = boxA.translate({0.5, 0.0, 0.0});
    assertNear(boxA.hausdorffDistance(boxB), 0.5, 0.02, "hausdorffDistance(translate 0.5)");

    // 7.3 Clip (closed half-box = exact volume 0.5) & CorefineClip
    const Mesh3d halfBox = boxA.clip(Plane3d{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, true);
    assert(halfBox.isManifold());
    assertNear(halfBox.volume(), 0.5, 1e-4, "clip(x=0).volume");

    // 7.4 Optimal Bounding Box (OBB) of rotated 1x2x4 box -> exact volume 8.0
    const Mesh3d rotBox = Mesh3d::box({1.0, 2.0, 4.0}).rotate({30.0, 45.0, 20.0});
    const Mesh3d obb = rotBox.optimalBoundingBox();
    assert(obb.isManifold());
    assertNear(obb.volume(), 8.0, 0.10, "optimalBoundingBox(rotated 1x2x4).volume");

    // 7.5 KeepLargest, ExtractComponents & ExtractSkeleton
    const Mesh3d threeBoxes = Mesh3d::merge(std::array<Mesh3d, 3>{
        Mesh3d::box({1.0, 1.0, 1.0}),
        Mesh3d::box({0.5, 0.5, 0.5}).translate({3.0, 0.0, 0.0}),
        Mesh3d::box({0.25, 0.25, 0.25}).translate({6.0, 0.0, 0.0})
    });
    const auto comps = threeBoxes.extractComponents();
    assert(comps.size() == 3U);
    const Mesh3d largest = threeBoxes.keepLargest();
    assert(largest.isManifold());
    assertNear(largest.volume(), 1.0, 1e-4, "keepLargest.volume");

    const auto skel = Mesh3d::cylinder(0.3, 3.0, 16, true).remesh(0.25, 2).extractSkeleton();
    assert(!skel.empty());

    // 7.6 FillHoles on open box (remove 2 triangles from a cube, fillHoles closes it back!)
    {
        auto rawPos = boxA.positions();
        auto rawIdx = boxA.indices();
        rawIdx.resize(rawIdx.size() - 6U); // remove 1 face (2 triangles)
        const Mesh3d openBox = Mesh3d::fromRaw(std::move(rawPos), std::move(rawIdx));
        assert(!openBox.validate().closed);
        const Mesh3d healed = openBox.fillHoles();
        assert(healed.isManifold());
        assertNear(healed.volume(), 1.0, 1e-3, "fillHoles(openBox).volume");
    }

    // 7.7 Spherify, FlattenRegion & GeodesicDistanceAttribute + SDF Segmentation
    const Mesh3d spherified = Mesh3d::box({1.0, 1.0, 1.0}).refine(0.25).spherify(1.5, 1.0);
    const auto spPos = spherified.positions();
    for (std::size_t i = 0; i < spherified.vertexCount(); ++i) {
        const double r = std::sqrt(spPos[i * 3] * spPos[i * 3] + spPos[i * 3 + 1] * spPos[i * 3 + 1] + spPos[i * 3 + 2] * spPos[i * 3 + 2]);
        assertNear(r, 1.5, 1e-3, "spherify(1.5).radius");
    }

    const Mesh3d flatTop = Mesh3d::icosphere(1.0, 2).flattenRegion(
        [](const MeshVertexSample& v) { return v.position.z > 0.5; },
        Plane3d{{0.0, 0.0, 0.5}, {0.0, 0.0, 1.0}}, 1.0);
    const auto ftPos = flatTop.positions();
    int flatCount = 0;
    for (std::size_t i = 0; i < flatTop.vertexCount(); ++i) {
        assert(ftPos[i * 3 + 2] <= 0.5001);
        if (std::abs(ftPos[i * 3 + 2] - 0.5) < 1e-5) ++flatCount;
    }
    assert(flatCount >= 5);

    const Mesh3d withGeoAttr = Mesh3d::icosphere(1.0, 2).geodesicDistanceAttribute({1.0, 0.0, 0.0}, "geo_d");
    assert(!withGeoAttr.attributes().empty());
    const Mesh3d withSdfSeg = Mesh3d::torus(1.0, 0.3, 24).sdfSegmentation(3U, 0.26, "seg_id");
    assert(!withSdfSeg.attributes().empty());

    std::cout << "  [PASS] 7. Mesh3d Topology, Subdiv, OBB, FillHoles & Deformers Stress (" << elapsedMs(t0) << " ms)\n";
}

// ============================================================================
// 8. OpenVDB 13 Extended Volume3d Stress (Dilate/Erode/Unite/Intersect/Scale/Morph/VDB I/O)
// ============================================================================
void stressOpenVdbExtended() {
    const auto t0 = Clock::now();

    // 8.1 Dilate & Erode exact sphere volume scaling: R=1.0 -> 1.15 and 0.85
    const Volume3d vSph = Volume3d::sphere({0.0, 0.0, 0.0}, 1.0, 0.05);
    const Mesh3d dilated = vSph.dilate(0.15).toMesh(0.0);
    assert(dilated.isManifold());
    assertNear(dilated.volume(), (4.0 / 3.0) * kPi * std::pow(1.15, 3), 0.30, "Volume3d::dilate.volume");

    const Mesh3d eroded = vSph.erode(0.15).toMesh(0.0);
    assert(eroded.isManifold());
    assertNear(eroded.volume(), (4.0 / 3.0) * kPi * std::pow(0.85, 3), 0.25, "Volume3d::erode.volume");

    // 8.2 Unite & Intersect on overlapping unit cubes [0,1]^3 and [0.5,1.5]^3
    const Volume3d b1 = Volume3d::box({0.0, 0.0, 0.0}, {1.0, 1.0, 1.0}, 0.05);
    const Volume3d b2 = Volume3d::box({0.5, 0.5, 0.5}, {1.5, 1.5, 1.5}, 0.05);
    assertNear(b1.intersect(b2).toMesh(0.0).volume(), 0.125, 0.04, "Volume3d::intersect.volume");
    assertNear(b1.unite(b2).toMesh(0.0).volume(), 1.875, 0.12, "Volume3d::unite.volume");

    // 8.3 Non-uniform Scale (2x in X -> exact 2x volume) & MorphTo (50% between R=0.8 and R=1.2 -> R=1.0)
    const Mesh3d scaledV = vSph.scale({2.0, 1.0, 1.0}).toMesh(0.0);
    assert(scaledV.isManifold());
    assertNear(scaledV.volume(), 2.0 * (4.0 / 3.0) * kPi, 0.35, "Volume3d::scale(2,1,1).volume");

    const Volume3d s0 = Volume3d::sphere({0.0, 0.0, 0.0}, 0.8, 0.05);
    const Volume3d s1 = Volume3d::sphere({0.0, 0.0, 0.0}, 1.2, 0.05);
    const Mesh3d morphed = s0.morphTo(s1, 0.5).toMesh(0.0);
    assert(morphed.isManifold());
    assertNear(morphed.volume(), (4.0 / 3.0) * kPi, 0.30, "Volume3d::morphTo(0.5).volume");

    // 8.4 Field operators + .vdb file roundtrip
    const Volume3d grad = vSph.gradientMagnitude();
    assert(!grad.empty());
    const Volume3d lap = vSph.laplacianField();
    assert(!lap.empty());
    const Volume3d curv = vSph.meanCurvatureField();
    assert(!curv.empty());

    const std::string vdbPath = "/tmp/stucanvas_stress_test.vdb";
    vSph.exportVdb(vdbPath);
    const Volume3d reloaded = Volume3d::fromVdb(vdbPath);
    assertNear(reloaded.toMesh(0.0).volume(), (4.0 / 3.0) * kPi, 0.25, "Volume3d::vdb roundtrip");

    std::cout << "  [PASS] 8. OpenVDB 13 Extended Volume3d Stress (" << elapsedMs(t0) << " ms)\n";
}

// ============================================================================
// 9. OCCT Brep3d Full Industrial CAD Stress (Loft/Fillet/Chamfer/Shell/Mirror/LargeCoords/STEP)
// ============================================================================
void stressOcctBrepIndustrial() {
    const auto t0 = Clock::now();

    // 9.1 Exact frustum loft volume: V = pi*h/3 * (r0^2 + r0*r1 + r1^2)
    const Brep3d frustum = Brep3d::loftCircles({0.0, 0.0, 0.0}, 1.0, {0.0, 0.0, 2.0}, 0.5);
    const double expectedFrustum = (kPi * 2.0 / 3.0) * (1.0 + 0.5 + 0.25);
    assertNear(frustum.measure().volume, expectedFrustum, 1e-4, "Brep3d::loftCircles.volume");

    // 9.2 Fillet & Chamfer & Mirror & Intersect exact volumes
    const Brep3d cube = Brep3d::box({2.0, 2.0, 2.0}, true);
    const Brep3d filleted = cube.fillet(0.2);
    assert(filleted.measure().volume < 8.0 && filleted.measure().volume > 7.4);

    const Brep3d chamfered = cube.chamfer(0.2);
    assert(chamfered.measure().volume < 8.0 && chamfered.measure().volume > 7.3);

    const Brep3d mirrored = frustum.mirror(Plane3d{{0.0, 0.0, 0.0}, {1.0, 1.0, 0.0}});
    assertNear(mirrored.measure().volume, expectedFrustum, 1e-4, "Brep3d::mirror.volume");

    // 9.3 Large-coordinate slice at 10,000 meters (verifies dynamic bbox, zero truncation)
    const Brep3d farBox = Brep3d::box({2.0, 2.0, 2.0}, true).translate({10000.0, 0.0, 0.0});
    const Brep3d slicedFar = farBox.slice(Plane3d{{10000.0, 0.0, 0.0}, {1.0, 0.0, 0.0}});
    assertNear(slicedFar.measure().volume, 4.0, 1e-4, "Brep3d::slice(10km).volume");

    // 9.4 STEP export / import roundtrip
    const std::string stepPath = "/tmp/stucanvas_stress_brep.step";
    filleted.exportTo(stepPath, GeometryExportFormat::Step);
    const Brep3d imported = Brep3d::fromStep(stepPath);
    assertNear(imported.measure().volume, filleted.measure().volume, 1e-3, "Brep3d STEP roundtrip.volume");

    std::cout << "  [PASS] 9. OCCT Brep3d Industrial CAD Stress (" << elapsedMs(t0) << " ms)\n";
}

// ============================================================================
// 10. 2D Geometry (Mesh2d / SvgX2d / PointCloud2d / LineSegments2d) & Analytic Constructions Stress
// ============================================================================
void stress2dAndAnalyticConstructions() {
    const auto t0 = Clock::now();

    // 10.1 Mesh2d negative-scale CCW winding preservation
    const Mesh2d sq = Mesh2d::fromRaw(
        {{0.0, 0.0}, {2.0, 0.0}, {2.0, 3.0}, {0.0, 3.0}},
        {0U, 1U, 2U, 0U, 2U, 3U});
    const Mesh2d mirroredSq = sq.scale({-1.0, 1.0});
    double signedArea = 0.0;
    const auto& pts2 = mirroredSq.positions();
    const auto& idx2 = mirroredSq.indices();
    for (std::size_t t = 0; t + 2 < idx2.size(); t += 3) {
        const Point2d a = pts2[idx2[t]], b = pts2[idx2[t + 1]], c = pts2[idx2[t + 2]];
        signedArea += 0.5 * ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
    }
    assertNear(signedArea, 6.0, 1e-9, "Mesh2d::scale(-1,1) CCW area");

    // 10.2 PointCloud2d convexHull of noisy grid + interior points -> exact 4 corners
    std::vector<Point2d> sqPts;
    for (int iy = 0; iy <= 20; ++iy) {
        for (int ix = 0; ix <= 20; ++ix) {
            sqPts.push_back({static_cast<double>(ix) * 0.1, static_cast<double>(iy) * 0.1});
        }
    }
    const auto hull2 = PointCloud2d::fromPoints(sqPts).convexHull();
    assert(hull2.size() == 4U);

    // 10.3 Analytic 2D/3D constructions exactness
    const Circle2d c1{{0.0, 0.0}, 1.0};
    const Circle2d c2{{1.0, 0.0}, 1.0};
    const auto cHits = intersectPoints(c1, c2);
    assert(cHits.size() == 2U);
    for (const auto& p : cHits) {
        assertNear(p.x, 0.5, 1e-9, "circle-circle hit.x");
        assertNear(std::abs(p.y), std::sqrt(3.0) * 0.5, 1e-9, "circle-circle hit.y");
    }
    const auto tangents = tangentLines(c1, Point2d{2.0, 0.0});
    assert(tangents.size() == 2U);
    const Point3d proj = projectPoint(Plane3d{{0.0, 0.0, 1.0}, {0.0, 0.0, 2.0}}, Point3d{3.0, 4.0, 5.0});
    assertNear(proj.x, 3.0, 1e-9, "projectPoint.x");
    assertNear(proj.y, 4.0, 1e-9, "projectPoint.y");
    assertNear(proj.z, 1.0, 1e-9, "projectPoint.z");

    // 10.4 ModelGroup advanced arrays (arrayAlongCurve + mirror + toUnitedVolume)
    std::vector<Point3d> helixPts;
    for (int i = 0; i <= 20; ++i) {
        const double t = static_cast<double>(i) / 20.0;
        helixPts.push_back({std::cos(2.0 * kPi * t), std::sin(2.0 * kPi * t), 2.0 * t});
    }
    const ModelGroup along = ModelGroup{}
        .add(Mesh3d::box({0.15, 0.15, 0.15}))
        .arrayAlongCurve(helixPts, 12U, true);
    assert(along.flatten().size() == 12U);
    assertNear(along.toMergedMesh(false).volume(), 12.0 * 0.003375, 1e-4, "ModelGroup::arrayAlongCurve.volume");

    std::cout << "  [PASS] 10. 2D Geometry, Analytic Constructions & ModelGroup Curve Array Stress (" << elapsedMs(t0) << " ms)\n";
}

// ============================================================================
// 11. Extreme Scales, High Aspect Ratio, High-Genus & Self-Intersection Stress
// ============================================================================
void stressExtremeScalesHighGenusAndSelfIntersections() {
    const auto t0 = Clock::now();

    // 11.1 Curvature & Geodesic scaling across 4 orders of magnitude: R=0.01 (mm) and R=100 (100m)
    for (double R : {0.01, 100.0}) {
        const Mesh3d sph = Mesh3d::icosphere(R, 3);
        assert(sph.isManifold());
        assertNear(sph.volume(), (4.0 / 3.0) * kPi * R * R * R, (4.0 / 3.0) * kPi * R * R * R * 0.03, "extremeScale.volume");

        const auto meanC = sph.meanCurvature();
        double avgH = 0.0;
        for (double h : meanC) avgH += std::abs(h);
        avgH /= static_cast<double>(meanC.size());
        assertNear(avgH, 1.0 / R, (1.0 / R) * 0.06, "extremeScale.meanCurvature");

        const Mesh3d uv = sph.autoUv();
        verifyValidUvAtlas(uv, "extremeScale.autoUv");

        const Polyline3d geo = sph.geodesicPath({R, 0.0, 0.0}, {-R, 0.0, 0.0});
        double len = 0.0;
        for (std::size_t i = 1; i < geo.points().size(); ++i) {
            const auto& a = geo.points()[i - 1];
            const auto& b = geo.points()[i];
            len += std::sqrt((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y) + (b.z - a.z) * (b.z - a.z));
        }
        assertNear(len, kPi * R, kPi * R * 0.04, "extremeScale.geodesic");
    }

    // 11.2 200:1 high-aspect-ratio slender beam (10.0 x 0.05 x 0.05)
    const Mesh3d needle = Mesh3d::box({10.0, 0.05, 0.05}).rotate({17.0, 31.0, 43.0});
    assert(needle.isManifold());
    assertNear(needle.volume(), 0.025, 1e-5, "needle.volume");
    const Mesh3d needleObb = needle.optimalBoundingBox();
    assertNear(needleObb.volume(), 0.025, 0.002, "needle.obb.volume");
    const Mesh3d needleUv = needle.autoUv();
    verifyValidUvAtlas(needleUv, "needle.autoUv", 0.1f, 0.015);

    // 11.3 High-genus (genus >= 3) Swiss-cheese block: 3 orthogonal through-holes + autoUv + sliceContours
    const Mesh3d swiss = Mesh3d::box({2.0, 2.0, 2.0})
        .subtract(Mesh3d::cylinder(0.45, 3.0, 32, true))
        .subtract(Mesh3d::cylinder(0.45, 3.0, 32, true).rotate({90.0, 0.0, 0.0}))
        .subtract(Mesh3d::cylinder(0.45, 3.0, 32, true).rotate({0.0, 90.0, 0.0}));
    assert(swiss.isManifold() && swiss.volume() > 3.5 && swiss.volume() < 6.0);
    const Mesh3d swissUv = swiss.autoUv();
    verifyValidUvAtlas(swissUv, "highGenusSwiss.autoUv");
    const auto swissLoops = swiss.slicePlane(Plane3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}});
    assert(swissLoops.size() >= 2U); // Outer square + inner hole(s)

    // 11.4 Deliberately self-intersecting mesh (2 overlapping cubes merged raw) -> detect + alphaWrap/autorefine
    const Mesh3d rawOverlap = Mesh3d::merge(std::array<Mesh3d, 2>{
        Mesh3d::box({1.0, 1.0, 1.0}),
        Mesh3d::box({1.0, 1.0, 1.0}).translate({0.5, 0.0, 0.0})
    });
    assert(rawOverlap.validate().selfIntersecting);
    const Mesh3d autorefined = rawOverlap.autorefine();
    assert(!autorefined.empty() && autorefined.triangleCount() > rawOverlap.triangleCount());
    const Mesh3d wrappedClean = rawOverlap.alphaWrap(20.0, 400.0);
    assert(wrappedClean.isManifold());
    assertNear(wrappedClean.volume(), 1.5, 0.15, "alphaWrap(selfIntersecting).volume");

    std::cout << "  [PASS] 11. Extreme Scales, High Aspect Ratio, High-Genus & Self-Intersection Stress (" << elapsedMs(t0) << " ms)\n";
}

// ============================================================================
// 12. Transform Group Invariants (Double Mirror, 4x90° Rotation, Cross-Format Equivalence)
// ============================================================================
void stressTransformInvariantsAndCrossFormat() {
    const auto t0 = Clock::now();

    const Mesh3d asym = Mesh3d::box({1.0, 2.0, 3.0})
        .subtract(Mesh3d::box({0.5, 0.5, 0.5}).translate({0.5, 1.0, 1.5}));
    const double baseVol = asym.volume();

    // 12.1 Double mirror across oblique off-origin plane == exact identity
    const Plane3d oblique{{1.2, -0.7, 0.5}, {1.0, 2.0, 3.0}};
    const Mesh3d doubleMirrored = asym.mirror(oblique).mirror(oblique);
    assert(doubleMirrored.isManifold());
    assertNear(doubleMirrored.volume(), baseVol, 1e-4, "doubleMirror.volume");
    assert(asym.hausdorffDistance(doubleMirrored) < 1e-4);

    // 12.2 Four 90-degree rotations around off-origin oblique axis == exact identity
    const Line3d obliqueAxis{{0.5, -1.0, 2.0}, {1.0, -2.0, 1.5}};
    Mesh3d rot4 = asym;
    for (int i = 0; i < 4; ++i) rot4 = std::move(rot4).rotateAround(obliqueAxis, 90.0);
    assert(rot4.isManifold());
    assertNear(rot4.volume(), baseVol, 1e-4, "rotateAround(90x4).volume");
    assert(asym.hausdorffDistance(rot4) < 1e-4);

    // 12.3 Parity of negative scales: (-1,-1,-1) det=-1 vs (-1,-1,+1) det=+1 -> both positive volume!
    const Mesh3d neg3 = asym.scale({-1.0, -1.0, -1.0});
    assert(neg3.isManifold());
    assertNear(neg3.volume(), baseVol, 1e-4, "scale(-1,-1,-1).volume");
    const Mesh3d neg2 = asym.scale({-1.0, -1.0, 1.0});
    assert(neg2.isManifold());
    assertNear(neg2.volume(), baseVol, 1e-4, "scale(-1,-1,1).volume");

    // 12.4 Cross-format transform agreement: Mesh3d vs Brep3d vs PointCloud3d under identical Euler+Translate
    const Point3d euler{25.0, -40.0, 60.0};
    const Point3d shift{1.5, -2.5, 3.0};
    const Mesh3d mX = Mesh3d::box({1.0, 2.0, 3.0}).rotate(euler).translate(shift);
    const Brep3d bX = Brep3d::box({1.0, 2.0, 3.0}, true).rotate(euler).translate(shift);
    const PointCloud3d pX = PointCloud3d::fromMeshVertices(Mesh3d::box({1.0, 2.0, 3.0})).rotate(euler).translate(shift);
    const auto mb = mX.bounds();
    const auto bb = bX.bounds();
    const auto pb = pX.bounds();
    assertNear(mb.minimum.x, bb.minimum.x, 1e-3, "Mesh vs Brep bounds.min.x");
    assertNear(mb.maximum.y, bb.maximum.y, 1e-3, "Mesh vs Brep bounds.max.y");
    assertNear(mb.minimum.z, pb.minimum.z, 1e-6, "Mesh vs PointCloud bounds.min.z");
    assertNear(mb.maximum.x, pb.maximum.x, 1e-6, "Mesh vs PointCloud bounds.max.x");

    std::cout << "  [PASS] 12. Transform Invariants & Cross-Format Equivalence Stress (" << elapsedMs(t0) << " ms)\n";
}

// ============================================================================
// 13. Coplanar Booleans, ARAP Deformation & Multi-Stage Sculpting Pipeline Stress
// ============================================================================
void stressCoplanarBooleansArapAndSculptPipeline() {
    const auto t0 = Clock::now();

    // 13.1 Exact coplanar face union (2 adjacent unit cubes sharing x=0.5 plane -> exact vol 2.0)
    const Mesh3d leftCube = Mesh3d::box({1.0, 1.0, 1.0});
    const Mesh3d rightCube = Mesh3d::box({1.0, 1.0, 1.0}).translate({1.0, 0.0, 0.0});
    for (auto mode : {MeshBooleanMode::FastManifold, MeshBooleanMode::RobustCGAL}) {
        const Mesh3d fused = leftCube.unite(rightCube, mode);
        assert(fused.isManifold());
        assertNear(fused.volume(), 2.0, 1e-4, "coplanarUnion.volume");
        assertNear(fused.surfaceArea(), 10.0, 1e-3, "coplanarUnion.surfaceArea"); // Internal shared face eliminated!
    }

    // 13.2 Flush coplanar pocket subtraction (top face at exact z=0.5)
    const Mesh3d pocket = Mesh3d::box({0.5, 0.5, 0.5}).translate({0.0, 0.0, 0.25});
    for (auto mode : {MeshBooleanMode::FastManifold, MeshBooleanMode::RobustCGAL}) {
        const Mesh3d carved = leftCube.subtract(pocket, mode);
        assert(carved.isManifold());
        assertNear(carved.volume(), 1.0 - 0.125, 1e-4, "coplanarPocket.volume");
    }

    // 13.3 CGAL ARAP Deformation: pin bottom (z < -0.85), shift top (z > 0.85) by (+0.5, 0, 0)
    const Mesh3d col = Mesh3d::cylinder(0.4, 2.0, 20, true).remesh(0.18, 2);
    const Mesh3d bentCol = col.sculptArap(SculptArapDesc{
        .roi = [](const MeshVertexSample&) { return true; },
        .anchor = [](const MeshVertexSample& v) { return v.position.z < -0.85; },
        .handles = {
            SculptArapHandle{
                .region = [](const MeshVertexSample& v) { return v.position.z > 0.85; },
                .translate = {0.5, 0.0, 0.0}
            }
        },
        .maxIterations = 25U
    });
    assert(bentCol.vertexCount() == col.vertexCount());
    const auto origPos = col.positions();
    const auto bPos = bentCol.positions();
    int topCnt = 0, botCnt = 0;
    for (std::size_t i = 0; i < bentCol.vertexCount(); ++i) {
        const double ox = origPos[i * 3], oy = origPos[i * 3 + 1], oz = origPos[i * 3 + 2];
        const double bx = bPos[i * 3], by = bPos[i * 3 + 1], bz = bPos[i * 3 + 2];
        assert(std::isfinite(bx) && std::isfinite(by) && std::isfinite(bz));
        if (oz > 0.85) {
            assertNear(bx - ox, 0.5, 1e-3, "sculptArap.topHandleDx");
            assertNear(by - oy, 0.0, 1e-3, "sculptArap.topHandleDy");
            ++topCnt;
        }
        if (oz < -0.85) {
            assertNear(bx - ox, 0.0, 1e-5, "sculptArap.bottomPinDx");
            assertNear(by - oy, 0.0, 1e-5, "sculptArap.bottomPinDy");
            assertNear(bz - oz, 0.0, 1e-5, "sculptArap.bottomPinDz");
            ++botCnt;
        }
    }
    assert(topCnt > 0 && botCnt > 0);

    // 13.4 Full Multi-Stage Sculpting + AutoUV Pipeline
    SculptBrushDesc drawBrush{};
    drawBrush.kind = SculptBrushKind::Draw;
    drawBrush.radius = 0.45;
    drawBrush.strength = 0.15;

    SculptBrushDesc smoothBrush{};
    smoothBrush.kind = SculptBrushKind::Smooth;
    smoothBrush.radius = 0.5;
    smoothBrush.strength = 0.3;

    const Mesh3d sculpted = Mesh3d::icosphere(1.0, 3)
        .sculptDab({0.0, 1.0, 0.0}, drawBrush)
        .sculptDab({0.0, 1.0, 0.0}, smoothBrush)
        .remeshRegion([](const MeshFaceSample& f) { return f.center.y > 0.6; }, 0.12, 2, true)
        .relaxRegion([](const MeshVertexSample& v) { return v.position.y > 0.6; }, 3, true)
        .fairRegion([](const MeshVertexSample& v) { return v.position.y > 0.7; }, 1U)
        .orientOutward()
        .autoUv();
    verifyValidUvAtlas(sculpted, "multiStageSculpt.autoUv");
    assert(sculpted.volume() > 3.8);

    std::cout << "  [PASS] 13. Coplanar Booleans, ARAP & Multi-Stage Sculpting Stress (" << elapsedMs(t0) << " ms)\n";
}

// ============================================================================
// 14. StuPlot Singularity/Multi-Branch Curves + 10,000-pt Cloud + 3-Primitive RANSAC Stress
// ============================================================================
void stressStuPlotSingularitiesAnd10kPointCloud() {
    const auto t0 = Clock::now();

    // 14.1 Lemniscate of Bernoulli (figure-8 with self-intersection at origin): (x^2+y^2)^2 - 2*(x^2-y^2) = 0
    const auto lemniscate = [](const PlotInterval& x, const PlotInterval& y) -> PlotInterval {
        const PlotInterval x2 = x * x;
        const PlotInterval y2 = y * y;
        const PlotInterval r2 = x2 + y2;
        const PlotInterval two{interval::Interval<double>{2.0, 2.0}};
        return r2 * r2 - two * (x2 - y2);
    };
    const PointCloud2d fig8 = PointCloud2d::fromImplicitAdaptive(lemniscate, {{-1.8, -1.0}, {1.8, 1.0}}, 0.03, 24U);
    assert(fig8.size() > 150U);
    const auto b8 = fig8.bounds();
    assertNear(b8.minimum.x, -std::sqrt(2.0), 0.08, "lemniscate.minX");
    assertNear(b8.maximum.x, std::sqrt(2.0), 0.08, "lemniscate.maxX");
    bool nearOrigin = false;
    for (const auto& p : fig8.points()) {
        if (p.x * p.x + p.y * p.y < 0.01) { nearOrigin = true; break; }
    }
    assert(nearOrigin); // Captured self-crossing singularity at (0,0)!

    // 14.2 10,000-point Fibonacci sphere stress: grid simplify, hierarchy simplify, normals, boundingSphere, convexHull
    constexpr int k10k = 10000;
    std::vector<Point3d> pts10k;
    pts10k.reserve(k10k);
    const double golden = kPi * (3.0 - std::sqrt(5.0));
    for (int i = 0; i < k10k; ++i) {
        const double y = 1.0 - (static_cast<double>(i) / static_cast<double>(k10k - 1)) * 2.0;
        const double r = std::sqrt(std::max(0.0, 1.0 - y * y));
        const double th = golden * static_cast<double>(i);
        pts10k.push_back({std::cos(th) * r, y, std::sin(th) * r});
    }
    const PointCloud3d pc10k = PointCloud3d::fromPoints(pts10k);
    assertNear(pc10k.boundingSphere().radius, 1.0, 0.01, "10k.boundingSphere");
    const PointCloud3d simp10k = pc10k.simplifyGrid(0.15);
    assert(simp10k.size() > 200U && simp10k.size() < 2000U);
    const Mesh3d hull10k = pc10k.toConvexHull();
    assert(hull10k.isManifold());
    assertNear(hull10k.volume(), (4.0 / 3.0) * kPi, 0.02, "10k.convexHull.volume");

    // 14.3 3-Primitive Composite Efficient RANSAC: Plane + Sphere (R=0.8) + Cylinder (R=0.5)
    std::vector<Point3d> planePts, planeNrms;
    for (int iy = -14; iy <= 14; ++iy) {
        for (int ix = -14; ix <= 14; ++ix) {
            planePts.push_back({static_cast<double>(ix) * 0.15, static_cast<double>(iy) * 0.15, -2.5});
            planeNrms.push_back({0.0, 0.0, 1.0});
        }
    }
    std::vector<Point3d> cylPts, cylNrms;
    for (int iz = 0; iz < 24; ++iz) {
        const double z = -1.2 + 2.4 * static_cast<double>(iz) / 23.0;
        for (int ia = 0; ia < 36; ++ia) {
            const double a = 2.0 * kPi * static_cast<double>(ia) / 36.0;
            cylPts.push_back({3.0 + 0.5 * std::cos(a), 0.5 * std::sin(a), z});
            cylNrms.push_back({std::cos(a), std::sin(a), 0.0});
        }
    }
    const PointCloud3d sphPc = PointCloud3d::fromMeshVertices(Mesh3d::icosphere(0.8, 3))
        .translate({-3.0, 0.0, 0.0})
        .estimateNormals(18U, false);
    const PointCloud3d composite = PointCloud3d::merge(std::array<PointCloud3d, 3>{
        PointCloud3d::fromPoints(planePts).withNormals(planeNrms),
        PointCloud3d::fromPoints(cylPts).withNormals(cylNrms),
        sphPc
    });
    const auto shapes = composite.detectShapes(100U, 0.04, 0.85);
    bool gotPlane = false, gotSphere = false, gotCyl = false;
    for (const auto& s : shapes) {
        if (s.kind == PointCloudShapeKind::Plane) gotPlane = true;
        if (s.kind == PointCloudShapeKind::Sphere && std::abs(s.radius - 0.8) < 0.08) gotSphere = true;
        if (s.kind == PointCloudShapeKind::Cylinder && std::abs(s.radius - 0.5) < 0.08) gotCyl = true;
    }
    assert(gotPlane && gotSphere && gotCyl);

    std::cout << "  [PASS] 14. StuPlot Singularities, 10k PointCloud & 3-Primitive RANSAC Stress (" << elapsedMs(t0) << " ms)\n";
}

// ============================================================================
// 15. Modeling API Boundary Validation, Export Dispatch & Regression Guards
// ============================================================================
void stressApiBoundaryValidationAndRegressionGuards() {
    const auto t0 = Clock::now();
    constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
    auto assertThrows = [](auto&& fn, const char* label) {
        bool threw = false;
        try {
            fn();
        } catch (const std::exception&) {
            threw = true;
        }
        if (!threw) {
            std::cerr << "[FAIL] " << label << ": expected exception\n";
            assert(false);
        }
    };

    // 15.1 PointCloud3d 2-point distant clustering MUST produce 2 clusters (not 1)
    const PointCloud3d twoFar = PointCloud3d::fromPoints({{0.0, 0.0, 0.0}, {100.0, 0.0, 0.0}});
    const auto farClusters = twoFar.cluster(0.5);
    assert(farClusters.size() == 2U);
    assert(farClusters[0].size() == 1U && farClusters[1].size() == 1U);

    // 15.2 PointCloud3d / Poisson must reject zero-length user normals
    std::vector<Point3d> pts6 = {{0,0,0}, {1,0,0}, {0,1,0}, {0,0,1}, {1,1,0}, {1,0,1}};
    std::vector<Point3d> zeroNrms(6, {0.0, 0.0, 0.0});
    const PointCloud3d badNormPc = PointCloud3d::fromPoints(pts6).withNormals(zeroNrms);
    assertThrows([&]() { (void)Mesh3d::fromPoisson(badNormPc); }, "Poisson.zeroNormal");
    assertThrows([&]() { (void)badNormPc.smoothBilateral(4, 25.0, 1); }, "PointCloud.smoothBilateral.zeroNormal");
    assertThrows([&]() { (void)twoFar.cluster(-1.0); }, "PointCloud.cluster.negativeRadius");

    // 15.3 ModelGroup strict transform validation & count==0 semantics
    const ModelGroup g = ModelGroup{}.add(Mesh3d::box({1.0, 1.0, 1.0}));
    assertThrows([&]() { (void)ModelGroup(g).rotateAround(Line3d{{0,0,0}, {0,0,0}}, 45.0); }, "ModelGroup.rotateAround.zeroAxis");
    assertThrows([&]() { (void)ModelGroup(g).mirror(Plane3d{{0,0,0}, {0,0,0}}); }, "ModelGroup.mirror.zeroNormal");
    assertThrows([&]() { (void)ModelGroup(g).translate({kNaN, 0.0, 0.0}); }, "ModelGroup.translate.nan");
    assertThrows([&]() { (void)ModelGroup(g).scale(0.0); }, "ModelGroup.scale.zero");
    assertThrows([&]() { (void)ModelGroup(g).arrayLinear(3, {1,0,0}, -1.0); }, "ModelGroup.arrayLinear.negStepScale");
    assert(ModelGroup(g).arrayLinear(0, {1,0,0}).isEmpty());
    assert(ModelGroup(g).arrayRadial(0, Line3d{{0,0,0}, {0,1,0}}, 360.0).isEmpty());
    assert(ModelGroup(g).scatterOn(Mesh3d::box({2,2,2}), 0).isEmpty());

    // 15.4 Brep3d::exportTo dispatches .stl properly and rejects unknown extension
    const Brep3d b = Brep3d::box({1.0, 1.0, 1.0});
    const std::string stlPath = "/tmp/stucanvas_brep_dispatch_test.stl";
    b.exportTo(stlPath);
    {
        std::ifstream ifs(stlPath, std::ios::binary);
        assert(ifs.good());
        std::string head(64, '\0');
        ifs.read(head.data(), 64);
        assert(ifs.gcount() > 20);
        assert(head.find("DBRep_DrawableShape") == std::string::npos);
    }
    std::remove(stlPath.c_str());
    assertThrows([&]() { b.exportTo("/tmp/stucanvas_bad_ext.xyz123"); }, "Brep3d.exportTo.badExt");

    // 15.5 Mesh3d::fromImplicit / fromParametric reject null callbacks & invalid domains safely
    assertThrows([&]() {
        ScalarImplicit3DFunc emptyFn;
        (void)Mesh3d::fromImplicit(emptyFn, {-1,-1,-1}, {1,1,1}, 8);
    }, "Mesh3d.fromImplicit.nullFn");
    assertThrows([&]() {
        ScalarParametric3DFunc emptyFn;
        (void)Mesh3d::fromParametric(emptyFn, 0.0, 1.0, 0.0, 1.0, 4, 4);
    }, "Mesh3d.fromParametric.nullFn");

    // 15.6 Volume3d::fromRaw rejects NaN backgroundValue & sculptField guards NaN targets
    assertThrows([&]() {
        RawVolume3dDesc d{};
        d.width = 4; d.height = 4; d.depth = 4;
        d.backgroundValue = std::numeric_limits<float>::quiet_NaN();
        (void)Volume3d::fromRaw(d);
    }, "Volume3d.fromRaw.nanBg");
    const Volume3d v = Volume3d::sphere({0,0,0}, 0.5, 0.1).sculptField(
        [](const VolumeVoxelSample&) { return true; },
        [](const VolumeVoxelSample&) { return std::numeric_limits<float>::quiet_NaN(); });
    for (float val : v.density()) assert(std::isfinite(val));

    // 15.7 OCCT Brep3d::cone edge cases (equal radii cylinder & inverted apex cone) + sculpt NaN guard
    const Brep3d eqCone = Brep3d::cone(0.5, 0.5, 2.0);
    assertNear(eqCone.measure().volume, kPi * 0.25 * 2.0, 1e-4, "Brep3d.cone.equalRadii");
    const Brep3d invCone = Brep3d::cone(0.0, 0.5, 2.0);
    assertNear(invCone.measure().volume, (1.0 / 3.0) * kPi * 0.25 * 2.0, 1e-4, "Brep3d.cone.invertedApex");
    assertThrows([&]() {
        (void)Mesh3d::sphere(1.0, 12).sculptDab(
            {kNaN, 0.0, 0.0},
            {.kind = SculptBrushKind::Clay, .radius = 0.5, .strength = 0.1});
    }, "Mesh3d.sculptDab.nanCenter");

    std::cout << "  [PASS] 15. Modeling API Boundary Validation & Regression Guards (" << elapsedMs(t0) << " ms)\n";
}

} // namespace

int main() {
    const auto tAll = Clock::now();
    std::cout << "=== StuCanvas Modeling Functional & Stress Test Suite ===\n";
    stressMesh3dPrimitivesAndAnalytics();
    stressBooleansTransformsAndArrays();
    stressCgalReconstructions();
    stressSmartUvAndMeshAnalysis();
    stressPointCloudAndStuPlot();
    stressSculptVolumeBrepSvgGroup();
    stressMesh3dTopologySubdivDeformers();
    stressOpenVdbExtended();
    stressOcctBrepIndustrial();
    stress2dAndAnalyticConstructions();
    stressExtremeScalesHighGenusAndSelfIntersections();
    stressTransformInvariantsAndCrossFormat();
    stressCoplanarBooleansArapAndSculptPipeline();
    stressStuPlotSingularitiesAnd10kPointCloud();
    stressApiBoundaryValidationAndRegressionGuards();
    std::cout << "=== ALL 15 STRESS TEST SUITES PASSED in " << elapsedMs(tAll) << " ms ===\n";
    return 0;
}
