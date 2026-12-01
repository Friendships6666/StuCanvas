#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

import stucanvas;

namespace fs = std::filesystem;

namespace {

constexpr std::uint32_t kWidth = 1280;
constexpr std::uint32_t kHeight = 720;
constexpr std::uint32_t kFps = 30;
constexpr std::uint32_t kDurationSec = 8;
constexpr std::uint64_t kTotalFrames = static_cast<std::uint64_t>(kFps) * kDurationSec; // 240 frames

} // namespace

int main() {
    using namespace stucanvas::geometry;
    using namespace stucanvas::art;
    using namespace stucanvas::graphics;

    fs::create_directories("export");
    const std::string outputPath = "export/geogebra_dag_animation.mp4";

    // 1. Build persistent GeoGebra-style Parametric DAG
    GeometryGraph gg(96);

    // Animated Scalar + Free Points driving 2D Circle, Arc, Lines, Rays, Tangent, Snap & Intersection
    const auto rScalar = gg.createScalar(1.35);
    const auto pCenter = gg.createPoint2({-2.2, 0.2});
    const auto pExt = gg.createPoint2({1.2, 1.8});
    const auto pThrough = gg.createPoint2({-0.5, 1.4});
    const auto pArc0 = gg.createPoint2({-3.6, -1.3});
    const auto pArc1 = gg.createPoint2({-2.2, -0.5});
    const auto pArc2 = gg.createPoint2({-0.8, -1.3});

    const auto dynCircle = gg.createCircle2FromScalar({.centerPointId = pCenter, .radiusScalarId = rScalar});
    const auto arc2 = gg.createArc2ByThreePoints({.pStartId = pArc0, .pMidId = pArc1, .pEndId = pArc2});
    const auto lineThrough = gg.createLine2({.pointA = pCenter, .pointB = pThrough});
    const auto perpLine = gg.createPerpendicularLine2({.pointId = pCenter, .lineOrRayOrSegId = lineThrough});
    const auto rayExt = gg.createRay2({.originPointId = pExt, .throughPointId = pCenter});
    const auto tanLine0 = gg.createTangentLine2({.pointId = pExt, .circleOrArcId = dynCircle, .branchIndex = 0, .mode = SolveMode::Analytic});
    const auto tanLine1 = gg.createTangentLine2({.pointId = pExt, .circleOrArcId = dynCircle, .branchIndex = 1, .mode = SolveMode::Analytic});
    const auto interPt0 = gg.createIntersectPoint2({.objA = lineThrough, .objB = dynCircle, .rootIndex = 0, .mode = SolveMode::Analytic});
    const auto interPt1 = gg.createIntersectPoint2({.objA = lineThrough, .objB = dynCircle, .rootIndex = 1, .mode = SolveMode::Iterative});
    const auto snapCircPt = gg.createPointOnObject2({.targetId = dynCircle, .parameterT = 0.0, .mode = SolveMode::Analytic});

    // 3D Infinite Plane, Animated Finite Patch, B-Rep Sphere + OCCT Tangent Plane, and 5 Platonic Solids
    const auto infGround = gg.createPlane3PointNormal({.pointId = gg.createPoint3({0.0, -1.75, 0.0}), .normal = {0.0, 1.0, 0.0}});
    const auto pat0 = gg.createPoint3({1.0, -0.9, -1.2});
    const auto pat1 = gg.createPoint3({3.6, -0.9, -1.2});
    const auto pat2 = gg.createPoint3({3.6, -0.6, 1.2});
    const auto pat3 = gg.createPoint3({1.0, -0.9, 1.2});
    const auto finitePatch = gg.createPatch3({.p0Id = pat0, .p1Id = pat1, .p2Id = pat2, .p3Id = pat3});
    const auto finitePatchMesh = gg.createPatchMesh3(finitePatch);

    const auto sphereCenter = Point3d{2.3, 0.65, 0.0};
    const auto sphereBrep = gg.createBrepPrimitive({.kind = GeometryNodeKind::SphereBrep3, .origin = sphereCenter, .a = 0.85});
    const auto sphereMesh = gg.createTessellateBrep3({.brep = sphereBrep, .linearTolerance = 0.02, .angularTolerance = 0.25});
    const auto queryPt3 = gg.createPoint3({2.3, 1.9, 0.4});
    const auto tanPlane = gg.createTangentPlane3({.pointId = queryPt3, .targetSurfaceId = sphereBrep});
    const auto projPt3 = gg.createProjectPointOnObject3({.pointId = queryPt3, .targetId = sphereBrep});

    const std::array<PlatonicKind, 5> platKinds{
        PlatonicKind::Tetrahedron, PlatonicKind::Hexahedron, PlatonicKind::Octahedron,
        PlatonicKind::Dodecahedron, PlatonicKind::Icosahedron};
    std::array<std::uint32_t, 5> platNodes{};
    for (std::size_t i = 0; i < 5; ++i) {
        const auto basePlat = gg.createPlatonicMesh3({.kind = platKinds[i], .radius = 0.48, .center = {0.0, 0.0, 0.0}});
        platNodes[i] = gg.createTransformMesh3({.meshNode = basePlat, .translation = {0.0, 2.35, 0.0}});
    }

    // 2. Dedicated Art Styles for Points, Lines/Curves, Planes, and Platonic Solids
    ArtStore art;

    LightNode sun{};
    sun.kind = LightKind::Directional;
    sun.direction = {-0.45, -1.0, -0.55};
    sun.color = {1.0f, 0.96f, 0.90f};
    sun.intensity = 70000.0;
    sun.castShadows = true;
    static_cast<void>(art.addLight(sun));

    LightNode fill{};
    fill.kind = LightKind::Point;
    fill.position = {-3.0, 3.5, 4.0};
    fill.color = {0.4f, 0.75f, 1.0f};
    fill.intensity = 140000.0;
    fill.falloff = 18.0;
    static_cast<void>(art.addLight(fill));

    EnvironmentNode env{};
    env.skyColor = {0.10f, 0.16f, 0.28f};
    env.horizonColor = {0.14f, 0.18f, 0.24f};
    env.groundColor = {0.05f, 0.05f, 0.07f};
    env.iblIntensity = 24000.0f;
    art.setEnvironment(env);

    auto makePointMat = [&](PointShape shape, std::array<float, 4> col, double radius, float glow) {
        MaterialNode m{};
        m.baseColor = col;
        m.metallic = 0.2f;
        m.roughness = 0.25f;
        m.pointStyle.shape = shape;
        m.pointStyle.radius = radius;
        m.pointStyle.color = col;
        m.pointStyle.haloColor = {col[0], col[1], col[2]};
        m.pointStyle.glowIntensity = glow;
        m.pointStyle.useCustomColor = true;
        return art.addMaterial(m);
    };
    auto makeCurveMat = [&](CurvePattern pat, std::array<float, 4> col, double thick, bool arrow, float glow = 0.4f) {
        MaterialNode m{};
        m.baseColor = col;
        m.metallic = 0.15f;
        m.roughness = 0.3f;
        m.emissive = {col[0], col[1], col[2]};
        m.emissiveIntensity = glow;
        m.curveStyle.pattern = pat;
        m.curveStyle.thickness = thick;
        m.curveStyle.infiniteExtent = 5.5;
        m.curveStyle.arrowHead = arrow;
        m.curveStyle.curveSegments = 72;
        return art.addMaterial(m);
    };

    const auto ptHaloRed = makePointMat(PointShape::Sphere, {1.0f, 0.25f, 0.25f, 1.0f}, 0.095, 1.6f);
    const auto ptDiamondGreen = makePointMat(PointShape::Sphere, {0.2f, 0.95f, 0.55f, 1.0f}, 0.095, 1.6f);
    const auto ptCrossYellow = makePointMat(PointShape::Sphere, {1.0f, 0.85f, 0.2f, 1.0f}, 0.095, 1.4f);

    const auto curCyanDashed = makeCurveMat(CurvePattern::Dashed, {0.2f, 0.85f, 1.0f, 1.0f}, 0.032, false, 0.8f);
    const auto curGoldSolid = makeCurveMat(CurvePattern::Solid, {1.0f, 0.78f, 0.22f, 1.0f}, 0.035, false, 0.6f);
    const auto curMagentaRay = makeCurveMat(CurvePattern::Solid, {0.95f, 0.35f, 0.85f, 1.0f}, 0.028, true, 0.7f);
    const auto curWhiteDotted = makeCurveMat(CurvePattern::Dotted, {0.9f, 0.95f, 1.0f, 1.0f}, 0.026, false, 0.5f);

    MaterialNode groundMat{};
    groundMat.baseColor = {0.14f, 0.18f, 0.25f, 1.0f};
    groundMat.roughness = 0.65f;
    groundMat.metallic = 0.1f;
    groundMat.planeStyle.halfExtent = 8.0;
    const auto groundMatId = art.addMaterial(groundMat);

    MaterialNode tanPlaneMat{};
    tanPlaneMat.baseColor = {0.25f, 0.9f, 0.75f, 1.0f};
    tanPlaneMat.emissive = {0.1f, 0.6f, 0.5f};
    tanPlaneMat.emissiveIntensity = 0.6f;
    tanPlaneMat.roughness = 0.25f;
    tanPlaneMat.planeStyle.halfExtent = 1.05;
    const auto tanPlaneMatId = art.addMaterial(tanPlaneMat);

    MaterialNode patchMat{};
    patchMat.baseColor = {0.35f, 0.55f, 0.95f, 1.0f};
    patchMat.metallic = 0.45f;
    patchMat.roughness = 0.25f;
    const auto patchMatId = art.addMaterial(patchMat);

    MaterialNode sphereMat{};
    sphereMat.baseColor = {0.88f, 0.52f, 0.24f, 1.0f};
    sphereMat.metallic = 0.85f;
    sphereMat.roughness = 0.18f;
    const auto sphereMatId = art.addMaterial(sphereMat);

    const std::array<std::array<float, 4>, 5> platColors{{
        {0.95f, 0.30f, 0.35f, 1.0f},
        {0.25f, 0.78f, 0.95f, 1.0f},
        {0.35f, 0.92f, 0.45f, 1.0f},
        {0.98f, 0.75f, 0.20f, 1.0f},
        {0.78f, 0.42f, 0.98f, 1.0f},
    }};
    std::array<std::uint32_t, 5> platMats{};
    for (std::size_t i = 0; i < 5; ++i) {
        MaterialNode pm{};
        pm.baseColor = platColors[i];
        pm.metallic = 0.75f;
        pm.roughness = 0.22f;
        platMats[i] = art.addMaterial(pm);
    }

    // 3. Encode 240 frames
    GraphicsHub hub{};
    const VideoEncoderHandle enc = hub.createVideoEncoder(VideoEncodeConfig{
        .outputPath = outputPath,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 12'000'000,
        .gopSize = kFps,
        .codec = VideoCodecKind::H264,
    });

    std::cout << "Rendering " << kTotalFrames << " GeoGebra DAG animation frames -> " << outputPath << "...\n";

    for (std::uint64_t f = 0; f < kTotalFrames; ++f) {
        const double tSec = static_cast<double>(f) / static_cast<double>(kFps);
        const double w = tSec * 1.1;

        // Animate DAG free parameters
        gg.modifyScalar(rScalar, 1.25 + 0.35 * std::sin(w * 1.4));
        gg.modifyPoint2(pThrough, {-2.2 + 1.6 * std::cos(w), 0.2 + 1.6 * std::sin(w)});
        gg.modifyPoint2(pExt, {1.0 + 0.5 * std::cos(w * 0.8), 1.6 + 0.6 * std::sin(w * 1.2)});
        gg.modifyPoint2(pArc1, {-2.2 + 0.3 * std::sin(w), -0.4 + 0.35 * std::cos(w * 1.3)});
        gg.modifyPoint3(pat2, {3.6, -0.55 + 0.45 * std::sin(w * 1.7), 1.2});
        gg.modifyPoint3(queryPt3, {
            sphereCenter.x + 1.5 * std::cos(w * 0.9),
            sphereCenter.y + 1.1 + 0.5 * std::sin(w * 1.3),
            sphereCenter.z + 1.5 * std::sin(w * 0.9)});

        // Animate 5 Platonic Solids orbiting & rotating
        for (std::size_t i = 0; i < 5; ++i) {
            const double ang = w * 0.65 + static_cast<double>(i) * (6.283185307179586 / 5.0);
            gg.modifyTransformMesh3({.nodeId = platNodes[i], .translation = {2.3 + 2.1 * std::cos(ang), 2.25 + 0.25 * std::sin(w * 2.0 + static_cast<double>(i)), 2.1 * std::sin(ang)}, .rotationDegrees = {tSec * 45.0, tSec * 70.0 + static_cast<double>(i) * 30.0, 0.0}, .scale = {1.0, 1.0, 1.0}});
        }

        // Evaluate all DAG leaf outputs
        for (const auto nid : {dynCircle, arc2, lineThrough, perpLine, rayExt,
                               tanLine0, tanLine1, interPt0, interPt1, snapCircPt,
                               infGround, finitePatchMesh, sphereMesh, tanPlane, projPt3}) {
            gg.evaluate(nid);
        }
        for (const auto pn : platNodes) gg.evaluate(pn);

        ArtScene3DConfig sc{};
        sc.backend = Scene3DBackend::Filament;
        sc.msaaSamples = 4;
        sc.clearColor = {0.04f, 0.06f, 0.11f, 1.0f};
        const double camAngle = 0.25 * std::sin(tSec * 0.45);
        sc.camera.eye = {0.2 + 9.2 * std::sin(camAngle), 3.3, 9.2 * std::cos(camAngle)};
        sc.camera.target = {0.2, 0.55, 0.0};
        sc.camera.fovDegrees = 42.0;

        sc.items.push_back({.geometryNodeId = infGround, .overrideMaterialId = groundMatId});
        sc.items.push_back({.geometryNodeId = finitePatchMesh, .overrideMaterialId = patchMatId});
        sc.items.push_back({.geometryNodeId = sphereMesh, .overrideMaterialId = sphereMatId});
        sc.items.push_back({.geometryNodeId = tanPlane, .overrideMaterialId = tanPlaneMatId});
        sc.items.push_back({.geometryNodeId = projPt3, .overrideMaterialId = ptHaloRed});

        sc.items.push_back({.geometryNodeId = dynCircle, .overrideMaterialId = curCyanDashed});
        sc.items.push_back({.geometryNodeId = arc2, .overrideMaterialId = curGoldSolid});
        sc.items.push_back({.geometryNodeId = lineThrough, .overrideMaterialId = curWhiteDotted});
        sc.items.push_back({.geometryNodeId = perpLine, .overrideMaterialId = curWhiteDotted});
        sc.items.push_back({.geometryNodeId = rayExt, .overrideMaterialId = curMagentaRay});
        sc.items.push_back({.geometryNodeId = tanLine0, .overrideMaterialId = curGoldSolid});
        sc.items.push_back({.geometryNodeId = tanLine1, .overrideMaterialId = curGoldSolid});

        sc.items.push_back({.geometryNodeId = pCenter, .overrideMaterialId = ptCrossYellow});
        sc.items.push_back({.geometryNodeId = pExt, .overrideMaterialId = ptCrossYellow});
        sc.items.push_back({.geometryNodeId = interPt0, .overrideMaterialId = ptDiamondGreen});
        sc.items.push_back({.geometryNodeId = interPt1, .overrideMaterialId = ptDiamondGreen});
        sc.items.push_back({.geometryNodeId = snapCircPt, .overrideMaterialId = ptHaloRed});

        for (std::size_t i = 0; i < 5; ++i) {
            sc.items.push_back({.geometryNodeId = platNodes[i], .overrideMaterialId = platMats[i]});
        }

        const GpuImageHandle img = hub.drawScene3D(kWidth, kHeight, gg, art, sc);
        hub.encodeVideoFrame(enc, img, static_cast<std::int64_t>(f));
        static_cast<void>(hub.submitAndReclaim());

        if (f == 0) hub.exportPng(img, "export/geogebra_dag_t0.png");
        else if (f == 60) hub.exportPng(img, "export/geogebra_dag_t2.png");
        else if (f == 150) hub.exportPng(img, "export/geogebra_dag_t5.png");
        else if (f == 239) hub.exportPng(img, "export/geogebra_dag_t8.png");
    }

    hub.finishVideoEncoder(enc);
    const std::uint64_t encoded = hub.encodedVideoFrameCount(enc);
    hub.waitIdle();
    assert(encoded == kTotalFrames);
    assert(hub.vramStats().validationErrors == 0);
    assert(fs::exists(outputPath) && fs::file_size(outputPath) > 10'000);

    std::cout << "Done! Encoded " << encoded << " frames to " << outputPath
              << " (" << fs::file_size(outputPath) << " bytes)\n";
    return 0;
}
