#include <filesystem>
#include <iostream>

import stucanvas;

int main() {
    using namespace stucanvas::graphics;
    using namespace stucanvas::geometry;
    using namespace stucanvas::art;

    std::filesystem::create_directories("export");

    GraphicsHubConfig cfg{};
    cfg.enableValidation = false;
    GraphicsHub hub(cfg);

    GeometryGraph geom;
    const std::uint32_t floorId = geom.createBoxMesh3({.size = Point3d{14.0, 0.2, 14.0}, .centered = true});
    const std::uint32_t sphereId = geom.createSphereMesh3({.radius = 1.1, .circularSegments = 48});
    const std::uint32_t torusId = geom.createTorusMesh3({.majorRadius = 1.4, .minorRadius = 0.35, .circularSegments = 64});
    for (const std::uint32_t id : {floorId, sphereId, torusId}) {
        geom.evaluate(id);
    }

    ArtStore art;
    applyThreePointStudioLighting(art);
    {
        EnvironmentNode env = art.environment();
        env.skyColor = {0.20f, 0.32f, 0.52f};
        env.iblIntensity = 55000.0f;
        art.setEnvironment(env);
    }

    MaterialNode floorMat{};
    floorMat.baseColor = {0.22f, 0.26f, 0.34f, 1.0f};
    floorMat.roughness = 0.35f;
    floorMat.metallic = 0.20f;
    const std::uint32_t floorMatId = art.addMaterial(floorMat);

    MaterialNode goldMat{};
    goldMat.baseColor = {0.95f, 0.72f, 0.28f, 1.0f};
    goldMat.metallic = 0.96f;
    goldMat.roughness = 0.14f;
    const std::uint32_t goldMatId = art.addMaterial(goldMat);

    MaterialNode chromeMat{};
    chromeMat.baseColor = {0.88f, 0.92f, 0.96f, 1.0f};
    chromeMat.metallic = 0.98f;
    chromeMat.roughness = 0.08f;
    const std::uint32_t chromeMatId = art.addMaterial(chromeMat);

    Mat4d floorM = Mat4d::identity();
    floorM.cols[13] = -0.1;

    Mat4d sphereM = Mat4d::identity();
    sphereM.cols[12] = -1.1;
    sphereM.cols[13] = 1.1;

    Mat4d torusM = Mat4d::identity();
    torusM.cols[12] = 1.3;
    torusM.cols[13] = 0.4;

    ArtScene3DConfig sceneCfg{};
    sceneCfg.msaaSamples = 4;
    sceneCfg.clearColor = {0.20f, 0.32f, 0.52f, 1.0f};
    sceneCfg.camera.eye = {3.8, 2.6, 4.6};
    sceneCfg.camera.target = {0.0, 0.85, 0.0};
    sceneCfg.camera.fovDegrees = 38.0;
    sceneCfg.items.push_back({.geometryNodeId = floorId, .modelMatrix = floorM, .overrideMaterialId = floorMatId});
    sceneCfg.items.push_back({.geometryNodeId = sphereId, .modelMatrix = sphereM, .overrideMaterialId = goldMatId});
    sceneCfg.items.push_back({.geometryNodeId = torusId, .modelMatrix = torusM, .overrideMaterialId = chromeMatId});

    // 1. Render same ArtStore + GeometryGraph via Cycles backend
    sceneCfg.backend = Scene3DBackend::Cycles;
    sceneCfg.rayTraceSamples = 64;
    sceneCfg.rayTraceMaxBounces = 6;
    sceneCfg.rayTraceDenoise = true;
    const GpuImageHandle cyclesImg = hub.drawScene3D(1280, 720, geom, art, sceneCfg);

    // 2. Render exact same ArtScene3DConfig via Filament backend
    sceneCfg.backend = Scene3DBackend::Filament;
    const GpuImageHandle filamentImg = hub.drawScene3D(1280, 720, geom, art, sceneCfg);

    static_cast<void>(hub.submitAndReclaim());
    hub.exportPng(cyclesImg, "export/cycles_zerocopy_optix_test.png");
    hub.exportPng(filamentImg, "export/filament_unified_draw_test.png");
    hub.waitIdle();

    std::cout << "Rendered unified drawScene3D (Cycles + Filament) successfully!\n";
    return 0;
}
