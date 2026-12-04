import std;
import stucanvas;

int main() {
    using namespace stucanvas::art;
    using namespace stucanvas::geometry;
    using namespace stucanvas::graphics;
    using namespace stucanvas::physics;

    std::filesystem::create_directories("export");

    GraphicsHubConfig cfg{};
    cfg.enableValidation = false;
    cfg.enableShaderBinaryCache = true;
    GraphicsHub hub(cfg);

    GeometryGraph geom;
    const std::uint32_t floorId = geom.createBoxMesh3({.size = Point3d{14.0, 0.2, 10.0}, .centered = true});
    geom.evaluate();

    auto makeTranslation = [](double tx, double ty, double tz) {
        Mat4dColMajor m = Mat4dColMajor::identity();
        m.cols[12] = tx;
        m.cols[13] = ty;
        m.cols[14] = tz;
        return m;
    };

    FluidWorld3D fluid(FluidWorld3DConfig{
        .cellSizeMeters = 0.05,
        .maxBlocks = 1024,
        .preferGpu = true,
        .buoyancyPerTemp = 2.0,
        .vorticityStrength = 1.4,
        .combustionEnabled = true,
    });
    static_cast<void>(fluid.addSphereEmitter(FluidSphereEmitterDesc{
        .position = {0.0, -0.25, 0.0},
        .radius = 0.28,
        .velocity = {0.0, 2.2, 0.0},
        .temperature = 1.2,
        .fuel = 1.0,
        .smoke = 0.9,
    }));
    for (int s = 0; s < 30; ++s) {
        fluid.step(1.0 / 60.0);
    }
    const FluidVoxelGrid vox = fluid.readbackVoxelGrid(64);
    std::cout << "NVIDIA Flow 2 backend=" << (fluid.usingGpuBackend() ? "Vulkan" : "CPU")
              << " activeBlocks=" << vox.activeBlockCount
              << " grid=" << vox.width << "x" << vox.height << "x" << vox.depth << "\n";

    const std::uint32_t flowVolId = geom.createVolumeGrid3({
        .width = std::max(4U, vox.width),
        .height = std::max(4U, vox.height),
        .depth = std::max(4U, vox.depth),
        .boundsMin = {vox.boundsMin[0], vox.boundsMin[1], vox.boundsMin[2]},
        .boundsMax = {vox.boundsMax[0], vox.boundsMax[1], vox.boundsMax[2]},
        .fieldKind = VolumeFieldKind::Fog,
        .density = vox.smoke.empty() ? std::vector<float>(64, 0.25f) : vox.smoke,
        .temperature = vox.temperature,
        .flame = vox.burn,
    });

    // Exercise orthogonal OpenVDB Volume3d ops & conversions
    const std::uint32_t vdbSphere = geom.createVolumeSphere3({.center = {0.0, 0.2, 0.0}, .radius = 0.45, .voxelSize = 0.04});
    const std::uint32_t vdbOffset = geom.createVolumeOffset3({.volumeNode = vdbSphere, .offset = -0.05});
    const std::uint32_t vdbMesh = geom.createVolumeToMesh3({.volumeNode = vdbOffset, .isovalue = 0.0});
    const std::uint32_t vdbRoundTrip = geom.createMeshToVolume3({.meshNode = vdbMesh, .voxelSize = 0.05, .fieldKind = VolumeFieldKind::LevelSet});
    const std::uint32_t vdbFog = geom.createVolumeSdfToFog3({.volumeNode = vdbRoundTrip});
    geom.evaluate();
    {
        const auto& vr = geom.assets().volume3(geom.node(vdbFog).output);
        const float* d = geom.assets().volume3Density(vr);
        float maxD = 0.0f;
        for (std::uint32_t k = 0; k < vr.voxelCount; ++k) maxD = std::max(maxD, d[k]);
        std::cout << "OpenVDB vdbFog grid=" << vr.width << "x" << vr.height << "x" << vr.depth
                  << " bounds=(" << vr.boundsMin.x << "," << vr.boundsMin.y << "," << vr.boundsMin.z
                  << ")..(" << vr.boundsMax.x << "," << vr.boundsMax.y << "," << vr.boundsMax.z
                  << ") maxD=" << maxD << "\n";
    }

    const std::uint32_t fireSmokeVolMat = geom.createArt(ArtPayload{VolumeMaterialNode{
        .scatteringColor = {0.72f, 0.76f, 0.82f, 1.0f},
        .absorptionColor = {0.22f, 0.22f, 0.25f},
        .densityScale = 3.5f,
        .anisotropy = 0.35f,
        .emissionStrength = 2.5f,
        .emissionColor = {1.0f, 0.48f, 0.10f},
        .blackbodyIntensity = 1.5f,
        .temperatureScaleKelvin = 1600.0f,
        .stepSize = 0.03f,
    }});
    const std::uint32_t fogCloudMat = geom.createArt(ArtPayload{VolumeMaterialNode{
        .scatteringColor = {0.82f, 0.90f, 1.0f, 1.0f},
        .absorptionColor = {0.10f, 0.12f, 0.16f},
        .densityScale = 2.0f,
        .anisotropy = 0.2f,
        .emissionStrength = 0.0f,
        .blackbodyIntensity = 0.0f,
        .stepSize = 0.03f,
    }});

    static_cast<void>(geom.createLight(LightNode{
        .kind = LightKind::Point,
        .position = {1.5, 2.5, 2.5},
        .color = {1.0f, 0.96f, 0.90f},
        .intensity = 800000.0f,
    }));
    static_cast<void>(geom.createLight(LightNode{
        .kind = LightKind::Directional,
        .direction = {-0.4, -0.8, -0.4},
        .color = {0.9f, 0.95f, 1.0f},
        .intensity = 120000.0f,
    }));
    const std::uint32_t cFloorMat = geom.createArt(ArtPayload{makeCyclesPrincipled({
        .baseColor = {0.22f, 0.25f, 0.30f, 1.0f},
        .roughness = 0.65f,
    })});
    geom.modifyArt(floorId, cFloorMat);
    geom.modifyArt(flowVolId, fireSmokeVolMat);
    geom.modifyArt(vdbFog, fogCloudMat);

    DrawRequest req{};
    req.width = 960;
    req.height = 540;
    req.dag = &geom;
    req.rayTraceSamples = 32;
    req.rayTraceMaxBounces = 6;
    req.rayTraceDenoise = true;
    req.clearColor = {0.06f, 0.09f, 0.14f, 1.0f};
    req.camera.eye = {0.0, 0.9, 3.2};
    req.camera.target = {0.0, 0.25, 0.0};
    req.camera.fovDegrees = 40.0;
    req.items = {
        {.nodeId = floorId, .modelMatrixColMajor = makeTranslation(0.0, -0.56, 0.0)},
        {.nodeId = flowVolId, .modelMatrixColMajor = makeTranslation(-0.65, 0.35, 0.0)},
        {.nodeId = vdbFog, .modelMatrixColMajor = makeTranslation(0.75, 0.0, 0.0)},
    };
    const GpuImageHandle img = hub.cmdDraw(req);
    hub.exportPng(img, "export/flow_cycles_volume_showcase.png");
    hub.submitAndReclaim();

    std::cout << "Exported Cycles + NVIDIA Flow 2 + OpenVDB volume showcase\n";
    return 0;
}
