#include <cstdint>
#include <filesystem>
#include <iostream>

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
    const std::uint32_t sphereId = geom.createSphereMesh3({.radius = 0.46, .circularSegments = 48});
    const std::uint32_t boxId = geom.createBoxMesh3({.size = Point3d{0.78, 0.78, 0.78}, .centered = true});
    const std::uint32_t torusId = geom.createTorusMesh3({.majorRadius = 0.42, .minorRadius = 0.14, .circularSegments = 48});
    const std::uint32_t floorId = geom.createBoxMesh3({.size = Point3d{14.0, 0.2, 10.0}, .centered = true});
    const std::uint32_t topLightId = geom.createBoxMesh3({.size = Point3d{7.0, 0.12, 4.0}, .centered = true});
    const std::uint32_t rimLightId = geom.createBoxMesh3({.size = Point3d{0.12, 3.0, 4.0}, .centered = true});
    const std::uint32_t gridLineX = geom.createSegment3({.a = geom.createPoint3({-2.5, 0.0, 0.0}), .b = geom.createPoint3({2.5, 0.0, 0.0})});
    const std::uint32_t gridLineZ = geom.createSegment3({.a = geom.createPoint3({0.0, 0.0, -2.5}), .b = geom.createPoint3({0.0, 0.0, 2.5})});
    geom.evaluate({sphereId, boxId, torusId, floorId, topLightId, rimLightId, gridLineX, gridLineZ});

    ArtStore art;
    const std::uint32_t floorMat = art.addArt(ArtPayload{LuisaMaterialNode{
        .baseColor = {0.22f, 0.25f, 0.30f, 1.0f},
        .roughness = 0.75f,
        .surfaceModel = LuisaSurfaceModel::Matte,
    }});
    const std::uint32_t topLightMat = art.addArt(ArtPayload{LuisaMaterialNode{
        .baseColor = {1.0f, 0.98f, 0.94f, 1.0f},
        .emissive = {1.0f, 0.97f, 0.92f},
        .emissiveIntensity = 18.0f,
        .surfaceModel = LuisaSurfaceModel::Matte,
    }});
    const std::uint32_t rimLightMat = art.addArt(ArtPayload{LuisaMaterialNode{
        .baseColor = {0.45f, 0.75f, 1.0f, 1.0f},
        .emissive = {0.45f, 0.75f, 1.0f},
        .emissiveIntensity = 12.0f,
        .surfaceModel = LuisaSurfaceModel::Matte,
    }});

    // 6 LuisaSurfaceModel variants
    const std::uint32_t disneyMat = art.addArt(ArtPayload{LuisaMaterialNode{
        .baseColor = {0.92f, 0.68f, 0.22f, 1.0f},
        .metallic = 0.90f,
        .roughness = 0.22f,
        .clearCoat = 0.85f,
        .clearCoatRoughness = 0.05f,
        .surfaceModel = LuisaSurfaceModel::Disney,
    }});
    const std::uint32_t glassMat = art.addArt(ArtPayload{LuisaMaterialNode{
        .baseColor = {0.84f, 0.96f, 1.0f, 1.0f},
        .roughness = 0.02f,
        .ior = 1.55f,
        .surfaceModel = LuisaSurfaceModel::Glass,
        .specularTransmission = 1.0f,
    }});
    const std::uint32_t metalMat = art.addArt(ArtPayload{LuisaMaterialNode{
        .baseColor = {0.95f, 0.62f, 0.45f, 1.0f},
        .roughness = 0.16f,
        .surfaceModel = LuisaSurfaceModel::Metal,
    }});
    const std::uint32_t mirrorMat = art.addArt(ArtPayload{LuisaMaterialNode{
        .baseColor = {0.96f, 0.97f, 0.99f, 1.0f},
        .roughness = 0.01f,
        .surfaceModel = LuisaSurfaceModel::Mirror,
    }});
    const std::uint32_t plasticMat = art.addArt(ArtPayload{LuisaMaterialNode{
        .baseColor = {0.85f, 0.16f, 0.22f, 1.0f},
        .roughness = 0.12f,
        .ior = 1.50f,
        .surfaceModel = LuisaSurfaceModel::Plastic,
    }});
    const std::uint32_t matteMat = art.addArt(ArtPayload{LuisaMaterialNode{
        .baseColor = {0.26f, 0.72f, 0.56f, 1.0f},
        .roughness = 0.85f,
        .surfaceModel = LuisaSurfaceModel::Matte,
    }});

    const std::uint32_t vecMat = art.addArt(ArtPayload{VectorArtNode{
        .primaryColor = {0.15f, 0.95f, 1.0f, 1.0f},
        .strokeWidthPx = 4.0f,
    }});
    geom.modifyArt(gridLineX, vecMat);
    geom.modifyArt(gridLineZ, vecMat);

    auto makeTranslation = [](double x, double y, double z) -> Mat4d {
        return Mat4d{{
            1.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            x, y, z, 1.0,
        }};
    };

    // Scene 1: 6 LuisaSurfaceModel showcase
    {
        DrawGeometryDesc desc{};
        desc.geometry = &geom;
        desc.art = &art;
        desc.rayTraceSamples = 32;
        desc.rayTraceMaxBounces = 8;
        desc.rayTraceDenoise = true;
        desc.clearColor = {0.09f, 0.13f, 0.20f, 1.0f};
        desc.camera.eye = {0.0, 1.75, 4.6};
        desc.camera.target = {0.0, 0.15, 0.0};
        desc.camera.fovDegrees = 38.0;
        desc.items = {
            {.geometryNodeId = floorId, .modelMatrix = makeTranslation(0.0, -0.56, 0.0), .overrideArtId = floorMat},
            {.geometryNodeId = topLightId, .modelMatrix = makeTranslation(0.0, 4.2, 0.5), .overrideArtId = topLightMat},
            {.geometryNodeId = rimLightId, .modelMatrix = makeTranslation(-5.0, 1.6, -1.0), .overrideArtId = rimLightMat},
            {.geometryNodeId = sphereId, .modelMatrix = makeTranslation(-2.5, 0.0, 0.0), .overrideArtId = disneyMat},
            {.geometryNodeId = sphereId, .modelMatrix = makeTranslation(-1.5, 0.0, 0.0), .overrideArtId = glassMat},
            {.geometryNodeId = sphereId, .modelMatrix = makeTranslation(-0.5, 0.0, 0.0), .overrideArtId = metalMat},
            {.geometryNodeId = sphereId, .modelMatrix = makeTranslation(0.5, 0.0, 0.0), .overrideArtId = mirrorMat},
            {.geometryNodeId = sphereId, .modelMatrix = makeTranslation(1.5, 0.0, 0.0), .overrideArtId = plasticMat},
            {.geometryNodeId = boxId, .modelMatrix = makeTranslation(2.5, -0.07, 0.0), .overrideArtId = matteMat},
        };
        const GpuImageHandle img = hub.draw(DrawRequest{
            .width = 1280,
            .height = 720,
            .desc = std::move(desc),
        });
        hub.exportPng(img, "export/luisa_materials_showcase.png");
        static_cast<void>(hub.submitAndReclaim());
    }

    // Scene 2: Mixed LuisaRender + SCanvas Vector3D dispatch in single DrawRequest
    {
        DrawGeometryDesc desc{};
        desc.geometry = &geom;
        desc.art = &art;
        desc.rayTraceSamples = 32;
        desc.rayTraceMaxBounces = 8;
        desc.rayTraceDenoise = true;
        desc.clearColor = {0.08f, 0.11f, 0.18f, 1.0f};
        desc.camera.eye = {2.2, 1.85, 2.8};
        desc.camera.target = {0.0, 0.1, 0.0};
        desc.camera.fovDegrees = 42.0;
        desc.items = {
            {.geometryNodeId = floorId, .modelMatrix = makeTranslation(0.0, -0.56, 0.0), .overrideArtId = floorMat},
            {.geometryNodeId = topLightId, .modelMatrix = makeTranslation(0.0, 4.0, 0.0), .overrideArtId = topLightMat},
            {.geometryNodeId = torusId, .modelMatrix = makeTranslation(-0.65, 0.1, 0.0), .overrideArtId = metalMat},
            {.geometryNodeId = sphereId, .modelMatrix = makeTranslation(0.70, 0.0, 0.15), .overrideArtId = glassMat},
            {.geometryNodeId = gridLineX, .modelMatrix = makeTranslation(0.0, -0.45, 0.0)},
            {.geometryNodeId = gridLineZ, .modelMatrix = makeTranslation(0.0, -0.45, 0.0)},
        };
        const GpuImageHandle img = hub.draw(DrawRequest{
            .width = 1280,
            .height = 720,
            .desc = std::move(desc),
        });
        hub.exportPng(img, "export/luisa_mixed_engines_showcase.png");
        static_cast<void>(hub.submitAndReclaim());
    }

    // Scene 3: Textured LuisaMaterialNode (TriplanarSmart + Procedural Normal Map + Texture Cache Reuse)
    {
        const std::uint32_t checkerTex = art.addCheckerTexture(
            256, 256,
            {210, 218, 228, 255},
            {48, 58, 74, 255},
            8, 8);
        const std::uint32_t brushedTex = art.addBrushedMetalTexture(
            256, 256,
            {215, 170, 120, 255},
            0.28f);
        const std::uint32_t knurledNorm = art.addProceduralNormalMap(
            256, 256,
            NormalPatternKind::Knurled,
            0.35f,
            10.0f);
        const std::uint32_t rippleNorm = art.addProceduralNormalMap(
            256, 256,
            NormalPatternKind::Ripple,
            0.40f,
            8.0f);

        const std::uint32_t checkerFloorMat = art.addArt(ArtPayload{LuisaMaterialNode{
            .baseColor = {1.0f, 1.0f, 1.0f, 1.0f},
            .roughness = 0.60f,
            .baseColorMapId = checkerTex,
            .mappingMode = TextureMappingMode::TriplanarSmart,
            .uvScaleX = 0.6f,
            .uvScaleY = 0.6f,
            .surfaceModel = LuisaSurfaceModel::Matte,
        }});
        const std::uint32_t brushedKnurledMetalMat = art.addArt(ArtPayload{LuisaMaterialNode{
            .baseColor = {1.0f, 1.0f, 1.0f, 1.0f},
            .roughness = 0.22f,
            .baseColorMapId = brushedTex,
            .normalMapId = knurledNorm,
            .normalScale = 1.0f,
            .mappingMode = TextureMappingMode::TriplanarSmart,
            .uvScaleX = 1.5f,
            .uvScaleY = 1.5f,
            .surfaceModel = LuisaSurfaceModel::Metal,
        }});
        const std::uint32_t rippleDisneyMat = art.addArt(ArtPayload{LuisaMaterialNode{
            .baseColor = {0.22f, 0.68f, 0.92f, 1.0f},
            .metallic = 0.25f,
            .roughness = 0.25f,
            .clearCoat = 0.8f,
            .clearCoatRoughness = 0.06f,
            .normalMapId = rippleNorm,
            .normalScale = 1.0f,
            .mappingMode = TextureMappingMode::TriplanarSmart,
            .uvScaleX = 1.5f,
            .uvScaleY = 1.5f,
            .surfaceModel = LuisaSurfaceModel::Disney,
        }});
        const std::uint32_t checkerBoxMat = art.addArt(ArtPayload{LuisaMaterialNode{
            .baseColor = {0.95f, 0.85f, 0.72f, 1.0f},
            .roughness = 0.35f,
            .baseColorMapId = checkerTex,
            .mappingMode = TextureMappingMode::TriplanarSmart,
            .uvScaleX = 1.2f,
            .uvScaleY = 1.2f,
            .surfaceModel = LuisaSurfaceModel::Plastic,
        }});

        auto makeScene3 = [&]() {
            DrawGeometryDesc desc{};
            desc.geometry = &geom;
            desc.art = &art;
            desc.rayTraceSamples = 32;
            desc.rayTraceMaxBounces = 8;
            desc.rayTraceDenoise = true;
            desc.clearColor = {0.07f, 0.10f, 0.16f, 1.0f};
            desc.camera.eye = {0.0, 1.65, 3.8};
            desc.camera.target = {0.0, 0.05, 0.0};
            desc.camera.fovDegrees = 38.0;
            desc.items = {
                {.geometryNodeId = floorId, .modelMatrix = makeTranslation(0.0, -0.56, 0.0), .overrideArtId = checkerFloorMat},
                {.geometryNodeId = topLightId, .modelMatrix = makeTranslation(0.0, 4.2, 0.6), .overrideArtId = topLightMat},
                {.geometryNodeId = rimLightId, .modelMatrix = makeTranslation(-4.8, 1.6, -0.8), .overrideArtId = rimLightMat},
                {.geometryNodeId = sphereId, .modelMatrix = makeTranslation(-1.1, 0.0, 0.0), .overrideArtId = brushedKnurledMetalMat},
                {.geometryNodeId = torusId, .modelMatrix = makeTranslation(0.0, 0.02, 0.15), .overrideArtId = rippleDisneyMat},
                {.geometryNodeId = boxId, .modelMatrix = makeTranslation(1.15, -0.07, 0.0), .overrideArtId = checkerBoxMat},
            };
            return desc;
        };

        // First render uploads textures & registers them in LuisaRender memory cache
        {
            const GpuImageHandle img = hub.draw(DrawRequest{
                .width = 1280,
                .height = 720,
                .desc = makeScene3(),
            });
            hub.exportPng(img, "export/luisa_textured_showcase.png");
            static_cast<void>(hub.submitAndReclaim());
        }
        // Second render hits contentHash cache (uploads empty bytes, resolves via mem://)
        {
            const GpuImageHandle img2 = hub.draw(DrawRequest{
                .width = 640,
                .height = 360,
                .desc = makeScene3(),
            });
            hub.exportPng(img2, "export/luisa_textured_cached_showcase.png");
            static_cast<void>(hub.submitAndReclaim());
        }
    }

    // Scene 4: NVIDIA Flow 2 Fire/Smoke Simulation + OpenVDB Volume3d rendered in Cycles & LuisaRender
    {
        FluidWorld3D fluid(FluidWorld3DConfig{
            .cellSize = 0.05,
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

        // Also exercise orthogonal OpenVDB Volume3d ops & conversions
        const std::uint32_t vdbSphere = geom.createVolumeSphere3({.center = {0.0, 0.2, 0.0}, .radius = 0.45, .voxelSize = 0.04});
        const std::uint32_t vdbOffset = geom.createVolumeOffset3({.volumeNode = vdbSphere, .offset = -0.05});
        const std::uint32_t vdbMesh = geom.createVolumeToMesh3({.volumeNode = vdbOffset, .isovalue = 0.0});
        const std::uint32_t vdbRoundTrip = geom.createMeshToVolume3({.meshNode = vdbMesh, .voxelSize = 0.05, .fieldKind = VolumeFieldKind::LevelSet});
        const std::uint32_t vdbFog = geom.createVolumeSdfToFog3({.volumeNode = vdbRoundTrip});
        geom.evaluate({flowVolId, vdbFog});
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

        const std::uint32_t fireSmokeVolMat = art.addArt(ArtPayload{VolumeMaterialNode{
            .scatteringColor = {0.72f, 0.76f, 0.82f, 1.0f},
            .absorptionColor = {0.22f, 0.22f, 0.25f},
            .densityScale = 3.5f,
            .anisotropy = 0.35f,
            .emissionStrength = 2.5f,
            .emissionColor = {1.0f, 0.48f, 0.10f},
            .blackbodyIntensity = 1.5f,
            .temperatureScale = 1600.0f,
            .stepSize = 0.03f,
        }});
        const std::uint32_t fogCloudMat = art.addArt(ArtPayload{VolumeMaterialNode{
            .scatteringColor = {0.82f, 0.90f, 1.0f, 1.0f},
            .absorptionColor = {0.10f, 0.12f, 0.16f},
            .densityScale = 2.0f,
            .anisotropy = 0.2f,
            .emissionStrength = 0.0f,
            .blackbodyIntensity = 0.0f,
            .stepSize = 0.03f,
        }});

        // 4A. Render with Cycles
        {
            art.clearLights();
            static_cast<void>(art.addLight(LightNode{
                .kind = LightKind::Point,
                .position = {1.5, 2.5, 2.5},
                .color = {1.0f, 0.96f, 0.90f},
                .intensity = 800000.0f,
            }));
            static_cast<void>(art.addLight(LightNode{
                .kind = LightKind::Directional,
                .direction = {-0.4, -0.8, -0.4},
                .color = {0.9f, 0.95f, 1.0f},
                .intensity = 120000.0f,
            }));
            const std::uint32_t cFloorMat = art.addArt(ArtPayload{CyclesMaterialNode{
                .baseColor = {0.22f, 0.25f, 0.30f, 1.0f},
                .roughness = 0.65f,
            }});
            DrawGeometryDesc desc{};
            desc.geometry = &geom;
            desc.art = &art;
            desc.rayTraceSamples = 32;
            desc.rayTraceMaxBounces = 6;
            desc.rayTraceDenoise = true;
            desc.clearColor = {0.06f, 0.09f, 0.14f, 1.0f};
            desc.camera.eye = {0.0, 0.9, 3.2};
            desc.camera.target = {0.0, 0.25, 0.0};
            desc.camera.fovDegrees = 40.0;
            desc.items = {
                {.geometryNodeId = floorId, .modelMatrix = makeTranslation(0.0, -0.56, 0.0), .overrideArtId = cFloorMat},
                {.geometryNodeId = flowVolId, .modelMatrix = makeTranslation(-0.65, 0.35, 0.0), .overrideArtId = fireSmokeVolMat},
                {.geometryNodeId = vdbFog, .modelMatrix = makeTranslation(0.75, 0.0, 0.0), .overrideArtId = fogCloudMat},
            };
            const GpuImageHandle img = hub.draw(DrawRequest{.width = 960, .height = 540, .desc = std::move(desc)});
            hub.exportPng(img, "export/flow_cycles_volume_showcase.png");
            static_cast<void>(hub.submitAndReclaim());
        }

        // 4B. Render with LuisaRender
        {
            art.clearLights();
            static_cast<void>(art.addLight(LightNode{
                .kind = LightKind::Point,
                .position = {1.5, 2.5, 2.5},
                .color = {1.0f, 0.96f, 0.90f},
                .intensity = 800000.0f,
            }));
            static_cast<void>(art.addLight(LightNode{
                .kind = LightKind::Directional,
                .direction = {-0.4, -0.8, -0.4},
                .color = {0.9f, 0.95f, 1.0f},
                .intensity = 120000.0f,
            }));
            const std::uint32_t lFloorMat = art.addArt(ArtPayload{LuisaMaterialNode{
                .baseColor = {0.22f, 0.25f, 0.30f, 1.0f},
                .roughness = 0.65f,
            }});
            DrawGeometryDesc desc{};
            desc.geometry = &geom;
            desc.art = &art;
            desc.pbrBackend = Scene3DBackend::LuisaRender;
            desc.rayTraceSamples = 32;
            desc.rayTraceMaxBounces = 6;
            desc.rayTraceDenoise = true;
            desc.clearColor = {0.06f, 0.09f, 0.14f, 1.0f};
            desc.camera.eye = {0.0, 0.9, 3.2};
            desc.camera.target = {0.0, 0.25, 0.0};
            desc.camera.fovDegrees = 40.0;
            desc.items = {
                {.geometryNodeId = floorId, .modelMatrix = makeTranslation(0.0, -0.56, 0.0), .overrideArtId = lFloorMat},
                {.geometryNodeId = flowVolId, .modelMatrix = makeTranslation(-0.65, 0.35, 0.0), .overrideArtId = fireSmokeVolMat},
                {.geometryNodeId = vdbFog, .modelMatrix = makeTranslation(0.75, 0.0, 0.0), .overrideArtId = fogCloudMat},
            };
            const GpuImageHandle img = hub.draw(DrawRequest{.width = 960, .height = 540, .desc = std::move(desc)});
            hub.exportPng(img, "export/flow_luisa_volume_showcase.png");
            static_cast<void>(hub.submitAndReclaim());
        }
    }

    std::cout << "Exported Cycles + NVIDIA Flow 2 + OpenVDB volume showcase\n";
    return 0;
}
