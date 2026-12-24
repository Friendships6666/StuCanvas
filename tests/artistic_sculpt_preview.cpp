#include <imgui.h>

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <string_view>

import stucanvas;

int main(int argc, char** argv) {
    using namespace stucanvas::art;
    using namespace stucanvas::modeling;
    using namespace stucanvas::graphics;

    bool smoke = false;
    for (int i = 1; i < argc; ++i) {
        if (std::string_view(argv[i]) == "--smoke") {
            smoke = true;
        }
    }

    GraphicsHubConfig cfg{};
    cfg.enableValidation = true;
    cfg.enableShaderBinaryCache = true;
    cfg.enableWindowPresentation = true;
    GraphicsHub hub(cfg);

    PresentWindowConfig winCfg{};
    winCfg.title = "StuCanvas Artistic Mesh3 Sculpt Preview (CGAL + Manifold + Cycles PBR)";
    winCfg.width = 1600;
    winCfg.height = 960;
    winCfg.resizable = true;
    winCfg.presentMode = WindowPresentMode::VSync;
    const PresentWindowHandle win = hub.createPresentWindow(winCfg);

    // -------------------------------------------------------------------------
    // Sculpted Lotus-Coral Chalice & Geodesic Filigree Crown via GeoArtDag
    // -------------------------------------------------------------------------
    GeoArtDag dag;

    // 1. Scalloped Pedestal Base: Gear -> Bevel -> Catmull-Clark Subdivision -> Transform
    const auto gearBase = dag.createGearMesh3({
        .teethCount = 14,
        .outerRadiusMeters = 0.88,
        .innerRadiusMeters = 0.72,
        .thicknessMeters = 0.14,
        .boreRadiusMeters = 0.18,
    });
    const auto beveledBase = dag.createBevelEdgesMesh3({
        .meshNode = gearBase,
        .widthMeters = 0.04,
        .angleThresholdRadians = 0.4,
    });
    const auto smoothBase = dag.createSubdivideCatmullClarkMesh3({
        .meshNode = beveledBase,
        .iterations = 1,
    });
    const auto basePedestal = dag.createTransformMesh3({
        .meshNode = smoothBase,
        .translation = {0.0, -0.92, 0.0},
        .rotationDegrees = {90.0, 0.0, 0.0},
        .scale = {1.0, 1.0, 1.0},
    });

    // 2. Sculpted Organic Chalice Body: Superellipsoid -> Taper -> Twist -> FBM Noise -> Fairing
    const auto coreBody = dag.createSuperellipsoidMesh3({
        .radiusXMeters = 0.62,
        .radiusYMeters = 0.88,
        .radiusZMeters = 0.62,
        .e1 = 0.65,
        .e2 = 0.45,
        .segments = 48,
    });
    const auto taperedBody = dag.createTaperMesh3({
        .meshNode = coreBody,
        .axis = Axis3::Y,
        .factor = 0.42,
    });
    const auto twistedBody = dag.createTwistMesh3({
        .meshNode = taperedBody,
        .axis = Axis3::Y,
        .angleRadians = 1.65,
    });
    const auto displacedBody = dag.createDisplaceNoiseMesh3({
        .meshNode = twistedBody,
        .amplitudeMeters = 0.032,
        .frequency = 4.2,
        .octaves = 4,
        .seed = 42,
    });
    const auto sculptedBody = dag.createFairMesh3({
        .meshNode = displacedBody,
        .regionRadiusMeters = 0.55,
        .centerMeters = {0.0, 0.75, 0.0},
    });

    // 3. Geodesic Honeycomb Cage: Icosphere -> DualMesh -> Wireframe Struts -> Transform
    const auto cageIco = dag.createIcosphereMesh3({
        .radiusMeters = 0.86,
        .subdivisions = 2,
        .centerMeters = {0.0, 0.0, 0.0},
    });
    const auto cageDual = dag.createDualMesh3({.meshNode = cageIco});
    const auto cageWire = dag.createWireframeMesh3({
        .meshNode = cageDual,
        .thicknessMeters = 0.022,
        .radialSegments = 6,
    });
    const auto cagePos = dag.createTransformMesh3({
        .meshNode = cageWire,
        .translation = {0.0, 0.12, 0.0},
        .rotationDegrees = {0.0, 0.0, 0.0},
        .scale = {1.0, 1.12, 1.0},
    });

    // 4. Orbiting Crystal Stars: Icosphere(0) -> PokeFaces -> Radial Array
    const auto gemSeed = dag.createIcosphereMesh3({
        .radiusMeters = 0.085,
        .subdivisions = 0,
        .centerMeters = {0.72, 0.0, 0.0},
    });
    const auto gemStar = dag.createPokeFacesMesh3({
        .meshNode = gemSeed,
        .pokeOffsetMeters = 0.065,
    });
    const auto gemCrown = dag.createArrayRadialMesh3({
        .meshNode = gemStar,
        .count = 8,
        .axis = Axis3::Y,
        .centerMeters = {0.0, 0.0, 0.0},
        .totalAngleRadians = 6.283185307179586,
    });
    const auto gemRing = dag.createTransformMesh3({
        .meshNode = gemCrown,
        .translation = {0.0, 0.88, 0.0},
        .rotationDegrees = {0.0, 0.0, 0.0},
        .scale = {1.0, 1.0, 1.0},
    });

    // 5. Studio Pedestal Plinth
    const auto plinth = dag.createGridMesh3({
        .sizeUMeters = 10.0,
        .sizeVMeters = 10.0,
        .subdivisionsU = 24,
        .subdivisionsV = 24,
        .normalAxis = Axis3::Y,
    });
    const auto plinthWave = dag.createWaveDeformMesh3({
        .meshNode = plinth,
        .amplitudeMeters = 0.04,
        .wavelengthMeters = 1.2,
        .phaseRadians = 0.0,
        .radial = true,
    });
    const auto plinthPos = dag.createTransformMesh3({
        .meshNode = plinthWave,
        .translation = {0.0, -1.04, 0.0},
        .rotationDegrees = {0.0, 0.0, 0.0},
        .scale = {1.0, 1.0, 1.0},
    });

    dag.evaluate();

    // -------------------------------------------------------------------------
    // PBR Materials & Studio Lighting
    // -------------------------------------------------------------------------
    const auto jadeMat = dag.createArt(ArtPayload{makeCyclesPrincipled({
        .baseColor = {0.14f, 0.72f, 0.68f, 1.0f},
        .metallic = 0.12f,
        .roughness = 0.18f,
        .clearCoat = 0.85f,
        .clearCoatRoughness = 0.06f,
    })});
    const auto goldMat = dag.createArt(ArtPayload{makeCyclesPrincipled({
        .baseColor = {0.96f, 0.76f, 0.34f, 1.0f},
        .metallic = 0.96f,
        .roughness = 0.22f,
        .clearCoat = 0.30f,
    })});
    const auto crystalMat = dag.createArt(ArtPayload{makeCyclesPrincipled({
        .baseColor = {0.78f, 0.48f, 1.0f, 1.0f},
        .metallic = 0.35f,
        .roughness = 0.08f,
        .emissive = {0.42f, 0.18f, 0.88f},
        .emissiveIntensity = 1.6f,
        .clearCoat = 1.0f,
    })});
    const auto floorMat = dag.createArt(ArtPayload{makeCyclesPrincipled({
        .baseColor = {0.08f, 0.10f, 0.15f, 1.0f},
        .metallic = 0.25f,
        .roughness = 0.42f,
    })});

    dag.modifyArt(basePedestal, goldMat);
    dag.modifyArt(sculptedBody, jadeMat);
    dag.modifyArt(cagePos, goldMat);
    dag.modifyArt(gemRing, crystalMat);
    dag.modifyArt(plinthPos, floorMat);

    dag.setEnvironment(EnvironmentNode{
        .zenithColorLinearRgb = {0.35f, 0.48f, 0.72f},
        .horizonColor = {0.22f, 0.28f, 0.40f},
        .groundColor = {0.06f, 0.08f, 0.12f},
        .environmentIntensityScale = 48000.0f,
    });
    static_cast<void>(dag.createLight(LightNode{
        .kind = LightKind::Directional,
        .travelDirection = {-0.55, -0.85, -0.45},
        .colorLinearRgb = {1.0f, 0.96f, 0.90f},
        .intensityInSelectedUnit = 95000.0f,
        .castShadows = true,
    }));
    static_cast<void>(dag.createLight(LightNode{
        .kind = LightKind::Point,
        .positionMeters = {2.4, 2.0, -1.8},
        .colorLinearRgb = {0.35f, 0.85f, 1.0f},
        .intensityInSelectedUnit = 42000.0f,
    }));

    float camYaw = 0.65f;
    float camHeight = 1.15f;
    float camDist = 3.65f;
    float twistAngle = 1.65f;
    float noiseAmp = 0.032f;
    float taperFactor = 0.42f;
    bool autoSpin = true;

    float lastTwist = twistAngle;
    float lastNoise = noiseAmp;
    float lastTaper = taperFactor;

    std::uint32_t winW = winCfg.width;
    std::uint32_t winH = winCfg.height;
    int ticks = 0;

    while (hub.presentWindowAlive(win)) {
        const auto events = hub.pollWindowEvents();
        for (const auto& ev : events) {
            if (ev.window.windowId == win.windowId) {
                if (ev.resized && ev.width > 0 && ev.height > 0) {
                    winW = ev.width;
                    winH = ev.height;
                }
                if (ev.closed) {
                    break;
                }
            }
        }
        if (!hub.presentWindowAlive(win)) {
            break;
        }

        if (autoSpin && !smoke) {
            camYaw += 0.012f;
        }

        bool dirty = false;
        if (std::abs(taperFactor - lastTaper) > 1e-4f) {
            dag.modifyTaperMesh3({.nodeId = taperedBody, .axis = Axis3::Y, .factor = static_cast<double>(taperFactor)});
            lastTaper = taperFactor;
            dirty = true;
        }
        if (std::abs(twistAngle - lastTwist) > 1e-4f) {
            dag.modifyTwistMesh3({.nodeId = twistedBody, .axis = Axis3::Y, .angleRadians = static_cast<double>(twistAngle)});
            lastTwist = twistAngle;
            dirty = true;
        }
        if (std::abs(noiseAmp - lastNoise) > 1e-4f) {
            dag.modifyDisplaceNoiseMesh3({
                .nodeId = displacedBody,
                .amplitudeMeters = static_cast<double>(noiseAmp),
                .frequency = 4.2,
                .octaves = 4,
                .seed = 42,
            });
            lastNoise = noiseAmp;
            dirty = true;
        }
        if (dirty) {
            dag.evaluate();
        }

        DrawRequest req{};
        req.width = winW;
        req.height = winH;
        req.dag = &dag;
        req.clearColor = {0.035f, 0.048f, 0.082f, 1.0f};
        req.camera.eyePositionMeters = {
            static_cast<double>(camDist) * std::cos(camYaw),
            static_cast<double>(camHeight),
            static_cast<double>(camDist) * std::sin(camYaw),
        };
        req.camera.targetPositionMeters = {0.0, 0.05, 0.0};
        req.camera.verticalFovDegrees = 38.0;
        req.items = {
            {.nodeId = basePedestal},
            {.nodeId = sculptedBody},
            {.nodeId = cagePos},
            {.nodeId = gemRing},
            {.nodeId = plinthPos},
        };

        const GpuImageHandle sceneImg = hub.cmdDraw(req);
        const GpuImageHandle uiOverlay = hub.cmdDraw(DrawRequest{.width = winW, .height = winH, .imguiWindow = win, .imguiCallback = [&]() {
            ImGui::SetNextWindowPos(ImVec2(20.0f, 20.0f), ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowSize(ImVec2(360.0f, 235.0f), ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowBgAlpha(0.82f);
            if (ImGui::Begin("Artistic Mesh3 Sculpt")) {
                ImGui::Text("Nodes: Gear + Bevel + CatmullClark + Taper");
                ImGui::Text("       Twist + FBM Noise + Fair + Dual + Wireframe");
                ImGui::Text("       Icosphere + PokeFaces + RadialArray + Wave");
                ImGui::Separator();
                ImGui::Checkbox("Auto Turntable", &autoSpin);
                ImGui::SliderFloat("Orbit Yaw", &camYaw, -3.14f, 6.28f);
                ImGui::SliderFloat("Cam Height", &camHeight, -0.3f, 2.8f);
                ImGui::SliderFloat("Cam Dist", &camDist, 1.8f, 6.5f);
                ImGui::SliderFloat("Twist (rad)", &twistAngle, 0.0f, 4.0f);
                ImGui::SliderFloat("Taper", &taperFactor, -0.4f, 0.9f);
                ImGui::SliderFloat("Sculpt Noise", &noiseAmp, 0.0f, 0.08f);
            }
            ImGui::End();
        }});

        const GpuImageHandle frame = hub.cmdBlendImages(sceneImg, {{.image = uiOverlay}});
        if (smoke && ticks == 1) {
            std::filesystem::create_directories("export");
            hub.exportPng(frame, "export/artistic_sculpt_preview.png");
        }
        hub.cmdPresentImage(win, frame);
        hub.submitAndReclaim();

        if (smoke && ++ticks >= 2) {
            break;
        }
    }

    hub.submitAndReclaim();
    return 0;
}
