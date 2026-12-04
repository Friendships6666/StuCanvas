#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <string_view>
#include <vector>

import stucanvas;

int main(int argc, char** argv) {
    using namespace stucanvas::art;
    using namespace stucanvas::geometry;
    using namespace stucanvas::graphics;
    using namespace stucanvas::physics;

    bool smokePreview = false;
    for (int i = 1; i < argc; ++i) {
        if (std::string_view(argv[i]) == "--smoke") {
            smokePreview = true;
        }
    }

    GraphicsHubConfig cfg{};
    cfg.enableValidation = false;
    cfg.enableShaderBinaryCache = true;
    cfg.enableWindowPresentation = true;
    GraphicsHub hub(cfg);

    PresentWindowConfig winCfg{};
    winCfg.title = "StuCanvas NVIDIA Flow 2 + Cycles Fire & Smoke Volume Preview";
    winCfg.width = 1280;
    winCfg.height = 720;
    winCfg.resizable = true;
    winCfg.presentMode = WindowPresentMode::VSync;
    const PresentWindowHandle win = hub.createPresentWindow(winCfg);

    // 1. NVIDIA Flow 2 sparse-voxel combustion simulation (high-resolution 1.2cm voxels + strong vorticity)
    FluidWorld3D fluid(FluidWorld3DConfig{
        .cellSizeMeters = 0.012,
        .maxBlocks = 16384,
        .preferGpu = true,
        .buoyancyPerTemp = 5.2,
        .buoyancyPerSmoke = 0.45,
        .coolingRate = 2.2,
        .ignitionTemp = 0.24,
        .burnPerTemp = 5.2,
        .fuelPerBurn = 1.9,
        .tempPerBurn = 3.0,
        .smokePerBurn = 1.5,
        .vorticityStrength = 8.5,
        .combustionEnabled = true,
    });
    const std::uint32_t mainEmitter = fluid.addSphereEmitter(FluidSphereEmitterDesc{
        .position = {0.0, -0.46, 0.0},
        .radius = 0.12,
        .velocity = {0.0, 3.8, 0.0},
        .temperature = 1.75,
        .fuel = 1.5,
        .smoke = 0.14,
    });
    struct JetSpec {
        double angle;
        double dist;
        double radius;
        double speed;
        double phase;
    };
    const std::array<JetSpec, 5> jetSpecs{{
        {0.0,   0.13, 0.075, 3.3, 0.0},
        {1.25,  0.14, 0.070, 3.1, 1.3},
        {2.50,  0.12, 0.080, 3.4, 2.6},
        {3.75,  0.14, 0.068, 3.0, 3.9},
        {5.00,  0.13, 0.075, 3.2, 5.1},
    }};
    std::array<std::uint32_t, 5> sideEmitters{};
    for (std::size_t j = 0; j < jetSpecs.size(); ++j) {
        const auto& js = jetSpecs[j];
        sideEmitters[j] = fluid.addSphereEmitter(FluidSphereEmitterDesc{
            .position = {js.dist * std::cos(js.angle), -0.44, js.dist * std::sin(js.angle)},
            .radius = js.radius,
            .velocity = {0.35 * std::cos(js.angle), js.speed, 0.35 * std::sin(js.angle)},
            .temperature = 1.45,
            .fuel = 1.2,
            .smoke = 0.11,
        });
    }

    auto perturbEmitters = [&](int stepIdx) {
        const double t = static_cast<double>(stepIdx) * 0.24;
        fluid.updateSphereEmitter(mainEmitter, FluidSphereEmitterDesc{
            .position = {0.022 * std::sin(t * 1.9), -0.46, 0.022 * std::cos(t * 1.5)},
            .radius = 0.115 + 0.015 * std::sin(t * 2.7),
            .velocity = {0.55 * std::cos(t * 2.3), 3.8 + 0.55 * std::sin(t * 3.1), 0.55 * std::sin(t * 2.1)},
            .temperature = 1.75 + 0.15 * std::sin(t * 2.9),
            .fuel = 1.5,
            .smoke = 0.14,
        });
        for (std::size_t j = 0; j < jetSpecs.size(); ++j) {
            const auto& js = jetSpecs[j];
            const double ph = t + js.phase;
            const double ang = js.angle + 0.18 * std::sin(ph * 1.7);
            const double r = js.dist + 0.02 * std::cos(ph * 2.1);
            fluid.updateSphereEmitter(sideEmitters[j], FluidSphereEmitterDesc{
                .position = {r * std::cos(ang), -0.44, r * std::sin(ang)},
                .radius = js.radius * (0.9 + 0.15 * std::sin(ph * 2.6)),
                .velocity = {
                    0.50 * std::cos(ang + 0.6 * std::sin(ph * 2.2)),
                    js.speed + 0.65 * std::cos(ph * 2.4),
                    0.50 * std::sin(ang + 0.6 * std::cos(ph * 2.0)),
                },
                .temperature = 1.45 + 0.20 * std::sin(ph * 2.5),
                .fuel = 1.2,
                .smoke = 0.11,
            });
        }
    };

    // Pre-step with turbulent flickering so frame 0 shows finely resolved rising flame tongues
    for (int i = 0; i < 72; ++i) {
        perturbEmitters(i);
        fluid.step(1.0 / 60.0);
    }

    GeoArtDag geom;
    const std::uint32_t floorId = geom.createBoxMesh3({.size = Point3d{14.0, 0.2, 14.0}, .centered = true});
    const std::uint32_t flowVolId = geom.createVolumeGrid3({
        .width = 4, .height = 4, .depth = 4,
        .fieldKind = VolumeFieldKind::Fog,
        .density = std::vector<float>(64, 0.0f),
    });
    geom.evaluate();

    const std::uint32_t floorMatId = geom.createArt(ArtPayload{makeCyclesPrincipled({
        .baseColor = {0.14f, 0.16f, 0.20f, 1.0f},
        .roughness = 0.55f,
    })});
    geom.modifyArt(floorId, floorMatId);

    static_cast<void>(geom.createLight(LightNode{
        .kind = LightKind::Point,
        .position = {2.4, 2.8, 2.6},
        .color = {0.70f, 0.80f, 1.0f},
        .intensity = 14000.0f,
    }));
    static_cast<void>(geom.createLight(LightNode{
        .kind = LightKind::Directional,
        .direction = {-0.5, -0.7, -0.4},
        .color = {0.60f, 0.72f, 0.92f},
        .intensity = 4500.0f,
    }));

    bool playing = !smokePreview;
    int simStep = 72;
    int rtSamples = 64;
    float densityScale = 4.2f;
    float emissionStrength = 0.0f;
    float blackbodyIntensity = 24.0f;
    float temperatureScaleKelvin = 2800.0f;
    float anisotropy = 0.42f;
    float camOrbit = 0.55f;
    float camHeight = 0.58f;
    float camDist = 2.45f;

    int cachedStep = -1;
    int cachedSamples = -1;
    float cachedDensity = -1.0f;
    float cachedBlackbody = -1.0f;
    float cachedTempScale = -1.0f;
    float cachedAniso = -999.0f;
    float cachedOrbit = -999.0f;
    float cachedHeight = -999.0f;
    float cachedDist = -999.0f;
    std::uint32_t activeBlocks = 0;
    std::array<std::uint32_t, 3> gridDims{0, 0, 0};
    GpuImageHandle cachedScene{};

    std::uint32_t winW = winCfg.width;
    std::uint32_t winH = winCfg.height;
    int smokeTicks = 0;
    bool stepOnce = false;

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

        if (playing || stepOnce) {
            perturbEmitters(simStep);
            fluid.step(1.0 / 60.0);
            ++simStep;
            stepOnce = false;
        }

        const bool dirty =
            !cachedScene ||
            simStep != cachedStep ||
            rtSamples != cachedSamples ||
            std::abs(densityScale - cachedDensity) > 1e-3f ||
            std::abs(blackbodyIntensity - cachedBlackbody) > 1e-3f ||
            std::abs(temperatureScaleKelvin - cachedTempScale) > 1.0f ||
            std::abs(anisotropy - cachedAniso) > 1e-3f ||
            std::abs(camOrbit - cachedOrbit) > 1e-4f ||
            std::abs(camHeight - cachedHeight) > 1e-4f ||
            std::abs(camDist - cachedDist) > 1e-4f;

        if (dirty) {
            if (simStep != cachedStep) {
                const FluidVoxelGrid vox = fluid.readbackVoxelGrid(224);
                activeBlocks = vox.activeBlockCount;
                gridDims = {vox.width, vox.height, vox.depth};
                geom.modifyVolumeGrid3({
                    .volumeNodeId = flowVolId,
                    .width = std::max(4U, vox.width),
                    .height = std::max(4U, vox.height),
                    .depth = std::max(4U, vox.depth),
                    .boundsMin = {vox.boundsMin[0], vox.boundsMin[1], vox.boundsMin[2]},
                    .boundsMax = {vox.boundsMax[0], vox.boundsMax[1], vox.boundsMax[2]},
                    .fieldKind = VolumeFieldKind::Fog,
                    .density = vox.smoke.empty() ? std::vector<float>(64, 0.0f) : vox.smoke,
                    .temperature = vox.temperature,
                    .flame = vox.burn,
                });
                geom.evaluate();
            }

            // Pure physical blackbody emission driven by Flow 2 temperature + dark soot smoke
            geom.modifyArt(flowVolId, ArtPayload{VolumeMaterialNode{
                .scatteringColor = {0.20f, 0.21f, 0.23f, 1.0f},
                .absorptionColor = {0.72f, 0.74f, 0.78f},
                .densityScale = densityScale,
                .anisotropy = anisotropy,
                .emissionStrength = emissionStrength,
                .emissionColor = {1.0f, 0.45f, 0.08f},
                .blackbodyIntensity = blackbodyIntensity,
                .blackbodyTint = {1.0f, 0.85f, 0.60f},
                .temperatureScaleKelvin = temperatureScaleKelvin,
                .stepSize = 0.006f,
            }});

            DrawRequest req{};
            req.width = winW;
            req.height = winH;
            req.dag = &geom;
            req.rayTraceSamples = static_cast<std::uint32_t>(rtSamples);
            req.rayTraceMaxBounces = 6;
            req.rayTraceDenoise = true;
            req.clearColor = {0.015f, 0.018f, 0.025f, 1.0f};
            req.camera.eye = {
                camDist * std::cos(camOrbit),
                camHeight,
                camDist * std::sin(camOrbit),
            };
            req.camera.target = {0.0, 0.42, 0.0};
            req.camera.fovDegrees = 42.0;
            req.items = {
                {
                    .nodeId = floorId,
                    .modelMatrixColMajor = {
                        1.0, 0.0, 0.0, 0.0,
                        0.0, 1.0, 0.0, 0.0,
                        0.0, 0.0, 1.0, 0.0,
                        0.0, -0.75, 0.0, 1.0,
                    },
                },
                {
                    .nodeId = flowVolId,
                    .modelMatrixColMajor = {
                        1.0, 0.0, 0.0, 0.0,
                        0.0, 1.0, 0.0, 0.0,
                        0.0, 0.0, 1.0, 0.0,
                        0.0, 0.25, 0.0, 1.0,
                    },
                },
            };

            cachedScene = hub.cmdDraw(req);
            cachedStep = simStep;
            cachedSamples = rtSamples;
            cachedDensity = densityScale;
            cachedBlackbody = blackbodyIntensity;
            cachedTempScale = temperatureScaleKelvin;
            cachedAniso = anisotropy;
            cachedOrbit = camOrbit;
            cachedHeight = camHeight;
            cachedDist = camDist;
        }

        const GpuImageHandle uiOverlay = hub.cmdDraw(DrawRequest{.width = winW, .height = winH, .imguiWindow = win, .imguiCallback = [&]() {
            ImGui::SetNextWindowPos(ImVec2(20.0f, 20.0f), ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowSize(ImVec2(390.0f, 275.0f), ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowBgAlpha(0.84f);
            if (ImGui::Begin("NVIDIA Flow 2 + Cycles Fire Volume")) {
                ImGui::Text("Sim: NVIDIA Flow 2 (%s, blocks=%u, %ux%ux%u)",
                            fluid.usingGpuBackend() ? "Vulkan" : "CPU",
                            activeBlocks, gridDims[0], gridDims[1], gridDims[2]);
                ImGui::Text("Render: Cycles PrincipledVolume (Step=%d)", simStep);
                if (ImGui::Button(playing ? "Pause" : "Play")) playing = !playing;
                ImGui::SameLine();
                if (ImGui::Button("Step +1")) stepOnce = true;
                ImGui::SliderInt("Cycles Samples", &rtSamples, 8, 256);
                ImGui::SliderFloat("Density Scale", &densityScale, 0.5f, 12.0f);
                ImGui::SliderFloat("Blackbody", &blackbodyIntensity, 0.0f, 32.0f);
                ImGui::SliderFloat("Temp (K)", &temperatureScaleKelvin, 800.0f, 5000.0f);
                ImGui::SliderFloat("Anisotropy", &anisotropy, -0.8f, 0.8f);
                ImGui::SliderFloat("Orbit", &camOrbit, -3.14f, 3.14f);
                ImGui::SliderFloat("Height", &camHeight, -0.2f, 2.5f);
                ImGui::SliderFloat("Distance", &camDist, 1.5f, 6.0f);
            }
            ImGui::End();
        }});

        const GpuImageHandle presented = hub.cmdBlendImages(cachedScene, {{.image = uiOverlay}});
        if (smokePreview && smokeTicks == 1) {
            std::filesystem::create_directories("export");
            hub.exportPng(presented, "export/cycles_flow_fire_smoke.png");
            std::cout << "Exported export/cycles_flow_fire_smoke.png (activeBlocks="
                      << activeBlocks << " grid=" << gridDims[0] << "x" << gridDims[1] << "x" << gridDims[2] << ")\n";
        }
        hub.cmdPresentImage(win, presented);
        hub.submitAndReclaim();
        if (smokePreview && ++smokeTicks >= 2) {
            break;
        }
    }

    hub.submitAndReclaim();
    return 0;
}
