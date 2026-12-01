#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <vector>

import stucanvas;

namespace {

constexpr int kTotalFrames = 72;

double smoothstep01(double t) noexcept {
    const double x = std::clamp(t, 0.0, 1.0);
    return x * x * (3.0 - 2.0 * x);
}

} // namespace

int main(int argc, char** argv) {
    using namespace stucanvas::art;
    using namespace stucanvas::geometry;
    using namespace stucanvas::graphics;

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
    winCfg.title = "StuCanvas LuisaRender (Vulkan) - Glass Sphere -> Cube Morph";
    winCfg.width = 1280;
    winCfg.height = 720;
    winCfg.resizable = true;
    winCfg.presentMode = WindowPresentMode::VSync;
    const PresentWindowHandle win = hub.createPresentWindow(winCfg);

    // 1. GeometryGraph: Glass Sphere -> Glass Cube via MorphMesh3 node
    GeometryGraph geom;
    const std::uint32_t sphereId = geom.createSphereMesh3({.radius = 0.78, .circularSegments = 48});
    const std::uint32_t cubeId = geom.createBoxMesh3({.size = Point3d{1.22, 1.22, 1.22}, .centered = true});
    const std::uint32_t morphId = geom.createMorphMesh3({.meshA = sphereId, .meshB = cubeId, .t = 0.0, .voxelEdgeLength = 0.055});
    const std::uint32_t floorId = geom.createBoxMesh3({.size = Point3d{12.0, 0.2, 12.0}, .centered = true});
    const std::uint32_t lightPanelId = geom.createBoxMesh3({.size = Point3d{4.5, 0.12, 4.5}, .centered = true});
    const std::uint32_t rimPanelId = geom.createBoxMesh3({.size = Point3d{0.12, 3.0, 3.5}, .centered = true});
    geom.evaluate({morphId, floorId, lightPanelId, rimPanelId});

    // 2. ArtStore: LuisaMaterialNode (Glass, Matte floor, Emissive studio panels)
    ArtStore art;
    LuisaMaterialNode glassMat{
        .baseColor = {0.86f, 0.96f, 1.0f, 1.0f},
        .roughness = 0.025f,
        .ior = 1.52f,
        .surfaceModel = LuisaSurfaceModel::Glass,
        .specularTransmission = 1.0f,
    };
    const std::uint32_t floorMatId = art.addArt(ArtPayload{LuisaMaterialNode{
        .baseColor = {0.24f, 0.27f, 0.34f, 1.0f},
        .roughness = 0.78f,
        .surfaceModel = LuisaSurfaceModel::Matte,
    }});
    const std::uint32_t topLightMatId = art.addArt(ArtPayload{LuisaMaterialNode{
        .baseColor = {1.0f, 0.98f, 0.94f, 1.0f},
        .emissive = {1.0f, 0.96f, 0.90f},
        .emissiveIntensity = 18.0f,
        .surfaceModel = LuisaSurfaceModel::Matte,
    }});
    const std::uint32_t rimLightMatId = art.addArt(ArtPayload{LuisaMaterialNode{
        .baseColor = {0.55f, 0.80f, 1.0f, 1.0f},
        .emissive = {0.55f, 0.80f, 1.0f},
        .emissiveIntensity = 10.0f,
        .surfaceModel = LuisaSurfaceModel::Matte,
    }});

    geom.modifyArt(floorId, floorMatId);
    geom.modifyArt(lightPanelId, topLightMatId);
    geom.modifyArt(rimPanelId, rimLightMatId);

    bool playing = true;
    int curFrame = 0;
    int rtSamples = 16;
    float glassIor = 1.52f;
    float glassRoughness = 0.025f;
    float camOrbit = 0.68f;
    float camHeight = 1.45f;
    float camDist = 3.25f;

    int cachedFrame = -1;
    int cachedSamples = -1;
    float cachedIor = -1.0f;
    float cachedRough = -1.0f;
    float cachedOrbit = -999.0f;
    float cachedHeight = -999.0f;
    float cachedDist = -999.0f;
    GpuImageHandle cachedScene{};

    std::uint32_t winW = winCfg.width;
    std::uint32_t winH = winCfg.height;
    int smokeTicks = 0;
    while (hub.presentWindowAlive(win)) {
        const auto events = hub.pollWindowEvents();
        for (const auto& ev : events) {
            if (ev.window.windowId == win.windowId) {
                if (ev.resized && ev.width > 0 && ev.height > 0) {
                    winW = ev.width;
                    winH = ev.height;
                }
                if (ev.closed) {
                    hub.destroyPresentWindow(win);
                    break;
                }
            }
        }
        if (!hub.presentWindowAlive(win)) {
            break;
        }

        if (playing && !smokePreview) {
            curFrame = (curFrame + 1) % kTotalFrames;
        }

        // Ping-pong smoothly: 0 -> 1 -> 0
        const double rawPhase = static_cast<double>(curFrame) / static_cast<double>(kTotalFrames - 1);
        const double pingPong = (rawPhase <= 0.5) ? (rawPhase * 2.0) : ((1.0 - rawPhase) * 2.0);
        const double morphT = smoothstep01(pingPong);

        const bool dirty =
            !cachedScene ||
            curFrame != cachedFrame ||
            rtSamples != cachedSamples ||
            std::abs(glassIor - cachedIor) > 1e-4f ||
            std::abs(glassRoughness - cachedRough) > 1e-4f ||
            std::abs(camOrbit - cachedOrbit) > 1e-4f ||
            std::abs(camHeight - cachedHeight) > 1e-4f ||
            std::abs(camDist - cachedDist) > 1e-4f;

        if (dirty) {
            if (curFrame != cachedFrame) {
                geom.modifyMorphProgress({.morphNodeId = morphId, .t = morphT});
                geom.evaluate(morphId);
            }

            glassMat.ior = glassIor;
            glassMat.roughness = glassRoughness;
            const std::uint32_t frameGlassId = art.addArt(ArtPayload{glassMat});

            DrawGeometryDesc desc{};
            desc.geometry = &geom;
            desc.art = &art;
            desc.rayTraceSamples = static_cast<std::uint32_t>(rtSamples);
            desc.rayTraceMaxBounces = 8;
            desc.clearColor = {0.10f, 0.14f, 0.22f, 1.0f};
            desc.camera.eye = {
                camDist * std::cos(camOrbit),
                camHeight,
                camDist * std::sin(camOrbit),
            };
            desc.camera.target = {0.0, 0.05, 0.0};
            desc.camera.fovDegrees = 42.0;
            desc.items = {
                {.geometryNodeId = morphId, .overrideArtId = frameGlassId},
                {
                    .geometryNodeId = floorId,
                    .modelMatrix = {
                        1.0, 0.0, 0.0, 0.0,
                        0.0, 1.0, 0.0, 0.0,
                        0.0, 0.0, 1.0, 0.0,
                        0.0, -0.92, 0.0, 1.0,
                    },
                },
                {
                    .geometryNodeId = lightPanelId,
                    .modelMatrix = {
                        1.0, 0.0, 0.0, 0.0,
                        0.0, 1.0, 0.0, 0.0,
                        0.0, 0.0, 1.0, 0.0,
                        0.0, 4.2, 0.0, 1.0,
                    },
                },
                {
                    .geometryNodeId = rimPanelId,
                    .modelMatrix = {
                        1.0, 0.0, 0.0, 0.0,
                        0.0, 1.0, 0.0, 0.0,
                        0.0, 0.0, 1.0, 0.0,
                        -3.8, 1.4, -1.5, 1.0,
                    },
                },
            };

            cachedScene = hub.draw(DrawRequest{
                .width = winW,
                .height = winH,
                .desc = std::move(desc),
            });
            cachedFrame = curFrame;
            cachedSamples = rtSamples;
            cachedIor = glassIor;
            cachedRough = glassRoughness;
            cachedOrbit = camOrbit;
            cachedHeight = camHeight;
            cachedDist = camDist;
        }

        const GpuImageHandle uiOverlay = hub.drawImGui(win, winW, winH, [&]() {
            ImGui::SetNextWindowPos(ImVec2(20.0f, 20.0f), ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowSize(ImVec2(370.0f, 240.0f), ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowBgAlpha(0.84f);
            if (ImGui::Begin("LuisaRender (Vulkan) Glass Morph")) {
                ImGui::Text("Backend: LuisaRender (Vulkan Path Tracing)");
                ImGui::Text("Geometry: MorphMesh3 (Sphere -> Cube t=%.2f)", morphT);
                if (ImGui::Button(playing ? "Pause" : "Play")) playing = !playing;
                ImGui::SliderInt("Frame", &curFrame, 0, kTotalFrames - 1);
                ImGui::SliderInt("Luisa Samples", &rtSamples, 4, 64);
                ImGui::SliderFloat("Glass IOR", &glassIor, 1.10f, 2.20f);
                ImGui::SliderFloat("Glass Roughness", &glassRoughness, 0.005f, 0.35f);
                ImGui::SliderFloat("Orbit", &camOrbit, -3.14f, 3.14f);
                ImGui::SliderFloat("Height", &camHeight, 0.2f, 3.5f);
                ImGui::SliderFloat("Distance", &camDist, 2.0f, 6.5f);
            }
            ImGui::End();
        });

        const GpuImageHandle presented = hub.blendImages(cachedScene, {{.image = uiOverlay}});
        if (smokePreview && smokeTicks == 1) {
            std::filesystem::create_directories("export");
            hub.exportPng(presented, "export/luisa_glass_morph_smoke.png");
        }
        hub.presentImage(win, presented);
        static_cast<void>(hub.submitAndReclaim());
        if (smokePreview && ++smokeTicks >= 2) {
            break;
        }
    }

    static_cast<void>(hub.submitAndReclaim());
    return 0;
}
