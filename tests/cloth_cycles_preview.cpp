#include <imgui.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

import stucanvas;

namespace {

using namespace stucanvas::art;
using namespace stucanvas::geometry;
using namespace stucanvas::graphics;
using namespace stucanvas::physics;

constexpr int kGridN = 44;
constexpr std::uint32_t kTotalFrames = 140;

struct ClothFrame {
    std::vector<double> positions;
    bool collisionFreeIpc{true};
};

} // namespace

int main(int argc, char** argv) {
    bool smokePreview = false;
    for (int i = 1; i < argc; ++i) {
        if (std::string(argv[i]) == "--smoke-preview") {
            smokePreview = true;
        }
    }

    // 1. Build 20x20 cloth grid above a metallic sphere and floor
    std::vector<double> initPos;
    std::vector<double> invMass;
    std::vector<std::uint32_t> indices;
    initPos.reserve(static_cast<std::size_t>(kGridN * kGridN) * 3U);
    invMass.reserve(static_cast<std::size_t>(kGridN * kGridN));

    const double span = 2.1;
    for (int r = 0; r < kGridN; ++r) {
        for (int c = 0; c < kGridN; ++c) {
            const double u = static_cast<double>(c) / static_cast<double>(kGridN - 1);
            const double v = static_cast<double>(r) / static_cast<double>(kGridN - 1);
            initPos.push_back((u - 0.5) * span + 0.04);
            initPos.push_back(2.05);
            initPos.push_back((v - 0.5) * span - 0.03);
            invMass.push_back(1.0);
        }
    }
    for (int r = 0; r + 1 < kGridN; ++r) {
        for (int c = 0; c + 1 < kGridN; ++c) {
            const std::uint32_t i0 = static_cast<std::uint32_t>(r * kGridN + c);
            const std::uint32_t i1 = i0 + 1U;
            const std::uint32_t i2 = i0 + static_cast<std::uint32_t>(kGridN);
            const std::uint32_t i3 = i2 + 1U;
            indices.insert(indices.end(), {i0, i2, i1, i1, i2, i3});
        }
    }

    // 2. Simulate cloth with Jolt SoftBody + persistent disk cache + IPC CCD verification
    PhysicsWorld3D pw(PhysicsWorld3DConfig{
        .gravity = {0.0, -9.81, 0.0},
        .fixedTimeStep = 1.0 / 60.0,
        .collisionSteps = 2,
        .workerThreads = 4,
        .enableCache = true,
    });
    (void)pw.addBody(RigidBody3DDesc{
        .motionType = BodyMotionType::Static,
        .shape = {.kind = Shape3DKind::Box, .halfExtents = {6.0, 0.25, 6.0}},
        .position = {0.0, -0.25, 0.0},
        .friction = 0.6,
    });
    (void)pw.addBody(RigidBody3DDesc{
        .motionType = BodyMotionType::Static,
        .shape = {.kind = Shape3DKind::Sphere, .radius = 0.72},
        .position = {0.0, 0.72, 0.0},
        .friction = 0.35,
    });
    (void)pw.addSoftBody(SoftBody3DDesc{
        .meshPositions = initPos,
        .meshIndices = indices,
        .vertexInvMasses = invMass,
        .compliance = 1e-6,
        .bendCompliance = 5e-4,
        .friction = 0.45,
        .linearDamping = 0.25,
        .vertexRadius = 0.035,
        .numIterations = 14,
        .facesDoubleSided = true,
    });

    std::vector<ClothFrame> frames;
    frames.reserve(kTotalFrames);
    std::vector<double> prevPos = pw.softBodyStates()[0].vertexPositions;
    for (std::uint32_t f = 0; f < kTotalFrames; ++f) {
        if (f > 0) {
            static_cast<void>(pw.step(1U));
        }
        const auto& curPos = pw.softBodyStates()[0].vertexPositions;
        const bool freeIpc = (f == 0) ? true : checkStepCollisionFreeIPC(prevPos, curPos, indices, 0.0);
        frames.push_back(ClothFrame{curPos, freeIpc});
        prevPos = curPos;
    }

    // 3. Setup Cycles rendering + SDL3/ImGui preview window
    GraphicsHub hub(GraphicsHubConfig{
        .enableValidation = false,
        .enableWindowPresentation = true,
    });

    ArtStore art;
    const auto clothMat = art.addMaterial(MaterialNode{
        .baseColor = {0.78f, 0.14f, 0.20f},
        .metallic = 0.02f,
        .roughness = 0.58f,
        .clearCoat = 0.08f,
    });
    const auto sphereMat = art.addMaterial(MaterialNode{
        .baseColor = {0.92f, 0.74f, 0.36f},
        .metallic = 0.92f,
        .roughness = 0.18f,
    });
    const auto floorMat = art.addMaterial(MaterialNode{
        .baseColor = {0.18f, 0.20f, 0.24f},
        .metallic = 0.0f,
        .roughness = 0.75f,
    });

    std::uint32_t winW = 1280;
    std::uint32_t winH = 720;
    const PresentWindowHandle win = hub.createPresentWindow(PresentWindowConfig{
        .title = "StuCanvas Cloth Simulation (Jolt SoftBody + IPC CCD + Cycles)",
        .width = winW,
        .height = winH,
        .resizable = true,
        .presentMode = WindowPresentMode::VSync,
    });

    int curFrame = 48; // Drape frame over the sphere
    bool playing = !smokePreview;
    int rtSamples = smokePreview ? 16 : 24;
    float camOrbit = 0.65f;
    float camHeight = 1.95f;
    float camDist = 3.85f;

    int cachedFrame = -1;
    int cachedSamples = -1;
    float cachedOrbit = -1.0f, cachedHeight = -1.0f, cachedDist = -1.0f;
    GpuImageHandle cachedScene{};
    int smokeTicks = 0;
    auto prevTick = std::chrono::steady_clock::now();

    while (hub.presentWindowAlive(win)) {
        for (const auto& ev : hub.pollWindowEvents()) {
            if (ev.resized && ev.width > 0 && ev.height > 0) {
                winW = ev.width;
                winH = ev.height;
            }
        }
        if (!hub.presentWindowAlive(win)) break;

        const auto now = std::chrono::steady_clock::now();
        const double dtSec = std::chrono::duration<double>(now - prevTick).count();
        prevTick = now;
        if (playing) {
            curFrame = (curFrame + (dtSec > 0.01 ? 1 : 0)) % static_cast<int>(kTotalFrames);
        }

        const bool dirty = !cachedScene || cachedFrame != curFrame || cachedSamples != rtSamples ||
            std::abs(cachedOrbit - camOrbit) > 1e-4f || std::abs(cachedHeight - camHeight) > 1e-4f ||
            std::abs(cachedDist - camDist) > 1e-4f;

        if (dirty) {
            GeometryGraph geom;
            const auto& cf = frames[static_cast<std::size_t>(curFrame)];
            const auto clothNode = geom.createMesh3({.positions = cf.positions.data(), .vertexCount = cf.positions.size() / 3U, .indices = indices.data(), .triangleCount = indices.size() / 3U});
            geom.modifyMaterial(clothNode, clothMat);

            const auto sphereMesh = geom.createSphereMesh3({.radius = 0.66, .circularSegments = 40});
            geom.modifyMaterial(sphereMesh, sphereMat);

            const auto floorMesh = geom.createBoxMesh3({.size = Point3d{10.0, 0.2, 10.0}, .centered = true});
            geom.modifyMaterial(floorMesh, floorMat);

            ArtScene3DConfig sc{};
            sc.backend = Scene3DBackend::Cycles;
            sc.rayTraceSamples = static_cast<std::uint32_t>(rtSamples);
            sc.rayTraceMaxBounces = 4;
            sc.rayTraceDenoise = true;
            sc.clearColor = {0.06f, 0.08f, 0.12f, 1.0f};
            sc.items = {
                {.geometryNodeId = clothNode},
                {
                    .geometryNodeId = sphereMesh,
                    .modelMatrix = {
                        1.0, 0.0, 0.0, 0.0,
                        0.0, 1.0, 0.0, 0.0,
                        0.0, 0.0, 1.0, 0.0,
                        0.0, 0.72, 0.0, 1.0,
                    },
                },
                {
                    .geometryNodeId = floorMesh,
                    .modelMatrix = {
                        1.0, 0.0, 0.0, 0.0,
                        0.0, 1.0, 0.0, 0.0,
                        0.0, 0.0, 1.0, 0.0,
                        0.0, -0.1, 0.0, 1.0,
                    },
                },
            };
            sc.camera.eye = {
                camDist * std::cos(camOrbit),
                camHeight,
                camDist * std::sin(camOrbit),
            };
            sc.camera.target = {0.0, 0.85, 0.0};
            sc.camera.fovDegrees = 42.0;

            cachedScene = hub.drawScene3D(winW, winH, geom, art, sc);
            cachedFrame = curFrame;
            cachedSamples = rtSamples;
            cachedOrbit = camOrbit;
            cachedHeight = camHeight;
            cachedDist = camDist;
        }

        const GpuImageHandle uiOverlay = hub.drawImGui(win, winW, winH, [&]() {
            ImGui::SetNextWindowPos(ImVec2(20.0f, 20.0f), ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowSize(ImVec2(360.0f, 230.0f), ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowBgAlpha(0.84f);
            if (ImGui::Begin("Cloth + Cycles Inspector")) {
                ImGui::Text("Backend: Cycles Path Tracing");
                ImGui::Text("Physics Cache: hits=%llu misses=%llu",
                            static_cast<unsigned long long>(pw.cacheHits()),
                            static_cast<unsigned long long>(pw.cacheMisses()));
                ImGui::Text("IPC Self-CCD: %s",
                            frames[static_cast<std::size_t>(curFrame)].collisionFreeIpc
                                ? "Collision-Free"
                                : "Contact/Overlap");
                if (ImGui::Button(playing ? "Pause" : "Play")) playing = !playing;
                ImGui::SliderInt("Frame", &curFrame, 0, static_cast<int>(kTotalFrames) - 1);
                ImGui::SliderInt("Cycles Samples", &rtSamples, 4, 64);
                ImGui::SliderFloat("Orbit", &camOrbit, -3.14f, 3.14f);
                ImGui::SliderFloat("Height", &camHeight, 0.6f, 4.0f);
                ImGui::SliderFloat("Distance", &camDist, 2.0f, 7.0f);
            }
            ImGui::End();
        });

        const GpuImageHandle presented = hub.blendImages(cachedScene, {{.image = uiOverlay}});
        if (smokePreview && smokeTicks == 1) {
            std::filesystem::create_directories("export");
            hub.exportPng(presented, "export/cloth_cycles_smoke.png");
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
