#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>
#include <string_view>
#include <vector>

import stucanvas;

namespace {

stucanvas::graphics::Mat4d makeRotateX(double angleRad) noexcept {
    const double c = std::cos(angleRad);
    const double s = std::sin(angleRad);
    stucanvas::graphics::Mat4d m = stucanvas::graphics::Mat4d::identity();
    m.cols[5] = c;
    m.cols[6] = s;
    m.cols[9] = -s;
    m.cols[10] = c;
    return m;
}

stucanvas::graphics::Mat4d makeRotateY(double angleRad) noexcept {
    const double c = std::cos(angleRad);
    const double s = std::sin(angleRad);
    stucanvas::graphics::Mat4d m = stucanvas::graphics::Mat4d::identity();
    m.cols[0] = c;
    m.cols[2] = -s;
    m.cols[8] = s;
    m.cols[10] = c;
    return m;
}

stucanvas::graphics::Mat4d makeRotateZ(double angleRad) noexcept {
    const double c = std::cos(angleRad);
    const double s = std::sin(angleRad);
    stucanvas::graphics::Mat4d m = stucanvas::graphics::Mat4d::identity();
    m.cols[0] = c;
    m.cols[1] = s;
    m.cols[4] = -s;
    m.cols[5] = c;
    return m;
}

stucanvas::graphics::Mat4d mulMat4(const stucanvas::graphics::Mat4d& a,
                                   const stucanvas::graphics::Mat4d& b) noexcept {
    stucanvas::graphics::Mat4d out{};
    for (std::size_t col = 0; col < 4; ++col) {
        for (std::size_t row = 0; row < 4; ++row) {
            double sum = 0.0;
            for (std::size_t k = 0; k < 4; ++k) {
                sum += a.cols[k * 4U + row] * b.cols[col * 4U + k];
            }
            out.cols[col * 4U + row] = sum;
        }
    }
    return out;
}

struct CubeWindowPreset {
    const char* title;
    std::array<float, 4> baseColor;
    float metallic;
    float roughness;
    std::array<float, 4> clearColor;
    std::array<double, 3> cameraEye;
    double fovDeg;
    bool orthographic;
    double speedX;
    double speedY;
    double speedZ;
    bool orbitCamera;
};

} // namespace

int main(int argc, char** argv) {
    using namespace stucanvas::graphics;
    using namespace stucanvas::geometry;
    using namespace stucanvas::art;

    std::uint64_t maxFrames = 0; // 0 = infinite loop until all 10 windows are closed
    for (int i = 1; i < argc; ++i) {
        std::string_view arg(argv[i]);
        if (arg.starts_with("--frames=")) {
            maxFrames = static_cast<std::uint64_t>(std::stoull(std::string(arg.substr(9))));
        }
    }

    constexpr std::size_t kNumWindows = 10;
    const std::array<CubeWindowPreset, kNumWindows> presets{{
        {"Cube 01 - Classic Isometric", {0.95f, 0.55f, 0.35f, 1.0f}, 0.90f, 0.22f,
         {0.06f, 0.08f, 0.12f, 1.0f}, {2.8, 2.2, 2.8}, 40.0, false, 0.25, 1.00, 0.00, false},
        {"Cube 02 - Low Hero Angle", {0.25f, 0.65f, 0.98f, 1.0f}, 0.70f, 0.25f,
         {0.05f, 0.09f, 0.14f, 1.0f}, {2.5, -1.6, 3.0}, 42.0, false, 0.15, 1.30, 0.20, false},
        {"Cube 03 - Steep Top-Down", {0.20f, 0.85f, 0.55f, 1.0f}, 0.55f, 0.28f,
         {0.05f, 0.10f, 0.09f, 1.0f}, {1.6, 4.2, 1.8}, 36.0, false, 0.60, 0.85, 0.45, false},
        {"Cube 04 - Gold Tumble", {0.98f, 0.80f, 0.28f, 1.0f}, 0.95f, 0.18f,
         {0.09f, 0.07f, 0.05f, 1.0f}, {0.0, 1.8, 3.8}, 38.0, false, 1.10, 0.75, 0.90, false},
        {"Cube 05 - Crimson Counter-Spin", {0.92f, 0.22f, 0.32f, 1.0f}, 0.40f, 0.24f,
         {0.10f, 0.05f, 0.07f, 1.0f}, {-3.2, 1.5, 2.4}, 40.0, false, -0.80, -1.20, 0.35, false},
        {"Cube 06 - Violet Orbit Cam", {0.68f, 0.38f, 0.96f, 1.0f}, 0.65f, 0.22f,
         {0.07f, 0.05f, 0.11f, 1.0f}, {3.4, 1.9, 0.0}, 40.0, false, 0.35, 0.55, 0.25, true},
        {"Cube 07 - Ortho Axonometric", {0.32f, 0.90f, 0.95f, 1.0f}, 0.75f, 0.20f,
         {0.04f, 0.09f, 0.11f, 1.0f}, {3.0, 3.0, 3.0}, 35.0, true, 0.40, 1.15, -0.30, false},
        {"Cube 08 - Silver Fast Roll", {0.88f, 0.90f, 0.94f, 1.0f}, 0.98f, 0.15f,
         {0.07f, 0.07f, 0.09f, 1.0f}, {2.2, 0.8, -3.2}, 44.0, false, 1.60, 0.40, 1.40, false},
        {"Cube 09 - Amber Side Profile", {0.96f, 0.58f, 0.14f, 1.0f}, 0.50f, 0.32f,
         {0.10f, 0.07f, 0.04f, 1.0f}, {4.0, 0.3, 0.4}, 34.0, false, 0.95, 0.30, -0.85, false},
        {"Cube 10 - Close-Up Wobble", {0.94f, 0.42f, 0.78f, 1.0f}, 0.60f, 0.20f,
         {0.09f, 0.05f, 0.09f, 1.0f}, {1.9, 1.6, 2.2}, 52.0, false, 0.70, -0.90, 0.55, true},
    }};

    GraphicsHubConfig hubCfg{};
    hubCfg.enableValidation = false; // Fast smooth presentation across 10 windows
    hubCfg.enableShaderBinaryCache = true;
    hubCfg.enableWindowPresentation = true;

    GraphicsHub hub(hubCfg);
    if (!hub.windowPresentationActive()) {
        std::cerr << "Window presentation not active\n";
        return 1;
    }

    GeometryGraph geom(16);
    const std::uint32_t boxId = geom.createBoxMesh3({.size = {1.8, 1.8, 1.8}, .centered = true});
    geom.evaluate(boxId);

    ArtStore art;
    applyThreePointStudioLighting(art);

    std::array<std::uint32_t, kNumWindows> matIds{};
    std::array<PresentWindowHandle, kNumWindows> windows{};
    for (std::size_t i = 0; i < kNumWindows; ++i) {
        MaterialNode mat{};
        mat.baseColor = presets[i].baseColor;
        mat.metallic = presets[i].metallic;
        mat.roughness = presets[i].roughness;
        matIds[i] = art.addMaterial(mat);

        windows[i] = hub.createPresentWindow(PresentWindowConfig{
            .title = presets[i].title,
            .width = 400,
            .height = 360,
            .resizable = true,
            .presentMode = WindowPresentMode::VSync,
        });
    }

    std::uint64_t frame = 0;
    while (true) {
        for (const auto& ev : hub.pollWindowEvents()) {
            if (ev.closed) {
                hub.destroyPresentWindow(ev.window);
            }
        }

        bool anyAlive = false;
        for (const auto w : windows) {
            if (hub.presentWindowAlive(w)) {
                anyAlive = true;
                break;
            }
        }
        if (!anyAlive || (maxFrames > 0 && frame >= maxFrames)) {
            break;
        }

        const double t = static_cast<double>(frame) * 0.03;
        for (std::size_t i = 0; i < kNumWindows; ++i) {
            if (!hub.presentWindowAlive(windows[i])) {
                continue;
            }
            const auto& p = presets[i];

            ArtScene3DConfig cfg{};
            cfg.msaaSamples = 4;
            cfg.clearColor = p.clearColor;
            cfg.camera.projection = p.orthographic ? CameraProjection::Orthographic
                                                   : CameraProjection::Perspective;
            if (p.orthographic) {
                cfg.camera.orthoLeft = -2.0;
                cfg.camera.orthoRight = 2.0;
                cfg.camera.orthoBottom = -1.8;
                cfg.camera.orthoTop = 1.8;
            }
            if (p.orbitCamera) {
                const double r = std::hypot(p.cameraEye[0], p.cameraEye[2]);
                const double baseAngle = std::atan2(p.cameraEye[2], p.cameraEye[0]);
                const double ang = baseAngle + t * 0.65;
                cfg.camera.eye = {r * std::cos(ang), p.cameraEye[1] + 0.6 * std::sin(t * 0.8), r * std::sin(ang)};
            } else {
                cfg.camera.eye = {p.cameraEye[0], p.cameraEye[1], p.cameraEye[2]};
            }
            cfg.camera.target = {0.0, 0.0, 0.0};
            cfg.camera.fovDegrees = p.fovDeg;

            const Mat4d rot = mulMat4(
                makeRotateZ(t * p.speedZ),
                mulMat4(makeRotateY(t * p.speedY), makeRotateX(t * p.speedX)));

            cfg.items.push_back(GeometryRenderItem{
                .geometryNodeId = boxId,
                .modelMatrix = rot,
                .overrideMaterialId = matIds[i],
            });

            std::vector<CompositeNode> dag{
                CompositeNode{
                    .nodeId = 1,
                    .kind = CompositeOpKind::DrawGeometry3D,
                    .outputMsaaSamples = 4,
                    .outputWidth = 400,
                    .outputHeight = 360,
                    .geometry = &geom,
                    .art = &art,
                    .scene3dConfig = std::move(cfg),
                },
                CompositeNode{
                    .nodeId = 2,
                    .kind = CompositeOpKind::PresentWindow,
                    .backgroundNodeId = 1,
                    .presentWindow = windows[i],
                },
            };
            static_cast<void>(hub.reduceCompositeDag(dag, 2));
        }

        static_cast<void>(hub.submitAndReclaim());
        ++frame;
    }

    for (const auto w : windows) {
        hub.destroyPresentWindow(w);
    }
    hub.waitIdle();
    std::cout << "sdl3_10_windows_demo finished " << frame << " frames cleanly.\n";
    return 0;
}
