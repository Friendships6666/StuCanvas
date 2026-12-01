#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>
#include <string_view>
#include <vector>

import stucanvas;

namespace {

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

} // namespace

int main(int argc, char** argv) {
    using namespace stucanvas::graphics;
    using namespace stucanvas::geometry;
    using namespace stucanvas::art;
    using namespace stucanvas::svgx;

    std::uint64_t maxFrames = 0; // 0 = run until all windows are closed
    for (int i = 1; i < argc; ++i) {
        std::string_view arg(argv[i]);
        if (arg.starts_with("--frames=")) {
            maxFrames = static_cast<std::uint64_t>(std::stoull(std::string(arg.substr(9))));
        }
    }

    GraphicsHubConfig hubCfg{};
    hubCfg.enableValidation = true;
    hubCfg.enableShaderBinaryCache = true;
    hubCfg.enableWindowPresentation = true;

    GraphicsHub hub(hubCfg);
    if (!hub.windowPresentationActive()) {
        std::cerr << "Window presentation not active\n";
        return 1;
    }

    const PresentWindowHandle win1 = hub.createPresentWindow(PresentWindowConfig{
        .title = "StuCanvas Window 1 - 3D Copper Torus",
        .width = 800,
        .height = 600,
        .resizable = true,
        .presentMode = WindowPresentMode::VSync,
    });
    const PresentWindowHandle win2 = hub.createPresentWindow(PresentWindowConfig{
        .title = "StuCanvas Window 2 - SVGX + 3D Blend",
        .width = 800,
        .height = 600,
        .resizable = true,
        .presentMode = WindowPresentMode::VSync,
    });

    // Geometry + ART for Window 1 (Torus)
    GeometryGraph geom1(16);
    const std::uint32_t torusId = geom1.createTorusMesh3({.majorRadius = 1.15, .minorRadius = 0.42, .circularSegments = 48});
    geom1.evaluate(torusId);

    ArtStore art1;
    applyThreePointStudioLighting(art1);
    MaterialNode copper{};
    copper.baseColor = {0.95f, 0.58f, 0.42f, 1.0f};
    copper.metallic = 0.92f;
    copper.roughness = 0.22f;
    const std::uint32_t copperMatId = art1.addMaterial(copper);
    geom1.modifyMaterial(torusId, copperMatId);

    // Geometry + ART for Window 2 (Rotating Cube)
    GeometryGraph geom2(16);
    const std::uint32_t boxId = geom2.createBoxMesh3({.size = {1.8, 1.8, 1.8}, .centered = true});
    geom2.evaluate(boxId);

    ArtStore art2;
    applyThreePointStudioLighting(art2);
    MaterialNode cobalt{};
    cobalt.baseColor = {0.25f, 0.62f, 0.98f, 1.0f};
    cobalt.metallic = 0.55f;
    cobalt.roughness = 0.28f;
    const std::uint32_t cobaltMatId = art2.addMaterial(cobalt);
    geom2.modifyMaterial(boxId, cobaltMatId);

    const SvgXDocument bgSvg = parseSvgX(
        "<svg viewBox='0 0 800 600'>"
        "<defs><linearGradient id='g' x1='0%' y1='0%' x2='100%' y2='100%'>"
        "<stop offset='0%' stop-color='#101828'/>"
        "<stop offset='100%' stop-color='#1d2939'/>"
        "</linearGradient></defs>"
        "<rect width='800' height='600' fill='url(#g)'/>"
        "<circle cx='140' cy='110' r='54' fill='#38bdf8' fill-opacity='0.25'/>"
        "<circle cx='660' cy='490' r='78' fill='#f472b6' fill-opacity='0.20'/>"
        "</svg>");

    std::uint64_t frame = 0;
    while (hub.presentWindowAlive(win1) || hub.presentWindowAlive(win2)) {
        static_cast<void>(hub.pollWindowEvents());
        if (maxFrames > 0 && frame >= maxFrames) {
            break;
        }
        const double t = static_cast<double>(frame) * 0.04;

        if (hub.presentWindowAlive(win1)) {
            ArtScene3DConfig cfg1{};
            cfg1.msaaSamples = 4;
            cfg1.clearColor = {0.06f, 0.08f, 0.12f, 1.0f};
            cfg1.camera.eye = {0.0, 2.2, 4.2};
            cfg1.camera.target = {0.0, 0.0, 0.0};
            cfg1.camera.fovDegrees = 40.0;
            cfg1.items.push_back(GeometryRenderItem{
                .geometryNodeId = torusId,
                .modelMatrix = mulMat4(makeRotateY(t), makeRotateX(0.45 + 0.25 * std::sin(t * 0.7))),
            });

            std::vector<CompositeNode> dag1{
                CompositeNode{
                    .nodeId = 1,
                    .kind = CompositeOpKind::DrawGeometry3D,
                    .outputMsaaSamples = 4,
                    .outputWidth = 800,
                    .outputHeight = 600,
                    .geometry = &geom1,
                    .art = &art1,
                    .scene3dConfig = std::move(cfg1),
                },
                CompositeNode{
                    .nodeId = 2,
                    .kind = CompositeOpKind::PresentWindow,
                    .backgroundNodeId = 1,
                    .presentWindow = win1,
                },
            };
            static_cast<void>(hub.reduceCompositeDag(dag1, 2));
        }

        if (hub.presentWindowAlive(win2)) {
            ArtScene3DConfig cfg2{};
            cfg2.msaaSamples = 4;
            cfg2.clearColor = {0.0f, 0.0f, 0.0f, 0.0f};
            cfg2.camera.eye = {2.8, 2.1, 3.2};
            cfg2.camera.target = {0.0, 0.0, 0.0};
            cfg2.camera.fovDegrees = 38.0;
            cfg2.items.push_back(GeometryRenderItem{
                .geometryNodeId = boxId,
                .modelMatrix = makeRotateY(-t * 1.2),
            });

            BlendLayer layer3d{};
            layer3d.posX = 200.0f;
            layer3d.posY = 100.0f;
            layer3d.borderRadius = 28.0f;
            layer3d.borderWidth = 3.0f;
            layer3d.borderColor = {0.4f, 0.8f, 1.0f, 0.9f};

            std::vector<CompositeNode> dag2{
                CompositeNode{
                    .nodeId = 1,
                    .kind = CompositeOpKind::DrawSvgX,
                    .outputWidth = 800,
                    .outputHeight = 600,
                    .svgDoc = bgSvg,
                },
                CompositeNode{
                    .nodeId = 2,
                    .kind = CompositeOpKind::DrawGeometry3D,
                    .outputMsaaSamples = 4,
                    .outputWidth = 400,
                    .outputHeight = 400,
                    .geometry = &geom2,
                    .art = &art2,
                    .scene3dConfig = std::move(cfg2),
                },
                CompositeNode{
                    .nodeId = 3,
                    .kind = CompositeOpKind::Blend,
                    .backgroundNodeId = 1,
                    .layerNodeIds = {2},
                    .layerDescs = {layer3d},
                },
                CompositeNode{
                    .nodeId = 4,
                    .kind = CompositeOpKind::PresentWindow,
                    .backgroundNodeId = 3,
                    .presentWindow = win2,
                },
            };
            static_cast<void>(hub.reduceCompositeDag(dag2, 4));
        }

        static_cast<void>(hub.submitAndReclaim());
        ++frame;
    }

    hub.destroyPresentWindow(win2);
    hub.destroyPresentWindow(win1);
    hub.waitIdle();
    std::cout << "sdl3_multiwindow_demo finished " << frame << " frames cleanly.\n";
    return 0;
}
