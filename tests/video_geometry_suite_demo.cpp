#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

import stucanvas;

namespace fs = std::filesystem;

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

stucanvas::graphics::Mat4d makeTranslation(double tx, double ty, double tz) noexcept {
    stucanvas::graphics::Mat4d m = stucanvas::graphics::Mat4d::identity();
    m.cols[12] = tx;
    m.cols[13] = ty;
    m.cols[14] = tz;
    return m;
}

stucanvas::graphics::Mat4d mulMat4(const stucanvas::graphics::Mat4d& a,
                                   const stucanvas::graphics::Mat4d& b) noexcept {
    stucanvas::graphics::Mat4d out{};
    for (int col = 0; col < 4; ++col) {
        for (int row = 0; row < 4; ++row) {
            double sum = 0.0;
            for (int k = 0; k < 4; ++k) {
                sum += a.cols[k * 4 + row] * b.cols[col * 4 + k];
            }
            out.cols[col * 4 + row] = sum;
        }
    }
    return out;
}

stucanvas::svgx::SvgXDocument makeHudBg(std::uint32_t w, std::uint32_t h, int frame, int totalFrames,
                                         const char* accentHex) {
    const double progressW = (static_cast<double>(w - 48U) * static_cast<double>(frame + 1)) /
                             static_cast<double>(totalFrames);
    std::ostringstream ss;
    ss << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << w << "\" height=\"" << h
       << "\" viewBox=\"0 0 " << w << " " << h << "\">"
       << "<defs><linearGradient id=\"bg\" x1=\"0\" y1=\"0\" x2=\"1\" y2=\"1\">"
       << "<stop offset=\"0\" stop-color=\"#090f1d\"/><stop offset=\"1\" stop-color=\"#18243b\"/></linearGradient></defs>"
       << "<rect x=\"0\" y=\"0\" width=\"" << w << "\" height=\"" << h << "\" fill=\"url(#bg)\"/>"
       << "<rect x=\"20\" y=\"" << (h - 28U) << "\" width=\"" << (w - 40U)
       << "\" height=\"10\" rx=\"5\" fill=\"#1e293b\"/>"
       << "<rect x=\"24\" y=\"" << (h - 26U) << "\" width=\"" << progressW
       << "\" height=\"6\" rx=\"3\" fill=\"" << accentHex << "\"/>"
       << "</svg>";
    return stucanvas::svgx::parseSvgX(ss.str());
}

} // namespace

int main(int argc, char** argv) {
    const fs::path outDir = argc > 1 ? fs::path(argv[1]) : fs::path("export/videos");
    fs::create_directories(outDir);

    using namespace stucanvas::art;
    using namespace stucanvas::geometry;
    using namespace stucanvas::graphics;
    using namespace stucanvas::svgx;

    GraphicsHub hub(GraphicsHubConfig{.enableValidation = true, .enableShaderBinaryCache = true});
    if (!hub.hardwareVideoEncodeActive()) {
        std::cerr << "Hardware Vulkan Video encode is not active on this device.\n";
        return 1;
    }

    // Build geometries
    GeometryGraph geom(128);
    // 1. Filleted bracket
    const auto b1 = geom.createBoxBrep3({.minimum = {-1.1, -0.75, -0.9}, .maximum = {1.1, 0.75, 0.9}});
    const auto c1 = geom.createBrepPrimitive({.kind = GeometryNodeKind::CylinderBrep3, .origin = {0.0, -1.1, 0.0}, .a = 0.5, .b = 2.2});
    const auto bracketNode = geom.createTessellateBrep3({.brep = geom.createBrepEdgeFeature({.brep = geom.createBrepBoolean3({.a = b1, .b = c1, .operation = BooleanOperation::Difference}), .kind = GeometryNodeKind::FilletBrep3, .amount = 0.10}), .linearTolerance = 0.02, .angularTolerance = 0.35});

    // 2. Torus
    const auto torusNode = geom.createTessellateBrep3({.brep = geom.createTorusBrep3({.origin = {0.0, 0.0, 0.0}, .majorRadius = 1.2, .minorRadius = 0.38}), .linearTolerance = 0.015, .angularTolerance = 0.3});

    // 3. CSG Sphere & Box - Cylinder
    const auto csgNode = geom.createMeshBoolean3({.a = geom.createMeshBoolean3({.a = geom.createSphereMesh3({.radius = 1.15, .circularSegments = 48}), .b = geom.createBoxMesh3({.size = {1.7, 1.7, 1.7}, .centered = true}), .operation = BooleanOperation::Intersection}), .b = geom.createCylinderMesh3({.height = 2.4, .radiusLow = 0.52, .radiusHigh = 0.52, .circularSegments = 48, .centered = true}), .operation = BooleanOperation::Difference});

    // 4. Lofted tapered tower
    const auto rectA = geom.createRectangle2({.minimum = {-1.0, -1.0}, .maximum = {1.0, 1.0}});
    const auto rectB = geom.createRectangle2({.minimum = {-0.45, -0.45}, .maximum = {0.45, 0.45}});
    const auto towerNode = geom.createTessellateBrep3({.brep = geom.createLoftRectanglesBrep3({.rect0 = rectA, .z0 = -0.95, .rect1 = rectB, .z1 = 0.95}), .linearTolerance = 0.02, .angularTolerance = 0.35});

    // 5. Extra geometries for multi-object scene
    const auto wedgeNode = geom.createTessellateBrep3({.brep = geom.createBrepEdgeFeature({.brep = geom.createWedgeBrep3({.dx = 1.6, .dy = 1.3, .dz = 1.4, .ltx = 0.5}), .kind = GeometryNodeKind::ChamferBrep3, .amount = 0.07}), .linearTolerance = 0.02, .angularTolerance = 0.35});
    const auto revNode = geom.createTessellateBrep3({.brep = geom.createRevolveCircleBrep3({.circle = geom.createCircle2({.centerPointId = geom.createPoint2({1.0, 0.0}), .radius = 0.34}), .angleRadians = 4.71238898}), .linearTolerance = 0.02, .angularTolerance = 0.35});
    const auto crossNode = geom.createMeshBoolean3({.a = geom.createCylinderMesh3({.height = 2.0, .radiusLow = 0.55, .radiusHigh = 0.55, .circularSegments = 40, .centered = true}), .b = geom.createTransformMesh3({.meshNode = geom.createCylinderMesh3({.height = 2.0, .radiusLow = 0.55, .radiusHigh = 0.55, .circularSegments = 40, .centered = true}), .translation = {0.0, 0.0, 0.0}, .rotationDegrees = {90.0, 0.0, 0.0}}), .operation = BooleanOperation::Union});

    for (auto n : {bracketNode, torusNode, csgNode, towerNode, wedgeNode, revNode, crossNode}) {
        geom.evaluate(n);
    }

    // Helper for 1-object animated video via Unified DAG (DrawSvgX + DrawGeometry3D + Blend + VideoEncode)
    auto encodeSingleObjectVideo = [&](const std::string& filename,
                                       VideoCodecKind codec,
                                       std::uint32_t geomNode,
                                       const ArtStore& art,
                                       const char* accentHex,
                                       int frames,
                                       bool spinObject) {
        const fs::path outPath = outDir / filename;
        const VideoEncoderHandle enc = hub.createVideoEncoder(VideoEncodeConfig{
            .outputPath = outPath.string(),
            .width = 512,
            .height = 512,
            .fps = 30,
            .bitrate = 6000000,
            .gopSize = 30,
            .codec = codec,
        });

        for (int f = 0; f < frames; ++f) {
            const double t = (2.0 * 3.14159265358979323846 * static_cast<double>(f)) / static_cast<double>(frames);
            ArtScene3DConfig cfg{};
            cfg.msaaSamples = 4;
            cfg.clearColor = {0.0f, 0.0f, 0.0f, 0.0f};
            cfg.camera.fovDegrees = 45.0;
            cfg.camera.nearPlane = 0.05;
            cfg.camera.farPlane = 100.0;
            cfg.camera.eye = spinObject
                ? Vec3d{3.8, 2.7, 4.2}
                : Vec3d{4.2 * std::cos(t), 2.3 + 0.4 * std::sin(t), 4.2 * std::sin(t)};
            cfg.camera.target = {0.0, 0.0, 0.0};

            GeometryRenderItem item{};
            item.geometryNodeId = geomNode;
            if (spinObject) {
                item.modelMatrix = mulMat4(makeRotateY(t), makeRotateX(t * 0.5));
            }
            cfg.items.push_back(item);

            std::vector<CompositeNode> dag;
            dag.push_back(CompositeNode{
                .nodeId = 1,
                .kind = CompositeOpKind::DrawSvgX,
                .outputWidth = 512,
                .outputHeight = 512,
                .svgDoc = makeHudBg(512, 512, f, frames, accentHex),
            });
            dag.push_back(CompositeNode{
                .nodeId = 2,
                .kind = CompositeOpKind::DrawGeometry3D,
                .outputMsaaSamples = 4,
                .outputWidth = 512,
                .outputHeight = 512,
                .geometry = &geom,
                .art = &art,
                .scene3dConfig = cfg,
            });
            BlendLayer l3d{};
            l3d.posX = 0.0f;
            l3d.posY = 0.0f;
            l3d.opacity = 1.0f;
            l3d.blendMode = BlendMode::Normal;
            dag.push_back(CompositeNode{
                .nodeId = 3,
                .kind = CompositeOpKind::Blend,
                .backgroundNodeId = 1,
                .layerNodeIds = {2},
                .layerDescs = {l3d},
            });
            dag.push_back(CompositeNode{
                .nodeId = 4,
                .kind = CompositeOpKind::VideoEncode,
                .backgroundNodeId = 3,
                .videoEncoder = enc,
                .videoPts = f,
            });

            static_cast<void>(hub.reduceCompositeDag(dag, 4));
            const GpuTimelineSync sync = hub.submitAndReclaim();
            hub.waitTimeline(sync.timelineValue);
        }
        hub.finishVideoEncoder(enc);
        std::cout << "Encoded " << outPath << " (" << hub.encodedVideoFrameCount(enc) << " frames)\n";
    };

    // Video 1: Filleted Bracket (Brushed Aluminum + Three-Point Studio)
    {
        ArtStore art;
        applyThreePointStudioLighting(art);
        ArtNodeGraph g;
        const auto t = g.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::BrushedMetalTexture, .colorA = {0.72f, 0.85f, 0.98f, 1.0f}, .scalarA = 0.25f});
        const auto n = g.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::NormalMap, .scalarA = 1.1f, .scalarB = 0.24f, .scalarC = 8.0f, .normalPattern = NormalPatternKind::Brushed});
        auto base = makeBrushedAluminum();
        base.baseColor = {1.0f, 1.0f, 1.0f, 1.0f};
        const auto b = g.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::PrincipledBSDF, .baseMaterial = base});
        g.connect(t, ArtSocket::Output, b, ArtSocket::BaseColor);
        g.connect(n, ArtSocket::Output, b, ArtSocket::Normal);
        geom.modifyMaterial(bracketNode, g.compileToMaterial(art, b, 128));
        encodeSingleObjectVideo("01_filleted_bracket_brushed_alu.mp4", VideoCodecKind::H264, bracketNode, art, "#38bdf8", 60, false);
    }

    // Video 2: Copper Torus (HEVC / H.265 hardware encode + HexGrid normal + spinning)
    {
        ArtStore art;
        applyOutdoorSunLighting(art);
        const auto hexNorm = art.addProceduralNormalMap(128, 128, NormalPatternKind::HexGrid, 0.28f, 6.0f);
        auto mat = makeAnodizedCopper(hexNorm);
        mat.uvScaleX = 2.0f;
        mat.uvScaleY = 2.0f;
        geom.modifyMaterial(torusNode, art.addMaterial(mat));
        encodeSingleObjectVideo("02_copper_torus_hexgrid_hevc.mp4", VideoCodecKind::HEVC, torusNode, art, "#f59e0b", 60, true);
    }

    // Video 3: CSG Checker CarPaint (TriplanarSmart + Knurled normal + Studio lighting)
    {
        ArtStore art;
        applyThreePointStudioLighting(art);
        ArtNodeGraph g;
        const auto chk = g.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::CheckerTexture, .colorA = {0.18f, 0.90f, 0.56f, 1.0f}, .colorB = {0.08f, 0.36f, 0.34f, 1.0f}, .integerA = 8, .integerB = 8});
        const auto kn = g.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::NormalMap, .scalarA = 1.0f, .scalarB = 0.24f, .scalarC = 6.0f, .normalPattern = NormalPatternKind::Knurled});
        const auto b = g.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::PrincipledBSDF, .baseMaterial = makeCarPaint({1.0f, 1.0f, 1.0f, 1.0f})});
        g.connect(chk, ArtSocket::Output, b, ArtSocket::BaseColor);
        g.connect(kn, ArtSocket::Output, b, ArtSocket::Normal);
        geom.modifyMaterial(csgNode, g.compileToMaterial(art, b, 128));
        encodeSingleObjectVideo("03_csg_checker_carpaint.mp4", VideoCodecKind::H264, csgNode, art, "#10b981", 60, false);
    }

    // Video 4: Lofted Tower (BoxSmart + Checker + Spot Light)
    {
        ArtStore art;
        static_cast<void>(art.addLight(LightNode{.kind = LightKind::Spot, .position = {2.2, 4.0, 2.5}, .direction = {-0.45, -0.88, -0.50}, .color = {1.0f, 0.95f, 0.88f}, .intensity = 150000.0f, .falloff = 18.0, .spotInnerConeRad = 0.25f, .spotOuterConeRad = 0.78f}));
        art.setEnvironment(EnvironmentNode{.skyColor = {0.32f, 0.38f, 0.50f}, .horizonColor = {0.24f, 0.26f, 0.30f}, .groundColor = {0.10f, 0.10f, 0.12f}, .ambientColor = {0.32f, 0.34f, 0.38f}, .iblIntensity = 35000.0f});
        const auto chk = art.addCheckerTexture(128, 128, {235, 85, 65, 255}, {245, 215, 110, 255}, 6, 6);
        auto mat = makeMattePlastic({1.0f, 1.0f, 1.0f, 1.0f});
        mat.mappingMode = TextureMappingMode::BoxSmart;
        mat.baseColorMapId = chk;
        mat.uvRotationRad = 0.45f;
        geom.modifyMaterial(towerNode, art.addMaterial(mat));
        encodeSingleObjectVideo("04_loft_tower_boxsmart.mp4", VideoCodecKind::H264, towerNode, art, "#f43f5e", 60, true);
    }

    // Video 5: 1280x720 Multi-Geometry Orbital Showcase (4 distinct geometries + 4 ART materials in 1 scene!)
    {
        ArtStore multiArt;
        applyThreePointStudioLighting(multiArt);

        const auto grad = multiArt.addGradientTexture(128, 128, {248, 240, 225, 255}, {95, 165, 240, 255}, false);
        const auto rip = multiArt.addProceduralNormalMap(128, 128, NormalPatternKind::Ripple, 0.22f, 7.0f);
        auto mWedge = makeCeramic({1.0f, 1.0f, 1.0f, 1.0f});
        mWedge.baseColorMapId = grad;
        mWedge.normalMapId = rip;
        geom.modifyMaterial(wedgeNode, multiArt.addMaterial(mWedge));

        const auto knurl = multiArt.addProceduralNormalMap(128, 128, NormalPatternKind::Knurled, 0.32f, 8.0f);
        auto mRev = makeRubber({0.25f, 0.28f, 0.34f, 1.0f});
        mRev.sheenColor = {0.55f, 0.70f, 0.95f};
        mRev.normalMapId = knurl;
        geom.modifyMaterial(revNode, multiArt.addMaterial(mRev));

        ArtNodeGraph gCross;
        const auto mix = gCross.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::MixColor, .colorA = {0.65f, 0.25f, 0.95f, 1.0f}, .colorB = {0.20f, 0.85f, 0.90f, 1.0f}, .scalarA = 0.45f});
        const auto rCross = gCross.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::NormalMap, .scalarA = 1.1f, .scalarB = 0.26f, .scalarC = 6.0f, .normalPattern = NormalPatternKind::Ripple});
        auto baseCross = makeCeramic({1.0f, 1.0f, 1.0f, 1.0f});
        baseCross.metallic = 0.3f;
        const auto bCross = gCross.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::PrincipledBSDF, .baseMaterial = baseCross});
        gCross.connect(mix, ArtSocket::Output, bCross, ArtSocket::BaseColor);
        gCross.connect(rCross, ArtSocket::Output, bCross, ArtSocket::Normal);
        geom.modifyMaterial(crossNode, gCross.compileToMaterial(multiArt, bCross, 128));

        const auto hexTorus = multiArt.addProceduralNormalMap(128, 128, NormalPatternKind::HexGrid, 0.28f, 6.0f);
        const std::uint32_t multiTorusMatId = multiArt.addMaterial(makeAnodizedCopper(hexTorus));

        const fs::path multiPath = outDir / "05_multi_geometry_showcase_1280x720.mp4";
        const VideoEncoderHandle enc = hub.createVideoEncoder(VideoEncodeConfig{
            .outputPath = multiPath.string(),
            .width = 1280,
            .height = 720,
            .fps = 30,
            .bitrate = 12000000,
            .gopSize = 30,
            .codec = VideoCodecKind::H264,
        });

        constexpr int kMultiFrames = 90;
        for (int f = 0; f < kMultiFrames; ++f) {
            const double t = (2.0 * 3.14159265358979323846 * static_cast<double>(f)) / static_cast<double>(kMultiFrames);
            ArtScene3DConfig cfg{};
            cfg.msaaSamples = 4;
            cfg.clearColor = {0.0f, 0.0f, 0.0f, 0.0f};
            cfg.camera.fovDegrees = 45.0;
            cfg.camera.nearPlane = 0.05;
            cfg.camera.farPlane = 150.0;
            cfg.camera.eye = {8.2 * std::cos(t * 0.5), 4.4, 8.2 * std::sin(t * 0.5)};
            cfg.camera.target = {0.0, 0.0, 0.0};

            cfg.items.push_back(GeometryRenderItem{
                .geometryNodeId = wedgeNode,
                .modelMatrix = mulMat4(makeTranslation(-2.6, 0.0, -1.8), makeRotateY(t)),
            });
            cfg.items.push_back(GeometryRenderItem{
                .geometryNodeId = revNode,
                .modelMatrix = mulMat4(makeTranslation(2.6, 0.0, -1.8), makeRotateX(t)),
            });
            cfg.items.push_back(GeometryRenderItem{
                .geometryNodeId = crossNode,
                .modelMatrix = mulMat4(makeTranslation(-2.6, 0.0, 1.8), makeRotateY(-t)),
            });
            cfg.items.push_back(GeometryRenderItem{
                .geometryNodeId = torusNode,
                .modelMatrix = mulMat4(makeTranslation(2.6, 0.0, 1.8), makeRotateX(-t * 1.2)),
                .overrideMaterialId = multiTorusMatId,
            });

            std::vector<CompositeNode> dag;
            dag.push_back(CompositeNode{
                .nodeId = 1,
                .kind = CompositeOpKind::DrawSvgX,
                .outputWidth = 1280,
                .outputHeight = 720,
                .svgDoc = makeHudBg(1280, 720, f, kMultiFrames, "#a855f7"),
            });
            dag.push_back(CompositeNode{
                .nodeId = 2,
                .kind = CompositeOpKind::DrawGeometry3D,
                .outputMsaaSamples = 4,
                .outputWidth = 1280,
                .outputHeight = 720,
                .geometry = &geom,
                .art = &multiArt,
                .scene3dConfig = cfg,
            });
            BlendLayer l3d{};
            l3d.posX = 0.0f;
            l3d.posY = 0.0f;
            l3d.opacity = 1.0f;
            l3d.blendMode = BlendMode::Normal;
            dag.push_back(CompositeNode{
                .nodeId = 3,
                .kind = CompositeOpKind::Blend,
                .backgroundNodeId = 1,
                .layerNodeIds = {2},
                .layerDescs = {l3d},
            });
            dag.push_back(CompositeNode{
                .nodeId = 4,
                .kind = CompositeOpKind::VideoEncode,
                .backgroundNodeId = 3,
                .videoEncoder = enc,
                .videoPts = f,
            });

            static_cast<void>(hub.reduceCompositeDag(dag, 4));
            const GpuTimelineSync sync = hub.submitAndReclaim();
            hub.waitTimeline(sync.timelineValue);
        }
        hub.finishVideoEncoder(enc);
        std::cout << "Encoded " << multiPath << " (" << hub.encodedVideoFrameCount(enc) << " frames)\n";
    }

    hub.waitIdle();
    const VramStats stats = hub.vramStats();
    std::cout << "Video suite done | active_images=" << stats.activeImages
              << " | active_buffers=" << stats.activeBuffers
              << " | validation_errors=" << stats.validationErrors << "\n";
    return (stats.activeImages == 0 && stats.validationErrors == 0) ? 0 : 1;
}
