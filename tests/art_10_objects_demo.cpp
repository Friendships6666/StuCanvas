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

int main(int argc, char** argv) {
    const fs::path outDir = argc > 1 ? fs::path(argv[1]) : fs::path("export/art_10_objects");
    fs::create_directories(outDir);

    using namespace stucanvas::art;
    using namespace stucanvas::geometry;
    using namespace stucanvas::graphics;
    using namespace stucanvas::svgx;

    // 1. Model 10 distinct 3D CAD/Mesh objects
    GeometryGraph geom(128);

    // 01: OCCT Filleted Box - Cylinder
    const std::uint32_t b1 = geom.createBoxBrep3({.minimum = {-1.1, -0.75, -0.9}, .maximum = {1.1, 0.75, 0.9}});
    const std::uint32_t c1 = geom.createBrepPrimitive({.kind = GeometryNodeKind::CylinderBrep3, .origin = {0.0, -1.1, 0.0}, .a = 0.5, .b = 2.2});
    const std::uint32_t f1 = geom.createBrepEdgeFeature({.brep = geom.createBrepBoolean3({.a = b1, .b = c1, .operation = BooleanOperation::Difference}), .kind = GeometryNodeKind::FilletBrep3, .amount = 0.10});
    const std::uint32_t obj1 = geom.createTessellateBrep3({.brep = f1, .linearTolerance = 0.02, .angularTolerance = 0.35});

    // 02: OCCT Torus
    const std::uint32_t obj2 = geom.createTessellateBrep3({.brep = geom.createTorusBrep3({.origin = {0.0, 0.0, 0.0}, .majorRadius = 1.2, .minorRadius = 0.38}), .linearTolerance = 0.015, .angularTolerance = 0.3});

    // 03: Manifold Sphere & Box Intersection - Cylinder Bore
    const std::uint32_t obj3 = geom.createMeshBoolean3({.a = geom.createMeshBoolean3({.a = geom.createSphereMesh3({.radius = 1.15, .circularSegments = 48}), .b = geom.createBoxMesh3({.size = {1.7, 1.7, 1.7}, .centered = true}), .operation = BooleanOperation::Intersection}), .b = geom.createCylinderMesh3({.height = 2.4, .radiusLow = 0.52, .radiusHigh = 0.52, .circularSegments = 48, .centered = true}), .operation = BooleanOperation::Difference});

    // 04: OCCT Chamfered Wedge
    const std::uint32_t w4 = geom.createWedgeBrep3({.dx = 1.8, .dy = 1.4, .dz = 1.6, .ltx = 0.55});
    const std::uint32_t obj4 = geom.createTessellateBrep3({.brep = geom.createBrepEdgeFeature({.brep = w4, .kind = GeometryNodeKind::ChamferBrep3, .amount = 0.08}), .linearTolerance = 0.02, .angularTolerance = 0.35});

    // 05: OCCT Lofted Cone Frustum (Circle -> Circle)
    const std::uint32_t circA = geom.createCircle2({.centerPointId = geom.createPoint2({0.0, 0.0}), .radius = 1.15});
    const std::uint32_t circB = geom.createCircle2({.centerPointId = geom.createPoint2({0.0, 0.0}), .radius = 0.48});
    const std::uint32_t obj5 = geom.createTessellateBrep3({.brep = geom.createLoftCirclesBrep3({.circle0 = circA, .z0 = -0.9, .circle1 = circB, .z1 = 0.9}), .linearTolerance = 0.02, .angularTolerance = 0.35});

    // 06: OCCT Lofted Tapered Tower (Rect -> Rect)
    const std::uint32_t rectA = geom.createRectangle2({.minimum = {-1.0, -1.0}, .maximum = {1.0, 1.0}});
    const std::uint32_t rectB = geom.createRectangle2({.minimum = {-0.45, -0.45}, .maximum = {0.45, 0.45}});
    const std::uint32_t obj6 = geom.createTessellateBrep3({.brep = geom.createLoftRectanglesBrep3({.rect0 = rectA, .z0 = -0.95, .rect1 = rectB, .z1 = 0.95}), .linearTolerance = 0.02, .angularTolerance = 0.35});

    // 07: OCCT Revolved Ring (270 deg)
    const std::uint32_t revCirc = geom.createCircle2({.centerPointId = geom.createPoint2({1.05, 0.0}), .radius = 0.36});
    const std::uint32_t obj7 = geom.createTessellateBrep3({.brep = geom.createRevolveCircleBrep3({.circle = revCirc, .angleRadians = 4.71238898}), .linearTolerance = 0.02, .angularTolerance = 0.35});

    // 08: OCCT Shelled Hollow Box
    const std::uint32_t box8 = geom.createBoxBrep3({.minimum = {-0.95, -0.95, -0.95}, .maximum = {0.95, 0.95, 0.95}});
    const std::uint32_t obj8 = geom.createTessellateBrep3({.brep = geom.createShellBrep3({.brep = box8, .faceIndex = 5, .thickness = 0.16}), .linearTolerance = 0.02, .angularTolerance = 0.35});

    // 09: Manifold Smooth-Refined Torus
    const std::uint32_t obj9 = geom.createSmoothRefineMesh3({.meshNode = geom.createTorusMesh3({.majorRadius = 1.15, .minorRadius = 0.36, .circularSegments = 36}), .minSharpAngleDeg = 60.0, .minSmoothness = 0.0, .subdivisions = 2});

    // 10: Manifold Cross-Cylinder Union
    const std::uint32_t cylA = geom.createCylinderMesh3({.height = 2.2, .radiusLow = 0.62, .radiusHigh = 0.62, .circularSegments = 40, .centered = true});
    const std::uint32_t cylB = geom.createTransformMesh3({.meshNode = geom.createCylinderMesh3({.height = 2.2, .radiusLow = 0.62, .radiusHigh = 0.62, .circularSegments = 40, .centered = true}), .translation = {0.0, 0.0, 0.0}, .rotationDegrees = {90.0, 0.0, 0.0}});
    const std::uint32_t obj10 = geom.createMeshBoolean3({.a = cylA, .b = cylB, .operation = BooleanOperation::Union});

    const std::array<std::uint32_t, 10> objNodes = {
        obj1, obj2, obj3, obj4, obj5, obj6, obj7, obj8, obj9, obj10};
    const std::array<const char*, 10> objNames = {
        "01_brushed_alu_bracket.png",
        "02_anodized_copper_torus.png",
        "03_carpaint_checker_csg.png",
        "04_ceramic_gradient_wedge.png",
        "05_neon_grid_cone.png",
        "06_plastic_checker_tower.png",
        "07_rubber_knurled_revolve.png",
        "08_ruby_carpaint_shell.png",
        "09_gold_hex_smooth_torus.png",
        "10_mixcolor_ripple_cross.png"};

    for (std::uint32_t id : objNodes) {
        geom.evaluate(id);
    }

    // 2. Build 10 distinct ArtStores (different lights, environments, materials, textures, and ArtNodeGraphs)
    std::vector<ArtStore> artStores(10);

    // 01: Three-Point Studio Lighting + ArtNodeGraph (Brushed Aluminum + Brushed Normal)
    {
        applyThreePointStudioLighting(artStores[0]);
        ArtNodeGraph g;
        const auto m = g.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::Mapping, .uvScale = {2.0f, 2.0f}, .uvRotationRad = 0.25f});
        const auto t = g.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::BrushedMetalTexture, .colorA = {0.72f, 0.84f, 0.96f, 1.0f}, .scalarA = 0.25f});
        const auto n = g.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::NormalMap, .scalarA = 1.1f, .scalarB = 0.24f, .scalarC = 8.0f, .normalPattern = NormalPatternKind::Brushed});
        auto base = makeBrushedAluminum();
        base.baseColor = {1.0f, 1.0f, 1.0f, 1.0f};
        const auto b = g.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::PrincipledBSDF, .baseMaterial = base});
        g.connect(m, ArtSocket::Output, t, ArtSocket::UV);
        g.connect(t, ArtSocket::Output, b, ArtSocket::BaseColor);
        g.connect(n, ArtSocket::Output, b, ArtSocket::Normal);
        geom.modifyMaterial(objNodes[0], g.compileToMaterial(artStores[0], b, 128));
    }

    // 02: Outdoor Sun Lighting + Anodized Copper + HexGrid Normal
    {
        applyOutdoorSunLighting(artStores[1]);
        const auto hexNorm = artStores[1].addProceduralNormalMap(128, 128, NormalPatternKind::HexGrid, 0.28f, 6.0f);
        auto mat = makeAnodizedCopper(hexNorm);
        mat.uvScaleX = 2.0f;
        mat.uvScaleY = 2.0f;
        geom.modifyMaterial(objNodes[1], artStores[1].addMaterial(mat));
    }

    // 03: Studio Lighting + CarPaint ClearCoat + CheckerTexture + Knurled Normal
    {
        applyThreePointStudioLighting(artStores[2]);
        ArtNodeGraph g;
        const auto chk = g.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::CheckerTexture, .colorA = {0.18f, 0.88f, 0.55f, 1.0f}, .colorB = {0.08f, 0.38f, 0.34f, 1.0f}, .integerA = 8, .integerB = 8});
        const auto kn = g.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::NormalMap, .scalarA = 1.0f, .scalarB = 0.24f, .scalarC = 6.0f, .normalPattern = NormalPatternKind::Knurled});
        const auto b = g.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::PrincipledBSDF, .baseMaterial = makeCarPaint({1.0f, 1.0f, 1.0f, 1.0f})});
        g.connect(chk, ArtSocket::Output, b, ArtSocket::BaseColor);
        g.connect(kn, ArtSocket::Output, b, ArtSocket::Normal);
        geom.modifyMaterial(objNodes[2], g.compileToMaterial(artStores[2], b, 128));
    }

    // 04: Warm Sunset Directional + Cool Sky SH IBL + Ceramic + GradientTexture + Ripple Normal
    {
        static_cast<void>(artStores[3].addLight(LightNode{.kind = LightKind::Directional, .direction = {-0.7, -0.5, -0.4}, .color = {1.0f, 0.72f, 0.45f}, .intensity = 125000.0f}));
        artStores[3].setEnvironment(EnvironmentNode{.skyColor = {0.32f, 0.55f, 0.95f}, .horizonColor = {0.85f, 0.52f, 0.35f}, .groundColor = {0.15f, 0.12f, 0.14f}, .ambientColor = {0.4f, 0.4f, 0.45f}, .iblIntensity = 42000.0f});
        const auto grad = artStores[3].addGradientTexture(128, 128, {248, 240, 225, 255}, {95, 165, 240, 255}, false);
        const auto rip = artStores[3].addProceduralNormalMap(128, 128, NormalPatternKind::Ripple, 0.22f, 7.0f);
        auto mat = makeCeramic({1.0f, 1.0f, 1.0f, 1.0f});
        mat.baseColorMapId = grad;
        mat.normalMapId = rip;
        geom.modifyMaterial(objNodes[3], artStores[3].addMaterial(mat));
    }

    // 05: Dark Cyberpunk Dual-Point Neon Lighting + EmissiveNeon + GridTexture
    {
        static_cast<void>(artStores[4].addLight(LightNode{.kind = LightKind::Point, .position = {2.5, 2.0, 2.5}, .color = {0.15f, 0.85f, 1.0f}, .intensity = 120000.0f, .falloff = 14.0}));
        static_cast<void>(artStores[4].addLight(LightNode{.kind = LightKind::Point, .position = {-2.5, -1.0, 2.0}, .color = {1.0f, 0.20f, 0.75f}, .intensity = 110000.0f, .falloff = 14.0}));
        artStores[4].setEnvironment(EnvironmentNode{.skyColor = {0.12f, 0.18f, 0.36f}, .horizonColor = {0.18f, 0.12f, 0.28f}, .groundColor = {0.06f, 0.06f, 0.10f}, .ambientColor = {0.22f, 0.25f, 0.35f}, .iblIntensity = 26000.0f});
        const auto grid = artStores[4].addGridTexture(128, 128, {24, 34, 64, 255}, {40, 235, 255, 255}, 8, 8, 4);
        auto mat = makeEmissiveNeon({0.18f, 0.88f, 1.0f}, 12.0f);
        mat.baseColor = {0.35f, 0.55f, 0.85f, 1.0f};
        mat.mappingMode = TextureMappingMode::Cylindrical;
        mat.uvScaleX = 2.0f;
        mat.baseColorMapId = grid;
        mat.emissiveMapId = grid;
        geom.modifyMaterial(objNodes[4], artStores[4].addMaterial(mat));
    }

    // 06: Top-Down Spot Light + Matte Plastic + Rotated Checker
    {
        static_cast<void>(artStores[5].addLight(LightNode{.kind = LightKind::Spot, .position = {1.5, 3.8, 2.2}, .direction = {-0.35, -0.88, -0.45}, .color = {1.0f, 0.95f, 0.88f}, .intensity = 140000.0f, .falloff = 18.0, .spotInnerConeRad = 0.25f, .spotOuterConeRad = 0.75f}));
        artStores[5].setEnvironment(EnvironmentNode{.skyColor = {0.30f, 0.35f, 0.45f}, .horizonColor = {0.22f, 0.24f, 0.28f}, .groundColor = {0.10f, 0.10f, 0.12f}, .ambientColor = {0.28f, 0.30f, 0.34f}, .iblIntensity = 30000.0f});
        const auto chk = artStores[5].addCheckerTexture(128, 128, {235, 90, 65, 255}, {245, 215, 110, 255}, 6, 6);
        auto mat = makeMattePlastic({1.0f, 1.0f, 1.0f, 1.0f});
        mat.mappingMode = TextureMappingMode::BoxSmart;
        mat.baseColorMapId = chk;
        mat.uvRotationRad = 0.55f;
        geom.modifyMaterial(objNodes[5], artStores[5].addMaterial(mat));
    }

    // 07: Dramatic Rim + Warm Key + Rubber with Sheen + Knurled Normal
    {
        static_cast<void>(artStores[6].addLight(LightNode{.kind = LightKind::Directional, .direction = {0.4, -0.8, -0.5}, .color = {1.0f, 0.90f, 0.75f}, .intensity = 105000.0f}));
        static_cast<void>(artStores[6].addLight(LightNode{.kind = LightKind::Point, .position = {-2.6, 2.2, -1.8}, .color = {0.45f, 0.65f, 1.0f}, .intensity = 95000.0f, .falloff = 14.0}));
        artStores[6].setEnvironment(EnvironmentNode{.skyColor = {0.28f, 0.34f, 0.46f}, .horizonColor = {0.20f, 0.22f, 0.26f}, .groundColor = {0.10f, 0.09f, 0.09f}, .ambientColor = {0.30f, 0.32f, 0.36f}, .iblIntensity = 32000.0f});
        const auto knurl = artStores[6].addProceduralNormalMap(128, 128, NormalPatternKind::Knurled, 0.35f, 8.0f);
        auto mat = makeRubber({0.22f, 0.24f, 0.28f, 1.0f});
        mat.sheenColor = {0.55f, 0.65f, 0.85f};
        mat.sheenRoughness = 0.45f;
        mat.normalMapId = knurl;
        geom.modifyMaterial(objNodes[6], artStores[6].addMaterial(mat));
    }

    // 08: Studio Lighting + Ruby Red CarPaint + Radial Gradient
    {
        applyThreePointStudioLighting(artStores[7]);
        const auto rad = artStores[7].addGradientTexture(128, 128, {245, 55, 85, 255}, {95, 10, 35, 255}, true);
        auto mat = makeCarPaint({1.0f, 1.0f, 1.0f, 1.0f});
        mat.baseColorMapId = rad;
        mat.clearCoat = 1.0f;
        mat.clearCoatRoughness = 0.02f;
        geom.modifyMaterial(objNodes[7], artStores[7].addMaterial(mat));
    }

    // 09: Golden Hour Directional + Brushed Gold Metal + HexGrid Normal
    {
        static_cast<void>(artStores[8].addLight(LightNode{.kind = LightKind::Directional, .direction = {-0.5, -0.7, -0.6}, .color = {1.0f, 0.92f, 0.72f}, .intensity = 120000.0f}));
        static_cast<void>(artStores[8].addLight(LightNode{.kind = LightKind::Point, .position = {2.2, -1.5, 2.4}, .color = {0.95f, 0.65f, 0.30f}, .intensity = 65000.0f, .falloff = 12.0}));
        artStores[8].setEnvironment(EnvironmentNode{.skyColor = {0.42f, 0.48f, 0.62f}, .horizonColor = {0.55f, 0.42f, 0.28f}, .groundColor = {0.18f, 0.14f, 0.10f}, .ambientColor = {0.42f, 0.36f, 0.28f}, .iblIntensity = 40000.0f});
        const auto brushedGold = artStores[8].addBrushedMetalTexture(128, 128, {245, 198, 72, 255}, 0.20f);
        const auto hexNorm = artStores[8].addProceduralNormalMap(128, 128, NormalPatternKind::HexGrid, 0.22f, 7.0f);
        auto mat = makeBrushedAluminum(hexNorm);
        mat.baseColorMapId = brushedGold;
        mat.baseColor = {1.0f, 1.0f, 1.0f, 1.0f};
        mat.roughness = 0.20f;
        geom.modifyMaterial(objNodes[8], artStores[8].addMaterial(mat));
    }

    // 10: Studio Lighting + ArtNodeGraph MixColor + Ripple Normal
    {
        applyThreePointStudioLighting(artStores[9]);
        ArtNodeGraph g;
        const auto mix = g.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::MixColor, .colorA = {0.65f, 0.25f, 0.95f, 1.0f}, .colorB = {0.20f, 0.85f, 0.90f, 1.0f}, .scalarA = 0.42f});
        const auto rip = g.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::NormalMap, .scalarA = 1.2f, .scalarB = 0.28f, .scalarC = 6.0f, .normalPattern = NormalPatternKind::Ripple});
        auto base = makeCeramic({1.0f, 1.0f, 1.0f, 1.0f});
        base.metallic = 0.25f;
        const auto b = g.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::PrincipledBSDF, .baseMaterial = base});
        g.connect(mix, ArtSocket::Output, b, ArtSocket::BaseColor);
        g.connect(rip, ArtSocket::Output, b, ArtSocket::Normal);
        geom.modifyMaterial(objNodes[9], g.compileToMaterial(artStores[9], b, 128));
    }

    // 3. Render all 10 objects asynchronously into orthogonal GpuImageHandles
    GraphicsHub hub(GraphicsHubConfig{.enableValidation = true, .enableShaderBinaryCache = true});
    std::vector<GpuImageHandle> objImages;
    objImages.reserve(10);

    for (std::size_t i = 0; i < 10; ++i) {
        ArtScene3DConfig cfg{};
        cfg.msaaSamples = 4;
        cfg.clearColor = {0.0f, 0.0f, 0.0f, 0.0f};
        cfg.camera.projection = CameraProjection::Perspective;
        cfg.camera.eye = {2.55, 2.05, 2.85};
        cfg.camera.target = {0.0, 0.0, 0.0};
        cfg.camera.up = {0.0, 1.0, 0.0};
        cfg.camera.fovDegrees = 40.0;
        cfg.camera.nearPlane = 0.05;
        cfg.camera.farPlane = 100.0;
        cfg.items.push_back(GeometryRenderItem{.geometryNodeId = objNodes[i]});
        const GpuImageHandle img = hub.renderGeometryScene3D(384, 384, geom, artStores[i], cfg);
        hub.exportPng(img, (outDir / objNames[i]).string());
        objImages.push_back(img);
    }

    // 4. Render 1600x720 SVGX Gallery Background (5x2 cards)
    std::ostringstream svg;
    svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"1600\" height=\"720\" viewBox=\"0 0 1600 720\">"
        << "<defs><linearGradient id=\"bg\" x1=\"0\" y1=\"0\" x2=\"1\" y2=\"1\">"
        << "<stop offset=\"0\" stop-color=\"#0b1120\"/><stop offset=\"1\" stop-color=\"#1a243a\"/></linearGradient></defs>"
        << "<rect x=\"0\" y=\"0\" width=\"1600\" height=\"720\" fill=\"url(#bg)\"/>";
    for (int row = 0; row < 2; ++row) {
        for (int col = 0; col < 5; ++col) {
            const int x = 40 + col * 308;
            const int y = 44 + row * 324;
            svg << "<rect x=\"" << x << "\" y=\"" << y
                << "\" width=\"288\" height=\"296\" rx=\"18\" fill=\"#0f172a\" opacity=\"0.78\" "
                << "stroke=\"#334155\" stroke-width=\"1.5\"/>";
        }
    }
    svg << "</svg>";
    const GpuImageHandle bgImg = hub.renderSvgX(1600, 720, parseSvgX(svg.str()));

    // 5. Composite all 10 rendered ART objects onto the SVGX gallery via Slang BDA DAG
    std::vector<CompositeNode> dag;
    dag.push_back(CompositeNode{.nodeId = 1, .kind = CompositeOpKind::LeafImage, .leafImage = bgImg});
    std::vector<std::uint32_t> layerIds;
    std::vector<BlendLayer> layerDescs;
    for (std::size_t i = 0; i < 10; ++i) {
        const std::uint32_t lid = static_cast<std::uint32_t>(i + 2);
        dag.push_back(CompositeNode{.nodeId = lid, .kind = CompositeOpKind::LeafImage, .leafImage = objImages[i]});
        layerIds.push_back(lid);

        const int row = static_cast<int>(i / 5U);
        const int col = static_cast<int>(i % 5U);
        BlendLayer bl{};
        bl.posX = static_cast<float>(46 + col * 308);
        bl.posY = static_cast<float>(54 + row * 324);
        bl.scaleX = 0.72f;
        bl.scaleY = 0.72f;
        bl.opacity = 1.0f;
        bl.blendMode = BlendMode::Normal;
        bl.borderRadius = 14.0f;
        bl.shadowColor = {0.0f, 0.0f, 0.0f, 0.55f};
        bl.shadowBlur = 10.0f;
        layerDescs.push_back(bl);
    }
    dag.push_back(CompositeNode{
        .nodeId = 12,
        .kind = CompositeOpKind::Blend,
        .backgroundNodeId = 1,
        .layerNodeIds = std::move(layerIds),
        .layerDescs = std::move(layerDescs),
    });

    const GpuImageHandle finalImg = hub.reduceCompositeDag(dag, 12);
    const GpuTimelineSync sync = hub.submitAndReclaim();
    hub.waitTimeline(sync.timelineValue);

    const fs::path showcasePath = outDir / "11_showcase_10_objects.png";
    hub.exportPng(finalImg, showcasePath.string());
    hub.waitIdle();

    const VramStats stats = hub.vramStats();
    std::cout << "Exported 10-object ART showcase to " << showcasePath
              << " | timeline=" << hub.currentTimelineValue()
              << " | active_images=" << stats.activeImages
              << " | validation_errors=" << stats.validationErrors << "\n";
    return (stats.activeImages == 0 && stats.validationErrors == 0) ? 0 : 1;
}
