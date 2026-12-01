#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

import stucanvas;

namespace fs = std::filesystem;

namespace {

stucanvas::graphics::Mesh3DInstance extractMesh3D(const stucanvas::geometry::GeometryGraph& graph,
                                                  std::uint32_t meshNodeId,
                                                  std::array<float, 4> baseColor,
                                                  float metallic,
                                                  float roughness) {
    const auto& node = graph.node(meshNodeId);
    const auto& meshRec = graph.assets().mesh3(node.output);
    const double* posPtr = graph.assets().mesh3Positions(meshRec);
    const std::uint32_t* idxPtr = graph.assets().mesh3Indices(meshRec);

    stucanvas::graphics::Mesh3DInstance out{};
    out.positions.assign(posPtr, posPtr + static_cast<std::size_t>(meshRec.positionCount) * 3U);
    out.indices.assign(idxPtr, idxPtr + static_cast<std::size_t>(meshRec.triangleCount) * 3U);
    out.baseColor = baseColor;
    out.metallic = metallic;
    out.roughness = roughness;
    return out;
}

std::string readTextFile(const fs::path& p) {
    std::ifstream in(p, std::ios::binary);
    if (!in) {
        return {};
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

} // namespace

int main(int argc, char** argv) {
    const fs::path outDir = argc > 1 ? fs::path(argv[1]) : fs::path("export/cad_svg_blend");
    fs::create_directories(outDir);

    using namespace stucanvas::geometry;
    using namespace stucanvas::graphics;
    using namespace stucanvas::svgx;

    // 1. Model 3 real CAD objects using GeometryGraph (OCCT BRep + Manifold CSG)
    GeometryGraph geom(64);

    // CAD 1: OCCT BRep Box cut by Cylinder + Filleted edges -> Tessellated
    const std::uint32_t boxBrep = geom.createBoxBrep3({.minimum = {-1.2, -0.8, -1.0}, .maximum = {1.2, 0.8, 1.0}});
    const std::uint32_t cylBrep = geom.createBrepPrimitive({.kind = GeometryNodeKind::CylinderBrep3, .origin = {0.0, -1.2, 0.0}, .a = 0.55, .b = 2.4});
    const std::uint32_t cutBrep = geom.createBrepBoolean3({.a = boxBrep, .b = cylBrep, .operation = BooleanOperation::Difference});
    const std::uint32_t filletBrep = geom.createBrepEdgeFeature({.brep = cutBrep, .kind = GeometryNodeKind::FilletBrep3, .amount = 0.12});
    const std::uint32_t cad1MeshNode = geom.createTessellateBrep3({.brep = filletBrep, .linearTolerance = 0.02, .angularTolerance = 0.35});
    geom.evaluate(cad1MeshNode);

    // CAD 2: OCCT BRep Torus -> Tessellated
    const std::uint32_t torusBrep = geom.createTorusBrep3({.origin = {0.0, 0.0, 0.0}, .majorRadius = 1.25, .minorRadius = 0.38});
    const std::uint32_t cad2MeshNode = geom.createTessellateBrep3({.brep = torusBrep, .linearTolerance = 0.015, .angularTolerance = 0.3});
    geom.evaluate(cad2MeshNode);

    // CAD 3: Manifold CSG (Sphere & Box intersection, cut by Cylinder)
    const std::uint32_t sphMesh = geom.createSphereMesh3({.radius = 1.15, .circularSegments = 48});
    const std::uint32_t bxMesh = geom.createBoxMesh3({.size = {1.7, 1.7, 1.7}, .centered = true});
    const std::uint32_t interMesh = geom.createMeshBoolean3({.a = sphMesh, .b = bxMesh, .operation = BooleanOperation::Intersection});
    const std::uint32_t holeMesh = geom.createCylinderMesh3({.height = 2.5, .radiusLow = 0.55, .radiusHigh = 0.55, .circularSegments = 48, .centered = true});
    const std::uint32_t cad3MeshNode = geom.createMeshBoolean3({.a = interMesh, .b = holeMesh, .operation = BooleanOperation::Difference});
    geom.evaluate(cad3MeshNode);

    // 2. Mount Blender-style ART Shader Node Graphs, Presets, Normal Maps & 3-Point Studio Lighting onto all 3 CAD objects
    stucanvas::art::ArtStore art;
    stucanvas::art::applyThreePointStudioLighting(art);

    // CAD 1 Material: ArtNodeGraph (Mapping -> BrushedMetalTexture + NormalMap(Brushed) -> PrincipledBSDF)
    {
        stucanvas::art::ArtNodeGraph g1;
        const auto map1 = g1.addNode(stucanvas::art::ArtShaderNode{
            .kind = stucanvas::art::ArtShaderNodeKind::Mapping,
            .uvScale = {2.0f, 2.0f},
            .uvRotationRad = 0.25f,
        });
        const auto brushedTex = g1.addNode(stucanvas::art::ArtShaderNode{
            .kind = stucanvas::art::ArtShaderNodeKind::BrushedMetalTexture,
            .colorA = {0.32f, 0.72f, 0.98f, 1.0f},
            .scalarA = 0.24f,
        });
        const auto brushedNorm = g1.addNode(stucanvas::art::ArtShaderNode{
            .kind = stucanvas::art::ArtShaderNodeKind::NormalMap,
            .scalarA = 1.15f,
            .scalarB = 0.22f,
            .scalarC = 8.0f,
            .normalPattern = stucanvas::art::NormalPatternKind::Brushed,
        });
        auto bsdfBase = stucanvas::art::makeBrushedAluminum();
        bsdfBase.baseColor = {1.0f, 1.0f, 1.0f, 1.0f};
        const auto bsdf1 = g1.addNode(stucanvas::art::ArtShaderNode{
            .kind = stucanvas::art::ArtShaderNodeKind::PrincipledBSDF,
            .baseMaterial = bsdfBase,
        });
        g1.connect(map1, stucanvas::art::ArtSocket::Output, brushedTex, stucanvas::art::ArtSocket::UV);
        g1.connect(brushedTex, stucanvas::art::ArtSocket::Output, bsdf1, stucanvas::art::ArtSocket::BaseColor);
        g1.connect(brushedNorm, stucanvas::art::ArtSocket::Output, bsdf1, stucanvas::art::ArtSocket::Normal);
        geom.modifyMaterial(cad1MeshNode, g1.compileToMaterial(art, bsdf1, 128));
    }

    // CAD 2 Material: Anodized Copper Preset + Procedural HexGrid Normal Map + ClearCoat
    {
        const auto hexNorm = art.addProceduralNormalMap(
            128, 128, stucanvas::art::NormalPatternKind::HexGrid, 0.26f, 6.0f);
        auto copper = stucanvas::art::makeAnodizedCopper(hexNorm);
        copper.uvScaleX = 2.0f;
        copper.uvScaleY = 2.0f;
        geom.modifyMaterial(cad2MeshNode, art.addMaterial(copper));
    }

    // CAD 3 Material: ArtNodeGraph (CheckerTexture + Knurled NormalMap + CarPaint ClearCoat)
    {
        stucanvas::art::ArtNodeGraph g3;
        const auto checker3 = g3.addNode(stucanvas::art::ArtShaderNode{
            .kind = stucanvas::art::ArtShaderNodeKind::CheckerTexture,
            .colorA = {0.22f, 0.90f, 0.56f, 1.0f},
            .colorB = {0.10f, 0.45f, 0.36f, 1.0f},
            .integerA = 8,
            .integerB = 8,
        });
        const auto knurl3 = g3.addNode(stucanvas::art::ArtShaderNode{
            .kind = stucanvas::art::ArtShaderNodeKind::NormalMap,
            .scalarA = 1.0f,
            .scalarB = 0.24f,
            .scalarC = 6.0f,
            .normalPattern = stucanvas::art::NormalPatternKind::Knurled,
        });
        const auto bsdf3 = g3.addNode(stucanvas::art::ArtShaderNode{
            .kind = stucanvas::art::ArtShaderNodeKind::PrincipledBSDF,
            .baseMaterial = stucanvas::art::makeCarPaint({1.0f, 1.0f, 1.0f, 1.0f}),
        });
        g3.connect(checker3, stucanvas::art::ArtSocket::Output, bsdf3, stucanvas::art::ArtSocket::BaseColor);
        g3.connect(knurl3, stucanvas::art::ArtSocket::Output, bsdf3, stucanvas::art::ArtSocket::Normal);
        geom.modifyMaterial(cad3MeshNode, g3.compileToMaterial(art, bsdf3, 128));
    }

    // 3. Render CAD objects with GeometryNode + ART + Filament PBR + MSAA=4 into orthogonal GpuImageHandles
    GraphicsHub hub(GraphicsHubConfig{.enableValidation = true, .enableShaderBinaryCache = true});

    auto renderArtCad = [&](std::uint32_t meshNode, Vec3d eye) -> GpuImageHandle {
        ArtScene3DConfig cfg{};
        cfg.msaaSamples = 4;
        cfg.clearColor = {0.0f, 0.0f, 0.0f, 0.0f};
        cfg.camera.projection = CameraProjection::Perspective;
        cfg.camera.eye = eye;
        cfg.camera.target = {0.0, 0.0, 0.0};
        cfg.camera.up = {0.0, 1.0, 0.0};
        cfg.camera.fovDegrees = 40.0;
        cfg.camera.nearPlane = 0.05;
        cfg.camera.farPlane = 100.0;
        cfg.items.push_back(GeometryRenderItem{.geometryNodeId = meshNode});
        return hub.renderGeometryScene3D(512, 512, geom, art, cfg);
    };

    const GpuImageHandle cad1Img = renderArtCad(cad1MeshNode, {2.8, 2.1, 3.2});
    const GpuImageHandle cad2Img = renderArtCad(cad2MeshNode, {2.6, 2.4, 2.9});
    const GpuImageHandle cad3Img = renderArtCad(cad3MeshNode, {2.5, 2.0, 2.7});

    hub.exportPng(cad1Img, (outDir / "01_cad_bracket.png").string());
    hub.exportPng(cad2Img, (outDir / "02_cad_torus.png").string());
    hub.exportPng(cad3Img, (outDir / "03_cad_manifold.png").string());

    // 3. Render 2D SVG background + real SVG icon from export/svg100 (or inline fallback)
    const SvgXDocument bgDoc = parseSvgX(R"SVG(
<svg xmlns="http://www.w3.org/2000/svg" width="1024" height="640" viewBox="0 0 1024 640">
  <defs>
    <linearGradient id="bgGrad" x1="0" y1="0" x2="1" y2="1">
      <stop offset="0" stop-color="#0f172a"/>
      <stop offset="1" stop-color="#1e293b"/>
    </linearGradient>
    <linearGradient id="accent" x1="0" y1="0" x2="1" y2="0">
      <stop offset="0" stop-color="#38bdf8"/>
      <stop offset="1" stop-color="#a855f7"/>
    </linearGradient>
  </defs>
  <rect x="0" y="0" width="1024" height="640" fill="url(#bgGrad)"/>
  <g opacity="0.16" stroke="#94a3b8" stroke-width="1">
    <line x1="0" y1="160" x2="1024" y2="160"/>
    <line x1="0" y1="320" x2="1024" y2="320"/>
    <line x1="0" y1="480" x2="1024" y2="480"/>
    <line x1="256" y1="0" x2="256" y2="640"/>
    <line x1="512" y1="0" x2="512" y2="640"/>
    <line x1="768" y1="0" x2="768" y2="640"/>
  </g>
  <rect x="28" y="28" width="968" height="72" rx="14" fill="#0b1220" opacity="0.85" stroke="url(#accent)" stroke-width="2"/>
  <rect x="44" y="132" width="290" height="460" rx="18" fill="#0b1220" opacity="0.55" stroke="#334155" stroke-width="1.5"/>
  <rect x="366" y="132" width="290" height="460" rx="18" fill="#0b1220" opacity="0.55" stroke="#334155" stroke-width="1.5"/>
  <rect x="688" y="132" width="290" height="460" rx="18" fill="#0b1220" opacity="0.55" stroke="#334155" stroke-width="1.5"/>
</svg>)SVG");
    const GpuImageHandle svgBgImg = hub.renderSvgX(1024, 640, bgDoc);
    hub.exportPng(svgBgImg, (outDir / "04_svg_background.png").string());

    std::string iconText = readTextFile("export/svg100/9_folder-godot.svg");
    if (iconText.empty()) {
        iconText = "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"96\" height=\"96\">"
                   "<circle cx=\"48\" cy=\"48\" r=\"40\" fill=\"#38bdf8\"/></svg>";
    }
    const GpuImageHandle svgIconImg = hub.renderSvgX(96, 96, parseSvgX(iconText));

    // 4. Connect DAG and reduce all CAD + SVG images via Slang BDA compute shader + Timeline semaphores
    std::vector<CompositeNode> dag;
    dag.push_back(CompositeNode{.nodeId = 1, .kind = CompositeOpKind::LeafImage, .leafImage = svgBgImg});
    dag.push_back(CompositeNode{.nodeId = 2, .kind = CompositeOpKind::LeafImage, .leafImage = cad1Img});
    dag.push_back(CompositeNode{.nodeId = 3, .kind = CompositeOpKind::LeafImage, .leafImage = cad2Img});
    dag.push_back(CompositeNode{.nodeId = 4, .kind = CompositeOpKind::LeafImage, .leafImage = cad3Img});
    dag.push_back(CompositeNode{.nodeId = 5, .kind = CompositeOpKind::LeafImage, .leafImage = svgIconImg});

    BlendLayer card1{};
    card1.posX = 54.0f;
    card1.posY = 200.0f;
    card1.scaleX = 0.52f;
    card1.scaleY = 0.52f;
    card1.opacity = 1.0f;
    card1.blendMode = BlendMode::Normal;
    card1.borderRadius = 16.0f;
    card1.shadowColor = {0.0f, 0.0f, 0.0f, 0.6f};
    card1.shadowBlur = 10.0f;

    BlendLayer card2 = card1;
    card2.posX = 376.0f;

    BlendLayer card3 = card1;
    card3.posX = 698.0f;

    BlendLayer badge{};
    badge.posX = 48.0f;
    badge.posY = 36.0f;
    badge.scaleX = 0.58f;
    badge.scaleY = 0.58f;
    badge.opacity = 0.95f;
    badge.blendMode = BlendMode::Normal;

    dag.push_back(CompositeNode{
        .nodeId = 6,
        .kind = CompositeOpKind::Blend,
        .backgroundNodeId = 1,
        .layerNodeIds = {2, 3, 4},
        .layerDescs = {card1, card2, card3},
    });
    dag.push_back(CompositeNode{
        .nodeId = 7,
        .kind = CompositeOpKind::Blend,
        .backgroundNodeId = 6,
        .layerNodeIds = {5},
        .layerDescs = {badge},
    });

    const GpuImageHandle finalImg = hub.reduceCompositeDag(dag, 7);
    const GpuTimelineSync batchSync = hub.submitAndReclaim();
    hub.waitTimeline(batchSync.timelineValue);

    const fs::path finalPng = outDir / "05_cad_svg_composite.png";
    hub.exportPng(finalImg, finalPng.string());
    hub.waitIdle();

    const VramStats stats = hub.vramStats();
    std::cout << "Exported CAD + SVG composite PNGs to " << outDir
              << " | timeline=" << hub.currentTimelineValue()
              << " | active_images=" << stats.activeImages
              << " | validation_errors=" << stats.validationErrors << "\n";

    return (stats.activeImages == 0 && stats.validationErrors == 0) ? 0 : 1;
}
