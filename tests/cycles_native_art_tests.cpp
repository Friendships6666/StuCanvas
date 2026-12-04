#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <sys/wait.h>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

import stucanvas;

namespace {

using namespace stucanvas::art;
using stucanvas::geometry::GeoArtDag;
using stucanvas::graphics::DrawRequest;
using stucanvas::graphics::GraphicsHub;
using stucanvas::graphics::GraphicsHubConfig;

constexpr std::uint32_t kWidth = 80;
constexpr std::uint32_t kHeight = 80;
std::filesystem::path exportDir;

constexpr std::array kRed{0.72f, 0.015f, 0.015f};
constexpr std::array kBlue{0.015f, 0.015f, 0.72f};

std::uint32_t addEmission(CyclesMaterialNode& mat, std::array<float, 3> color, float strength = 1.0f) {
    return mat.graph.addNode({.type = "emission", .inputs = {
        {.socket = "Color", .value = color}, {.socket = "Strength", .value = strength},
    }});
}

CyclesMaterialNode emissionMaterial(std::array<float, 3> color, float strength = 1.0f) {
    CyclesMaterialNode mat;
    const auto emitter = addEmission(mat, color, strength);
    mat.graph.connect({.fromNode = emitter, .output = "Emission", .toNode = 0, .input = "Surface"});
    return mat;
}

CyclesMaterialNode mixedMaterial() {
    CyclesMaterialNode mat;
    const auto red = addEmission(mat, kRed);
    const auto blue = addEmission(mat, kBlue);
    const auto mix = mat.graph.addNode({.type = "mix_closure", .inputs = {{.socket = "Fac", .value = 0.5f}}});
    mat.graph.connect({.fromNode = red, .output = "Emission", .toNode = mix, .input = "Closure1"});
    mat.graph.connect({.fromNode = blue, .output = "Emission", .toNode = mix, .input = "Closure2"});
    mat.graph.connect({.fromNode = mix, .output = "Closure", .toNode = 0, .input = "Surface"});
    return mat;
}

CyclesMaterialNode unknownNodeMaterial() {
    CyclesMaterialNode mat;
    const auto unknown = mat.graph.addNode({.type = "not_a_cycles_shader_node"});
    mat.graph.connect({.fromNode = unknown, .output = "Closure", .toNode = 0, .input = "Surface"});
    return mat;
}

CyclesMaterialNode cyclicMaterial() {
    CyclesMaterialNode mat;
    const auto emitter = addEmission(mat, kRed);
    const auto a = mat.graph.addNode({.type = "mix_closure"});
    const auto b = mat.graph.addNode({.type = "mix_closure"});
    mat.graph.connect({.fromNode = emitter, .output = "Emission", .toNode = a, .input = "Closure1"});
    mat.graph.connect({.fromNode = emitter, .output = "Emission", .toNode = b, .input = "Closure1"});
    mat.graph.connect({.fromNode = a, .output = "Closure", .toNode = b, .input = "Closure2"});
    mat.graph.connect({.fromNode = b, .output = "Closure", .toNode = a, .input = "Closure2"});
    mat.graph.connect({.fromNode = a, .output = "Closure", .toNode = 0, .input = "Surface"});
    return mat;
}

void require(bool condition, std::string_view message) {
    if (!condition) throw std::runtime_error(std::string(message));
}

std::uint32_t addBox(GeoArtDag& dag) {
    return dag.createBoxMesh3({.size = {.x = 1.4, .y = 1.4, .z = 1.4}, .centered = true});
}

float floatInput(const CyclesMaterialNode& mat, std::string_view type, std::string_view socket) {
    for (const auto& node : mat.graph.nodes) {
        if (node.type != type) continue;
        for (const auto& input : node.inputs) {
            if (input.socket == socket) return std::get<float>(input.value);
        }
    }
    throw std::runtime_error("missing Cycles input: " + std::string(socket));
}

std::vector<std::uint8_t> render(GraphicsHub& hub,
                                 const GeoArtDag& dag,
                                 std::uint32_t box,
                                 std::string_view snapshot = {},
                                 stucanvas::graphics::CyclesPassKind pass = stucanvas::graphics::CyclesPassKind::Combined,
                                 std::string aovName = {},
                                 bool denoise = false) {
    const auto image = hub.cmdDraw(DrawRequest{
        .width = kWidth,
        .height = kHeight,
        .dag = &dag,
        .items = {{.nodeId = box}},
        .camera = {.eye = {.x = 0.0, .y = 0.0, .z = 3.0}},
        .rayTraceSamples = 12,
        .rayTraceMaxBounces = 4,
        .rayTraceDenoise = denoise,
        .cyclesPass = pass,
        .cyclesAovName = std::move(aovName),
    });
    auto pixels = hub.readbackRgba(image);
    if (!exportDir.empty() && !snapshot.empty()) {
        hub.exportPng(image, (exportDir / (std::string(snapshot) + ".png")).string());
    }
    return pixels;
}

std::array<double, 3> meanCenterRgb(const std::vector<std::uint8_t>& pixels) {
    require(pixels.size() == static_cast<std::size_t>(kWidth) * kHeight * 4U,
            "unexpected image size from Cycles readback");

    constexpr std::uint32_t kWindowRadius = 7;
    std::array<double, 3> rgb{};
    for (std::uint32_t y = kHeight / 2U - kWindowRadius; y < kHeight / 2U + kWindowRadius; ++y) {
        for (std::uint32_t x = kWidth / 2U - kWindowRadius; x < kWidth / 2U + kWindowRadius; ++x) {
            const auto p = (static_cast<std::size_t>(y) * kWidth + x) * 4U;
            for (std::size_t c = 0; c < rgb.size(); ++c) rgb[c] += pixels[p + c];
        }
    }
    for (auto& channel : rgb) channel /= 4U * kWindowRadius * kWindowRadius;
    return rgb;
}

void verifyAppearance(const GraphicsHubConfig& cfg) {
    GraphicsHub hub(cfg);
    GeoArtDag dag;
    const auto box = addBox(dag);
    const auto redId = dag.createArt(ArtPayload{emissionMaterial(kRed)});
    const auto blueId = dag.createArt(ArtPayload{emissionMaterial(kBlue)});
    const auto mixedId = dag.createArt(ArtPayload{mixedMaterial()});
    require(redId == dag.createArt(ArtPayload{emissionMaterial(kRed)}), "equal graphs did not deduplicate");
    require(redId != blueId && redId != mixedId && blueId != mixedId,
            "different native shader graphs were deduplicated into the same material");

    auto readMaterial = [&](std::uint32_t artId, std::string_view snapshot) {
        dag.modifyArt(box, artId);
        return meanCenterRgb(render(hub, dag, box, snapshot));
    };
    const auto red = readMaterial(redId, "01-emission-red");
    const auto blue = readMaterial(blueId, "02-emission-blue");
    const auto mixed = readMaterial(mixedId, "03-emission-mixed");
    const auto redAgain = readMaterial(redId, "04-emission-red-again");

    require(red[0] > red[1] + 55.0 && red[0] > red[2] + 55.0, "red graph did not emit red");
    require(blue[2] > blue[0] + 55.0 && blue[2] > blue[1] + 55.0, "blue graph did not emit blue");
    require(mixed[0] > mixed[1] + 35.0 && mixed[2] > mixed[1] + 35.0,
            "mixed closure did not emit both red and blue");
    require(redAgain[0] > redAgain[1] + 55.0 && redAgain[0] > redAgain[2] + 55.0,
            "returning to the first material reused the wrong shader");

    const auto redTexture = dag.art().addTextureRgba8(1, 1, {220, 5, 5, 255}, false);
    const auto blueTexture = dag.art().addTextureRgba8(1, 1, {5, 5, 220, 255}, false);
    auto readTexture = [&](std::uint32_t textureId, std::string_view snapshot, std::string_view extension = {}) {
        CyclesMaterialNode material;
        const auto image = material.graph.addNode({.type = "image_texture", .textureId = textureId});
        const auto emitter = material.graph.addNode({.type = "emission"});
        if (!extension.empty()) {
            material.graph.setInput(image, "Extension", std::string(extension));
            const auto uv = material.graph.addNode({.type = "combine_xyz", .inputs = {
                {.socket = "X", .value = 1.5f}, {.socket = "Y", .value = 0.5f},
            }});
            material.graph.connect({.fromNode = uv, .output = "Vector", .toNode = image, .input = "Vector"});
        }
        material.graph.connect({.fromNode = image, .output = "Color", .toNode = emitter, .input = "Color"});
        material.graph.connect({.fromNode = emitter, .output = "Emission", .toNode = 0, .input = "Surface"});
        return readMaterial(dag.createArt(ArtPayload{std::move(material)}), snapshot);
    };
    const auto texturedRed = readTexture(redTexture, "05-texture-red");
    const auto texturedBlue = readTexture(blueTexture, "06-texture-blue");
    require(texturedRed[0] > texturedRed[2] + 55.0, "native image graph did not use the red texture");
    require(texturedBlue[2] > texturedBlue[0] + 55.0, "native image graph ignored the changed texture binding");

    // For these dimensions the previous loader sampled only every eighth byte, all of them equal.
    std::vector<std::uint8_t> greenPixels(64U * 64U * 4U, 0);
    auto bluePixels = greenPixels;
    for (std::size_t i = 0; i < greenPixels.size(); i += 4U) {
        greenPixels[i + 1U] = bluePixels[i + 2U] = 220;
        greenPixels[i + 3U] = bluePixels[i + 3U] = 255;
    }
    const auto largeGreen = dag.art().addTextureRgba8(64, 64, std::move(greenPixels), false);
    const auto largeBlue = dag.art().addTextureRgba8(64, 64, std::move(bluePixels), false);
    const auto greenSample = readTexture(largeGreen, "07-texture-green-repeat", "periodic");
    const auto blueSample = readTexture(largeBlue, "08-texture-blue-repeat", "periodic");
    const auto clippedSample = readTexture(largeGreen, "09-texture-clipped", "black");
    require(greenSample[1] > greenSample[2] + 55.0 && blueSample[2] > blueSample[1] + 55.0,
        "Cycles loader deduplicated two textures with different content");
    require(greenSample[1] > clippedSample[1] + 55.0,
        "native texture extension mode was ignored or missing from the cache key");

    ArtNodeGraph gradientGraph;
    const auto gradient = gradientGraph.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::GradientTexture,
        .colorA = {0.75f, 0.01f, 0.03f, 1.0f}, .colorB = {0.95f, 0.02f, 0.05f, 1.0f}});
    const auto gradientEmitter = gradientGraph.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::EmissionShader,
        .scalarA = 1.0f});
    gradientGraph.connect(gradient, ArtSocket::Output, gradientEmitter, ArtSocket::Emissive);
    const auto gradientRgb = readMaterial(gradientGraph.compileToCyclesMaterial(dag.art(), gradientEmitter),
                                         "10-gradient");
    require(gradientRgb[0] > gradientRgb[1] + 55.0, "native gradient ignored its endpoint colors");

    // Exercise texture and mapping node conversion through the typed graph.
    const auto greenTexture = dag.art().addTextureRgba8(1, 1, {10, 225, 15, 255}, false);
    ArtNodeGraph artGraph;
    const auto mappingId = artGraph.addNode(ArtShaderNode{
        .kind = ArtShaderNodeKind::Mapping,
        .uvScale = {2.0f, 2.0f},
        .uvOffset = {0.1f, 0.2f},
    });
    const auto imgNodeId = artGraph.addNode(ArtShaderNode{
        .kind = ArtShaderNodeKind::ImageTexture,
        .textureId = greenTexture,
    });
    const auto emitNodeId = artGraph.addNode(ArtShaderNode{
        .kind = ArtShaderNodeKind::EmissionShader,
        .scalarA = 2.0f,
    });
    artGraph.connect(mappingId, ArtSocket::Output, imgNodeId, ArtSocket::UV);
    artGraph.connect(imgNodeId, ArtSocket::Output, emitNodeId, ArtSocket::Emissive);
    const auto compiledArtMatId = artGraph.compileToCyclesMaterial(dag.art(), emitNodeId);
    const auto compiledGreen = readMaterial(compiledArtMatId, "11-texture-mapping");
    require(compiledGreen[1] > compiledGreen[0] + 55.0 && compiledGreen[1] > compiledGreen[2] + 55.0,
            "ArtNodeGraph::compileToCyclesMaterial did not emit green from ImageTexture");

    // Verify CheckerTexture + MixColor + PrincipledBSDF can be rendered.
    ArtNodeGraph proceduralGraph;
    const auto checkerId = proceduralGraph.addNode(ArtShaderNode{
        .kind = ArtShaderNodeKind::CheckerTexture,
        .colorA = {0.9f, 0.1f, 0.1f, 1.0f},
        .colorB = {0.1f, 0.2f, 0.9f, 1.0f},
        .integerA = 4,
    });
    const auto mixNodeId = proceduralGraph.addNode(ArtShaderNode{
        .kind = ArtShaderNodeKind::MixColor,
        .colorB = {0.95f, 0.95f, 0.95f, 1.0f},
        .scalarA = 0.25f,
    });
    const auto bsdfId = proceduralGraph.addNode(ArtShaderNode{
        .kind = ArtShaderNodeKind::PrincipledBSDF,
        .baseMaterial = makeCeramic({0.8f, 0.8f, 0.8f, 1.0f}),
    });
    proceduralGraph.connect(checkerId, ArtSocket::Output, mixNodeId, ArtSocket::ColorA);
    proceduralGraph.connect(mixNodeId, ArtSocket::Output, bsdfId, ArtSocket::BaseColor);
    const auto proceduralMatId = proceduralGraph.compileToCyclesMaterial(dag.art(), bsdfId);
    const auto* compiledMat = dag.art().findCyclesMaterial(proceduralMatId);
    require(compiledMat != nullptr && !compiledMat->graph.links.empty(),
            "ArtNodeGraph::compileToCyclesMaterial produced no links");
    static_cast<void>(readMaterial(proceduralMatId, "12-checker-principled"));

    // The art graph adapter also rejects cyclic graphs.
    ArtNodeGraph cyclicArtGraph;
    const auto cMixA = cyclicArtGraph.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::InvertColor});
    const auto cMixB = cyclicArtGraph.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::InvertColor});
    const auto cBsdf = cyclicArtGraph.addNode(ArtShaderNode{.kind = ArtShaderNodeKind::PrincipledBSDF});
    cyclicArtGraph.connect(cMixA, ArtSocket::Output, cMixB, ArtSocket::ColorA);
    cyclicArtGraph.connect(cMixB, ArtSocket::Output, cMixA, ArtSocket::ColorA);
    cyclicArtGraph.connect(cMixB, ArtSocket::Output, cBsdf, ArtSocket::BaseColor);
    bool caughtCycle = false;
    try {
        static_cast<void>(cyclicArtGraph.compileToCyclesMaterial(dag.art(), cBsdf));
    } catch (const std::runtime_error&) {
        caughtCycle = true;
    }
    require(caughtCycle, "ArtNodeGraph::compileToCyclesMaterial failed to reject cycle");

    // Verify Cycles presets & NativePrincipled volume presets
    const auto marbleId = dag.createArt(ArtPayload{makeCyclesProceduralMarble()});
    const auto* marbleMat = dag.art().findCyclesMaterial(marbleId);
    require(marbleMat != nullptr && floatInput(*marbleMat, "wave_texture", "Detail Scale") > 0.0f,
            "procedural marble requires nonzero Detail Scale for spatial distortion");
    static_cast<void>(readMaterial(marbleId, "13-procedural-marble"));

    const auto glass = makeCyclesGlass();
    require(floatInput(glass, "principled_bsdf", "Transmission Weight") > 0.99f &&
            floatInput(glass, "principled_bsdf", "IOR") > 1.4f, "makeCyclesGlass invalid");
    const auto iridescent = makeCyclesIridescent();
    require(floatInput(iridescent, "principled_bsdf", "Thin Film Thickness") > 0.0f &&
            floatInput(iridescent, "principled_bsdf", "Thin Film IOR") > 1.0f, "makeCyclesIridescent invalid");
    const auto wax = makeCyclesSubsurfaceWax();
    require(floatInput(wax, "principled_bsdf", "Subsurface Weight") > 0.5f &&
            floatInput(wax, "principled_bsdf", "Subsurface Scale") > 0.0f, "makeCyclesSubsurfaceWax invalid");

    const auto smoke = makeCyclesNativeSmoke();
    require(smoke.mode == CyclesVolumeMode::NativePrincipled &&
                smoke.densitySource == CyclesVolumeDensitySource::Grid &&
                smoke.sampling == CyclesVolumeSampling::MultipleImportance,
            "makeCyclesNativeSmoke invalid");
    const auto fire = makeCyclesNativeFire();
    require(fire.mode == CyclesVolumeMode::NativePrincipled &&
                fire.emissionSource == CyclesVolumeEmissionSource::FlameGrid &&
                fire.temperatureSource == CyclesVolumeTemperatureSource::GridTimesScaleKelvin,
            "makeCyclesNativeFire invalid");

    // Bind more than 16 distinct ArtStore textures directly, without a slot table.
    CyclesMaterialNode manyTexMat;
    for (std::uint8_t i = 0U; i < 19U; ++i) {
        const auto id = dag.art().addTextureRgba8(1, 1, {i, 35, 120, 255}, false);
        static_cast<void>(manyTexMat.graph.addNode({.type = "image_texture", .textureId = id}));
    }
    const auto image = manyTexMat.graph.addNode({.type = "image_texture", .textureId = greenTexture});
    const auto emitter = addEmission(manyTexMat, kRed);
    manyTexMat.graph.connect({.fromNode = image, .output = "Color", .toNode = emitter, .input = "Color"});
    manyTexMat.graph.connect({.fromNode = emitter, .output = "Emission", .toNode = 0, .input = "Surface"});
    const auto manyTexId = dag.createArt(ArtPayload{manyTexMat});
    require(manyTexId == dag.createArt(ArtPayload{manyTexMat}), "equal textured graphs did not deduplicate");
    manyTexMat.graph.nodes[image - 1U].textureId = blueTexture;
    const auto reboundId = dag.createArt(ArtPayload{std::move(manyTexMat)});
    require(manyTexId != reboundId, "graphs with different texture references were merged");
    const auto manyTexRgb = readMaterial(manyTexId, "14-direct-texture-reference");
    require(manyTexRgb[1] > manyTexRgb[0] + 55.0 && manyTexRgb[1] > manyTexRgb[2] + 55.0,
            "direct texture reference did not render the green texture");
    const auto reboundRgb = readMaterial(reboundId, {});
    require(reboundRgb[2] > reboundRgb[1] + 55.0, "worker reused a graph with the old texture reference");

    // Valid sample tables exercise >256 KiB of typed numeric data.
    constexpr std::array rampColor{0.05f, 0.1f, 0.9f};
    CyclesMaterialNode largeMat;
    const auto largeEmitter = addEmission(largeMat, rampColor, 2.0f);
    largeMat.graph.connect({.fromNode = largeEmitter, .output = "Emission", .toNode = 0, .input = "Surface"});
    const std::vector<std::array<float, 3>> ramp(1024U, rampColor);
    const std::vector<float> alpha(1024U, 1.0f);
    for (std::size_t i = 0; i < 18U; ++i) {
        const auto node = largeMat.graph.addNode({.type = "rgb_ramp", .inputs = {
            {.socket = "Ramp", .value = ramp}, {.socket = "Ramp Alpha", .value = alpha},
        }});
        if (i == 17U) {
            largeMat.graph.connect({.fromNode = node, .output = "Color", .toNode = largeEmitter, .input = "Color"});
        }
    }
    const auto largeGraphRgb = readMaterial(dag.createArt(ArtPayload{std::move(largeMat)}), "15-large-shader-graph");
    require(largeGraphRgb[2] > largeGraphRgb[0] + 55.0 && largeGraphRgb[2] > largeGraphRgb[1] + 55.0,
            "large typed shader graph failed to render blue");

    // 3. Verify AOV output pass (surface emits red, AOV "mask" outputs green)
    ArtNodeGraph aovGraph;
    const auto aovSurface = aovGraph.addNode(ArtShaderNode{
        .kind = ArtShaderNodeKind::EmissionShader,
        .colorA = {0.95f, 0.05f, 0.05f, 1.0f},
        .scalarA = 2.0f,
    });
    const auto aovColorSrc = aovGraph.addNode(ArtShaderNode{
        .kind = ArtShaderNodeKind::MixColor,
        .colorA = {0.05f, 0.95f, 0.05f, 1.0f},
        .colorB = {0.05f, 0.95f, 0.05f, 1.0f},
        .scalarA = 0.5f,
    });
    const auto aovOutNode = aovGraph.addNode(ArtShaderNode{
        .kind = ArtShaderNodeKind::AOVOutput,
        .textParam = "mask<&\"",
    });
    aovGraph.connect(aovColorSrc, ArtSocket::Output, aovOutNode, ArtSocket::BaseColor);
    const auto aovMatId = aovGraph.compileToCyclesMaterial(dag.art(), aovSurface);
    dag.modifyArt(box, aovMatId);
    const auto aovCombinedRgb = meanCenterRgb(render(hub, dag, box, "16-aov-combined"));
    require(aovCombinedRgb[0] > aovCombinedRgb[1] + 55.0, "AOV test combined pass did not emit red");
    const auto aovMaskRgb = meanCenterRgb(render(hub, dag, box, "17-aov-color",
        stucanvas::graphics::CyclesPassKind::AovColor, "mask<&\""));
    require(aovMaskRgb[1] > aovMaskRgb[0] + 55.0 && aovMaskRgb[1] > aovMaskRgb[2] + 55.0,
            "AOV color pass 'mask' did not output green");

    using stucanvas::graphics::CyclesPassKind;
    const auto emissionRgb = meanCenterRgb(render(hub, dag, box, {}, CyclesPassKind::Emission));
    require(emissionRgb[0] > emissionRgb[1] + 55.0, "three-channel GPU emission pass lost its color");
    const auto depthRgb = meanCenterRgb(render(hub, dag, box, {}, CyclesPassKind::Depth));
    require(depthRgb[0] > 25.0 && depthRgb[0] == depthRgb[1] && depthRgb[1] == depthRgb[2],
        "single-channel GPU depth pass did not resolve to grayscale");
    const auto denoisedRgb = meanCenterRgb(render(hub, dag, box, {}, CyclesPassKind::Combined, {}, true));
    require(denoisedRgb[0] > denoisedRgb[1] + 55.0, "render with GPU denoising requested lost its surface color");

    const auto principledId = dag.createArt(ArtPayload{makeCyclesPrincipled({
        .baseColor = {0.0f, 0.0f, 0.0f, 1.0f}, .emissiveIntensity = 2.0f, .emissiveMapId = greenTexture,
    })});
    const auto principledRgb = readMaterial(principledId, "18-principled-emission-texture");
    require(principledRgb[1] > principledRgb[0] + 55.0 && principledRgb[1] > principledRgb[2] + 55.0,
            "typed Principled graph did not apply its emission texture");

    // 19. True linear Float32/HDR readback (> 1.0 HDR and < 0.0 signed AOV value)
    {
        CyclesMaterialNode hdrMat;
        const auto em = hdrMat.graph.addNode({.type = "emission", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{1.0f, 0.25f, 0.1f}},
            {.socket = "Strength", .value = 4.0f},
        }});
        const auto aovNeg = hdrMat.graph.addNode({.type = "aov_output", .inputs = {
            {.socket = "AOV Name", .value = std::string("signed_val")},
            {.socket = "Value", .value = -2.5f},
        }});
        hdrMat.graph.connect({.fromNode = em, .output = "Emission", .toNode = 0, .input = "Surface"});
        static_cast<void>(aovNeg);
        dag.modifyArt(box, dag.createArt(ArtPayload{std::move(hdrMat)}));
        const auto hdrHandle = hub.cmdDraw(DrawRequest{
            .width = kWidth, .height = kHeight, .dag = &dag, .items = {{.nodeId = box}},
            .rayTraceSamples = 8, .rayTraceMaxBounces = 4, .rayTraceDenoise = false,
        });
        const auto hdrF32 = hub.readbackRgba32f(hdrHandle);
        const std::size_t centerIdx = (static_cast<std::size_t>(kHeight / 2U) * kWidth + (kWidth / 2U)) * 4U;
        require(hdrF32.size() == static_cast<std::size_t>(kWidth) * kHeight * 4U && hdrF32[centerIdx] > 3.5f,
                "readbackRgba32f did not preserve HDR > 1.0 linear float");

        const auto negHandle = hub.cmdDraw(DrawRequest{
            .width = kWidth, .height = kHeight, .dag = &dag, .items = {{.nodeId = box}},
            .rayTraceSamples = 8, .rayTraceMaxBounces = 4, .rayTraceDenoise = false,
            .cyclesConfig = stucanvas::graphics::CyclesRenderConfig{
                .passKind = CyclesPassKind::AovValue,
                .aovName = "signed_val",
            },
        });
        const auto negF32 = hub.readbackRgba32f(negHandle);
        require(negF32[centerIdx] < -2.0f,
                "readbackRgba32f did not preserve negative signed AOV float");
    }

    // 20. Texture Alpha: Ignore forces 1.0, Unassociated preserves straight RGB without double-unassociate
    {
        const auto halfAlphaTex = dag.art().addTextureRgba8(1, 1, {200, 40, 20, 128}, false);
        CyclesMaterialNode ignoreMat;
        const auto imgIgn = ignoreMat.graph.addNode({
            .type = "image_texture",
            .inputs = {{.socket = "Alpha Type", .value = std::string("ignore")}},
            .textureId = halfAlphaTex,
        });
        const auto emIgn = addEmission(ignoreMat, kRed);
        ignoreMat.graph.connect({.fromNode = imgIgn, .output = "Alpha", .toNode = emIgn, .input = "Color"});
        ignoreMat.graph.connect({.fromNode = emIgn, .output = "Emission", .toNode = 0, .input = "Surface"});
        const auto ignRgb = readMaterial(dag.createArt(ArtPayload{std::move(ignoreMat)}), {});
        require(ignRgb[0] > 230.0 && ignRgb[1] > 230.0 && ignRgb[2] > 230.0,
                "image_texture Alpha Type=ignore did not force Alpha to 1.0");

        CyclesMaterialNode straightMat;
        const auto imgStr = straightMat.graph.addNode({
            .type = "image_texture",
            .inputs = {{.socket = "Alpha Type", .value = std::string("unassociated")}},
            .textureId = halfAlphaTex,
        });
        const auto emStr = addEmission(straightMat, kRed);
        const auto mulTiny = straightMat.graph.addNode({
            .type = "math",
            .inputs = {
                {.socket = "Type", .value = std::string("multiply")},
                {.socket = "Value2", .value = 0.0001f},
            },
        });
        const auto addOne = straightMat.graph.addNode({
            .type = "math",
            .inputs = {
                {.socket = "Type", .value = std::string("add")},
                {.socket = "Value2", .value = 1.0f},
            },
        });
        straightMat.graph.connect({.fromNode = imgStr, .output = "Color", .toNode = emStr, .input = "Color"});
        straightMat.graph.connect({.fromNode = imgStr, .output = "Alpha", .toNode = mulTiny, .input = "Value1"});
        straightMat.graph.connect({.fromNode = mulTiny, .output = "Value", .toNode = addOne, .input = "Value1"});
        straightMat.graph.connect({.fromNode = addOne, .output = "Value", .toNode = emStr, .input = "Strength"});
        straightMat.graph.connect({.fromNode = emStr, .output = "Emission", .toNode = 0, .input = "Surface"});
        const auto strRgb = readMaterial(dag.createArt(ArtPayload{std::move(straightMat)}), {});
        require(strRgb[0] > 180.0 && strRgb[0] < 245.0 && strRgb[1] < 130.0 && strRgb[0] > strRgb[1] + 90.0,
                "image_texture Alpha Type=unassociated did not preserve straight RGB: rgb=(" +
                    std::to_string(strRgb[0]) + "," + std::to_string(strRgb[1]) + "," +
                    std::to_string(strRgb[2]) + ")");
    }

    // 21. Typed World Graph + Holdout + TransparentFilm + Object/Material Index + SceneTime/Frame
    {
        EnvironmentNode worldEnv = dag.art().environment();
        const auto bgNode = worldEnv.worldGraph.addNode({.type = "background_shader", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.05f, 0.90f, 0.15f}},
            {.socket = "Strength", .value = 1.0f},
        }});
        worldEnv.worldGraph.connect({.fromNode = bgNode, .output = "Background", .toNode = 0, .input = "Surface"});
        dag.art().setEnvironment(worldEnv);

        CyclesMaterialNode holdoutMat;
        const auto hold = holdoutMat.graph.addNode({.type = "holdout"});
        holdoutMat.graph.connect({.fromNode = hold, .output = "Holdout", .toNode = 0, .input = "Surface"});
        dag.modifyArt(box, dag.createArt(ArtPayload{std::move(holdoutMat)}));

        const auto holdHandle = hub.cmdDraw(DrawRequest{
            .width = kWidth, .height = kHeight, .dag = &dag, .items = {{.nodeId = box}},
            .rayTraceSamples = 8, .rayTraceMaxBounces = 4, .rayTraceDenoise = false,
            .cyclesConfig = stucanvas::graphics::CyclesRenderConfig{
                .transparentFilm = true,
                .sceneTime = 1.25f,
                .sceneFrame = 30.0f,
            },
        });
        const auto holdF32 = hub.readbackRgba32f(holdHandle);
        const std::size_t centerIdx = (static_cast<std::size_t>(kHeight / 2U) * kWidth + (kWidth / 2U)) * 4U;
        const std::size_t cornerIdx = 0U;
        require(holdF32[centerIdx + 3U] < 0.05f && holdF32[cornerIdx + 1U] >= 0.0f,
                "holdout with transparentFilm did not produce transparent center alpha");

        // Restore studio environment and verify object_info Material Index + Random
        dag.art().setEnvironment(EnvironmentNode{});
        CyclesMaterialNode objInfoMat;
        objInfoMat.materialPassId = 7;
        const auto oi = objInfoMat.graph.addNode({.type = "object_info"});
        const auto mul = objInfoMat.graph.addNode({.type = "math", .inputs = {
            {.socket = "math_type", .value = std::string("multiply")},
            {.socket = "Value2", .value = 0.1f},
        }});
        const auto emOi = objInfoMat.graph.addNode({.type = "emission", .inputs = {{.socket = "Strength", .value = 1.0f}}});
        objInfoMat.graph.connect({.fromNode = oi, .output = "Material Index", .toNode = mul, .input = "Value1"});
        objInfoMat.graph.connect({.fromNode = mul, .output = "Value", .toNode = emOi, .input = "Color"});
        objInfoMat.graph.connect({.fromNode = emOi, .output = "Emission", .toNode = 0, .input = "Surface"});
        dag.modifyArt(box, dag.createArt(ArtPayload{std::move(objInfoMat)}));
        const auto oiHandle = hub.cmdDraw(DrawRequest{
            .width = kWidth, .height = kHeight, .dag = &dag,
            .items = {{.nodeId = box, .objectRandomId = 0.5f}},
            .rayTraceSamples = 8, .rayTraceMaxBounces = 4, .rayTraceDenoise = false,
        });
        const auto oiF32 = hub.readbackRgba32f(oiHandle);
        require(std::abs(oiF32[centerIdx] - 0.7f) < 0.05f,
                "object_info Material Index did not match materialPassId=7");
    }

    // 22. Mesh3D Fine-Grained Vertex Colors + Named Attribute + DrawItem::overrideMaterialId
    {
        auto fineSphere = dag.createSphereMesh3({.radius = 0.85, .circularSegments = 32});
        dag.paintMeshRegionVertexColors(
            fineSphere,
            stucanvas::geometry::MeshRegionSelector{
                .kind = stucanvas::geometry::MeshRegionKind::HalfSpace,
                .center = {0.0, 0.0, 0.0},
                .planeNormal = {0.0, 1.0, 0.0},
            },
            {0.95f, 0.05f, 0.05f, 1.0f});
        dag.paintMeshRegionVertexColors(
            fineSphere,
            stucanvas::geometry::MeshRegionSelector{
                .kind = stucanvas::geometry::MeshRegionKind::HalfSpace,
                .center = {0.0, 0.0, 0.0},
                .planeNormal = {0.0, -1.0, 0.0},
            },
            {0.05f, 0.05f, 0.95f, 1.0f});

        CyclesMaterialNode vcMat;
        const auto vc = vcMat.graph.addNode({.type = "vertex_color"});
        const auto vcEm = vcMat.graph.addNode({.type = "emission", .inputs = {{.socket = "Strength", .value = 1.0f}}});
        vcMat.graph.connect({.fromNode = vc, .output = "Color", .toNode = vcEm, .input = "Color"});
        vcMat.graph.connect({.fromNode = vcEm, .output = "Emission", .toNode = 0, .input = "Surface"});
        dag.modifyArt(fineSphere, dag.createArt(ArtPayload{std::move(vcMat)}));

        const auto vcHandle = hub.cmdDraw(DrawRequest{
            .width = kWidth, .height = kHeight, .dag = &dag,
            .items = {{.nodeId = fineSphere}},
            .camera = {.eye = {.x = 0.0, .y = 0.0, .z = 3.0}},
            .rayTraceSamples = 8, .rayTraceMaxBounces = 4, .rayTraceDenoise = false,
        });
        const auto vcF32 = hub.readbackRgba32f(vcHandle);
        const std::size_t topIdx = (static_cast<std::size_t>(kHeight / 3U) * kWidth + (kWidth / 2U)) * 4U;
        const std::size_t botIdx = (static_cast<std::size_t>(2U * kHeight / 3U) * kWidth + (kWidth / 2U)) * 4U;
        require(vcF32[topIdx + 0U] > vcF32[topIdx + 2U] + 0.4f &&
                vcF32[botIdx + 2U] > vcF32[botIdx + 0U] + 0.4f,
                "vertex_color did not shade top red vs bottom blue on Mesh3D");

        // Named scalar attribute via writeMeshRegionAttribute
        dag.writeMeshRegionAttribute(
            fineSphere,
            stucanvas::geometry::MeshRegionSelector{
                .kind = stucanvas::geometry::MeshRegionKind::HalfSpace,
                .center = {0.0, 0.0, 0.0},
                .planeNormal = {1.0, 0.0, 0.0},
            },
            "heat_mask", 0.9f, 0.1f);
        CyclesMaterialNode attrMat;
        const auto at = attrMat.graph.addNode({.type = "attribute", .inputs = {{.socket = "Attribute", .value = std::string("heat_mask")}}});
        const auto atEm = attrMat.graph.addNode({.type = "emission", .inputs = {{.socket = "Strength", .value = 1.0f}}});
        attrMat.graph.connect({.fromNode = at, .output = "Fac", .toNode = atEm, .input = "Color"});
        attrMat.graph.connect({.fromNode = atEm, .output = "Emission", .toNode = 0, .input = "Surface"});
        const auto attrArtId = dag.createArt(ArtPayload{std::move(attrMat)});
        const auto attrHandle = hub.cmdDraw(DrawRequest{
            .width = kWidth, .height = kHeight, .dag = &dag,
            .items = {{.nodeId = fineSphere, .overrideMaterialId = attrArtId}},
            .camera = {.eye = {.x = 0.0, .y = 0.0, .z = 3.0}},
            .rayTraceSamples = 8, .rayTraceMaxBounces = 4, .rayTraceDenoise = false,
        });
        const auto attrF32 = hub.readbackRgba32f(attrHandle);
        const std::size_t rightIdx = (static_cast<std::size_t>(kHeight / 2U) * kWidth + (2U * kWidth / 3U)) * 4U;
        const std::size_t leftIdx = (static_cast<std::size_t>(kHeight / 2U) * kWidth + (kWidth / 3U)) * 4U;
        require(attrF32[rightIdx] > attrF32[leftIdx] + 0.4f,
                "named Mesh attribute 'heat_mask' + overrideMaterialId did not shade right brighter than left");
    }

    // 23. MeshRegionSelector fine-grained modeling (HalfSpace Inflate & NormalCone ExtrudeFaces)
    {
        const auto baseSphere = dag.createSphereMesh3({.radius = 1.0, .circularSegments = 24});
        const auto topInflated = dag.createInflateMesh3({
            .meshNode = baseSphere,
            .distanceMeters = 0.35,
            .region = stucanvas::geometry::MeshRegionSelector{
                .kind = stucanvas::geometry::MeshRegionKind::HalfSpace,
                .center = {0.0, 0.2, 0.0},
                .planeNormal = {0.0, 1.0, 0.0},
            },
        });
        dag.evaluate();
        const auto& baseM = dag.assets().mesh3(dag.node(baseSphere).output);
        const auto& infM = dag.assets().mesh3(dag.node(topInflated).output);
        const double* bp = dag.assets().mesh3Positions(baseM);
        const double* ip = dag.assets().mesh3Positions(infM);
        require(baseM.positionCount == infM.positionCount, "region inflate changed vertex count");
        double maxTopDeltaSq = 0.0;
        double maxBotDeltaSq = 0.0;
        for (std::uint32_t v = 0; v < baseM.positionCount; ++v) {
            const double dx = ip[v * 3U + 0U] - bp[v * 3U + 0U];
            const double dy = ip[v * 3U + 1U] - bp[v * 3U + 1U];
            const double dz = ip[v * 3U + 2U] - bp[v * 3U + 2U];
            const double d2 = dx * dx + dy * dy + dz * dz;
            if (bp[v * 3U + 1U] > 0.3) maxTopDeltaSq = std::max(maxTopDeltaSq, d2);
            if (bp[v * 3U + 1U] < 0.0) maxBotDeltaSq = std::max(maxBotDeltaSq, d2);
        }
        require(maxTopDeltaSq > 0.25 * 0.25 && maxBotDeltaSq < 1e-18,
                "HalfSpace region inflate did not isolate top region from bottom");

        const auto cube = dag.createBoxMesh3({.size = {.x = 1.0, .y = 1.0, .z = 1.0}, .centered = true});
        const auto topExtruded = dag.createExtrudeFacesMesh3({
            .meshNode = cube,
            .distanceMeters = 0.5,
            .scaleFactor = 1.0,
            .region = stucanvas::geometry::MeshRegionSelector{
                .kind = stucanvas::geometry::MeshRegionKind::NormalCone,
                .planeNormal = {0.0, 1.0, 0.0},
                .minNormalDot = 0.8,
            },
        });
        dag.evaluate();
        const auto& extM = dag.assets().mesh3(dag.node(topExtruded).output);
        const double* ep = dag.assets().mesh3Positions(extM);
        double minY = 1e9, maxY = -1e9;
        for (std::uint32_t v = 0; v < extM.positionCount; ++v) {
            minY = std::min(minY, ep[v * 3U + 1U]);
            maxY = std::max(maxY, ep[v * 3U + 1U]);
        }
        require(maxY > 0.95 && std::abs(minY - (-0.5)) < 1e-6,
                "NormalCone region extrude did not extrude only +Y faces");
    }
}

void verifyVolume(const GraphicsHubConfig& cfg) {
    GraphicsHub hub(cfg);
    GeoArtDag dag;
    constexpr std::uint32_t size = 8;
    const auto grid = dag.createVolumeGrid3({.width = size, .height = size, .depth = size,
        .density = std::vector<float>(size * size * size, 0.6f),
        .temperature = std::vector<float>(size * size * size, 1200.0f),
        .flame = std::vector<float>(size * size * size, 1.0f)});
    auto material = makeCyclesNativeFire();
    material.emissionStrength = 6.0f;
    material.emissionColor = {1.0f, 0.01f, 0.01f};
    material.blackbodyIntensity = 0.0f;
    dag.modifyArt(grid, ArtPayload{material});
    const auto emitting = meanCenterRgb(render(hub, dag, grid, "19-volume-fire-on"));
    material.emissionStrength = 0.0f;
    dag.modifyArt(grid, ArtPayload{material});
    const auto unlit = meanCenterRgb(render(hub, dag, grid, "20-volume-fire-off"));
    require(emitting[0] > unlit[0] + 35.0, "native Cycles volume did not use the flame channel");
}

void expectRejected(const GraphicsHubConfig& cfg, CyclesMaterialNode material, std::string_view label) {
    GraphicsHub hub(cfg);
    GeoArtDag dag;
    const auto box = addBox(dag);

    try {
        dag.modifyArt(box, ArtPayload{std::move(material)});
        static_cast<void>(render(hub, dag, box));
    } catch (const std::exception& e) {
        const std::string_view message(e.what());
        if (!message.contains("shader graph") && !message.contains("ShaderGraph")) {
            throw std::runtime_error(std::string(label) + ": unexpected failure: " + e.what());
        }
        dag.modifyArt(box, ArtPayload{emissionMaterial(kRed)});
        const auto red = meanCenterRgb(render(hub, dag, box));
        require(red[0] > red[2] + 55.0, "valid graph failed after rejecting an invalid graph");
        return;
    }
    throw std::runtime_error(std::string(label) + ": invalid graph was accepted");
}

std::atomic<int> hungWorkerPid{0};
static_assert(decltype(hungWorkerPid)::is_always_lock_free);

void recordWorkerPid(int, siginfo_t* info, void*) {
    hungWorkerPid.store(info->si_pid, std::memory_order_relaxed);
}

void verifyIpc(const char* workerPath) {
    using namespace std::chrono_literals;
    const auto clock = std::chrono::steady_clock::now;
    GraphicsHubConfig cfg{.enableValidation = true, .cyclesWorkerPath = workerPath, .cyclesReplyTimeoutMs = 450U};
    GeoArtDag dag;
    const auto box = addBox(dag);
    dag.modifyArt(box, ArtPayload{emissionMaterial(kRed)});
    const auto enqueue = [&](GraphicsHub& hub, std::uint32_t samples) {
        return hub.cmdDraw(DrawRequest{.width = kWidth, .height = kHeight, .dag = &dag,
            .items = {{.nodeId = box}}, .rayTraceSamples = samples});
    };
    const auto expectFailure = [&](GraphicsHub& hub, std::uint32_t samples, std::string_view reason) {
        const auto image = enqueue(hub, samples);
        try {
            static_cast<void>(hub.readbackRgba(image));
        } catch (const std::runtime_error& error) {
            require(std::string_view(error.what()).contains(reason), error.what());
            return;
        }
        throw std::runtime_error("expected Cycles IPC failure");
    };
    {
        GraphicsHub hub(cfg);
        const auto start = clock();
        expectFailure(hub, 2U, "timed out");
        require(clock() - start < 2s, "partial replies extended the overall Cycles deadline");
        expectFailure(hub, 3U, "GPU unavailable");
        expectFailure(hub, 4U, "CPU fallback is disabled");
    }

    struct sigaction action{};
    action.sa_sigaction = recordWorkerPid;
    action.sa_flags = SA_SIGINFO;
    ::sigemptyset(&action.sa_mask);
    require(::sigaction(SIGUSR1, &action, nullptr) == 0, "could not install worker test notification");
    cfg.cyclesReplyTimeoutMs = 0U;
    {
        GraphicsHub hub(cfg);
        const auto image = enqueue(hub, 1U);
        hub.submitAndReclaim();
        const auto deadline = clock() + 3s;
        while (hungWorkerPid.load(std::memory_order_relaxed) == 0 && clock() < deadline) {
            std::this_thread::sleep_for(5ms);
        }
        require(hungWorkerPid.load(std::memory_order_relaxed) > 0, "IPC fixture never received the render request");
    }
    int status{};
    require(::waitpid(hungWorkerPid.load(std::memory_order_relaxed), &status, WNOHANG) == -1 && errno == ECHILD,
        "hung Cycles worker was not reaped by Hub teardown");
    for (int i = 0; i < 10; ++i) {
        GraphicsHub hub(cfg);
    }
}

} // namespace

int main(int argc, char** argv) {
    try {
        if (argc == 3 && std::string_view(argv[1]) == "--ipc-test") {
            verifyIpc(argv[2]);
            return 0;
        }
        GraphicsHubConfig cfg{.enableValidation = true, .cyclesReplyTimeoutMs = 30000U};
        if (argc == 3 && std::string_view(argv[1]) == "--export-png") {
            exportDir = argv[2];
            require(!exportDir.empty(), "--export-png requires an output directory");
            std::filesystem::create_directories(exportDir);
        } else if (argc == 2) {
            cfg.cyclesWorkerPath = argv[1];
        } else {
            require(argc == 1, "usage: stucanvas_cycles_native_art_tests [worker-path | --export-png DIR]");
        }
        verifyAppearance(cfg);
        verifyVolume(cfg);
        expectRejected(cfg, unknownNodeMaterial(), "unknown shader node");
        auto osl = emissionMaterial(kRed);
        osl.graph.nodes.front() = CyclesShaderNode{.type = "osl"};
        expectRejected(cfg, std::move(osl), "OSL cannot fall back to CPU");
        expectRejected(cfg, cyclicMaterial(), "cyclic shader graph");
        auto invalidValue = emissionMaterial(kRed);
        invalidValue.graph.setInput(1U, "Strength", std::string("1.0"));
        expectRejected(cfg, std::move(invalidValue), "string sent to a float socket");
        std::cout << "Cycles native shader graph tests passed\n";
    } catch (const std::exception& e) {
        std::cerr << "Cycles native shader graph tests failed: " << e.what() << '\n';
        return 1;
    }
    return 0;
}
