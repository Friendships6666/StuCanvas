#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

import stucanvas;

namespace {

using namespace stucanvas::art;
using stucanvas::geometry::Axis3;
using stucanvas::geometry::GeoArtDag;
using stucanvas::graphics::DrawItem;
using stucanvas::graphics::DrawRequest;
using stucanvas::graphics::GraphicsHub;
using stucanvas::graphics::GraphicsHubConfig;
using stucanvas::graphics::Mat4dColMajor;
using stucanvas::graphics::Vec3d;

constexpr std::uint32_t kWidth = 64;
constexpr std::uint32_t kHeight = 64;
constexpr std::uint32_t kSamples = 8;
constexpr std::uint32_t kMaxBounces = 6;

void require(bool condition, std::string_view message) {
    if (!condition) {
        throw std::runtime_error(std::string(message));
    }
}

Mat4dColMajor translate(double x, double y, double z) noexcept {
    auto m = Mat4dColMajor::identity();
    m.cols[12] = x;
    m.cols[13] = y;
    m.cols[14] = z;
    return m;
}

void setBlackEnvironment(GeoArtDag& dag) {
    dag.art().setEnvironment(EnvironmentNode{
        .skyColor = {0.0f, 0.0f, 0.0f},
        .skyAlpha = 0.0f,
        .horizonColor = {0.0f, 0.0f, 0.0f},
        .groundColor = {0.0f, 0.0f, 0.0f},
        .ambientColor = {0.0f, 0.0f, 0.0f},
        .iblIntensity = 0.0f,
    });
}

std::vector<std::uint8_t> renderItems(GraphicsHub& hub,
                                      const GeoArtDag& dag,
                                      std::vector<DrawItem> items,
                                      Vec3d eye = {0.0, 0.0, 3.0},
                                      Vec3d target = {0.0, 0.0, 0.0},
                                      std::uint32_t samples = kSamples) {
    const auto image = hub.cmdDraw(DrawRequest{
        .width = kWidth,
        .height = kHeight,
        .dag = &dag,
        .items = std::move(items),
        .camera = {.eye = eye, .target = target},
        .clearColor = {0.0f, 0.0f, 0.0f, 1.0f},
        .rayTraceSamples = samples,
        .rayTraceMaxBounces = kMaxBounces,
        .rayTraceDenoise = false,
    });
    auto pixels = hub.readbackRgba(image);
    require(pixels.size() == static_cast<std::size_t>(kWidth) * kHeight * 4U,
            "unexpected image size from Cycles readback");
    return pixels;
}

std::vector<std::uint8_t> renderSingle(GraphicsHub& hub,
                                       const GeoArtDag& dag,
                                       std::uint32_t nodeId,
                                       Mat4dColMajor xform = Mat4dColMajor::identity(),
                                       Vec3d eye = {0.0, 0.0, 3.0}) {
    return renderItems(hub, dag, {{.nodeId = nodeId, .modelMatrixColMajor = xform}}, eye);
}

std::array<double, 3> meanRectRgb(const std::vector<std::uint8_t>& pixels,
                                  std::uint32_t x0,
                                  std::uint32_t y0,
                                  std::uint32_t x1,
                                  std::uint32_t y1) {
    std::array<double, 3> rgb{};
    std::size_t count = 0;
    for (std::uint32_t y = y0; y < y1; ++y) {
        for (std::uint32_t x = x0; x < x1; ++x) {
            const auto p = (static_cast<std::size_t>(y) * kWidth + x) * 4U;
            rgb[0] += pixels[p + 0U];
            rgb[1] += pixels[p + 1U];
            rgb[2] += pixels[p + 2U];
            ++count;
        }
    }
    require(count > 0, "empty sample rectangle");
    for (double& c : rgb) {
        c /= static_cast<double>(count);
    }
    return rgb;
}

std::array<double, 3> meanCenterRgb(const std::vector<std::uint8_t>& pixels) {
    return meanRectRgb(pixels, 26U, 26U, 38U, 38U);
}

std::array<double, 3> meanRingRgb(const std::vector<std::uint8_t>& pixels,
                                  double rMin,
                                  double rMax) {
    std::array<double, 3> rgb{};
    std::size_t count = 0;
    const double cx = (static_cast<double>(kWidth) - 1.0) * 0.5;
    const double cy = (static_cast<double>(kHeight) - 1.0) * 0.5;
    for (std::uint32_t y = 0; y < kHeight; ++y) {
        for (std::uint32_t x = 0; x < kWidth; ++x) {
            const double dx = static_cast<double>(x) - cx;
            const double dy = static_cast<double>(y) - cy;
            const double r = std::sqrt(dx * dx + dy * dy);
            if (r >= rMin && r <= rMax) {
                const auto p = (static_cast<std::size_t>(y) * kWidth + x) * 4U;
                rgb[0] += pixels[p + 0U];
                rgb[1] += pixels[p + 1U];
                rgb[2] += pixels[p + 2U];
                ++count;
            }
        }
    }
    require(count > 0, "empty sample ring");
    for (double& c : rgb) {
        c /= static_cast<double>(count);
    }
    return rgb;
}

double luminance(const std::array<double, 3>& rgb) noexcept {
    return 0.2126 * rgb[0] + 0.7152 * rgb[1] + 0.0722 * rgb[2];
}

double meanAbsDiffRect(const std::vector<std::uint8_t>& a,
                       const std::vector<std::uint8_t>& b,
                       std::uint32_t x0,
                       std::uint32_t y0,
                       std::uint32_t x1,
                       std::uint32_t y1) {
    double sum = 0.0;
    std::size_t count = 0;
    for (std::uint32_t y = y0; y < y1; ++y) {
        for (std::uint32_t x = x0; x < x1; ++x) {
            const auto p = (static_cast<std::size_t>(y) * kWidth + x) * 4U;
            for (std::size_t c = 0; c < 3U; ++c) {
                sum += std::abs(static_cast<double>(a[p + c]) - static_cast<double>(b[p + c]));
                ++count;
            }
        }
    }
    return count > 0 ? sum / static_cast<double>(count) : 0.0;
}

double rectLuminanceStdDev(const std::vector<std::uint8_t>& pixels,
                           std::uint32_t x0,
                           std::uint32_t y0,
                           std::uint32_t x1,
                           std::uint32_t y1) {
    std::vector<double> lums;
    lums.reserve(static_cast<std::size_t>(x1 - x0) * (y1 - y0));
    double mean = 0.0;
    for (std::uint32_t y = y0; y < y1; ++y) {
        for (std::uint32_t x = x0; x < x1; ++x) {
            const auto p = (static_cast<std::size_t>(y) * kWidth + x) * 4U;
            const double l = 0.2126 * pixels[p + 0U] + 0.7152 * pixels[p + 1U] + 0.0722 * pixels[p + 2U];
            lums.push_back(l);
            mean += l;
        }
    }
    mean /= static_cast<double>(lums.size());
    double var = 0.0;
    for (double l : lums) {
        const double d = l - mean;
        var += d * d;
    }
    return std::sqrt(var / static_cast<double>(lums.size()));
}

double rectChannelSpan(const std::vector<std::uint8_t>& pixels,
                       std::uint32_t x0,
                       std::uint32_t y0,
                       std::uint32_t x1,
                       std::uint32_t y1) {
    double maxSpan = 0.0;
    for (std::size_t c = 0; c < 3U; ++c) {
        std::uint8_t lo = 255;
        std::uint8_t hi = 0;
        for (std::uint32_t y = y0; y < y1; ++y) {
            for (std::uint32_t x = x0; x < x1; ++x) {
                const auto v = pixels[(static_cast<std::size_t>(y) * kWidth + x) * 4U + c];
                lo = std::min(lo, v);
                hi = std::max(hi, v);
            }
        }
        maxSpan = std::max(maxSpan, static_cast<double>(hi - lo));
    }
    return maxSpan;
}

template<class Fn>
std::uint32_t makeMat(GeoArtDag& dag, Fn&& fn) {
    CyclesMaterialNode mat;
    fn(mat);
    return dag.createArt(ArtPayload{std::move(mat)});
}

std::uint32_t makeEmissionMat(GeoArtDag& dag, std::array<float, 3> color, float strength = 1.0f) {
    return makeMat(dag, [&](CyclesMaterialNode& mat) {
        const auto em = mat.graph.addNode({.type = "emission", .inputs = {
            {.socket = "Color", .value = color},
            {.socket = "Strength", .value = strength},
        }});
        mat.graph.connect({.fromNode = em, .output = "Emission", .toNode = 0, .input = "Surface"});
    });
}

// ============================================================================
// Part 1: BSDFs & Closures
// ============================================================================

void testDiffuseBsdf(GraphicsHub& hub) {
    GeoArtDag dag;
    setBlackEnvironment(dag);
    dag.art().addLight(LightNode{
        .kind = LightKind::Directional,
        .direction = {0.5, -0.3, -1.0},
        .color = {1.0f, 1.0f, 1.0f},
        .intensity = 150000.0,
    });
    const auto sphere = dag.createSphereMesh3({.radius = 0.9, .circularSegments = 32});

    const auto redId = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto bsdf = m.graph.addNode({.type = "diffuse_bsdf", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.9f, 0.05f, 0.05f}},
            {.socket = "Roughness", .value = 0.0f},
        }});
        m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
    });
    const auto blueId = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto bsdf = m.graph.addNode({.type = "diffuse_bsdf", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.05f, 0.05f, 0.9f}},
            {.socket = "Roughness", .value = 0.0f},
        }});
        m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
    });
    const auto roughId = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto bsdf = m.graph.addNode({.type = "diffuse_bsdf", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.9f, 0.05f, 0.05f}},
            {.socket = "Roughness", .value = 1.0f},
        }});
        m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
    });

    dag.modifyArt(sphere, redId);
    const auto redPx = renderSingle(hub, dag, sphere);
    const auto redRgb = meanCenterRgb(redPx);
    require(redRgb[0] > redRgb[2] + 40.0, "diffuse_bsdf red base color did not reflect red");

    dag.modifyArt(sphere, blueId);
    const auto blueRgb = meanCenterRgb(renderSingle(hub, dag, sphere));
    require(blueRgb[2] > blueRgb[0] + 40.0, "diffuse_bsdf blue base color did not reflect blue");

    dag.modifyArt(sphere, roughId);
    const auto roughPx = renderSingle(hub, dag, sphere);
    const double roughDiff = meanAbsDiffRect(redPx, roughPx, 18U, 18U, 46U, 46U);
    require(roughDiff > 2.0, "diffuse_bsdf roughness=0.0 vs 1.0 produced no shading difference");
}

void testGlossyAndMetallicBsdf(GraphicsHub& hub) {
    GeoArtDag dag;
    setBlackEnvironment(dag);

    const auto mirrorBox = dag.createBoxMesh3({.size = {.x = 1.6, .y = 1.6, .z = 0.4}, .centered = true});
    const auto reflector = dag.createBoxMesh3({.size = {.x = 1.6, .y = 1.6, .z = 0.2}, .centered = true});
    dag.modifyArt(reflector, makeEmissionMat(dag, {0.1f, 0.95f, 0.1f}, 3.0f));

    const auto sharpGlossy = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto bsdf = m.graph.addNode({.type = "glossy_bsdf", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{1.0f, 1.0f, 1.0f}},
            {.socket = "Roughness", .value = 0.01f},
        }});
        m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
    });
    const auto roughGlossy = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto bsdf = m.graph.addNode({.type = "glossy_bsdf", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{1.0f, 1.0f, 1.0f}},
            {.socket = "Roughness", .value = 0.85f},
        }});
        m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
    });

    auto renderPair = [&](std::uint32_t matId) {
        dag.modifyArt(mirrorBox, matId);
        return meanCenterRgb(renderItems(hub, dag, {
            {.nodeId = mirrorBox, .modelMatrixColMajor = translate(0.0, 0.0, 0.0)},
            {.nodeId = reflector, .modelMatrixColMajor = translate(0.0, 0.0, 4.5)},
        }));
    };

    const auto sharpRgb = renderPair(sharpGlossy);
    const auto roughRgb = renderPair(roughGlossy);
    require(sharpRgb[1] > sharpRgb[0] + 60.0 && sharpRgb[1] > roughRgb[1] + 40.0,
            "glossy_bsdf sharp specular vs rough blur did not behave as expected");

    // metallic_bsdf: white reflector behind camera, colored metal reflection
    dag.modifyArt(reflector, makeEmissionMat(dag, {1.0f, 1.0f, 1.0f}, 3.0f));
    const auto redMetal = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto bsdf = m.graph.addNode({.type = "metallic_bsdf", .inputs = {
            {.socket = "Base Color", .value = std::array<float, 3>{0.95f, 0.08f, 0.05f}},
            {.socket = "Edge Tint", .value = std::array<float, 3>{0.95f, 0.15f, 0.1f}},
            {.socket = "Roughness", .value = 0.05f},
        }});
        m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
    });
    const auto blueMetal = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto bsdf = m.graph.addNode({.type = "metallic_bsdf", .inputs = {
            {.socket = "Base Color", .value = std::array<float, 3>{0.05f, 0.08f, 0.95f}},
            {.socket = "Edge Tint", .value = std::array<float, 3>{0.1f, 0.15f, 0.95f}},
            {.socket = "Roughness", .value = 0.05f},
        }});
        m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
    });
    const auto redMetalRgb = renderPair(redMetal);
    const auto blueMetalRgb = renderPair(blueMetal);
    require(redMetalRgb[0] > redMetalRgb[2] + 45.0, "metallic_bsdf red base color failed");
    require(blueMetalRgb[2] > blueMetalRgb[0] + 45.0, "metallic_bsdf blue base color failed");
}

void testGlassAndRefractionBsdf(GraphicsHub& hub) {
    GeoArtDag dag;
    setBlackEnvironment(dag);

    const auto frontBox = dag.createBoxMesh3({.size = {.x = 1.4, .y = 1.4, .z = 0.6}, .centered = true});
    const auto sphere = dag.createSphereMesh3({.radius = 0.85, .circularSegments = 32});
    const auto target = dag.createBoxMesh3({.size = {.x = 4.0, .y = 4.0, .z = 0.2}, .centered = true});

    // Green emissive target behind glass_bsdf box
    dag.modifyArt(target, makeEmissionMat(dag, {0.05f, 0.95f, 0.05f}, 2.5f));
    const auto clearGlass = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto bsdf = m.graph.addNode({.type = "glass_bsdf", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{1.0f, 1.0f, 1.0f}},
            {.socket = "Roughness", .value = 0.0f},
            {.socket = "IOR", .value = 1.5f},
        }});
        m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
    });
    dag.modifyArt(frontBox, clearGlass);
    const auto glassGreen = meanCenterRgb(renderItems(hub, dag, {
        {.nodeId = frontBox, .modelMatrixColMajor = translate(0.0, 0.0, 0.0)},
        {.nodeId = target, .modelMatrixColMajor = translate(0.0, 0.0, -2.0)},
    }));
    require(glassGreen[1] > glassGreen[0] + 50.0 && glassGreen[1] > glassGreen[2] + 50.0,
            "glass_bsdf did not transmit the green target behind it");

    // Checkerboard emissive target behind refraction_bsdf sphere: IOR 1.0 vs 1.5
    const auto checkerTarget = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto tc = m.graph.addNode({.type = "texture_coordinate"});
        const auto chk = m.graph.addNode({.type = "checker_texture", .inputs = {
            {.socket = "Color1", .value = std::array<float, 3>{0.95f, 0.05f, 0.05f}},
            {.socket = "Color2", .value = std::array<float, 3>{0.05f, 0.05f, 0.95f}},
            {.socket = "scale", .value = 6.0f},
        }});
        const auto em = m.graph.addNode({.type = "emission", .inputs = {{.socket = "Strength", .value = 2.0f}}});
        m.graph.connect({.fromNode = tc, .output = "Generated", .toNode = chk, .input = "Vector"});
        m.graph.connect({.fromNode = chk, .output = "Color", .toNode = em, .input = "Color"});
        m.graph.connect({.fromNode = em, .output = "Emission", .toNode = 0, .input = "Surface"});
    });
    dag.modifyArt(target, checkerTarget);

    auto makeRefraction = [&](float ior) {
        return makeMat(dag, [ior](CyclesMaterialNode& m) {
            const auto bsdf = m.graph.addNode({.type = "refraction_bsdf", .inputs = {
                {.socket = "Color", .value = std::array<float, 3>{1.0f, 1.0f, 1.0f}},
                {.socket = "Roughness", .value = 0.0f},
                {.socket = "IOR", .value = ior},
            }});
            m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
        });
    };

    dag.modifyArt(sphere, makeRefraction(1.0f));
    const auto ior10 = renderItems(hub, dag, {
        {.nodeId = sphere, .modelMatrixColMajor = translate(0.0, 0.0, 0.0)},
        {.nodeId = target, .modelMatrixColMajor = translate(0.0, 0.0, -2.0)},
    });
    dag.modifyArt(sphere, makeRefraction(1.5f));
    const auto ior15 = renderItems(hub, dag, {
        {.nodeId = sphere, .modelMatrixColMajor = translate(0.0, 0.0, 0.0)},
        {.nodeId = target, .modelMatrixColMajor = translate(0.0, 0.0, -2.0)},
    });
    const double refractDiff = meanAbsDiffRect(ior10, ior15, 20U, 20U, 44U, 44U);
    require(refractDiff > 15.0, "refraction_bsdf IOR 1.0 vs 1.5 did not bend rays differently");
}

void testToonSheenTranslucentTransparentSss(GraphicsHub& hub) {
    GeoArtDag dag;
    setBlackEnvironment(dag);
    dag.art().addLight(LightNode{
        .kind = LightKind::Directional,
        .direction = {0.4, -0.3, -1.0},
        .color = {1.0f, 1.0f, 1.0f},
        .intensity = 180000.0,
    });
    const auto sphere = dag.createSphereMesh3({.radius = 0.9, .circularSegments = 32});

    // toon_bsdf: diffuse vs glossy component
    const auto toonDiffuse = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto bsdf = m.graph.addNode({.type = "toon_bsdf", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.9f, 0.2f, 0.1f}},
            {.socket = "Component", .value = std::string("diffuse")},
            {.socket = "Size", .value = 0.55f},
            {.socket = "Smooth", .value = 0.0f},
        }});
        m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
    });
    const auto toonGlossy = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto bsdf = m.graph.addNode({.type = "toon_bsdf", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.9f, 0.2f, 0.1f}},
            {.socket = "Component", .value = std::string("glossy")},
            {.socket = "Size", .value = 0.2f},
            {.socket = "Smooth", .value = 0.0f},
        }});
        m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
    });
    dag.modifyArt(sphere, toonDiffuse);
    const auto toonDiffPx = renderSingle(hub, dag, sphere);
    require(meanCenterRgb(toonDiffPx)[0] > 40.0, "toon_bsdf diffuse component did not shade lit sphere");
    dag.modifyArt(sphere, toonGlossy);
    const auto toonGlossPx = renderSingle(hub, dag, sphere);
    require(meanAbsDiffRect(toonDiffPx, toonGlossPx, 18U, 18U, 46U, 46U) > 10.0,
            "toon_bsdf diffuse vs glossy components produced identical shading");

    // sheen_bsdf: grazing rim > center
    const auto sheenMat = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto bsdf = m.graph.addNode({.type = "sheen_bsdf", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.95f, 0.2f, 0.2f}},
            {.socket = "Roughness", .value = 0.45f},
            {.socket = "Distribution", .value = std::string("microfiber")},
        }});
        m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
    });
    dag.modifyArt(sphere, sheenMat);
    const auto sheenPx = renderSingle(hub, dag, sphere);
    const auto sheenCenter = meanCenterRgb(sheenPx);
    const auto sheenRim = meanRingRgb(sheenPx, 17.0, 21.0);
    require(sheenRim[0] > sheenCenter[0] + 5.0,
            "sheen_bsdf did not exhibit stronger grazing rim response than center");

    // translucent_bsdf & subsurface_scattering on thin geometry with back-light
    dag.art().clearLights();
    const auto thinBox = dag.createBoxMesh3({.size = {.x = 1.6, .y = 1.6, .z = 0.06}, .centered = true});
    const auto backPanel = dag.createBoxMesh3({.size = {.x = 3.0, .y = 3.0, .z = 0.2}, .centered = true});
    dag.modifyArt(backPanel, makeEmissionMat(dag, {0.1f, 0.95f, 0.1f}, 6.0f));

    const auto opaqueDiffuse = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto bsdf = m.graph.addNode({.type = "diffuse_bsdf", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{1.0f, 1.0f, 1.0f}},
        }});
        m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
    });
    const auto translucentMat = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto bsdf = m.graph.addNode({.type = "translucent_bsdf", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{1.0f, 1.0f, 1.0f}},
        }});
        m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
    });
    auto renderBacklit = [&](std::uint32_t matId) {
        dag.modifyArt(thinBox, matId);
        return meanCenterRgb(renderItems(hub, dag, {
            {.nodeId = thinBox, .modelMatrixColMajor = translate(0.0, 0.0, 0.0)},
            {.nodeId = backPanel, .modelMatrixColMajor = translate(0.0, 0.0, -1.5)},
        }));
    };
    const auto opaqueBack = renderBacklit(opaqueDiffuse);
    const auto translucentBack = renderBacklit(translucentMat);
    require(luminance(opaqueBack) < 5.0 && translucentBack[1] > opaqueBack[1] + 25.0,
            "translucent_bsdf did not transmit back-lit green light");

    // standalone subsurface_scattering on thin geometry
    dag.modifyArt(backPanel, makeEmissionMat(dag, {1.0f, 1.0f, 1.0f}, 8.0f));
    const auto sssMat = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto sss = m.graph.addNode({.type = "subsurface_scattering", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.95f, 0.85f, 0.85f}},
            {.socket = "Scale", .value = 0.35f},
            {.socket = "Radius", .value = std::array<float, 3>{1.0f, 0.05f, 0.05f}},
        }});
        m.graph.connect({.fromNode = sss, .output = "BSSRDF", .toNode = 0, .input = "Surface"});
    });
    const auto sssRgb = renderBacklit(sssMat);
    require(sssRgb[0] > 20.0 && sssRgb[0] > sssRgb[2] + 10.0,
            "subsurface_scattering did not scatter reddish light through thin geometry");

    // transparent_bsdf: colored transmission letting white background show through
    const auto greenTransp = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto bsdf = m.graph.addNode({.type = "transparent_bsdf", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.05f, 0.95f, 0.05f}},
        }});
        m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
    });
    const auto redTransp = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto bsdf = m.graph.addNode({.type = "transparent_bsdf", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.95f, 0.05f, 0.05f}},
        }});
        m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
    });
    const auto transpG = renderBacklit(greenTransp);
    const auto transpR = renderBacklit(redTransp);
    require(transpG[1] > transpG[0] + 60.0 && transpR[0] > transpR[1] + 60.0,
            "transparent_bsdf did not tint transmitted background target");
}

void testPrincipledBsdfFeatures(GraphicsHub& hub) {
    GeoArtDag dag;
    setBlackEnvironment(dag);

    const auto sphere = dag.createSphereMesh3({.radius = 0.85, .circularSegments = 32});
    const auto thinBox = dag.createBoxMesh3({.size = {.x = 1.6, .y = 1.6, .z = 0.06}, .centered = true});
    const auto target = dag.createBoxMesh3({.size = {.x = 4.0, .y = 4.0, .z = 0.2}, .centered = true});

    // 1. Transmission + IOR (1.0 vs 1.5 over checker target)
    const auto checkerTarget = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto tc = m.graph.addNode({.type = "texture_coordinate"});
        const auto chk = m.graph.addNode({.type = "checker_texture", .inputs = {
            {.socket = "Color1", .value = std::array<float, 3>{0.95f, 0.1f, 0.1f}},
            {.socket = "Color2", .value = std::array<float, 3>{0.1f, 0.1f, 0.95f}},
            {.socket = "scale", .value = 6.0f},
        }});
        const auto em = m.graph.addNode({.type = "emission", .inputs = {{.socket = "Strength", .value = 2.0f}}});
        m.graph.connect({.fromNode = tc, .output = "Generated", .toNode = chk, .input = "Vector"});
        m.graph.connect({.fromNode = chk, .output = "Color", .toNode = em, .input = "Color"});
        m.graph.connect({.fromNode = em, .output = "Emission", .toNode = 0, .input = "Surface"});
    });
    dag.modifyArt(target, checkerTarget);

    auto makeTransmissive = [&](float ior) {
        return makeMat(dag, [ior](CyclesMaterialNode& m) {
            const auto bsdf = m.graph.addNode({.type = "principled_bsdf", .inputs = {
                {.socket = "Base Color", .value = std::array<float, 3>{1.0f, 1.0f, 1.0f}},
                {.socket = "Roughness", .value = 0.0f},
                {.socket = "Transmission Weight", .value = 1.0f},
                {.socket = "IOR", .value = ior},
            }});
            m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
        });
    };
    dag.modifyArt(sphere, makeTransmissive(1.0f));
    const auto pIor10 = renderItems(hub, dag, {
        {.nodeId = sphere}, {.nodeId = target, .modelMatrixColMajor = translate(0.0, 0.0, -2.0)},
    });
    dag.modifyArt(sphere, makeTransmissive(1.5f));
    const auto pIor15 = renderItems(hub, dag, {
        {.nodeId = sphere}, {.nodeId = target, .modelMatrixColMajor = translate(0.0, 0.0, -2.0)},
    });
    require(meanAbsDiffRect(pIor10, pIor15, 20U, 20U, 44U, 44U) > 15.0,
            "principled_bsdf Transmission/IOR 1.0 vs 1.5 failed");

    // 2. SSS on back-lit thin box
    dag.modifyArt(target, makeEmissionMat(dag, {1.0f, 1.0f, 1.0f}, 8.0f));
    const auto noSss = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto bsdf = m.graph.addNode({.type = "principled_bsdf", .inputs = {
            {.socket = "Base Color", .value = std::array<float, 3>{0.95f, 0.85f, 0.85f}},
            {.socket = "Subsurface Weight", .value = 0.0f},
        }});
        m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
    });
    const auto withSss = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto bsdf = m.graph.addNode({.type = "principled_bsdf", .inputs = {
            {.socket = "Base Color", .value = std::array<float, 3>{0.95f, 0.85f, 0.85f}},
            {.socket = "Subsurface Weight", .value = 1.0f},
            {.socket = "Subsurface Scale", .value = 0.35f},
            {.socket = "Subsurface Radius", .value = std::array<float, 3>{1.0f, 0.05f, 0.05f}},
        }});
        m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
    });
    dag.modifyArt(thinBox, noSss);
    const auto noSssRgb = meanCenterRgb(renderItems(hub, dag, {
        {.nodeId = thinBox}, {.nodeId = target, .modelMatrixColMajor = translate(0.0, 0.0, -1.5)},
    }));
    dag.modifyArt(thinBox, withSss);
    const auto withSssRgb = meanCenterRgb(renderItems(hub, dag, {
        {.nodeId = thinBox}, {.nodeId = target, .modelMatrixColMajor = translate(0.0, 0.0, -1.5)},
    }));
    require(withSssRgb[0] > noSssRgb[0] + 20.0, "principled_bsdf Subsurface Weight failed");

    // 3. Thin Film interference on dielectric surface reflecting white panel
    const auto reflector = dag.createBoxMesh3({.size = {.x = 3.0, .y = 3.0, .z = 0.2}, .centered = true});
    dag.modifyArt(reflector, makeEmissionMat(dag, {1.0f, 1.0f, 1.0f}, 2.0f));
    const auto flatBox = dag.createBoxMesh3({.size = {.x = 1.6, .y = 1.6, .z = 0.4}, .centered = true});
    auto makeThinFilm = [&](float thickness) {
        return makeMat(dag, [thickness](CyclesMaterialNode& m) {
            const auto bsdf = m.graph.addNode({.type = "principled_bsdf", .inputs = {
                {.socket = "Base Color", .value = std::array<float, 3>{0.0f, 0.0f, 0.0f}},
                {.socket = "Metallic", .value = 0.0f},
                {.socket = "Roughness", .value = 0.05f},
                {.socket = "Thin Film Thickness", .value = thickness},
                {.socket = "Thin Film IOR", .value = 2.0f},
            }});
            m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
        });
    };
    dag.modifyArt(flatBox, makeThinFilm(0.0f));
    const auto tf0 = meanCenterRgb(renderItems(hub, dag, {
        {.nodeId = flatBox}, {.nodeId = reflector, .modelMatrixColMajor = translate(0.0, 0.0, 4.5)},
    }));
    dag.modifyArt(flatBox, makeThinFilm(550.0f));
    const auto tf450 = meanCenterRgb(renderItems(hub, dag, {
        {.nodeId = flatBox}, {.nodeId = reflector, .modelMatrixColMajor = translate(0.0, 0.0, 4.5)},
    }));
    const double tfShift = std::abs(tf0[0] - tf450[0]) + std::abs(tf0[1] - tf450[1]) + std::abs(tf0[2] - tf450[2]);
    require(tfShift > 10.0, "principled_bsdf Thin Film Thickness did not shift reflected color");

    // 4. Clearcoat
    auto makeCoat = [&](float coatWeight) {
        return makeMat(dag, [coatWeight](CyclesMaterialNode& m) {
            const auto bsdf = m.graph.addNode({.type = "principled_bsdf", .inputs = {
                {.socket = "Base Color", .value = std::array<float, 3>{0.0f, 0.0f, 0.0f}},
                {.socket = "Roughness", .value = 0.9f},
                {.socket = "Specular IOR Level", .value = 0.0f},
                {.socket = "Coat Weight", .value = coatWeight},
                {.socket = "Coat Roughness", .value = 0.02f},
                {.socket = "Coat Tint", .value = std::array<float, 3>{0.2f, 1.0f, 0.2f}},
            }});
            m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
        });
    };
    dag.modifyArt(flatBox, makeCoat(0.0f));
    const auto coat0 = meanCenterRgb(renderItems(hub, dag, {
        {.nodeId = flatBox}, {.nodeId = reflector, .modelMatrixColMajor = translate(0.0, 0.0, 4.5)},
    }));
    dag.modifyArt(flatBox, makeCoat(1.0f));
    const auto coat1 = meanCenterRgb(renderItems(hub, dag, {
        {.nodeId = flatBox}, {.nodeId = reflector, .modelMatrixColMajor = translate(0.0, 0.0, 4.5)},
    }));
    require(coat1[1] > coat0[1] + 25.0, "principled_bsdf Coat Weight did not add clearcoat reflection");

    // 5. Alpha transparency
    dag.modifyArt(target, makeEmissionMat(dag, {0.05f, 0.1f, 0.95f}, 2.0f));
    auto makeAlpha = [&](float alpha) {
        return makeMat(dag, [alpha](CyclesMaterialNode& m) {
            const auto bsdf = m.graph.addNode({.type = "principled_bsdf", .inputs = {
                {.socket = "Base Color", .value = std::array<float, 3>{0.9f, 0.05f, 0.05f}},
                {.socket = "Alpha", .value = alpha},
            }});
            m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
        });
    };
    dag.modifyArt(flatBox, makeAlpha(1.0f));
    const auto alpha1 = meanCenterRgb(renderItems(hub, dag, {
        {.nodeId = flatBox}, {.nodeId = target, .modelMatrixColMajor = translate(0.0, 0.0, -2.0)},
    }));
    dag.modifyArt(flatBox, makeAlpha(0.1f));
    const auto alpha01 = meanCenterRgb(renderItems(hub, dag, {
        {.nodeId = flatBox}, {.nodeId = target, .modelMatrixColMajor = translate(0.0, 0.0, -2.0)},
    }));
    require(alpha01[2] > alpha1[2] + 60.0, "principled_bsdf Alpha=0.1 did not let blue target show through");

    // 6. Anisotropy: elongated horizontal emissive bar reflected with rotation 0.0 vs 0.25
    const auto bar = dag.createBoxMesh3({.size = {.x = 3.5, .y = 0.25, .z = 0.2}, .centered = true});
    dag.modifyArt(bar, makeEmissionMat(dag, {1.0f, 1.0f, 1.0f}, 4.0f));
    auto makeAniso = [&](float rotation) {
        return makeMat(dag, [rotation](CyclesMaterialNode& m) {
            const auto bsdf = m.graph.addNode({.type = "principled_bsdf", .inputs = {
                {.socket = "Base Color", .value = std::array<float, 3>{0.9f, 0.9f, 0.9f}},
                {.socket = "Metallic", .value = 1.0f},
                {.socket = "Roughness", .value = 0.35f},
                {.socket = "Anisotropic", .value = 0.9f},
                {.socket = "Anisotropic Rotation", .value = rotation},
            }});
            m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
        });
    };
    dag.modifyArt(sphere, makeAniso(0.0f));
    const auto aniso0 = renderItems(hub, dag, {
        {.nodeId = sphere}, {.nodeId = bar, .modelMatrixColMajor = translate(0.0, 0.0, 4.5)},
    });
    dag.modifyArt(sphere, makeAniso(0.25f));
    const auto aniso25 = renderItems(hub, dag, {
        {.nodeId = sphere}, {.nodeId = bar, .modelMatrixColMajor = translate(0.0, 0.0, 4.5)},
    });
    require(meanAbsDiffRect(aniso0, aniso25, 16U, 16U, 48U, 48U) > 3.0,
            "principled_bsdf Anisotropic Rotation 0.0 vs 0.25 produced no reflection difference");
}

void testClosuresAndEmission(GraphicsHub& hub) {
    GeoArtDag dag;
    setBlackEnvironment(dag);
    const auto box = dag.createBoxMesh3({.size = {.x = 1.6, .y = 1.6, .z = 1.6}, .centered = true});

    // add_closure: sum of red + blue emissions > single emission
    const auto redOnlyId = makeEmissionMat(dag, {0.35f, 0.0f, 0.0f}, 1.0f);
    const auto addId = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto emR = m.graph.addNode({.type = "emission", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.35f, 0.0f, 0.0f}},
            {.socket = "Strength", .value = 1.0f},
        }});
        const auto emB = m.graph.addNode({.type = "emission", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.0f, 0.0f, 0.35f}},
            {.socket = "Strength", .value = 1.0f},
        }});
        const auto add = m.graph.addNode({.type = "add_closure"});
        m.graph.connect({.fromNode = emR, .output = "Emission", .toNode = add, .input = "Closure1"});
        m.graph.connect({.fromNode = emB, .output = "Emission", .toNode = add, .input = "Closure2"});
        m.graph.connect({.fromNode = add, .output = "Closure", .toNode = 0, .input = "Surface"});
    });
    dag.modifyArt(box, redOnlyId);
    const auto redOnlyRgb = meanCenterRgb(renderSingle(hub, dag, box));
    dag.modifyArt(box, addId);
    const auto addRgb = meanCenterRgb(renderSingle(hub, dag, box));
    require(addRgb[0] > addRgb[1] + 50.0 && addRgb[2] > addRgb[1] + 50.0 &&
            std::abs(addRgb[0] - redOnlyRgb[0]) < 15.0,
            "add_closure did not sum red and blue emissions");

    // mix_closure: Fac 0.0, 0.5, 1.0 + checker factor
    auto makeMix = [&](float fac) {
        return makeMat(dag, [fac](CyclesMaterialNode& m) {
            const auto emR = m.graph.addNode({.type = "emission", .inputs = {
                {.socket = "Color", .value = std::array<float, 3>{0.7f, 0.01f, 0.01f}},
            }});
            const auto emB = m.graph.addNode({.type = "emission", .inputs = {
                {.socket = "Color", .value = std::array<float, 3>{0.01f, 0.01f, 0.7f}},
            }});
            const auto mix = m.graph.addNode({.type = "mix_closure", .inputs = {
                {.socket = "Fac", .value = fac},
            }});
            m.graph.connect({.fromNode = emR, .output = "Emission", .toNode = mix, .input = "Closure1"});
            m.graph.connect({.fromNode = emB, .output = "Emission", .toNode = mix, .input = "Closure2"});
            m.graph.connect({.fromNode = mix, .output = "Closure", .toNode = 0, .input = "Surface"});
        });
    };
    dag.modifyArt(box, makeMix(0.0f));
    const auto mix0 = meanCenterRgb(renderSingle(hub, dag, box));
    dag.modifyArt(box, makeMix(0.5f));
    const auto mix05 = meanCenterRgb(renderSingle(hub, dag, box));
    dag.modifyArt(box, makeMix(1.0f));
    const auto mix1 = meanCenterRgb(renderSingle(hub, dag, box));
    require(mix0[0] > mix0[2] + 60.0, "mix_closure Fac=0.0 did not select Closure1");
    require(mix05[0] > mix05[1] + 35.0 && mix05[2] > mix05[1] + 35.0,
            "mix_closure Fac=0.5 did not blend Closure1 and Closure2");
    require(mix1[2] > mix1[0] + 60.0, "mix_closure Fac=1.0 did not select Closure2");

    const auto mixChecker = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto tc = m.graph.addNode({.type = "texture_coordinate"});
        const auto chk = m.graph.addNode({.type = "checker_texture", .inputs = {
            {.socket = "Color1", .value = std::array<float, 3>{0.0f, 0.0f, 0.0f}},
            {.socket = "Color2", .value = std::array<float, 3>{1.0f, 1.0f, 1.0f}},
            {.socket = "scale", .value = 6.0f},
        }});
        const auto emR = m.graph.addNode({.type = "emission", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.8f, 0.01f, 0.01f}},
        }});
        const auto emB = m.graph.addNode({.type = "emission", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.01f, 0.01f, 0.8f}},
        }});
        const auto mix = m.graph.addNode({.type = "mix_closure"});
        m.graph.connect({.fromNode = tc, .output = "Generated", .toNode = chk, .input = "Vector"});
        m.graph.connect({.fromNode = chk, .output = "Fac", .toNode = mix, .input = "Fac"});
        m.graph.connect({.fromNode = emR, .output = "Emission", .toNode = mix, .input = "Closure1"});
        m.graph.connect({.fromNode = emB, .output = "Emission", .toNode = mix, .input = "Closure2"});
        m.graph.connect({.fromNode = mix, .output = "Closure", .toNode = 0, .input = "Surface"});
    });
    dag.modifyArt(box, mixChecker);
    const auto mixChkPx = renderSingle(hub, dag, box);
    require(rectChannelSpan(mixChkPx, 20U, 20U, 44U, 44U) > 100.0,
            "mix_closure with checker factor did not produce spatial variation");

    // emission: strength sweep 0.5 vs 3.0
    dag.modifyArt(box, makeEmissionMat(dag, {0.25f, 0.25f, 0.25f}, 0.5f));
    const auto emLow = meanCenterRgb(renderSingle(hub, dag, box));
    dag.modifyArt(box, makeEmissionMat(dag, {0.25f, 0.25f, 0.25f}, 3.0f));
    const auto emHigh = meanCenterRgb(renderSingle(hub, dag, box));
    require(luminance(emHigh) > luminance(emLow) + 60.0,
            "emission Strength=3.0 was not significantly brighter than Strength=0.5");
}

// ============================================================================
// Part 2: Normals, Inputs, Lighting & Raytrace
// ============================================================================

void testBumpSetNormalNormalMapBevel(GraphicsHub& hub) {
    GeoArtDag dag;
    setBlackEnvironment(dag);
    dag.art().addLight(LightNode{
        .kind = LightKind::Directional,
        .direction = {-0.75, -0.25, -0.55},
        .color = {1.0f, 1.0f, 1.0f},
        .intensity = 180000.0,
    });
    const auto box = dag.createBoxMesh3({.size = {.x = 1.6, .y = 1.6, .z = 1.6}, .centered = true});

    // 1. bump vs flat
    const auto flatMat = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto bsdf = m.graph.addNode({.type = "diffuse_bsdf", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.85f, 0.85f, 0.85f}},
        }});
        m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
    });
    const auto bumpMat = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto tc = m.graph.addNode({.type = "texture_coordinate"});
        const auto wave = m.graph.addNode({.type = "wave_texture", .inputs = {
            {.socket = "scale", .value = 6.0f},
        }});
        const auto bump = m.graph.addNode({.type = "bump", .inputs = {
            {.socket = "Strength", .value = 1.0f},
            {.socket = "Distance", .value = 0.4f},
        }});
        const auto bsdf = m.graph.addNode({.type = "diffuse_bsdf", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.85f, 0.85f, 0.85f}},
        }});
        m.graph.connect({.fromNode = tc, .output = "Generated", .toNode = wave, .input = "Vector"});
        m.graph.connect({.fromNode = wave, .output = "Fac", .toNode = bump, .input = "Height"});
        m.graph.connect({.fromNode = bump, .output = "Normal", .toNode = bsdf, .input = "Normal"});
        m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
    });
    dag.modifyArt(box, flatMat);
    const auto flatPx = renderSingle(hub, dag, box);
    dag.modifyArt(box, bumpMat);
    const auto bumpPx = renderSingle(hub, dag, box);
    require(rectLuminanceStdDev(bumpPx, 20U, 20U, 44U, 44U) >
                rectLuminanceStdDev(flatPx, 20U, 20U, 44U, 44U) + 10.0,
            "bump node did not perturb flat lit surface normal");

    // 2. Set Normal must use the same direction from a literal or a linked vector.
    auto makeSetNormal = [&](std::array<float, 3> dir, bool linked) {
        return makeMat(dag, [dir, linked](CyclesMaterialNode& m) {
            const auto sn = m.graph.addNode({.type = "set_normal"});
            if (linked) {
                const auto vec = m.graph.addNode({.type = "combine_xyz", .inputs = {
                    {.socket = "X", .value = dir[0]},
                    {.socket = "Y", .value = dir[1]},
                    {.socket = "Z", .value = dir[2]},
                }});
                m.graph.connect({.fromNode = vec, .output = "Vector", .toNode = sn, .input = "Direction"});
            } else {
                m.graph.setInput(sn, "Direction", dir);
            }
            const auto bsdf = m.graph.addNode({.type = "diffuse_bsdf", .inputs = {
                {.socket = "Color", .value = std::array<float, 3>{0.9f, 0.9f, 0.9f}},
            }});
            m.graph.connect({.fromNode = sn, .output = "Normal", .toNode = bsdf, .input = "Normal"});
            m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
        });
    };
    dag.modifyArt(box, makeSetNormal({0.78f, 0.26f, 0.57f}, true));
    const auto snLit = meanCenterRgb(renderSingle(hub, dag, box));
    dag.modifyArt(box, makeSetNormal({-0.95f, -0.31f, 0.05f}, true));
    const auto snDark = meanCenterRgb(renderSingle(hub, dag, box));
    require(luminance(snLit) > luminance(snDark) + 40.0,
            "set_normal override did not change lit surface brightness");

    dag.modifyArt(box, makeSetNormal({0.78f, 0.26f, 0.57f}, false));
    const auto snLiteral = meanCenterRgb(renderSingle(hub, dag, box));
    require(std::abs(luminance(snLiteral) - luminance(snLit)) < 5.0,
            "set_normal literal direction differed from the same linked direction");

    // 3. normal_map (tangent-space)
    auto makeNormalMap = [&](std::array<float, 3> color) {
        return makeMat(dag, [color](CyclesMaterialNode& m) {
            const auto nm = m.graph.addNode({.type = "normal_map", .inputs = {
                {.socket = "Space", .value = std::string("tangent")},
                {.socket = "Strength", .value = 1.0f},
                {.socket = "Color", .value = color},
            }});
            const auto bsdf = m.graph.addNode({.type = "diffuse_bsdf", .inputs = {
                {.socket = "Color", .value = std::array<float, 3>{0.9f, 0.9f, 0.9f}},
            }});
            m.graph.connect({.fromNode = nm, .output = "Normal", .toNode = bsdf, .input = "Normal"});
            m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
        });
    };
    dag.modifyArt(box, makeNormalMap({0.95f, 0.5f, 0.5f}));
    const auto nmPosX = meanCenterRgb(renderSingle(hub, dag, box));
    dag.modifyArt(box, makeNormalMap({0.05f, 0.5f, 0.5f}));
    const auto nmNegX = meanCenterRgb(renderSingle(hub, dag, box));
    require(std::abs(luminance(nmPosX) - luminance(nmNegX)) > 20.0,
            "normal_map tangent-space perturbation did not change lit brightness");

    // 4. bevel: softens normal near box edges compared to flat box
    const auto bevelBox = dag.createBoxMesh3({.size = {.x = 1.0, .y = 1.0, .z = 1.0}, .centered = true});
    const auto bevelMat = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto bev = m.graph.addNode({.type = "bevel", .inputs = {
            {.socket = "Samples", .value = std::int32_t{4}},
            {.socket = "Radius", .value = 0.35f},
        }});
        const auto bsdf = m.graph.addNode({.type = "diffuse_bsdf", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.85f, 0.85f, 0.85f}},
        }});
        m.graph.connect({.fromNode = bev, .output = "Normal", .toNode = bsdf, .input = "Normal"});
        m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
    });
    dag.modifyArt(bevelBox, flatMat);
    const auto flatBevelPx = renderSingle(hub, dag, bevelBox);
    dag.modifyArt(bevelBox, bevelMat);
    const auto bevelPx = renderSingle(hub, dag, bevelBox);
    // Front face of 1x1x1 box at z=3 projects left edge around x=14
    const double bevelEdgeDiff = meanAbsDiffRect(flatBevelPx, bevelPx, 12U, 20U, 20U, 44U);
    require(bevelEdgeDiff > 3.0, "bevel node did not soften edge normals vs flat box");
}

void testFresnelLayerWeightWireframe(GraphicsHub& hub) {
    GeoArtDag dag;
    setBlackEnvironment(dag);
    const auto sphere = dag.createSphereMesh3({.radius = 0.9, .circularSegments = 32});

    // fresnel: normal incidence (center) darker than grazing edge (rim)
    const auto fresnelMat = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto fr = m.graph.addNode({.type = "fresnel", .inputs = {
            {.socket = "IOR", .value = 1.5f},
        }});
        const auto em = m.graph.addNode({.type = "emission", .inputs = {
            {.socket = "Strength", .value = 1.0f},
        }});
        m.graph.connect({.fromNode = fr, .output = "Fac", .toNode = em, .input = "Color"});
        m.graph.connect({.fromNode = em, .output = "Emission", .toNode = 0, .input = "Surface"});
    });
    dag.modifyArt(sphere, fresnelMat);
    const auto frPx = renderSingle(hub, dag, sphere);
    const double frCenter = luminance(meanCenterRgb(frPx));
    const double frRing17 = luminance(meanRingRgb(frPx, 17.0, 21.0));
    require(frRing17 > frCenter + 15.0,
            "fresnel did not increase toward grazing rim");

    // layer_weight: Facing output increases toward grazing rim
    const auto lwMat = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto lw = m.graph.addNode({.type = "layer_weight", .inputs = {
            {.socket = "Blend", .value = 0.5f},
        }});
        const auto em = m.graph.addNode({.type = "emission", .inputs = {
            {.socket = "Strength", .value = 1.0f},
        }});
        m.graph.connect({.fromNode = lw, .output = "Facing", .toNode = em, .input = "Color"});
        m.graph.connect({.fromNode = em, .output = "Emission", .toNode = 0, .input = "Surface"});
    });
    dag.modifyArt(sphere, lwMat);
    const auto lwPx = renderSingle(hub, dag, sphere);
    require(luminance(meanRingRgb(lwPx, 17.0, 21.0)) > luminance(meanCenterRgb(lwPx)) + 30.0,
            "layer_weight Facing did not increase toward grazing rim");

    // wireframe: edges bright, interiors dark
    const auto wireMat = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto wf = m.graph.addNode({.type = "wireframe", .inputs = {
            {.socket = "Size", .value = 0.05f},
        }});
        const auto em = m.graph.addNode({.type = "emission", .inputs = {
            {.socket = "Strength", .value = 1.5f},
        }});
        m.graph.connect({.fromNode = wf, .output = "Fac", .toNode = em, .input = "Color"});
        m.graph.connect({.fromNode = em, .output = "Emission", .toNode = 0, .input = "Surface"});
    });
    dag.modifyArt(sphere, wireMat);
    const auto wfPx = renderSingle(hub, dag, sphere);
    require(rectChannelSpan(wfPx, 20U, 20U, 44U, 44U) > 100.0,
            "wireframe did not distinguish triangle edges from interiors");
}

void testCameraInfoLightPathAmbientOcclusion(GraphicsHub& hub) {
    GeoArtDag dag;
    setBlackEnvironment(dag);
    const auto box = dag.createBoxMesh3({.size = {.x = 1.4, .y = 1.4, .z = 0.4}, .centered = true});

    // 1. camera_info: View Z Depth increases with distance from camera
    const auto camDepthMat = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto ci = m.graph.addNode({.type = "camera_info"});
        const auto mul = m.graph.addNode({.type = "math", .inputs = {
            {.socket = "math_type", .value = std::string("multiply")},
            {.socket = "Value2", .value = 0.15f},
        }});
        const auto em = m.graph.addNode({.type = "emission", .inputs = {
            {.socket = "Strength", .value = 1.0f},
        }});
        m.graph.connect({.fromNode = ci, .output = "View Z Depth", .toNode = mul, .input = "Value1"});
        m.graph.connect({.fromNode = mul, .output = "Value", .toNode = em, .input = "Color"});
        m.graph.connect({.fromNode = em, .output = "Emission", .toNode = 0, .input = "Surface"});
    });
    dag.modifyArt(box, camDepthMat);
    const auto nearDepth = meanCenterRgb(renderSingle(hub, dag, box, translate(0.0, 0.0, 1.0)));
    const auto farDepth = meanCenterRgb(renderSingle(hub, dag, box, translate(0.0, 0.0, -2.0)));
    require(luminance(farDepth) > luminance(nearDepth) + 40.0,
            "camera_info View Z Depth did not increase with distance");

    // 2. light_path: Is Camera Ray branching (camera sees Red, glossy reflection sees Green)
    const auto lpTarget = dag.createBoxMesh3({.size = {.x = 2.4, .y = 2.4, .z = 0.2}, .centered = true});
    const auto lpMat = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto lp = m.graph.addNode({.type = "light_path"});
        const auto emGreen = m.graph.addNode({.type = "emission", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.05f, 0.9f, 0.05f}},
            {.socket = "Strength", .value = 1.5f},
        }});
        const auto emRed = m.graph.addNode({.type = "emission", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.9f, 0.05f, 0.05f}},
            {.socket = "Strength", .value = 1.5f},
        }});
        const auto mix = m.graph.addNode({.type = "mix_closure"});
        m.graph.connect({.fromNode = lp, .output = "Is Camera Ray", .toNode = mix, .input = "Fac"});
        m.graph.connect({.fromNode = emGreen, .output = "Emission", .toNode = mix, .input = "Closure1"});
        m.graph.connect({.fromNode = emRed, .output = "Emission", .toNode = mix, .input = "Closure2"});
        m.graph.connect({.fromNode = mix, .output = "Closure", .toNode = 0, .input = "Surface"});
    });
    dag.modifyArt(lpTarget, lpMat);
    const auto directLp = meanCenterRgb(renderSingle(hub, dag, lpTarget));
    require(directLp[0] > directLp[1] + 50.0, "light_path Is Camera Ray did not render Red directly");

    const auto mirror = dag.createBoxMesh3({.size = {.x = 1.6, .y = 1.6, .z = 0.2}, .centered = true});
    dag.modifyArt(mirror, makeMat(dag, [](CyclesMaterialNode& m) {
        const auto bsdf = m.graph.addNode({.type = "glossy_bsdf", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{1.0f, 1.0f, 1.0f}},
            {.socket = "Roughness", .value = 0.0f},
        }});
        m.graph.connect({.fromNode = bsdf, .output = "BSDF", .toNode = 0, .input = "Surface"});
    }));
    const auto reflectedLp = meanCenterRgb(renderItems(hub, dag, {
        {.nodeId = mirror, .modelMatrixColMajor = translate(0.0, 0.0, 0.0)},
        {.nodeId = lpTarget, .modelMatrixColMajor = translate(0.0, 0.0, 4.5)},
    }));
    require(reflectedLp[1] > reflectedLp[0] + 50.0,
            "light_path Is Camera Ray did not branch to Green in glossy reflection");

    // 3. ambient_occlusion: occluded corner darker than open face
    const auto wall = dag.createBoxMesh3({.size = {.x = 3.0, .y = 2.0, .z = 0.2}, .centered = true});
    const auto occluder = dag.createBoxMesh3({.size = {.x = 1.0, .y = 1.0, .z = 1.0}, .centered = true});
    const auto aoMat = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto ao = m.graph.addNode({.type = "ambient_occlusion", .inputs = {
            {.socket = "Samples", .value = std::int32_t{4}},
            {.socket = "Distance", .value = 1.5f},
        }});
        const auto em = m.graph.addNode({.type = "emission", .inputs = {
            {.socket = "Strength", .value = 1.0f},
        }});
        m.graph.connect({.fromNode = ao, .output = "AO", .toNode = em, .input = "Color"});
        m.graph.connect({.fromNode = em, .output = "Emission", .toNode = 0, .input = "Surface"});
    });
    dag.modifyArt(wall, aoMat);
    dag.modifyArt(occluder, aoMat);
    const auto aoPx = renderItems(hub, dag, {
        {.nodeId = wall, .modelMatrixColMajor = translate(0.0, 0.0, 0.0)},
        {.nodeId = occluder, .modelMatrixColMajor = translate(-0.85, 0.0, 0.55)},
    });
    // Right side (x=[42,50]) is open face; just right of occluder (x=[28,33]) is occluded corner
    const auto aoOpen = meanRectRgb(aoPx, 42U, 26U, 50U, 38U);
    const auto aoCorner = meanRectRgb(aoPx, 28U, 26U, 33U, 38U);
    require(luminance(aoOpen) > luminance(aoCorner) + 15.0,
            "ambient_occlusion occluded corner was not darker than open face");
}

void testTextureCoordUvMapGeometry(GraphicsHub& hub) {
    GeoArtDag dag;
    setBlackEnvironment(dag);
    const auto sphere = dag.createSphereMesh3({.radius = 0.9, .circularSegments = 32});
    const std::array<double, 12> quadPos{
        -0.9, -0.9, 0.0,
         0.9, -0.9, 0.0,
         0.9,  0.9, 0.0,
        -0.9,  0.9, 0.0,
    };
    const std::array<std::uint32_t, 6> quadIdx{0, 1, 2, 0, 2, 3};
    const auto uvQuad = dag.createMesh3({
        .positions = quadPos.data(),
        .vertexCount = 4,
        .indices = quadIdx.data(),
        .triangleCount = 2,
    });
    const std::vector<float> quadUvs{0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 1.0f, 0.0f, 1.0f};

    auto verifyNonConstant = [&](std::uint32_t mesh,
                                 std::string_view type,
                                 std::string_view outSocket,
                                 std::string_view label,
                                 std::vector<float> uvs = {}) {
        const auto matId = makeMat(dag, [&](CyclesMaterialNode& m) {
            const auto src = m.graph.addNode({.type = std::string(type)});
            const auto em = m.graph.addNode({.type = "emission", .inputs = {{.socket = "Strength", .value = 1.0f}}});
            m.graph.connect({.fromNode = src, .output = std::string(outSocket), .toNode = em, .input = "Color"});
            m.graph.connect({.fromNode = em, .output = "Emission", .toNode = 0, .input = "Surface"});
        });
        dag.modifyArt(mesh, matId);
        const auto px = renderItems(hub, dag, {{.nodeId = mesh, .customUvs = std::move(uvs)}});
        require(rectChannelSpan(px, 20U, 20U, 44U, 44U) > 30.0, label);
    };

    verifyNonConstant(sphere, "texture_coordinate", "Generated",
                      "texture_coordinate Generated output was constant");
    verifyNonConstant(uvQuad, "uvmap", "UV",
                      "uvmap UV output was constant on UV quad", quadUvs);
    verifyNonConstant(sphere, "geometry", "Position",
                      "geometry Position output was constant on sphere");
    verifyNonConstant(sphere, "geometry", "Normal",
                      "geometry Normal output was constant on sphere");
}

void testRaycastAndRayPortalBsdf(GraphicsHub& hub) {
    GeoArtDag dag;
    setBlackEnvironment(dag);
    const std::array<double, 12> quadPos{
        -0.75, -0.75, 0.0,
         0.75, -0.75, 0.0,
         0.75,  0.75, 0.0,
        -0.75,  0.75, 0.0,
    };
    const std::array<std::uint32_t, 6> quadIdx{0, 1, 2, 0, 2, 3};
    const auto frontQuad = dag.createMesh3({
        .positions = quadPos.data(),
        .vertexCount = 4,
        .indices = quadIdx.data(),
        .triangleCount = 2,
    });
    const auto frontBox = dag.createBoxMesh3({.size = {.x = 1.5, .y = 1.5, .z = 0.2}, .centered = true});
    const auto targetBox = dag.createBoxMesh3({.size = {.x = 3.0, .y = 3.0, .z = 0.2}, .centered = true});
    dag.modifyArt(targetBox, makeEmissionMat(dag, {0.05f, 0.95f, 0.05f}, 2.0f));

    // 1. raycast: Is Hit == 0 when no target behind single-sided quad, Is Hit == 1 when target is behind
    const auto raycastMat = makeMat(dag, [](CyclesMaterialNode& m) {
        const auto geom = m.graph.addNode({.type = "geometry"});
        const auto dir = m.graph.addNode({.type = "combine_xyz", .inputs = {
            {.socket = "X", .value = 0.0f},
            {.socket = "Y", .value = 0.0f},
            {.socket = "Z", .value = -1.0f},
        }});
        const auto rc = m.graph.addNode({.type = "raycast", .inputs = {
            {.socket = "Length", .value = 4.0f},
        }});
        const auto em = m.graph.addNode({.type = "emission", .inputs = {{.socket = "Strength", .value = 1.5f}}});
        m.graph.connect({.fromNode = geom, .output = "Position", .toNode = rc, .input = "Position"});
        m.graph.connect({.fromNode = dir, .output = "Vector", .toNode = rc, .input = "Direction"});
        m.graph.connect({.fromNode = rc, .output = "Is Hit", .toNode = em, .input = "Color"});
        m.graph.connect({.fromNode = em, .output = "Emission", .toNode = 0, .input = "Surface"});
    });
    dag.modifyArt(frontQuad, raycastMat);
    const auto rcMiss = meanCenterRgb(renderSingle(hub, dag, frontQuad));
    const auto rcHit = meanCenterRgb(renderItems(hub, dag, {
        {.nodeId = frontQuad, .modelMatrixColMajor = translate(0.0, 0.0, 0.0)},
        {.nodeId = targetBox, .modelMatrixColMajor = translate(0.0, 0.0, -1.5)},
    }));
    require(luminance(rcMiss) < 5.0 && luminance(rcHit) > 150.0,
            "raycast Is Hit did not distinguish miss from hit (miss=" +
                std::to_string(luminance(rcMiss)) + " hit=" + std::to_string(luminance(rcHit)) + ")");

    // 2. ray_portal_bsdf: redirects ray to off-screen green target at (5.0, 0.0, -2.0)
    auto makePortalMat = [&](float xOffset) {
        return makeMat(dag, [xOffset](CyclesMaterialNode& m) {
            const auto geom = m.graph.addNode({.type = "geometry"});
            const auto shift = m.graph.addNode({.type = "combine_xyz", .inputs = {
                {.socket = "X", .value = xOffset},
                {.socket = "Y", .value = 0.0f},
                {.socket = "Z", .value = 0.0f},
            }});
            const auto addPos = m.graph.addNode({.type = "vector_math", .inputs = {
                {.socket = "Type", .value = std::string("add")},
            }});
            const auto dir = m.graph.addNode({.type = "combine_xyz", .inputs = {
                {.socket = "X", .value = 0.0f},
                {.socket = "Y", .value = 0.0f},
                {.socket = "Z", .value = -1.0f},
            }});
            const auto portal = m.graph.addNode({.type = "ray_portal_bsdf", .inputs = {
                {.socket = "Color", .value = std::array<float, 3>{1.0f, 1.0f, 1.0f}},
            }});
            m.graph.connect({.fromNode = geom, .output = "Position", .toNode = addPos, .input = "Vector1"});
            m.graph.connect({.fromNode = shift, .output = "Vector", .toNode = addPos, .input = "Vector2"});
            m.graph.connect({.fromNode = addPos, .output = "Vector", .toNode = portal, .input = "Position"});
            m.graph.connect({.fromNode = dir, .output = "Vector", .toNode = portal, .input = "Direction"});
            m.graph.connect({.fromNode = portal, .output = "BSDF", .toNode = 0, .input = "Surface"});
        });
    };
    const auto portalMissMat = makePortalMat(-5.0f);
    const auto portalHitMat = makePortalMat(5.0f);

    dag.modifyArt(frontBox, portalMissMat);
    const auto portalMiss = meanCenterRgb(renderItems(hub, dag, {
        {.nodeId = frontBox, .modelMatrixColMajor = translate(0.0, 0.0, 0.0)},
        {.nodeId = targetBox, .modelMatrixColMajor = translate(5.0, 0.0, -2.0)},
    }));
    dag.modifyArt(frontBox, portalHitMat);
    const auto portalHit = meanCenterRgb(renderItems(hub, dag, {
        {.nodeId = frontBox, .modelMatrixColMajor = translate(0.0, 0.0, 0.0)},
        {.nodeId = targetBox, .modelMatrixColMajor = translate(5.0, 0.0, -2.0)},
    }));
    require(luminance(portalMiss) < 5.0 && portalHit[1] > portalHit[0] + 80.0,
            "ray_portal_bsdf did not redirect ray to off-screen green target");
}

} // namespace

int main(int argc, char** argv) {
    try {
        GraphicsHubConfig cfg{.enableValidation = true, .cyclesReplyTimeoutMs = 120000U};
        if (argc == 2) {
            cfg.cyclesWorkerPath = argv[1];
        } else {
            require(argc == 1, "usage: stucanvas_cycles_node_acceptance_part2_tests [worker-path]");
        }
        GraphicsHub hub(cfg);

        testDiffuseBsdf(hub);
        testGlossyAndMetallicBsdf(hub);
        testGlassAndRefractionBsdf(hub);
        testToonSheenTranslucentTransparentSss(hub);
        testPrincipledBsdfFeatures(hub);
        testClosuresAndEmission(hub);
        testBumpSetNormalNormalMapBevel(hub);
        testFresnelLayerWeightWireframe(hub);
        testCameraInfoLightPathAmbientOcclusion(hub);
        testTextureCoordUvMapGeometry(hub);
        testRaycastAndRayPortalBsdf(hub);

        std::cout << "Cycles node acceptance part 2 tests passed\n";
    } catch (const std::exception& e) {
        std::cerr << "Cycles node acceptance part 2 tests failed: " << e.what() << '\n';
        return 1;
    }
    return 0;
}
