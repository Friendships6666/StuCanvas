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
using Input = decltype(CyclesShaderNode::inputs)::value_type;
using stucanvas::geometry::GeoArtDag;
using stucanvas::graphics::DrawRequest;
using stucanvas::graphics::GraphicsHub;
using stucanvas::graphics::GraphicsHubConfig;

constexpr std::uint32_t kWidth = 64;
constexpr std::uint32_t kHeight = 64;

constexpr std::array kRed{0.85f, 0.03f, 0.03f};
constexpr std::array kGreen{0.03f, 0.85f, 0.03f};
constexpr std::array kBlue{0.03f, 0.03f, 0.85f};
constexpr float kHalfPi = 1.57079632679f;

void require(bool condition, std::string_view message) {
    if (!condition) throw std::runtime_error(std::string(message));
}

std::vector<std::uint8_t> render(GraphicsHub& hub, const GeoArtDag& dag, std::uint32_t box) {
    const auto image = hub.cmdDraw(DrawRequest{
        .width = kWidth,
        .height = kHeight,
        .dag = &dag,
        .items = {{.nodeId = box}},
        .camera = {.eye = {.x = 0.0, .y = 0.0, .z = 3.0}},
        .rayTraceSamples = 4,
        .rayTraceMaxBounces = 2,
        .rayTraceDenoise = false,
    });
    auto pixels = hub.readbackRgba(image);
    require(pixels.size() == static_cast<std::size_t>(kWidth) * kHeight * 4U,
            "unexpected image size from Cycles readback");
    return pixels;
}

std::array<double, 3> meanRectRgb(const std::vector<std::uint8_t>& pixels,
                                  std::uint32_t x0, std::uint32_t y0,
                                  std::uint32_t x1, std::uint32_t y1) {
    require(x0 < x1 && y0 < y1 && x1 <= kWidth && y1 <= kHeight, "invalid rect");
    std::array<double, 3> rgb{};
    for (std::uint32_t y = y0; y < y1; ++y) {
        for (std::uint32_t x = x0; x < x1; ++x) {
            const auto p = (static_cast<std::size_t>(y) * kWidth + x) * 4U;
            for (std::size_t c = 0; c < 3; ++c) rgb[c] += pixels[p + c];
        }
    }
    const double count = static_cast<double>((x1 - x0) * (y1 - y0));
    for (auto& ch : rgb) ch /= count;
    return rgb;
}

std::array<double, 3> meanCenterRgb(const std::vector<std::uint8_t>& pixels) {
    return meanRectRgb(pixels, 26, 26, 38, 38);
}

double spatialSpread(const std::vector<std::uint8_t>& pixels,
                     std::uint32_t x0 = 20, std::uint32_t y0 = 20,
                     std::uint32_t x1 = 44, std::uint32_t y1 = 44) {
    std::array<double, 3> minCh{255.0, 255.0, 255.0};
    std::array<double, 3> maxCh{0.0, 0.0, 0.0};
    for (std::uint32_t y = y0; y < y1; ++y) {
        for (std::uint32_t x = x0; x < x1; ++x) {
            const auto p = (static_cast<std::size_t>(y) * kWidth + x) * 4U;
            for (std::size_t c = 0; c < 3; ++c) {
                const double v = pixels[p + c];
                minCh[c] = std::min(minCh[c], v);
                maxCh[c] = std::max(maxCh[c], v);
            }
        }
    }
    return std::max({maxCh[0] - minCh[0], maxCh[1] - minCh[1], maxCh[2] - minCh[2]});
}

double meanAbsDiff(const std::vector<std::uint8_t>& a, const std::vector<std::uint8_t>& b,
                   std::uint32_t x0 = 20, std::uint32_t y0 = 20,
                   std::uint32_t x1 = 44, std::uint32_t y1 = 44) {
    double sum = 0.0;
    for (std::uint32_t y = y0; y < y1; ++y) {
        for (std::uint32_t x = x0; x < x1; ++x) {
            const auto p = (static_cast<std::size_t>(y) * kWidth + x) * 4U;
            for (std::size_t c = 0; c < 3; ++c) {
                sum += std::abs(static_cast<double>(a[p + c]) - static_cast<double>(b[p + c]));
            }
        }
    }
    return sum / static_cast<double>((x1 - x0) * (y1 - y0) * 3U);
}

double luma(const std::array<double, 3>& rgb) {
    return (rgb[0] + rgb[1] + rgb[2]) / 3.0;
}

std::vector<std::uint8_t> renderMat(GraphicsHub& hub, GeoArtDag& dag, std::uint32_t box, CyclesMaterialNode mat) {
    dag.modifyArt(box, dag.createArt(ArtPayload{std::move(mat)}));
    return render(hub, dag, box);
}

void attachEmission(CyclesMaterialNode& mat, std::uint32_t srcNode, std::string outputSocket) {
    const auto emit = mat.graph.addNode({.type = "emission", .inputs = {{.socket = "Strength", .value = 1.0f}}});
    mat.graph.connect({.fromNode = srcNode, .output = std::move(outputSocket), .toNode = emit, .input = "Color"});
    mat.graph.connect({.fromNode = emit, .output = "Emission", .toNode = 0, .input = "Surface"});
}

std::vector<std::uint8_t> renderNodeOutput(GraphicsHub& hub, GeoArtDag& dag, std::uint32_t box,
                                           std::string type, std::vector<Input> inputs,
                                           std::string outputSocket = "Color") {
    CyclesMaterialNode mat;
    const auto node = mat.graph.addNode({.type = std::move(type), .inputs = std::move(inputs)});
    attachEmission(mat, node, std::move(outputSocket));
    return renderMat(hub, dag, box, std::move(mat));
}

std::vector<std::uint8_t> renderWithTexCoord(GraphicsHub& hub, GeoArtDag& dag, std::uint32_t box,
                                             std::string coordSocket, std::string type,
                                             std::vector<Input> inputs,
                                             std::string vectorInput = "Vector",
                                             std::string outputSocket = "Color") {
    CyclesMaterialNode mat;
    const auto tc = mat.graph.addNode({.type = "texture_coordinate"});
    const auto node = mat.graph.addNode({.type = std::move(type), .inputs = std::move(inputs)});
    mat.graph.connect({.fromNode = tc, .output = std::move(coordSocket), .toNode = node, .input = std::move(vectorInput)});
    attachEmission(mat, node, std::move(outputSocket));
    return renderMat(hub, dag, box, std::move(mat));
}

void testProceduralTexturesAndCoords(GraphicsHub& hub, GeoArtDag& dag, std::uint32_t box) {
    // 1. gradient_texture: linear vs spherical on Generated coordinates
    {
        const auto linearPx = renderWithTexCoord(
            hub, dag, box, "Generated", "gradient_texture",
            {{.socket = "gradient_type", .value = std::string("linear")}}, "Vector", "Fac");
        const auto left = meanRectRgb(linearPx, 20, 26, 28, 38);
        const auto right = meanRectRgb(linearPx, 36, 26, 44, 38);
        require(luma(right) > luma(left) + 40.0,
                "gradient_texture(linear) did not brighten from left to right");

        CyclesMaterialNode sphMat;
        const auto tc = sphMat.graph.addNode({.type = "texture_coordinate"});
        const auto shift = sphMat.graph.addNode({.type = "vector_math", .inputs = {
            {.socket = "Type", .value = std::string("subtract")},
            {.socket = "Vector2", .value = std::array{0.5f, 0.5f, 1.0f}},
        }});
        const auto grad = sphMat.graph.addNode({.type = "gradient_texture", .inputs = {
            {.socket = "gradient_type", .value = std::string("spherical")},
        }});
        sphMat.graph.connect({.fromNode = tc, .output = "Generated", .toNode = shift, .input = "Vector1"});
        sphMat.graph.connect({.fromNode = shift, .output = "Vector", .toNode = grad, .input = "Vector"});
        attachEmission(sphMat, grad, "Fac");
        const auto sphericalPx = renderMat(hub, dag, box, std::move(sphMat));
        const auto center = meanCenterRgb(sphericalPx);
        const auto edge = meanRectRgb(sphericalPx, 12, 12, 16, 16);
        require(luma(center) > luma(edge) + 35.0,
                "gradient_texture(spherical) was not brighter at center than corner");
    }

    // 2. noise_texture: varying scale/detail produces non-constant spatial pixels & distinct patterns
    {
        const auto n1 = renderWithTexCoord(
            hub, dag, box, "Object", "noise_texture",
            {{.socket = "scale", .value = 2.5f}, {.socket = "Detail", .value = 3.0f}},
            "Vector", "Fac");
        const auto n2 = renderWithTexCoord(
            hub, dag, box, "Object", "noise_texture",
            {{.socket = "scale", .value = 10.0f}, {.socket = "Detail", .value = 6.0f}},
            "Vector", "Fac");
        require(spatialSpread(n1) > 25.0, "noise_texture produced constant pixels");
        require(meanAbsDiff(n1, n2) > 5.0, "noise_texture ignored Scale/Detail change");
    }

    // 3. gabor_texture: 2D orientation response & 3D mode
    {
        const auto g2a = renderWithTexCoord(
            hub, dag, box, "Generated", "gabor_texture",
            {{.socket = "type", .value = std::string("2D")},
             {.socket = "scale", .value = 6.0f},
             {.socket = "Frequency", .value = 2.0f},
             {.socket = "Orientation 2D", .value = 0.0f}},
            "Vector", "Value");
        const auto g2b = renderWithTexCoord(
            hub, dag, box, "Generated", "gabor_texture",
            {{.socket = "type", .value = std::string("2D")},
             {.socket = "scale", .value = 6.0f},
             {.socket = "Frequency", .value = 2.0f},
             {.socket = "Orientation 2D", .value = kHalfPi}},
            "Vector", "Value");
        const auto g3 = renderWithTexCoord(
            hub, dag, box, "Object", "gabor_texture",
            {{.socket = "type", .value = std::string("3D")},
             {.socket = "scale", .value = 6.0f},
             {.socket = "Frequency", .value = 2.0f}},
            "Vector", "Value");
        require(spatialSpread(g2a) > 20.0 && spatialSpread(g3) > 20.0,
                "gabor_texture produced constant pixels");
        require(meanAbsDiff(g2a, g2b) > 5.0, "gabor_texture(2D) ignored Orientation 2D");
        require(meanAbsDiff(g2a, g3) > 5.0, "gabor_texture(3D) matched 2D output");
    }

    // 4. voronoi_texture: F1 vs Distance to Edge and Color cell output
    {
        const auto f1 = renderWithTexCoord(
            hub, dag, box, "Object", "voronoi_texture",
            {{.socket = "scale", .value = 4.0f}, {.socket = "Feature", .value = std::string("f1")}},
            "Vector", "Distance");
        const auto edge = renderWithTexCoord(
            hub, dag, box, "Object", "voronoi_texture",
            {{.socket = "scale", .value = 4.0f},
             {.socket = "Feature", .value = std::string("distance_to_edge")}},
            "Vector", "Distance");
        const auto color = renderWithTexCoord(
            hub, dag, box, "Object", "voronoi_texture",
            {{.socket = "scale", .value = 4.0f}, {.socket = "Feature", .value = std::string("f1")}},
            "Vector", "Color");
        require(spatialSpread(f1) > 30.0, "voronoi_texture(f1) produced constant pixels");
        require(meanAbsDiff(f1, edge) > 10.0, "voronoi_texture F1 matched distance_to_edge");
        require(spatialSpread(color) > 40.0, "voronoi_texture(Color) produced constant cells");
    }

    // 5. white_noise_texture: 3D spatial variation & 1D coordinate sensitivity
    {
        const auto wn3d = renderWithTexCoord(
            hub, dag, box, "Object", "white_noise_texture",
            {{.socket = "Dimensions", .value = std::string("3D")}},
            "Vector", "Color");
        require(spatialSpread(wn3d) > 30.0, "white_noise_texture(3D) produced constant pixels");

        const auto wn1a = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "white_noise_texture",
            {{.socket = "Dimensions", .value = std::string("1D")}, {.socket = "W", .value = 0.25f}},
            "Color"));
        const auto wn1b = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "white_noise_texture",
            {{.socket = "Dimensions", .value = std::string("1D")}, {.socket = "W", .value = 0.75f}},
            "Color"));
        const double diff = std::abs(wn1a[0] - wn1b[0]) + std::abs(wn1a[1] - wn1b[1]) + std::abs(wn1a[2] - wn1b[2]);
        require(diff > 15.0, "white_noise_texture(1D) returned identical color for distinct W");
    }

    // 6. wave_texture: bands vs rings + distortion
    {
        const auto bands = renderWithTexCoord(
            hub, dag, box, "Object", "wave_texture",
            {{.socket = "wave_type", .value = std::string("bands")},
             {.socket = "scale", .value = 3.0f},
             {.socket = "Distortion", .value = 0.0f}},
            "Vector", "Fac");
        const auto rings = renderWithTexCoord(
            hub, dag, box, "Object", "wave_texture",
            {{.socket = "wave_type", .value = std::string("rings")},
             {.socket = "scale", .value = 3.0f},
             {.socket = "Distortion", .value = 4.0f}},
            "Vector", "Fac");
        require(spatialSpread(bands) > 30.0 && spatialSpread(rings) > 30.0,
                "wave_texture produced constant pixels");
        require(meanAbsDiff(bands, rings) > 10.0, "wave_texture bands matched distorted rings");
    }

    // 7. magic_texture: depth/distortion change output
    {
        const auto m1 = renderWithTexCoord(
            hub, dag, box, "Object", "magic_texture",
            {{.socket = "Depth", .value = std::int32_t(1)},
             {.socket = "scale", .value = 3.0f},
             {.socket = "Distortion", .value = 0.5f}},
            "Vector", "Color");
        const auto m2 = renderWithTexCoord(
            hub, dag, box, "Object", "magic_texture",
            {{.socket = "Depth", .value = std::int32_t(4)},
             {.socket = "scale", .value = 3.0f},
             {.socket = "Distortion", .value = 3.0f}},
            "Vector", "Color");
        require(spatialSpread(m1) > 25.0, "magic_texture produced constant pixels");
        require(meanAbsDiff(m1, m2) > 10.0, "magic_texture ignored Depth/Distortion");
    }

    // 8. checker_texture: alternating colors at known UV coordinates
    {
        auto evalChecker = [&](float u, float v) {
            CyclesMaterialNode mat;
            const auto uv = mat.graph.addNode({.type = "combine_xyz", .inputs = {
                {.socket = "X", .value = u}, {.socket = "Y", .value = v},
            }});
            const auto chk = mat.graph.addNode({.type = "checker_texture", .inputs = {
                {.socket = "Color1", .value = kRed},
                {.socket = "Color2", .value = kBlue},
                {.socket = "scale", .value = 2.0f},
            }});
            mat.graph.connect({.fromNode = uv, .output = "Vector", .toNode = chk, .input = "Vector"});
            attachEmission(mat, chk, "Color");
            return meanCenterRgb(renderMat(hub, dag, box, std::move(mat)));
        };
        const auto cA = evalChecker(0.25f, 0.25f);
        const auto cB = evalChecker(0.75f, 0.25f);
        const bool aIsRed = cA[0] > cA[2] + 55.0;
        const bool bIsBlue = cB[2] > cB[0] + 55.0;
        const bool aIsBlue = cA[2] > cA[0] + 55.0;
        const bool bIsRed = cB[0] > cB[2] + 55.0;
        require((aIsRed && bIsBlue) || (aIsBlue && bIsRed),
                "checker_texture did not alternate Color1/Color2 across adjacent cells");
    }

    // 9. brick_texture: mortar vs brick colors and scale
    {
        const auto b1 = renderWithTexCoord(
            hub, dag, box, "Generated", "brick_texture",
            {{.socket = "Color1", .value = kRed},
             {.socket = "Color2", .value = kRed},
             {.socket = "Mortar", .value = kBlue},
             {.socket = "scale", .value = 4.0f},
             {.socket = "Mortar Size", .value = 0.04f}},
            "Vector", "Color");
        const auto b2 = renderWithTexCoord(
            hub, dag, box, "Generated", "brick_texture",
            {{.socket = "Color1", .value = kRed},
             {.socket = "Color2", .value = kRed},
             {.socket = "Mortar", .value = kBlue},
             {.socket = "scale", .value = 12.0f},
             {.socket = "Mortar Size", .value = 0.04f}},
            "Vector", "Color");
        require(spatialSpread(b1) > 40.0, "brick_texture did not show brick/mortar contrast");
        require(meanAbsDiff(b1, b2) > 10.0, "brick_texture ignored Scale change");
    }

    // 10. mapping: 4x4 asymmetric texture with distinct quadrants verifying translation, rotation, scale
    {
        // Row-major pixels: v=0..0.5 is bottom 2 rows (Red on left, Green on right),
        // v=0.5..1 is top 2 rows (Blue on left, Yellow on right).
        std::vector<std::uint8_t> quadPixels(4U * 4U * 4U, 0);
        for (std::uint32_t y = 0; y < 4U; ++y) {
            for (std::uint32_t x = 0; x < 4U; ++x) {
                const auto p = (y * 4U + x) * 4U;
                const bool right = x >= 2U;
                const bool top = y >= 2U;
                if (!top && !right) { quadPixels[p + 0] = 230; quadPixels[p + 1] = 10;  quadPixels[p + 2] = 10; }
                if (!top && right)  { quadPixels[p + 0] = 10;  quadPixels[p + 1] = 230; quadPixels[p + 2] = 10; }
                if (top && !right)  { quadPixels[p + 0] = 10;  quadPixels[p + 1] = 10;  quadPixels[p + 2] = 230; }
                if (top && right)   { quadPixels[p + 0] = 230; quadPixels[p + 1] = 230; quadPixels[p + 2] = 10; }
                quadPixels[p + 3] = 255;
            }
        }
        const auto quadTex = dag.art().addTextureRgba8(4, 4, std::move(quadPixels), false);

        auto evalMapped = [&](std::array<float, 3> uvIn,
                              std::array<float, 3> loc,
                              std::array<float, 3> rot,
                              std::array<float, 3> scl) {
            CyclesMaterialNode mat;
            const auto uv = mat.graph.addNode({.type = "combine_xyz", .inputs = {
                {.socket = "X", .value = uvIn[0]}, {.socket = "Y", .value = uvIn[1]}, {.socket = "Z", .value = uvIn[2]},
            }});
            const auto map = mat.graph.addNode({.type = "mapping", .inputs = {
                {.socket = "Type", .value = std::string("point")},
                {.socket = "Location", .value = loc},
                {.socket = "Rotation", .value = rot},
                {.socket = "Scale", .value = scl},
            }});
            const auto img = mat.graph.addNode({.type = "image_texture", .inputs = {
                {.socket = "Interpolation", .value = std::string("closest")},
                {.socket = "Extension", .value = std::string("periodic")},
            }, .textureId = quadTex});
            mat.graph.connect({.fromNode = uv, .output = "Vector", .toNode = map, .input = "Vector"});
            mat.graph.connect({.fromNode = map, .output = "Vector", .toNode = img, .input = "Vector"});
            attachEmission(mat, img, "Color");
            return meanCenterRgb(renderMat(hub, dag, box, std::move(mat)));
        };

        const auto idRgb = evalMapped({0.25f, 0.25f, 0.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {1.0f, 1.0f, 1.0f});
        const auto trRgb = evalMapped({0.25f, 0.25f, 0.0f}, {0.5f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {1.0f, 1.0f, 1.0f});
        const auto scRgb = evalMapped({0.25f, 0.25f, 0.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {3.0f, 3.0f, 1.0f});
        // Rotate (0.25, 0.25, 0) by -90 deg around Z -> (0.25, -0.25, 0) -> wraps to (0.25, 0.75, 0) (Blue)
        const auto rtRgb = evalMapped({0.25f, 0.25f, 0.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, -kHalfPi}, {1.0f, 1.0f, 1.0f});

        require(idRgb[0] > idRgb[1] + 55.0 && idRgb[0] > idRgb[2] + 55.0,
                "mapping(identity) did not sample Red quadrant");
        require(trRgb[1] > trRgb[0] + 55.0 && trRgb[1] > trRgb[2] + 55.0,
                "mapping(translation) did not move to Green quadrant");
        require(scRgb[0] > scRgb[2] + 55.0 && scRgb[1] > scRgb[2] + 55.0,
                "mapping(scale) did not move to Yellow quadrant");
        require(rtRgb[2] > rtRgb[0] + 55.0 && rtRgb[2] > rtRgb[1] + 55.0,
                "mapping(rotation) did not rotate Red quadrant to Blue quadrant");
    }

    // 11. radial_tiling: sector (Segment ID) output across 4 quadrants
    {
        CyclesMaterialNode mat;
        const auto tc = mat.graph.addNode({.type = "texture_coordinate"});
        const auto rt = mat.graph.addNode({.type = "radial_tiling", .inputs = {
            {.socket = "Sides", .value = 4.0f},
        }});
        const auto normId = mat.graph.addNode({.type = "math", .inputs = {
            {.socket = "Type", .value = std::string("divide")},
            {.socket = "Value2", .value = 4.0f},
        }});
        mat.graph.connect({.fromNode = tc, .output = "Object", .toNode = rt, .input = "Vector"});
        mat.graph.connect({.fromNode = rt, .output = "Segment ID", .toNode = normId, .input = "Value1"});
        attachEmission(mat, normId, "Value");
        const auto px = renderMat(hub, dag, box, std::move(mat));
        require(spatialSpread(px) > 35.0, "radial_tiling Segment ID did not vary across sectors");
    }

    // 12. normal: Dot product & Normal output
    {
        const auto dotAligned = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "normal",
            {{.socket = "direction", .value = std::array{1.0f, 0.0f, 0.0f}},
             {.socket = "Normal", .value = std::array{1.0f, 0.0f, 0.0f}}},
            "Dot"));
        const auto dotOrtho = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "normal",
            {{.socket = "direction", .value = std::array{1.0f, 0.0f, 0.0f}},
             {.socket = "Normal", .value = std::array{0.0f, 1.0f, 0.0f}}},
            "Dot"));
        const auto normOut = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "normal",
            {{.socket = "direction", .value = std::array{0.0f, 2.0f, 0.0f}}},
            "Normal"));
        require(luma(dotAligned) > luma(dotOrtho) + 150.0,
                "normal(Dot) did not distinguish aligned vs orthogonal vectors");
        require(normOut[1] > normOut[0] + 55.0 && normOut[1] > normOut[2] + 55.0,
                "normal(Normal) did not normalize direction vector");
    }

    // 13. rgb_to_bw: luminance weights (Green > Red > Blue)
    {
        const auto bwR = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "rgb_to_bw",
            {{.socket = "Color", .value = std::array{1.0f, 0.0f, 0.0f}}}, "Val")));
        const auto bwG = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "rgb_to_bw",
            {{.socket = "Color", .value = std::array{0.0f, 1.0f, 0.0f}}}, "Val")));
        const auto bwB = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "rgb_to_bw",
            {{.socket = "Color", .value = std::array{0.0f, 0.0f, 1.0f}}}, "Val")));
        require(bwG > bwR + 40.0 && bwR > bwB + 20.0,
                "rgb_to_bw did not follow luminance weights G > R > B");
    }
}

void testMathColorVectorCurves(GraphicsHub& hub, GeoArtDag& dag, std::uint32_t box) {
    // 14. value & 15. color
    {
        const auto valHi = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "value", {{.socket = "Value", .value = 0.85f}}, "Value")));
        const auto valLo = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "value", {{.socket = "Value", .value = 0.10f}}, "Value")));
        require(valHi > valLo + 100.0, "value node did not output scalar brightness");

        const auto colRed = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "color", {{.socket = "Value", .value = kRed}}, "Color"));
        require(colRed[0] > colRed[1] + 55.0 && colRed[0] > colRed[2] + 55.0,
                "color node did not output red");
    }

    // 16. invert: factor 0 vs 1
    {
        const auto inv0 = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "invert",
            {{.socket = "Fac", .value = 0.0f}, {.socket = "Color", .value = kRed}}, "Color"));
        const auto inv1 = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "invert",
            {{.socket = "Fac", .value = 1.0f}, {.socket = "Color", .value = kRed}}, "Color"));
        require(inv0[0] > inv0[2] + 55.0, "invert(Fac=0) modified input color");
        require(inv1[1] > inv1[0] + 55.0 && inv1[2] > inv1[0] + 55.0,
                "invert(Fac=1) did not invert red to cyan");
    }

    // 17. mix & 18. mix_color
    {
        const auto m0 = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "mix",
            {{.socket = "Type", .value = std::string("mix")},
             {.socket = "Fac", .value = 0.0f},
             {.socket = "Color1", .value = kRed},
             {.socket = "Color2", .value = kBlue}}, "Color"));
        const auto m5 = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "mix",
            {{.socket = "Type", .value = std::string("mix")},
             {.socket = "Fac", .value = 0.5f},
             {.socket = "Color1", .value = kRed},
             {.socket = "Color2", .value = kBlue}}, "Color"));
        const auto m1 = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "mix",
            {{.socket = "Type", .value = std::string("mix")},
             {.socket = "Fac", .value = 1.0f},
             {.socket = "Color1", .value = kRed},
             {.socket = "Color2", .value = kBlue}}, "Color"));
        require(m0[0] > m0[2] + 55.0 && m1[2] > m1[0] + 55.0, "mix(0/1) failed endpoints");
        require(m5[0] > m5[1] + 35.0 && m5[2] > m5[1] + 35.0, "mix(0.5) failed midpoint");

        const auto mc0 = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "mix_color",
            {{.socket = "Type", .value = std::string("mix")},
             {.socket = "Factor", .value = 0.0f},
             {.socket = "A", .value = kRed},
             {.socket = "B", .value = kBlue}}, "Result"));
        const auto mc5 = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "mix_color",
            {{.socket = "Type", .value = std::string("mix")},
             {.socket = "Factor", .value = 0.5f},
             {.socket = "A", .value = kRed},
             {.socket = "B", .value = kBlue}}, "Result"));
        const auto mc1 = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "mix_color",
            {{.socket = "Type", .value = std::string("mix")},
             {.socket = "Factor", .value = 1.0f},
             {.socket = "A", .value = kRed},
             {.socket = "B", .value = kBlue}}, "Result"));
        const auto mcMul = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "mix_color",
            {{.socket = "Type", .value = std::string("multiply")},
             {.socket = "Factor", .value = 1.0f},
             {.socket = "A", .value = std::array{0.8f, 0.8f, 0.05f}},
             {.socket = "B", .value = std::array{0.05f, 0.8f, 0.8f}}}, "Result"));
        const auto mcAdd = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "mix_color",
            {{.socket = "Type", .value = std::string("add")},
             {.socket = "Factor", .value = 1.0f},
             {.socket = "A", .value = kRed},
             {.socket = "B", .value = kBlue}}, "Result"));
        require(mc0[0] > mc0[2] + 55.0 && mc1[2] > mc1[0] + 55.0, "mix_color(0/1) failed endpoints");
        require(mc5[0] > mc5[1] + 35.0 && mc5[2] > mc5[1] + 35.0, "mix_color(0.5) failed midpoint");
        require(mcMul[1] > mcMul[0] + 55.0 && mcMul[1] > mcMul[2] + 55.0, "mix_color(multiply) failed");
        require(mcAdd[0] > mcAdd[1] + 55.0 && mcAdd[2] > mcAdd[1] + 55.0, "mix_color(add) failed");
    }

    // 19. mix_float, 20. mix_vector, 21. mix_vector_non_uniform
    {
        const auto mf0 = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "mix_float",
            {{.socket = "Factor", .value = 0.0f}, {.socket = "A", .value = 0.05f}, {.socket = "B", .value = 0.85f}},
            "Result")));
        const auto mf5 = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "mix_float",
            {{.socket = "Factor", .value = 0.5f}, {.socket = "A", .value = 0.05f}, {.socket = "B", .value = 0.85f}},
            "Result")));
        const auto mf1 = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "mix_float",
            {{.socket = "Factor", .value = 1.0f}, {.socket = "A", .value = 0.05f}, {.socket = "B", .value = 0.85f}},
            "Result")));
        require(mf1 > mf5 + 30.0 && mf5 > mf0 + 40.0, "mix_float did not interpolate monotonically");

        const auto mv = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "mix_vector",
            {{.socket = "Factor", .value = 1.0f}, {.socket = "A", .value = kRed}, {.socket = "B", .value = kGreen}},
            "Result"));
        require(mv[1] > mv[0] + 55.0, "mix_vector(1.0) did not select B");

        const auto mvnu = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "mix_vector_non_uniform",
            {{.socket = "Factor", .value = std::array{1.0f, 0.0f, 0.0f}},
             {.socket = "A", .value = std::array{0.0f, 0.0f, 0.0f}},
             {.socket = "B", .value = std::array{0.85f, 0.85f, 0.85f}}},
            "Result"));
        require(mvnu[0] > mvnu[1] + 55.0 && mvnu[0] > mvnu[2] + 55.0,
                "mix_vector_non_uniform did not apply per-axis Factor");
    }

    // 22. combine_color & 23. separate_color (RGB & HSV)
    {
        const auto ccRgb = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "combine_color",
            {{.socket = "Type", .value = std::string("rgb")},
             {.socket = "Red", .value = 0.85f},
             {.socket = "Green", .value = 0.03f},
             {.socket = "Blue", .value = 0.03f}}, "Color"));
        require(ccRgb[0] > ccRgb[1] + 55.0, "combine_color(rgb) failed");

        const auto ccHsv = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "combine_color",
            {{.socket = "Type", .value = std::string("hsv")},
             {.socket = "Red", .value = 0.3333f},
             {.socket = "Green", .value = 1.0f},
             {.socket = "Blue", .value = 0.85f}}, "Color"));
        require(ccHsv[1] > ccHsv[0] + 55.0 && ccHsv[1] > ccHsv[2] + 55.0,
                "combine_color(hsv) hue=1/3 did not produce green");

        const auto sepR = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "separate_color",
            {{.socket = "Type", .value = std::string("rgb")}, {.socket = "Color", .value = kRed}}, "Red")));
        const auto sepG = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "separate_color",
            {{.socket = "Type", .value = std::string("rgb")}, {.socket = "Color", .value = kRed}}, "Green")));
        require(sepR > sepG + 100.0, "separate_color(rgb) failed");

        const auto sepSat = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "separate_color",
            {{.socket = "Type", .value = std::string("hsv")}, {.socket = "Color", .value = kGreen}}, "Green")));
        const auto sepSatGray = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "separate_color",
            {{.socket = "Type", .value = std::string("hsv")},
             {.socket = "Color", .value = std::array{0.5f, 0.5f, 0.5f}}}, "Green")));
        require(sepSat > sepSatGray + 100.0, "separate_color(hsv) saturation failed");
    }

    // 24. combine_xyz, 25. separate_xyz, 26. get_vector_component
    {
        const auto cxyz = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "combine_xyz",
            {{.socket = "X", .value = 0.03f}, {.socket = "Y", .value = 0.85f}, {.socket = "Z", .value = 0.03f}},
            "Vector"));
        require(cxyz[1] > cxyz[0] + 55.0 && cxyz[1] > cxyz[2] + 55.0, "combine_xyz failed");

        const auto sx = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "separate_xyz", {{.socket = "Vector", .value = kGreen}}, "X")));
        const auto sy = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "separate_xyz", {{.socket = "Vector", .value = kGreen}}, "Y")));
        require(sy > sx + 100.0, "separate_xyz failed");

        const auto gvc0 = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "get_vector_component",
            {{.socket = "Vector", .value = kBlue}, {.socket = "Index", .value = std::int32_t(0)}}, "Value")));
        const auto gvc2 = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "get_vector_component",
            {{.socket = "Vector", .value = kBlue}, {.socket = "Index", .value = std::int32_t(2)}}, "Value")));
        require(gvc2 > gvc0 + 100.0, "get_vector_component failed");
    }

    // 27. hsv, 28. gamma, 29. brightness_contrast
    {
        const auto hsvShift = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "hsv",
            {{.socket = "Hue", .value = 0.833333f},
             {.socket = "Saturation", .value = 1.0f},
             {.socket = "Value", .value = 1.0f},
             {.socket = "Fac", .value = 1.0f},
             {.socket = "Color", .value = kRed}}, "Color"));
        require(hsvShift[1] > hsvShift[0] + 55.0 && hsvShift[1] > hsvShift[2] + 55.0,
                "hsv hue shift from red did not produce green");

        const auto gamLo = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "gamma",
            {{.socket = "Color", .value = std::array{0.4f, 0.4f, 0.4f}}, {.socket = "Gamma", .value = 0.4f}},
            "Color")));
        const auto gamHi = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "gamma",
            {{.socket = "Color", .value = std::array{0.4f, 0.4f, 0.4f}}, {.socket = "Gamma", .value = 2.5f}},
            "Color")));
        require(gamLo > gamHi + 60.0, "gamma node did not darken with higher gamma");

        const auto bcHi = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "brightness_contrast",
            {{.socket = "Color", .value = std::array{0.35f, 0.35f, 0.35f}},
             {.socket = "Bright", .value = 0.4f},
             {.socket = "Contrast", .value = 0.2f}}, "Color")));
        const auto bcLo = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "brightness_contrast",
            {{.socket = "Color", .value = std::array{0.35f, 0.35f, 0.35f}},
             {.socket = "Bright", .value = -0.2f},
             {.socket = "Contrast", .value = 0.2f}}, "Color")));
        require(bcHi > bcLo + 80.0, "brightness_contrast did not adjust brightness");
    }

    // 30. map_range, 31. vector_map_range, 32. clamp
    {
        const auto mrMid = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "map_range",
            {{.socket = "Value", .value = 5.0f},
             {.socket = "From Min", .value = 0.0f},
             {.socket = "From Max", .value = 10.0f},
             {.socket = "To Min", .value = 0.0f},
             {.socket = "To Max", .value = 1.0f}}, "Result")));
        const auto mrClamp = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "map_range",
            {{.socket = "Value", .value = 25.0f},
             {.socket = "From Min", .value = 0.0f},
             {.socket = "From Max", .value = 10.0f},
             {.socket = "To Min", .value = 0.0f},
             {.socket = "To Max", .value = 0.4f},
             {.socket = "Clamp", .value = true}}, "Result")));
        require(mrMid > 120.0 && mrClamp < mrMid - 10.0, "map_range failed mapping or clamping");

        const auto vmr = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "vector_map_range",
            {{.socket = "Vector", .value = std::array{1.0f, 5.0f, 10.0f}},
             {.socket = "From_Min_FLOAT3", .value = std::array{0.0f, 0.0f, 0.0f}},
             {.socket = "From_Max_FLOAT3", .value = std::array{10.0f, 10.0f, 10.0f}},
             {.socket = "To_Min_FLOAT3", .value = std::array{0.0f, 0.0f, 0.0f}},
             {.socket = "To_Max_FLOAT3", .value = std::array{1.0f, 1.0f, 1.0f}}}, "Vector"));
        require(vmr[2] > vmr[1] + 20.0 && vmr[1] > vmr[0] + 40.0, "vector_map_range failed");

        const auto clHi = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "clamp",
            {{.socket = "Value", .value = 2.0f}, {.socket = "Min", .value = 0.1f}, {.socket = "Max", .value = 0.3f}},
            "Result")));
        const auto clLo = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "clamp",
            {{.socket = "Value", .value = -1.0f}, {.socket = "Min", .value = 0.1f}, {.socket = "Max", .value = 0.3f}},
            "Result")));
        require(clHi > clLo + 30.0 && clHi < 190.0, "clamp failed min/max bounds");
    }

    // 33. math, 34. boolean_math, 35. integer_math
    {
        const auto mAdd = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "math",
            {{.socket = "Type", .value = std::string("add")},
             {.socket = "Value1", .value = 0.25f}, {.socket = "Value2", .value = 0.6f}}, "Value")));
        const auto mMul = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "math",
            {{.socket = "Type", .value = std::string("multiply")},
             {.socket = "Value1", .value = 0.25f}, {.socket = "Value2", .value = 0.2f}}, "Value")));
        const auto mPow = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "math",
            {{.socket = "Type", .value = std::string("power")},
             {.socket = "Value1", .value = 0.5f}, {.socket = "Value2", .value = 3.0f}}, "Value")));
        const auto mSin = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "math",
            {{.socket = "Type", .value = std::string("sine")},
             {.socket = "Value1", .value = kHalfPi}}, "Value")));
        require(mAdd > mMul + 100.0 && mSin > mPow + 60.0, "math(add/multiply/power/sine) failed");

        const auto bmAnd = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "boolean_math",
            {{.socket = "Type", .value = std::string("and")},
             {.socket = "Boolean1", .value = std::int32_t(1)},
             {.socket = "Boolean2", .value = std::int32_t(1)}}, "Boolean")));
        const auto bmXor = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "boolean_math",
            {{.socket = "Type", .value = std::string("xor")},
             {.socket = "Boolean1", .value = std::int32_t(1)},
             {.socket = "Boolean2", .value = std::int32_t(1)}}, "Boolean")));
        require(bmAnd > bmXor + 150.0, "boolean_math(and vs xor) failed");

        auto evalIntScaled = [&](std::string op, std::int32_t a, std::int32_t b) {
            CyclesMaterialNode mat;
            const auto im = mat.graph.addNode({.type = "integer_math", .inputs = {
                {.socket = "Type", .value = std::move(op)},
                {.socket = "Value1", .value = a},
                {.socket = "Value2", .value = b},
            }});
            const auto div = mat.graph.addNode({.type = "math", .inputs = {
                {.socket = "Type", .value = std::string("divide")},
                {.socket = "Value2", .value = 10.0f},
            }});
            mat.graph.connect({.fromNode = im, .output = "Value", .toNode = div, .input = "Value1"});
            attachEmission(mat, div, "Value");
            return luma(meanCenterRgb(renderMat(hub, dag, box, std::move(mat))));
        };
        const auto imAdd = evalIntScaled("add", 1, 1);
        const auto imMul = evalIntScaled("multiply", 3, 3);
        require(imMul > imAdd + 60.0, "integer_math(add vs multiply) failed");
    }

    // 36. vector_math, 37. vector_rotate, 38. vector_transform
    {
        const auto vmDot1 = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "vector_math",
            {{.socket = "Type", .value = std::string("dot_product")},
             {.socket = "Vector1", .value = std::array{1.0f, 0.0f, 0.0f}},
             {.socket = "Vector2", .value = std::array{1.0f, 0.0f, 0.0f}}}, "Value")));
        const auto vmDot0 = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "vector_math",
            {{.socket = "Type", .value = std::string("dot_product")},
             {.socket = "Vector1", .value = std::array{1.0f, 0.0f, 0.0f}},
             {.socket = "Vector2", .value = std::array{0.0f, 1.0f, 0.0f}}}, "Value")));
        const auto vmLen = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "vector_math",
            {{.socket = "Type", .value = std::string("length")},
             {.socket = "Vector1", .value = std::array{0.6f, 0.8f, 0.0f}}}, "Value")));
        const auto vmNorm = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "vector_math",
            {{.socket = "Type", .value = std::string("normalize")},
             {.socket = "Vector1", .value = std::array{0.0f, 5.0f, 0.0f}}}, "Vector"));
        require(vmDot1 > vmDot0 + 150.0 && vmLen > 200.0, "vector_math(dot_product/length) failed");
        require(vmNorm[1] > vmNorm[0] + 55.0 && vmNorm[1] > vmNorm[2] + 55.0,
                "vector_math(normalize) failed");

        const auto vr = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "vector_rotate",
            {{.socket = "Type", .value = std::string("z_axis")},
             {.socket = "Vector", .value = std::array{0.85f, 0.0f, 0.0f}},
             {.socket = "Angle", .value = kHalfPi}}, "Vector"));
        require(vr[1] > vr[0] + 55.0 && vr[1] > vr[2] + 55.0,
                "vector_rotate around Z by pi/2 did not rotate X to Y");

        const auto vtGreen = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "vector_transform",
            {{.socket = "Type", .value = std::string("vector")},
             {.socket = "Convert From", .value = std::string("object")},
             {.socket = "Convert To", .value = std::string("world")},
             {.socket = "Vector", .value = kGreen}}, "Vector"));
        const auto vtRed = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "vector_transform",
            {{.socket = "Type", .value = std::string("vector")},
             {.socket = "Convert From", .value = std::string("object")},
             {.socket = "Convert To", .value = std::string("world")},
             {.socket = "Vector", .value = kRed}}, "Vector"));
        require(vtGreen[1] > vtGreen[0] + 55.0 && vtRed[0] > vtRed[1] + 55.0,
                "vector_transform failed");
    }

    // 39. rgb_curves, 40. vector_curves, 41. float_curve, 42. rgb_ramp
    {
        const std::vector<std::array<float, 3>> redCurve{{1.0f, 0.0f, 0.0f}, {0.9f, 0.05f, 0.05f}};
        const auto rc = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "rgb_curves",
            {{.socket = "Curves", .value = redCurve},
             {.socket = "Min X", .value = 0.0f},
             {.socket = "Max X", .value = 1.0f},
             {.socket = "Fac", .value = 1.0f},
             {.socket = "Color", .value = std::array{0.5f, 0.5f, 0.5f}}}, "Color"));
        require(rc[0] > rc[1] + 55.0 && rc[0] > rc[2] + 55.0, "rgb_curves failed");

        const std::vector<std::array<float, 3>> greenCurve{{0.0f, 0.9f, 0.0f}, {0.05f, 0.9f, 0.05f}};
        const auto vc = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "vector_curves",
            {{.socket = "Curves", .value = greenCurve},
             {.socket = "Min X", .value = 0.0f},
             {.socket = "Max X", .value = 1.0f},
             {.socket = "Fac", .value = 1.0f},
             {.socket = "Vector", .value = std::array{0.5f, 0.5f, 0.5f}}}, "Vector"));
        require(vc[1] > vc[0] + 55.0 && vc[1] > vc[2] + 55.0, "vector_curves failed");

        const std::vector<float> invCurve{0.95f, 0.05f};
        const auto fcLo = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "float_curve",
            {{.socket = "Curve", .value = invCurve},
             {.socket = "Min X", .value = 0.0f},
             {.socket = "Max X", .value = 1.0f},
             {.socket = "Factor", .value = 1.0f},
             {.socket = "Value", .value = 0.1f}}, "Value")));
        const auto fcHi = luma(meanCenterRgb(renderNodeOutput(
            hub, dag, box, "float_curve",
            {{.socket = "Curve", .value = invCurve},
             {.socket = "Min X", .value = 0.0f},
             {.socket = "Max X", .value = 1.0f},
             {.socket = "Factor", .value = 1.0f},
             {.socket = "Value", .value = 0.9f}}, "Value")));
        require(fcLo > fcHi + 100.0, "float_curve failed decreasing curve evaluation");

        const std::vector<std::array<float, 3>> ramp{kRed, kBlue};
        const std::vector<float> alpha{1.0f, 1.0f};
        const auto rr0 = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "rgb_ramp",
            {{.socket = "Ramp", .value = ramp},
             {.socket = "Ramp Alpha", .value = alpha},
             {.socket = "Interpolate", .value = true},
             {.socket = "Fac", .value = 0.0f}}, "Color"));
        const auto rr5 = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "rgb_ramp",
            {{.socket = "Ramp", .value = ramp},
             {.socket = "Ramp Alpha", .value = alpha},
             {.socket = "Interpolate", .value = true},
             {.socket = "Fac", .value = 0.5f}}, "Color"));
        const auto rr1 = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "rgb_ramp",
            {{.socket = "Ramp", .value = ramp},
             {.socket = "Ramp Alpha", .value = alpha},
             {.socket = "Interpolate", .value = true},
             {.socket = "Fac", .value = 1.0f}}, "Color"));
        require(rr0[0] > rr0[2] + 55.0 && rr1[2] > rr1[0] + 55.0, "rgb_ramp endpoints failed");
        require(rr5[0] > rr5[1] + 35.0 && rr5[2] > rr5[1] + 35.0, "rgb_ramp interpolation failed");
    }

    // 43. wavelength & 44. blackbody
    {
        const auto wlRed = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "wavelength", {{.socket = "Wavelength", .value = 650.0f}}, "Color"));
        const auto wlBlue = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "wavelength", {{.socket = "Wavelength", .value = 460.0f}}, "Color"));
        require(wlRed[0] > wlRed[2] + 55.0 && wlBlue[2] > wlBlue[0] + 55.0,
                "wavelength(650nm vs 460nm) did not produce red vs blue");

        const auto bbWarm = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "blackbody", {{.socket = "Temperature", .value = 2000.0f}}, "Color"));
        const auto bbCool = meanCenterRgb(renderNodeOutput(
            hub, dag, box, "blackbody", {{.socket = "Temperature", .value = 9000.0f}}, "Color"));
        require(bbWarm[0] > bbWarm[2] + 55.0 && bbCool[2] > bbCool[0] + 5.0 && bbCool[2] > bbWarm[2] + 50.0,
                "blackbody(2000K vs 9000K) did not shift from warm to cool");
    }
}

} // namespace

int main(int argc, char** argv) {
    try {
        GraphicsHubConfig cfg{.enableValidation = true, .cyclesReplyTimeoutMs = 30000U};
        if (argc == 2) {
            cfg.cyclesWorkerPath = argv[1];
        } else {
            require(argc == 1, "usage: stucanvas_cycles_node_acceptance_part1_tests [worker-path]");
        }
        GraphicsHub hub(cfg);
        GeoArtDag dag;
        const auto box = dag.createBoxMesh3({.size = {.x = 1.4, .y = 1.4, .z = 1.4}, .centered = true});
        testProceduralTexturesAndCoords(hub, dag, box);
        testMathColorVectorCurves(hub, dag, box);
        std::cout << "Cycles node acceptance part 1 tests passed\n";
    } catch (const std::exception& e) {
        std::cerr << "Cycles node acceptance part 1 tests failed: " << e.what() << '\n';
        return 1;
    }
    return 0;
}
