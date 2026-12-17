#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

import stucanvas;

namespace {
using namespace stucanvas::art;
using namespace stucanvas::geometry;
using namespace stucanvas::graphics;
using namespace stucanvas::svgx;
using PlotInterval = StuPlot::IntervalSet<double>;
constexpr std::uint32_t fps = 60;
constexpr double pixelsPerUnit = 220.0;
constexpr std::size_t levels = 8;
constexpr std::array<float, levels> pointWidths{12.f, 9.f, 7.f, 5.5f, 4.3f, 3.3f, 2.6f, 2.f};
constexpr double gridDuration = 4.8;
constexpr double formulaDuration = 1.6;
constexpr double plotStart = gridDuration + formulaDuration;
constexpr double stepTime = 1.14;
constexpr double heartFadeStart = 16.7;
constexpr double circleStart = 18.1;
constexpr double rotateStart = 27.2;
constexpr double rotateDuration = 2.6;
constexpr double zStart = rotateStart + rotateDuration;
constexpr double zLength = 1.65;
constexpr double sphereStart = 34.0;
constexpr double sphereStep = 1.0;
constexpr std::size_t sphereLevels = 6;
constexpr double meshStart = 40.5;
constexpr double orbitStart = 41.5;
constexpr double orbitDuration = 6.0;
constexpr double returnHold = 0.7;
constexpr double secondOrbit = orbitStart + orbitDuration + returnHold;
constexpr int frameCount = 3300; // 55 seconds at 60 fps.
constexpr double tau = 6.283185307179586;

constexpr auto grid = R"typ(#set page(width: 1920pt, height: 1080pt, margin: 0pt, fill: none)
#import "@preview/cetz:0.3.4"
#place(center + horizon, cetz.canvas(length: 55pt, {
  import cetz.draw: grid, rect, line, content
  grid((-8, -6), (8, 6), step: 1,
    stroke: (paint: rgb("#662B45"), thickness: 0.85pt, cap: "butt"))
  rect((-8, -6), (8, 6), stroke: 1.15pt + rgb("#90445F"))
  let axis = 1.65pt + rgb("#B35A79")
  line((-9.35, 0), (9.35, 0), stroke: axis, mark: (end: ">"))
  line((0, -7.20), (0, 7.20), stroke: axis, mark: (end: ">"))
  content((9.06, -0.47), text(size: 24pt, fill: rgb("#E39AB2"))[$x$])
  content((0.44, 6.94), text(size: 24pt, fill: rgb("#E39AB2"))[$y$])
}))
)typ";

constexpr auto formula = R"typ(#set page(width: 1920pt, height: 1080pt, margin: 0pt, fill: none)
#set text(size: 41pt, fill: rgb("#F7C2CF"))
#place(top + center, dy: 72pt, block[$(x^2 + y^2 - 1)^3 - x^2 y^3 = 0$])
)typ";

constexpr auto circleFormula = R"typ(#set page(width: 1920pt, height: 1080pt, margin: 0pt, fill: none)
#set text(size: 41pt, fill: white)
#place(top + center, dy: 72pt, block[$x^2 + y^2 = 1$])
)typ";

constexpr auto sphereFormula = R"typ(#set page(width: 1920pt, height: 1080pt, margin: 0pt, fill: none)
#set text(size: 41pt, fill: white)
#place(top + center, dy: 72pt, block[$x^2 + y^2 + z^2 = 1$])
)typ";

constexpr auto zGlyph = R"typ(#set page(width: 1920pt, height: 1080pt, margin: 0pt, fill: none)
#place(top + left, dx: 977pt, dy: 220pt, text(size: 24pt, fill: rgb("#E39AB2"))[$z$])
)typ";

Mat4dColMajor cameraProjection(double t) {
    // Evaluate a cubic Bezier (0,0), (1/3,0), (2/3,1), (1,1).
    const double u = std::clamp((t - rotateStart) / rotateDuration, 0.0, 1.0);
    const double eased = 3.0 * (1.0 - u) * u * u + u * u * u;
    const auto turn = [t](double start) {
        const double x = std::clamp((t - start) / orbitDuration, 0.0, 1.0);
        return x * x * (3.0 - 2.0 * x);
    };
    // Camera azimuth decreases as this view-matrix yaw increases.
    const double yaw = 0.55 * eased + tau * (turn(secondOrbit) - turn(orbitStart));
    const double tilt = 1.02 * eased;
    const double c = std::cos(yaw), s = std::sin(yaw);
    const double ct = std::cos(tilt), st = std::sin(tilt);
    constexpr double sx = 2.0 * pixelsPerUnit / 1920.0;
    constexpr double sy = 2.0 * pixelsPerUnit / 1080.0;
    constexpr double depth = 0.12;
    return {.cols = {
        sx * c, -sy * ct * s, depth * st * s, 0,
        -sx * s, -sy * ct * c, depth * st * c, 0,
        0, -sy * st, -depth * ct, 0,
        0, 0, 0.5, 1,
    }};
}

std::uint32_t typstSource(GeoArtDag& dag, std::string_view text, std::uint32_t w, std::uint32_t h) {
    return dag.createSvgX(createSVGXFromTypstString({
        .typstUtf8 = text, .targetCanvasRect = {.maxX = static_cast<double>(w), .maxY = static_cast<double>(h)},
    }));
}

double smooth(double t) {
    const double x = std::clamp(t, 0.0, 1.0);
    return x * x * (3.0 - 2.0 * x);
}

std::uint32_t writing(GeoArtDag& dag, std::uint32_t src, std::uint32_t w,
                      bool isGrid, bool skiaReference) {
    const SvgXWriteAnimationConfig config{
        .strokeRatio = isGrid ? 1.0 : 0.68, .fillStartRatio = isGrid ? 1.0 : 0.58,
        .order = isGrid ? SvgXWriteOrder::Sequential : SvgXWriteOrder::Staggered,
        .lagRatio = 0.18,
        .strokeEasing = isGrid ? SvgXWriteEasing::Linear : SvgXWriteEasing::EaseInOutCubic,
        .synthesizedStrokeWidth = static_cast<double>(w) / 1920.0,
    };
    if (skiaReference) return dag.createSvgXWrite({.svgxNodeId = src, .config = config});
    const auto canvas = dag.createSvgXToSCanvas({.svgxNodeId = src});
    return dag.createSCanvasWrite({.scanvasNodeId = canvas, .config = config});
}
} // namespace

int main(int argc, char** argv) try {
    if (argc < 2 || argc > 4 || (argc == 4 && std::string_view(argv[3]) != "skia")) {
        throw std::invalid_argument("usage: stucanvas_heart_video OUTPUT [PREVIEW_SECONDS [skia]]");
    }
    const bool preview = argc >= 3;
    const bool skiaReference = argc == 4;
    const double previewTime = preview ? std::stod(argv[2]) : 0.0;
    const auto w = preview ? 1920U : 7680U;
    const auto h = preview ? 1080U : 4320U;
    GraphicsHub hub({.enableValidation = false});
    GeoArtDag dag;
    const auto black = dag.createSCanvas({});
    if (!std::isfinite(previewTime) || (skiaReference && previewTime >= heartFadeStart)) {
        throw std::invalid_argument("preview time must be finite; Skia reference is only for the original section");
    }
    const auto gridSource = typstSource(dag, grid, w, h);
    const auto heartSource = typstSource(dag, formula, w, h);
    const auto circleSource = typstSource(dag, circleFormula, w, h);
    const auto gridNode = writing(dag, gridSource, w, true, skiaReference);
    const auto formulaNode = writing(dag, heartSource, w, false, skiaReference);
    const auto morph = dag.createSCanvasMorph({.sourceSvgXNodeId = heartSource, .targetSvgXNodeId = circleSource});
    const auto sphereSource = typstSource(dag, sphereFormula, w, h);
    const auto sphereMorph = dag.createSCanvasMorph({.sourceSvgXNodeId = circleSource, .targetSvgXNodeId = sphereSource});
    const auto zLabel = writing(dag, typstSource(dag, zGlyph, w, h), w, false, false);
    const double scale = static_cast<double>(w) / 1920.0;
    const VectorPathStyle axisStyle{.stroke = SvgXColor{179, 90, 121, 255}, .strokeWidth = 1.65 * scale};
    const auto axisCanvas = dag.createSCanvas({.paths = {
        {.segments = {{.verb = VectorPathVerb::MoveTo, .p0 = {0, 0, -zLength}},
                      {.verb = VectorPathVerb::LineTo, .p0 = {0, 0, zLength}}}, .style = axisStyle},
        {.segments = {{.verb = VectorPathVerb::MoveTo, .p0 = {-0.027, 0, zLength - 0.043}},
                      {.verb = VectorPathVerb::LineTo, .p0 = {0, 0, zLength}},
                      {.verb = VectorPathVerb::LineTo, .p0 = {0.027, 0, zLength - 0.043}}}, .style = axisStyle},
    }});
    const auto zAxis = dag.createSCanvasWrite({.scanvasNodeId = axisCanvas, .config = {
        .strokeRatio = 1.0, .order = SvgXWriteOrder::Sequential, .strokeEasing = SvgXWriteEasing::EaseInOutCubic,
    }});
    const auto seekWrite = [&](std::uint32_t node, double progress) {
        if (skiaReference) dag.modifySvgXWrite({.nodeId = node, .progress = progress});
        else dag.modifySCanvasWrite({.nodeId = node, .progress = progress});
    };
    const auto makeClouds = [&](bool isCircle) {
        std::array<std::uint32_t, levels> nodes{};
        for (std::size_t i = 0; i < levels; ++i) {
            nodes[i] = dag.createImplicitPlot2({
                .func = [isCircle](const PlotInterval& x, const PlotInterval& y) {
                    const auto x2 = x * x;
                    const auto y2 = y * y;
                    const auto radius = x2 + y2 - 1.0;
                    if (isCircle) return radius;
                    return radius * radius * radius - x2 * y2 * y;
                },
                .xMin = -1.6, .xMax = 1.6, .yMin = -1.6, .yMax = 1.6,
                .samplingThreshold = 0.00001, .maxDepth = 3 + i,
            });
            const auto color = isCircle ? std::array{1.f, 1.f, 1.f, 1.f} : std::array{0.91f, 0.29f, 0.45f, 1.f};
            const auto style = dag.createArt(ArtPayload{VectorArtNode{
                .primaryColor = color, .shadingMode = VectorShadingMode::Unlit,
                .strokeWidthPx = pointWidths[i] * static_cast<float>(scale),
                .aaFeatherPx = 1.1f * static_cast<float>(scale),
                .enableLighting = false, .depthTest = false, .depthWrite = false,
            }});
            dag.modifyArt(nodes[i], style);
        }
        return nodes;
    };
    const auto hearts = makeClouds(false);
    const auto circles = makeClouds(true);
    std::array<std::uint32_t, levels> spheres{};
    for (std::size_t i = 0; i < sphereLevels; ++i) {
        spheres[i] = dag.createImplicitPlot3({
            .func = [](const PlotInterval& x, const PlotInterval& y, const PlotInterval& z) {
                return x * x + y * y + z * z - 1.0;
            },
            .xMin = -1.25, .xMax = 1.25, .yMin = -1.25, .yMax = 1.25,
            .zMin = -1.25, .zMax = 1.25, .samplingThreshold = 0.001, .maxDepth = 2 + i,
        });
        dag.modifyArt(spheres[i], dag.createArt(ArtPayload{VectorArtNode{
            .primaryColor = {0.94f, 0.97f, 1.f, 1.f}, .shadingMode = VectorShadingMode::Unlit,
            .strokeWidthPx = pointWidths[i + 2] * static_cast<float>(scale),
            .aaFeatherPx = 0.75f * static_cast<float>(scale), .enableLighting = false,
        }}));
    }
    const auto sphereMesh = dag.createSphereMesh3({.radius = 1.0, .circularSegments = 160});
    dag.modifyArt(sphereMesh, dag.createArt(ArtPayload{VectorArtNode{
        .primaryColor = {0.24f, 0.44f, 0.56f, 0.27f}, .secondaryColor = {0.72f, 0.88f, 0.96f, 1.f},
        .shadingMode = VectorShadingMode::Unlit, .enableLighting = false,
        .gridScale = 16.f, .wireframeOverlay = true, .depthWrite = false,
    }}));
    dag.evaluate();
    for (std::size_t i = 0; i < sphereLevels; ++i) {
        std::cerr << "Sphere subdivision " << i + 1 << ": "
                  << dag.assets().pointCloud3(dag.node(spheres[i]).output).count << " points\n";
    }

    const auto background = hub.cmdDraw({.width = w, .height = h, .dag = &dag,
        .items = {{.nodeId = black}}, .clearColor = {0, 0, 0, 1}});
    const double worldPerPixel = 1.0 / (pixelsPerUnit * scale);
    const Mat4dColMajor gridModel{.cols = {
        worldPerPixel, 0, 0, 0,
        0, -worldPerPixel, 0, 0,
        0, 0, 1, 0,
        -1920.0 / (2 * pixelsPerUnit), 1080.0 / (2 * pixelsPerUnit), 0, 1,
    }};
    const auto drawWorld = [&](std::uint32_t node, const Mat4dColMajor& projection,
                               const Mat4dColMajor& model = Mat4dColMajor::identity()) {
        return hub.cmdDraw({.width = w, .height = h, .dag = &dag,
            .items = {{.nodeId = node, .modelMatrixColMajor = model}},
            .camera = {.eye = {-50.0 * projection.cols[2], -50.0 * projection.cols[6], -50.0 * projection.cols[10]}},
            .viewProjectionMatrixColMajor = projection, .useExplicitViewProjection = true,
            .ambientColor = {0.56f, 0.58f, 0.62f}, .clearColor = {0, 0, 0, 0}});
    };
    std::array<GpuImageHandle, levels> pointLayers{};
    const std::array<std::uint32_t, levels>* cachedCloud = nullptr;
    double cachedCamera = -1.0;
    const auto updateCloud = [&](const auto& source, std::size_t count, std::size_t index,
                                 double cameraTime, const Mat4dColMajor& projection) {
        if (cachedCloud != &source || cachedCamera != cameraTime) {
            pointLayers = {};
            cachedCloud = &source;
            cachedCamera = cameraTime;
        }
        // Only two adjacent subdivision levels can contribute to a frame.
        for (std::size_t i = 0; i < levels; ++i) {
            if (i != index && i != index + 1) pointLayers[i] = {};
        }
        if (!pointLayers[index]) pointLayers[index] = drawWorld(source[index], projection);
        if (index + 1 < count && !pointLayers[index + 1]) pointLayers[index + 1] = drawWorld(source[index + 1], projection);
    };

    VideoEncoder encoder;
    if (!preview) encoder = hub.createVideoEncoder({.outputPath = argv[1], .width = w, .height = h,
        .fps = fps, .bitrate = 75000000, .gopSize = fps, .codec = VideoCodecKind::HEVC});
    GpuImageHandle gridImage, formulaImage, zImage, zLabelImage, meshImage;
    double lastGrid = -1, lastFormula = -1, lastMorph = -1, lastSphereMorph = -1;
    double lastCamera = -1, lastAxis = -1, lastLabel = -1;
    const auto count = preview ? 1 : frameCount;
    for (int f = 0; f < count; ++f) {
        const double t = preview ? previewTime : static_cast<double>(f) / fps;
        const double gridProgress = std::clamp(t / gridDuration, 0.0, 1.0);
        const double formulaProgress = smooth((t - gridDuration) / formulaDuration);
        const double cameraTime = t < orbitStart ? std::clamp(t, rotateStart, zStart)
            : (t < secondOrbit ? std::min(t, orbitStart + orbitDuration) : std::min(t, secondOrbit + orbitDuration));
        const auto projection = cameraProjection(cameraTime);
        const bool cameraChanged = cameraTime != lastCamera;
        if (gridProgress != lastGrid || cameraChanged) {
            if (gridProgress != lastGrid) seekWrite(gridNode, gridProgress);
            gridImage = skiaReference ? hub.cmdDraw({.width = w, .height = h, .dag = &dag,
                .items = {{.nodeId = gridNode}}, .clearColor = {0, 0, 0, 0}})
                : drawWorld(gridNode, projection, gridModel);
            lastGrid = gridProgress;
            lastCamera = cameraTime;
        }
        if (t < circleStart && formulaProgress != lastFormula) {
            seekWrite(formulaNode, formulaProgress);
            formulaImage = hub.cmdDraw({.width = w, .height = h, .dag = &dag,
                .items = {{.nodeId = formulaNode}}, .clearColor = {0, 0, 0, 0}});
            lastFormula = formulaProgress;
        } else if (t >= sphereStart) {
            const double progress = smooth((t - sphereStart) / 1.2);
            if (progress != lastSphereMorph) {
                dag.modifySCanvasMorph({.nodeId = sphereMorph, .progress = progress});
                formulaImage = hub.cmdDraw({.width = w, .height = h, .dag = &dag,
                    .items = {{.nodeId = sphereMorph}}, .clearColor = {0, 0, 0, 0}});
                lastSphereMorph = progress;
            }
        } else if (t >= circleStart) {
            const double progress = smooth((t - circleStart) / 1.6);
            if (progress != lastMorph) {
                dag.modifySCanvasMorph({.nodeId = morph, .progress = progress});
                formulaImage = hub.cmdDraw({.width = w, .height = h, .dag = &dag,
                    .items = {{.nodeId = morph}}, .clearColor = {0, 0, 0, 0}});
                lastMorph = progress;
            }
        }
        std::vector<BlendLayer> overlays{{.image = gridImage}, {.image = formulaImage}};
        const bool isSphere = t >= sphereStart;
        const bool isCircle = t >= circleStart;
        const double start = isSphere ? sphereStart : (isCircle ? circleStart : plotStart);
        const double phase = (t - start) / (isSphere ? sphereStep : stepTime);
        const double heartFade = 1.0 - smooth((t - heartFadeStart) / (circleStart - heartFadeStart));
        const double circleFade = 1.0 - smooth((t - (sphereStart - 0.8)) / 0.8);
        if (phase >= 0.0 && t < meshStart && (isCircle || heartFade > 0.0)) {
            const auto cloudCount = isSphere ? sphereLevels : levels;
            const auto& clouds = isSphere ? spheres : (isCircle ? circles : hearts);
            const double capped = std::min(phase, static_cast<double>(cloudCount - 1));
            const auto index = static_cast<std::size_t>(capped);
            const double fraction = capped - static_cast<double>(index);
            const float next = static_cast<float>(smooth((fraction - 0.13) / 0.84));
            const double fade = isSphere ? 1.0 : (isCircle ? circleFade : heartFade);
            const float reveal = static_cast<float>(smooth((t - start) / 0.56) * fade);
            updateCloud(clouds, cloudCount, index, cameraTime, projection);
            overlays.push_back({.image = pointLayers[index], .opacity = reveal * (1.f - next)});
            if (index + 1 < cloudCount && next > 0.f) {
                overlays.push_back({.image = pointLayers[index + 1], .opacity = reveal * next});
            }
        }
        if (t >= zStart) {
            const double axisProgress = std::clamp((t - zStart) / 2.0, 0.0, 1.0);
            const double labelProgress = smooth((t - zStart - 2.0) / 0.8);
            if (axisProgress != lastAxis || cameraChanged) {
                if (axisProgress != lastAxis) dag.modifySCanvasWrite({.nodeId = zAxis, .progress = axisProgress});
                zImage = drawWorld(zAxis, projection);
                lastAxis = axisProgress;
            }
            if (labelProgress != lastLabel) {
                dag.modifySCanvasWrite({.nodeId = zLabel, .progress = labelProgress});
                zLabelImage = hub.cmdDraw({.width = w, .height = h, .dag = &dag,
                    .items = {{.nodeId = zLabel}}, .clearColor = {0, 0, 0, 0}});
                lastLabel = labelProgress;
            }
            overlays.push_back({.image = zImage});
            overlays.push_back({.image = zLabelImage});
        }
        if (t >= meshStart) {
            pointLayers = {};
            if (!meshImage || cameraChanged) meshImage = drawWorld(sphereMesh, projection);
            overlays.push_back({.image = meshImage});
        }
        const auto image = hub.cmdBlendImages(background, overlays, w, h);
        if (preview) hub.exportPng(image, argv[1]);
        else hub.cmdEncodeVideoFrame(encoder, image, f);
        hub.submitAndReclaim();
        if (f % static_cast<int>(fps) == 0) std::cerr << "Frame " << f << " / " << count << '\n';
    }
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
