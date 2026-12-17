#include <imgui.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

import stucanvas;

namespace {

using namespace stucanvas::graphics;
using namespace stucanvas::svgx;
using stucanvas::geometry::SvgXWriteAnimationConfig;
using stucanvas::geometry::SvgXWriteEasing;
using stucanvas::geometry::SvgXWriteOrder;

constexpr double kPi = 3.14159265358979323846;

// Alternating Dirichlet Eta series for Riemann Zeta in the critical strip (Re(s) > 0, s != 1)
std::complex<double> evalRiemannZeta(double sigma, double t) {
    const std::complex<double> s(sigma, t);
    std::complex<double> eta(0.0, 0.0);
    constexpr int N = 56;
    for (int n = 1; n <= N; ++n) {
        const double sign = ((n & 1) == 1) ? 1.0 : -1.0;
        eta += sign * std::exp(-s * std::log(static_cast<double>(n)));
    }
    const std::complex<double> denom = 1.0 - std::exp((1.0 - s) * std::log(2.0));
    if (std::abs(denom) < 1e-6) {
        return std::complex<double>(4.0, 0.0);
    }
    return eta / denom;
}

// Approximate logarithmic integral Li(x) for x >= 2
double evalLi(double x) {
    if (x <= 1.05) return 0.0;
    const double u = std::log(x);
    double sum = 0.0;
    double term = u;
    double fact = 1.0;
    for (int k = 1; k <= 14; ++k) {
        sum += term / (static_cast<double>(k) * fact);
        term *= u;
        fact *= static_cast<double>(k + 1);
    }
    return 0.5772156649 + std::log(u) + sum;
}

int evalPrimePi(double x) {
    static constexpr std::array<int, 11> kPrimes{{2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31}};
    int c = 0;
    for (int p : kPrimes) {
        if (static_cast<double>(p) <= x) ++c;
    }
    return c;
}

SvgXNode makeLineNode(double x0, double y0, double x1, double y1,
                      SvgXColor col, double width, double opacity = 1.0,
                      double trimStop = 1.0, std::vector<double> dash = {}) {
    SvgXNode n{};
    SvgXPath p{};
    p.segments = {
        {SvgXPathVerb::MoveTo, x0, y0},
        {SvgXPathVerb::LineTo, x1, y1},
    };
    p.stroke.present = true;
    p.stroke.width = width;
    p.stroke.opacity = opacity;
    p.stroke.lineCap = SvgXLineCap::Round;
    p.stroke.dasharray = std::move(dash);
    p.stroke.paint.kind = SvgXPaintKind::Color;
    p.stroke.paint.color = col;
    if (trimStop < 0.9999) {
        n.skia.trimPath = {.enabled = true, .startT = 0.0, .stopT = std::clamp(trimStop, 0.0, 1.0), .inverted = false, .strokeOnly = true};
    }
    n.payload = std::move(p);
    return n;
}

SvgXNode makeConicCircleNode(double cx, double cy, double r,
                             SvgXColor fillCol, double fillOp,
                             SvgXColor strokeCol, double strokeW,
                             double glowSigma = 0.0) {
    constexpr double k = 0.7071067811865476;
    SvgXNode n{};
    SvgXPath p{};
    p.segments = {
        {SvgXPathVerb::MoveTo, cx + r, cy},
        {SvgXPathVerb::ConicTo, cx + r, cy + r, cx, cy + r, 0.0, 0.0, k},
        {SvgXPathVerb::ConicTo, cx - r, cy + r, cx - r, cy, 0.0, 0.0, k},
        {SvgXPathVerb::ConicTo, cx - r, cy - r, cx, cy - r, 0.0, 0.0, k},
        {SvgXPathVerb::ConicTo, cx + r, cy - r, cx + r, cy, 0.0, 0.0, k},
        {SvgXPathVerb::Close},
    };
    if (fillOp > 0.0) {
        p.fill.present = true;
        p.fill.opacity = fillOp;
        p.fill.paint.kind = SvgXPaintKind::Color;
        p.fill.paint.color = fillCol;
    }
    if (strokeW > 0.0) {
        p.stroke.present = true;
        p.stroke.width = strokeW;
        p.stroke.paint.kind = SvgXPaintKind::Color;
        p.stroke.paint.color = strokeCol;
    }
    if (glowSigma > 0.0) {
        n.skia.dropShadow = {true, false, 0.0, 0.0, glowSigma, glowSigma, strokeCol};
    }
    n.payload = std::move(p);
    return n;
}

// Accurate 2D Coordinate Grid with animated draw-in, arrowheads, and optional shaded strip
struct CoordGrid2D {
    double px0, py0, px1, py1; // screen rect
    double xMin, xMax, yMin, yMax;

    double toPx(double x) const noexcept {
        return px0 + (x - xMin) / (xMax - xMin) * (px1 - px0);
    }
    double toPy(double y) const noexcept {
        // Y points up in math coordinates, down in screen coordinates
        return py1 - (y - yMin) / (yMax - yMin) * (py1 - py0);
    }
};

void appendAnimatedGrid(SvgXGroup& dst,
                        const CoordGrid2D& g,
                        double xStepMinor, double xStepMajor,
                        double yStepMinor, double yStepMajor,
                        double gridAnimT,
                        double phaseShift = 0.0) {
    // Panel background
    {
        SvgXNode panel{};
        SvgXPath p{};
        p.segments = {
            {SvgXPathVerb::MoveTo, g.px0, g.py0},
            {SvgXPathVerb::LineTo, g.px1, g.py0},
            {SvgXPathVerb::LineTo, g.px1, g.py1},
            {SvgXPathVerb::LineTo, g.px0, g.py1},
            {SvgXPathVerb::Close},
        };
        p.fill.present = true;
        p.fill.paint.kind = SvgXPaintKind::Color;
        p.fill.paint.color = {10, 16, 34, 235};
        p.stroke.present = true;
        p.stroke.width = 1.5;
        p.stroke.paint.kind = SvgXPaintKind::Color;
        p.stroke.paint.color = {45, 95, 165, 150};
        panel.payload = std::move(p);
        dst.children.push_back(std::move(panel));
    }

    // Animated minor & major vertical lines
    int vi = 0;
    for (double x = std::ceil(g.xMin / xStepMinor) * xStepMinor; x <= g.xMax + 1e-6; x += xStepMinor, ++vi) {
        const bool isMajor = std::abs(std::fmod(std::abs(x), xStepMajor)) < 1e-4 ||
                             std::abs(std::fmod(std::abs(x), xStepMajor) - xStepMajor) < 1e-4;
        const double sx = g.toPx(x);
        const double localT = std::clamp(gridAnimT * 1.4 - 0.02 * vi, 0.0, 1.0);
        if (localT <= 0.01) continue;
        const double pulse = isMajor ? (0.75 + 0.25 * std::sin(phaseShift * 2.0 + x)) : 1.0;
        SvgXColor col = isMajor ? SvgXColor{52, 118, 195, static_cast<std::uint8_t>(110 * pulse)}
                                : SvgXColor{28, 58, 105, 65};
        dst.children.push_back(makeLineNode(sx, g.py1, sx, g.py0, col, isMajor ? 1.25 : 0.75, 1.0, localT));
    }

    // Animated minor & major horizontal lines
    int hi = 0;
    for (double y = std::ceil(g.yMin / yStepMinor) * yStepMinor; y <= g.yMax + 1e-6; y += yStepMinor, ++hi) {
        const bool isMajor = std::abs(std::fmod(std::abs(y), yStepMajor)) < 1e-4 ||
                             std::abs(std::fmod(std::abs(y), yStepMajor) - yStepMajor) < 1e-4;
        const double sy = g.toPy(y);
        const double localT = std::clamp(gridAnimT * 1.4 - 0.02 * hi, 0.0, 1.0);
        if (localT <= 0.01) continue;
        const double pulse = isMajor ? (0.75 + 0.25 * std::sin(phaseShift * 2.0 + y)) : 1.0;
        SvgXColor col = isMajor ? SvgXColor{52, 118, 195, static_cast<std::uint8_t>(110 * pulse)}
                                : SvgXColor{28, 58, 105, 65};
        dst.children.push_back(makeLineNode(g.px0, sy, g.px1, sy, col, isMajor ? 1.25 : 0.75, 1.0, localT));
    }

    // X & Y Axes (if 0 is within range)
    const double axisT = std::clamp(gridAnimT * 1.6, 0.0, 1.0);
    if (g.yMin <= 0.0 && g.yMax >= 0.0) {
        const double ay = g.toPy(0.0);
        dst.children.push_back(makeLineNode(g.px0, ay, g.px1, ay, {195, 225, 255, 230}, 2.2, 1.0, axisT));
    }
    if (g.xMin <= 0.0 && g.xMax >= 0.0) {
        const double ax = g.toPx(0.0);
        dst.children.push_back(makeLineNode(ax, g.py1, ax, g.py0, {195, 225, 255, 230}, 2.2, 1.0, axisT));
    }
}

SvgXDocument buildTypstBanner(const std::string& typstBody,
                              double canvasW,
                              double canvasH,
                              double targetWidthFrac,
                              double posXFrac,
                              double posYFrac) {
    SvgXDocument raw = createSVGXFromTypstString({
        .typstUtf8 = typstBody,
        .targetCanvasRect = {.maxX = canvasW * targetWidthFrac, .maxY = canvasH},
    });
    SvgXDocument out{};
    out.width = canvasW;
    out.height = canvasH;
    out.root.payload = SvgXGroup{};
    if (raw.width > 1.0 && raw.height > 1.0) {
        const double scale = (canvasW * targetWidthFrac) / raw.width;
        stucanvas::geometry::GeoArtDag placement;
        const auto source = placement.createSvgX(std::move(raw));
        const auto placed = placement.createSvgXTransform({
            .svgxNodeId = source,
            .transform = {.sx = scale, .sy = scale, .tx = canvasW * posXFrac, .ty = canvasH * posYFrac},
            .replaceExisting = true,
        });
        placement.evaluate();
        raw = placement.svgx(placed);
        out.root.asGroup().children.push_back(std::move(raw.root));
    }
    return out;
}

} // namespace

int main(int argc, char** argv) {
    bool smokePreview = false;
    bool exportVideo = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        if (arg == "--smoke-preview") smokePreview = true;
        if (arg == "--export-video") exportVideo = true;
    }

    std::filesystem::create_directories("export");

    constexpr std::uint32_t kWinW = 1280;
    constexpr std::uint32_t kWinH = 720;
    constexpr double kDurationSec = 12.0;
    constexpr double kFps = 30.0;

    GraphicsHub hub(GraphicsHubConfig{.enableWindowPresentation = !exportVideo});
    PresentWindowHandle win{};
    if (!exportVideo) {
        win = hub.createPresentWindow(PresentWindowConfig{
            .title = "Riemann Hypothesis 2D — Coordinate Grid & Math Curves",
            .width = kWinW,
            .height = kWinH,
            .resizable = true,
            .presentMode = WindowPresentMode::VSync,
        });
    }

    // Precompute 2D complex-plane trajectory of zeta(0.5 + it) for t in [0.5, 35.0]
    struct ZetaSample { double t; double re; double im; double absVal; };
    std::vector<ZetaSample> zetaSamples;
    {
        constexpr int kSteps = 420;
        zetaSamples.reserve(kSteps + 1);
        for (int i = 0; i <= kSteps; ++i) {
            const double t = 0.5 + (34.5 * i) / kSteps;
            const auto z = evalRiemannZeta(0.5, t);
            zetaSamples.push_back({t, z.real(), z.imag(), std::abs(z)});
        }
    }

    const std::array<double, 5> zeroTs{{14.134725, 21.022040, 25.010858, 30.424876, 32.935062}};

    // Typst Banners for all 3 Acts
    const SvgXDocument act1Title = buildTypstBanner(R"(
#set page(width: auto, height: auto, margin: 8pt, fill: none)
#set text(fill: rgb("#eaf6ff"), size: 18pt)
*Act I · Complex Critical Strip & Spiral*
$ zeta(s) = sum_(n=1)^infinity 1 / n^s = product_(p " prime") 1 / (1 - p^(-s)) $
)", static_cast<double>(kWinW), static_cast<double>(kWinH), 0.56, 0.04, 0.035);

    const SvgXDocument act2Title = buildTypstBanner(R"(
#set page(width: auto, height: auto, margin: 8pt, fill: none)
#set text(fill: rgb("#ffe8a6"), size: 18pt)
*Act II · Critical Line Zeros  |  Re(s) = 1/2*
$ |zeta(1/2 + i t)| = 0  ==>  t_1 approx 14.13, t_2 approx 21.02, t_3 approx 25.01 $
)", static_cast<double>(kWinW), static_cast<double>(kWinH), 0.62, 0.04, 0.035);

    const SvgXDocument act3Title = buildTypstBanner(R"(
#set page(width: auto, height: auto, margin: 8pt, fill: none)
#set text(fill: rgb("#a6ffdc"), size: 18pt)
*Act III · Prime Counting & Zero Harmonics*
$ pi(x) tilde "Li"(x) - sum_rho "Li"(x^rho), quad rho = 1/2 + i t_k $
)", static_cast<double>(kWinW), static_cast<double>(kWinH), 0.60, 0.04, 0.035);

    const SvgXDocument axisLabelsDoc = buildTypstBanner(R"(
#set page(width: auto, height: auto, margin: 4pt, fill: none)
#set text(fill: rgb("#8ecaff"), size: 13pt)
$ Re(zeta) , Im(zeta) , t in [0, 35] $
)", static_cast<double>(kWinW), static_cast<double>(kWinH), 0.22, 0.74, 0.05);

    SvgXWriteAnimationConfig writeCfg{};
    writeCfg.strokeRatio = 0.60;
    writeCfg.fillStartRatio = 0.60;
    writeCfg.order = SvgXWriteOrder::Staggered;
    writeCfg.lagRatio = 0.14;
    writeCfg.strokeEasing = SvgXWriteEasing::EaseInOutCubic;
    writeCfg.fillEasing = SvgXWriteEasing::SmoothStep;
    writeCfg.synthesizeStrokeIfMissing = true;
    writeCfg.inheritFillColorForSynthesizedStroke = true;
    writeCfg.synthesizedStrokeWidth = 1.6;
    writeCfg.fadeOutSynthesizedStrokeAfterFill = true;
    writeCfg.enableStrokeGlow = true;
    writeCfg.strokeGlowSigma = 2.4;
    writeCfg.strokeGlowColor = {80, 225, 255, 200};

    stucanvas::geometry::GeoArtDag svgDag;
    const auto gridNode = svgDag.createSvgX(SvgXDocument{});
    const auto act1Src = svgDag.createSvgX(act1Title);
    const auto act2Src = svgDag.createSvgX(act2Title);
    const auto act3Src = svgDag.createSvgX(act3Title);
    const auto axisSrc = svgDag.createSvgX(axisLabelsDoc);
    const std::array<std::uint32_t, 3> actWriteNodes{
        svgDag.createSvgXWrite({.svgxNodeId = act1Src, .progress = 0.0, .config = writeCfg}),
        svgDag.createSvgXWrite({.svgxNodeId = act2Src, .progress = 0.0, .config = writeCfg}),
        svgDag.createSvgXWrite({.svgxNodeId = act3Src, .progress = 0.0, .config = writeCfg}),
    };
    const auto axisWriteNode = svgDag.createSvgXWrite({.svgxNodeId = axisSrc, .progress = 0.0, .config = writeCfg});

    VideoEncoder videoEnc{};
    if (exportVideo) {
        videoEnc = hub.createVideoEncoder(VideoEncodeConfig{
            .outputPath = "export/riemann_hypothesis_2d.mp4",
            .width = kWinW,
            .height = kWinH,
            .fps = static_cast<std::uint32_t>(kFps),
            .bitrate = 8'000'000,
        });
    }

    bool playing = true;
    float timeSec = smokePreview ? 6.2f : 0.0f;
    float speed = 1.0f;
    std::uint32_t winW = kWinW;
    std::uint32_t winH = kWinH;
    auto prevTick = std::chrono::steady_clock::now();

    const int totalExportFrames = static_cast<int>(kDurationSec * kFps);
    int frameIdx = 0;

    while (exportVideo ? (frameIdx < totalExportFrames) : hub.presentWindowAlive(win)) {
        if (!exportVideo) {
            const auto events = hub.pollWindowEvents();
            for (const auto& ev : events) {
                if (ev.resized && ev.width > 0 && ev.height > 0) {
                    winW = ev.width;
                    winH = ev.height;
                }
            }
            if (!hub.presentWindowAlive(win)) break;
        }

        if (exportVideo) {
            timeSec = static_cast<float>(frameIdx / kFps);
        } else if (!smokePreview && playing) {
            const auto now = std::chrono::steady_clock::now();
            const double dt = std::chrono::duration<double>(now - prevTick).count();
            prevTick = now;
            if (dt > 0.0 && dt < 0.25) {
                timeSec += static_cast<float>(dt) * speed;
                if (timeSec >= static_cast<float>(kDurationSec)) timeSec = 0.0f;
            }
        } else {
            prevTick = std::chrono::steady_clock::now();
        }

        const double t = static_cast<double>(timeSec);
        const int act = (t < 4.0) ? 0 : ((t < 8.0) ? 1 : 2);
        const double actLocal = std::fmod(t, 4.0) / 4.0;
        const double writeP = std::clamp(actLocal / 0.72, 0.0, 1.0);
        const double gridAnimT = std::clamp(actLocal * 2.2, 0.0, 1.0);
        const double curveAnimT = std::clamp((actLocal - 0.12) / 0.78, 0.0, 1.0);

        // Build 2D Vector Scene Document
        SvgXDocument sceneDoc{};
        sceneDoc.width = static_cast<double>(kWinW);
        sceneDoc.height = static_cast<double>(kWinH);
        sceneDoc.root.payload = SvgXGroup{};
        auto& rootG = sceneDoc.root.asGroup();

        // Dark mathematical canvas background
        {
            SvgXNode bg{};
            SvgXPath p{};
            p.segments = {
                {SvgXPathVerb::MoveTo, 0.0, 0.0},
                {SvgXPathVerb::LineTo, 1280.0, 0.0},
                {SvgXPathVerb::LineTo, 1280.0, 720.0},
                {SvgXPathVerb::LineTo, 0.0, 720.0},
                {SvgXPathVerb::Close},
            };
            p.fill.present = true;
            p.fill.paint.kind = SvgXPaintKind::Color;
            p.fill.paint.color = {6, 10, 22, 255};
            bg.payload = std::move(p);
            rootG.children.push_back(std::move(bg));
        }

        if (act == 0) {
            // ACT 1: Two side-by-side 2D Coordinate Grids:
            // Left: Complex Strip (sigma in [-0.4, 1.4], t in [0, 35])
            // Right: Complex Value Spiral zeta(0.5 + it) in C (Re in [-2.2, 3.8], Im in [-3.0, 3.0])
            const CoordGrid2D stripGrid{55.0, 175.0, 560.0, 675.0, -0.4, 1.4, 0.0, 35.0};
            appendAnimatedGrid(rootG, stripGrid, 0.25, 0.5, 2.5, 5.0, gridAnimT, t);

            // Highlight shaded critical strip 0 <= sigma <= 1
            {
                const double sx0 = stripGrid.toPx(0.0);
                const double sx1 = stripGrid.toPx(1.0);
                SvgXNode stripRect{};
                SvgXPath p{};
                p.segments = {
                    {SvgXPathVerb::MoveTo, sx0, stripGrid.py0},
                    {SvgXPathVerb::LineTo, sx1, stripGrid.py0},
                    {SvgXPathVerb::LineTo, sx1, stripGrid.py1},
                    {SvgXPathVerb::LineTo, sx0, stripGrid.py1},
                    {SvgXPathVerb::Close},
                };
                p.fill.present = true;
                p.fill.opacity = 0.16 * gridAnimT;
                p.fill.paint.kind = SvgXPaintKind::Color;
                p.fill.paint.color = {50, 165, 255, 255};
                stripRect.payload = std::move(p);
                rootG.children.push_back(std::move(stripRect));

                // Critical line Re(s) = 0.5
                const double cx = stripGrid.toPx(0.5);
                rootG.children.push_back(makeLineNode(cx, stripGrid.py1, cx, stripGrid.py0,
                                                      {255, 210, 70, 240}, 3.0, 1.0, curveAnimT, {10.0, 6.0}));
            }

            // Right Grid: Complex Spiral zeta(0.5 + i*t) passing through origin (0,0)
            const CoordGrid2D spiralGrid{620.0, 175.0, 1225.0, 675.0, -2.0, 3.6, -2.8, 2.8};
            appendAnimatedGrid(rootG, spiralGrid, 0.5, 1.0, 0.5, 1.0, gridAnimT, t);

            // Zeta spiral path
            {
                SvgXNode spiralNode{};
                SvgXPath sp{};
                for (std::size_t i = 0; i < zetaSamples.size(); ++i) {
                    const double px = spiralGrid.toPx(std::clamp(zetaSamples[i].re, -1.95, 3.55));
                    const double py = spiralGrid.toPy(std::clamp(zetaSamples[i].im, -2.75, 2.75));
                    sp.segments.push_back({i == 0 ? SvgXPathVerb::MoveTo : SvgXPathVerb::LineTo, px, py});
                }
                sp.stroke.present = true;
                sp.stroke.width = 3.0;
                sp.stroke.lineCap = SvgXLineCap::Round;
                sp.stroke.lineJoin = SvgXLineJoin::Round;
                sp.stroke.paint.kind = SvgXPaintKind::LinearGradient;
                sp.stroke.paint.x1 = spiralGrid.px0;
                sp.stroke.paint.y1 = spiralGrid.py1;
                sp.stroke.paint.x2 = spiralGrid.px1;
                sp.stroke.paint.y2 = spiralGrid.py0;
                sp.stroke.paint.stops = {{0.0, {60, 235, 255, 255}}, {0.5, {255, 200, 75, 255}}, {1.0, {255, 95, 220, 255}}};
                spiralNode.skia.trimPath = {.enabled = true, .startT = 0.0, .stopT = curveAnimT, .inverted = false, .strokeOnly = true};
                spiralNode.skia.dropShadow = {true, false, 0.0, 0.0, 3.0, 3.0, {80, 225, 255, 180}};
                spiralNode.payload = std::move(sp);
                rootG.children.push_back(std::move(spiralNode));
            }

            // Origin zero marker (0, 0) on the spiral grid
            rootG.children.push_back(makeConicCircleNode(
                spiralGrid.toPx(0.0), spiralGrid.toPy(0.0),
                11.0 + 2.5 * std::sin(t * 5.0),
                {255, 215, 70, 220}, 0.85,
                {255, 255, 190, 255}, 2.4, 4.0));

        } else if (act == 1) {
            // ACT 2: Full-width 2D Graph of |zeta(0.5 + it)| and Re(zeta(0.5 + it)) vs t
            const CoordGrid2D waveGrid{65.0, 175.0, 1215.0, 675.0, 0.0, 35.0, -2.0, 3.6};
            appendAnimatedGrid(rootG, waveGrid, 1.0, 5.0, 0.5, 1.0, gridAnimT, t);

            // Re(zeta(0.5 + it)) wave (soft violet)
            {
                SvgXNode reNode{};
                SvgXPath p{};
                for (std::size_t i = 0; i < zetaSamples.size(); ++i) {
                    const double px = waveGrid.toPx(zetaSamples[i].t);
                    const double py = waveGrid.toPy(std::clamp(zetaSamples[i].re, -1.9, 3.5));
                    p.segments.push_back({i == 0 ? SvgXPathVerb::MoveTo : SvgXPathVerb::LineTo, px, py});
                }
                p.stroke.present = true;
                p.stroke.width = 2.2;
                p.stroke.opacity = 0.72;
                p.stroke.paint.kind = SvgXPaintKind::Color;
                p.stroke.paint.color = {185, 120, 255, 255};
                reNode.skia.trimPath = {.enabled = true, .startT = 0.0, .stopT = curveAnimT, .inverted = false, .strokeOnly = true};
                reNode.payload = std::move(p);
                rootG.children.push_back(std::move(reNode));
            }

            // |zeta(0.5 + it)| magnitude curve (glowing cyan-gold gradient)
            {
                SvgXNode magNode{};
                SvgXPath p{};
                for (std::size_t i = 0; i < zetaSamples.size(); ++i) {
                    const double px = waveGrid.toPx(zetaSamples[i].t);
                    const double py = waveGrid.toPy(std::clamp(zetaSamples[i].absVal, 0.0, 3.5));
                    p.segments.push_back({i == 0 ? SvgXPathVerb::MoveTo : SvgXPathVerb::LineTo, px, py});
                }
                p.stroke.present = true;
                p.stroke.width = 3.6;
                p.stroke.lineCap = SvgXLineCap::Round;
                p.stroke.lineJoin = SvgXLineJoin::Round;
                p.stroke.paint.kind = SvgXPaintKind::LinearGradient;
                p.stroke.paint.x1 = waveGrid.px0;
                p.stroke.paint.y1 = waveGrid.py1;
                p.stroke.paint.x2 = waveGrid.px1;
                p.stroke.paint.y2 = waveGrid.py1;
                p.stroke.paint.stops = {{0.0, {55, 235, 255, 255}}, {0.5, {255, 210, 75, 255}}, {1.0, {255, 95, 215, 255}}};
                magNode.skia.trimPath = {.enabled = true, .startT = 0.0, .stopT = curveAnimT, .inverted = false, .strokeOnly = true};
                magNode.skia.dropShadow = {true, false, 0.0, 0.0, 3.5, 3.5, {80, 225, 255, 180}};
                magNode.payload = std::move(p);
                rootG.children.push_back(std::move(magNode));
            }

            // Non-trivial zeros popping in along y = 0 as the curve sweeps past them
            const double sweptT = 0.5 + curveAnimT * 34.5;
            for (double zt : zeroTs) {
                if (sweptT >= zt) {
                    const double zx = waveGrid.toPx(zt);
                    const double zy = waveGrid.toPy(0.0);
                    const double rPulse = 10.0 + 2.5 * std::sin(t * 5.0 + zt);
                    rootG.children.push_back(makeConicCircleNode(zx, zy, rPulse * 1.45, {}, 0.0, {255, 215, 70, 210}, 1.8, 3.0));
                    rootG.children.push_back(makeConicCircleNode(zx, zy, 5.5, {255, 235, 120, 255}, 1.0, {255, 110, 60, 255}, 2.0, 2.5));
                }
            }
        } else {
            // ACT 3: 2D Prime Counting Staircase pi(x) vs Smooth Li(x) & Zero-Corrected Approximation
            const CoordGrid2D primeGrid{65.0, 175.0, 1215.0, 675.0, 1.0, 35.0, 0.0, 14.5};
            appendAnimatedGrid(rootG, primeGrid, 1.0, 5.0, 1.0, 2.0, gridAnimT, t);

            // Smooth Li(x) curve (gold)
            {
                SvgXNode liNode{};
                SvgXPath p{};
                constexpr int N = 180;
                for (int i = 0; i <= N; ++i) {
                    const double x = 2.0 + (33.0 * i) / N;
                    const double px = primeGrid.toPx(x);
                    const double py = primeGrid.toPy(std::clamp(evalLi(x), 0.0, 14.3));
                    p.segments.push_back({i == 0 ? SvgXPathVerb::MoveTo : SvgXPathVerb::LineTo, px, py});
                }
                p.stroke.present = true;
                p.stroke.width = 3.0;
                p.stroke.paint.kind = SvgXPaintKind::Color;
                p.stroke.paint.color = {255, 200, 70, 240};
                liNode.skia.trimPath = {.enabled = true, .startT = 0.0, .stopT = curveAnimT, .inverted = false, .strokeOnly = true};
                liNode.skia.dropShadow = {true, false, 0.0, 0.0, 2.5, 2.5, {255, 190, 60, 160}};
                liNode.payload = std::move(liNode.payload);
                liNode.payload = std::move(p);
                rootG.children.push_back(std::move(liNode));
            }

            // Exact Prime Counting Step Function pi(x) (glowing emerald-cyan)
            {
                SvgXNode piNode{};
                SvgXPath p{};
                double prevPi = 0.0;
                p.segments.push_back({SvgXPathVerb::MoveTo, primeGrid.toPx(1.5), primeGrid.toPy(0.0)});
                for (int xi = 2; xi <= 35; ++xi) {
                    const double curPi = static_cast<double>(evalPrimePi(static_cast<double>(xi)));
                    const double px = primeGrid.toPx(static_cast<double>(xi));
                    p.segments.push_back({SvgXPathVerb::LineTo, px, primeGrid.toPy(prevPi)});
                    if (curPi > prevPi) {
                        p.segments.push_back({SvgXPathVerb::LineTo, px, primeGrid.toPy(curPi)});
                        prevPi = curPi;
                    }
                }
                p.stroke.present = true;
                p.stroke.width = 3.4;
                p.stroke.paint.kind = SvgXPaintKind::Color;
                p.stroke.paint.color = {55, 245, 195, 255};
                piNode.skia.trimPath = {.enabled = true, .startT = 0.0, .stopT = curveAnimT, .inverted = false, .strokeOnly = true};
                piNode.skia.dropShadow = {true, false, 0.0, 0.0, 3.0, 3.0, {55, 245, 195, 170}};
                piNode.payload = std::move(p);
                rootG.children.push_back(std::move(piNode));
            }

            // Prime jump markers
            static constexpr std::array<int, 11> kPrimes{{2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31}};
            const double sweptX = 1.5 + curveAnimT * 33.5;
            for (int pr : kPrimes) {
                if (sweptX >= static_cast<double>(pr)) {
                    const double px = primeGrid.toPx(static_cast<double>(pr));
                    const double py = primeGrid.toPy(static_cast<double>(evalPrimePi(static_cast<double>(pr))));
                    rootG.children.push_back(makeConicCircleNode(px, py, 5.2, {75, 255, 185, 255}, 1.0, {210, 255, 240, 255}, 1.5, 2.0));
                }
            }
        }

        // Draw 2D Coordinate Grid + Curves + Typst Write-On Banners via GeoArtDag + unified DrawRequest
        svgDag.modifySvgX(gridNode, sceneDoc);
        const std::uint32_t activeWriteNode = actWriteNodes[static_cast<std::size_t>(act)];
        svgDag.modifySvgXWrite({.nodeId = activeWriteNode, .progress = writeP});
        svgDag.modifySvgXWrite({.nodeId = axisWriteNode, .progress = std::clamp(gridAnimT, 0.0, 1.0)});

        const GpuImageHandle gridSceneImg = hub.cmdDraw(DrawRequest{
            .width = winW,
            .height = winH,
            .dag = &svgDag,
            .items = {{.nodeId = gridNode}},
        });
        const GpuImageHandle formulaImg = hub.cmdDraw(DrawRequest{
            .width = winW,
            .height = winH,
            .dag = &svgDag,
            .items = {{.nodeId = activeWriteNode}},
        });
        const GpuImageHandle labelImg = hub.cmdDraw(DrawRequest{
            .width = winW,
            .height = winH,
            .dag = &svgDag,
            .items = {{.nodeId = axisWriteNode}},
        });

        std::vector<BlendLayer> overlays;
        overlays.push_back(BlendLayer{.image = formulaImg});
        overlays.push_back(BlendLayer{.image = labelImg});

        if (!exportVideo) {
            const GpuImageHandle uiImg = hub.cmdDraw(DrawRequest{.width = winW, .height = winH, .imguiWindow = win, .imguiCallback = [&]() {
                ImGui::SetNextWindowPos(ImVec2(900.0f, 545.0f), ImGuiCond_FirstUseEver);
                ImGui::SetNextWindowSize(ImVec2(355.0f, 150.0f), ImGuiCond_FirstUseEver);
                ImGui::SetNextWindowBgAlpha(0.84f);
                if (ImGui::Begin("Riemann Hypothesis 2D")) {
                    const char* actNames[] = {
                        "Act 1: Complex Strip & Spiral",
                        "Act 2: |zeta(1/2+it)| & Zeros",
                        "Act 3: Prime Staircase pi(x)"
                    };
                    ImGui::Text("%s", actNames[act]);
                    if (ImGui::Button(playing ? "Pause" : "Play")) playing = !playing;
                    ImGui::SameLine();
                    if (ImGui::Button("Restart")) timeSec = 0.0f;
                    ImGui::SliderFloat("Timeline", &timeSec, 0.0f, static_cast<float>(kDurationSec), "%.2f s");
                    ImGui::SliderFloat("Speed", &speed, 0.25f, 2.5f, "%.2fx");
                }
                ImGui::End();
            }});
            overlays.push_back(BlendLayer{.image = uiImg});
        }

        const GpuImageHandle composited = hub.cmdBlendImages(gridSceneImg, overlays, winW, winH);
        if (smokePreview) {
            hub.exportPng(composited, "export/riemann_2d_smoke.png");
        }
        if (exportVideo) {
            hub.cmdEncodeVideoFrame(videoEnc, composited, frameIdx);
        } else {
            hub.cmdPresentImage(win, composited);
        }
        hub.submitAndReclaim();

        if (smokePreview) break;
        ++frameIdx;
    }

    if (exportVideo) {
        std::cout << "Exported " << totalExportFrames << " frames to export/riemann_hypothesis_2d.mp4\n";
    }
    return 0;
}
