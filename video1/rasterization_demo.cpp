#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

import stucanvas;

namespace {

using namespace stucanvas::svgx;
using stucanvas::geometry::SvgX2d;
using namespace stucanvas::graphics;

constexpr std::uint32_t kWidth = 7680;
constexpr std::uint32_t kHeight = 4320;
constexpr std::uint32_t kFps = 60;
constexpr double kDurationSec = 36.0;
constexpr std::uint32_t kTotalFrames = static_cast<std::uint32_t>(kFps * kDurationSec);
constexpr double kScale8K = 4.0; // 1920x1080 logical units -> 7680x4320

struct Vec2 {
    double x{0.0};
    double y{0.0};
};

using SamplePattern4 = std::array<Vec2, 4>;

double clamp01(double x) {
    return std::clamp(x, 0.0, 1.0);
}

double window01(double e0, double e1, double x) {
    return clamp01((x - e0) / std::max(1e-9, e1 - e0));
}

// Exact CSS-style cubic-bezier(x1, y1, x2, y2) evaluator
double cubicBezier(double x1, double y1, double x2, double y2, double x) {
    const double target = clamp01(x);
    if (target <= 0.0) return 0.0;
    if (target >= 1.0) return 1.0;

    auto sampleX = [&](double t) {
        const double u = 1.0 - t;
        return 3.0 * u * u * t * x1 + 3.0 * u * t * t * x2 + t * t * t;
    };
    auto sampleY = [&](double t) {
        const double u = 1.0 - t;
        return 3.0 * u * u * t * y1 + 3.0 * u * t * t * y2 + t * t * t;
    };

    double lo = 0.0;
    double hi = 1.0;
    for (int i = 0; i < 16; ++i) {
        const double t = 0.5 * (lo + hi);
        if (sampleX(t) < target) {
            lo = t;
        } else {
            hi = t;
        }
    }
    return sampleY(0.5 * (lo + hi));
}

double bezierExpoOut(double e0, double e1, double x) {
    return cubicBezier(0.16, 1.0, 0.30, 1.0, window01(e0, e1, x));
}

double bezierQuartInOut(double e0, double e1, double x) {
    return cubicBezier(0.76, 0.0, 0.24, 1.0, window01(e0, e1, x));
}

double bezierSmooth(double e0, double e1, double x) {
    return cubicBezier(0.45, 0.05, 0.55, 0.95, window01(e0, e1, x));
}

double bezierBackOut(double e0, double e1, double x) {
    return cubicBezier(0.34, 1.56, 0.64, 1.0, window01(e0, e1, x));
}

double edgeFunc(Vec2 a, Vec2 b, Vec2 p) {
    return (p.x - a.x) * (b.y - a.y) - (p.y - a.y) * (b.x - a.x);
}

std::uint8_t toByte(double v) {
    return static_cast<std::uint8_t>(std::clamp(std::lround(v * 255.0), 0L, 255L));
}

SvgXNode makeRect(double x, double y, double w, double h,
                  SvgXColor fillCol, bool hasFill,
                  SvgXColor strokeCol = {}, double strokeW = 0.0,
                  double cornerRadius = 0.0, double alpha = 1.0) {
    SvgXNode n{};
    SvgXPath p{};
    p.segments = {
        {SvgXPathVerb::MoveTo, x, y},
        {SvgXPathVerb::LineTo, x + w, y},
        {SvgXPathVerb::LineTo, x + w, y + h},
        {SvgXPathVerb::LineTo, x, y + h},
        {SvgXPathVerb::Close},
    };
    p.fill.present = hasFill;
    if (hasFill) {
        p.fill.paint.kind = SvgXPaintKind::Color;
        p.fill.paint.color = fillCol;
    }
    if (strokeW > 0.0) {
        p.stroke.present = true;
        p.stroke.width = strokeW;
        p.stroke.paint.kind = SvgXPaintKind::Color;
        p.stroke.paint.color = strokeCol;
    }
    n.skia.cornerRadius = cornerRadius;
    n.skia.alpha = clamp01(alpha);
    n.payload = std::move(p);
    return n;
}

SvgXNode makeLine(Vec2 a, Vec2 b, SvgXColor strokeCol, double strokeW, double alpha = 1.0) {
    SvgXNode n{};
    SvgXPath p{};
    p.segments = {
        {SvgXPathVerb::MoveTo, a.x, a.y},
        {SvgXPathVerb::LineTo, b.x, b.y},
    };
    p.stroke.present = true;
    p.stroke.width = strokeW;
    p.stroke.lineCap = SvgXLineCap::Round;
    p.stroke.paint.kind = SvgXPaintKind::Color;
    p.stroke.paint.color = strokeCol;
    n.skia.alpha = clamp01(alpha);
    n.payload = std::move(p);
    return n;
}

SvgXNode makeCircle(Vec2 c, double r, SvgXColor fillCol,
                    SvgXColor strokeCol = {}, double strokeW = 0.0, double alpha = 1.0) {
    constexpr double kS = 0.7071067811865476;
    SvgXNode n{};
    SvgXPath p{};
    p.segments = {
        {SvgXPathVerb::MoveTo, c.x + r, c.y},
        {SvgXPathVerb::ConicTo, c.x + r, c.y + r, c.x, c.y + r, 0.0, 0.0, kS},
        {SvgXPathVerb::ConicTo, c.x - r, c.y + r, c.x - r, c.y, 0.0, 0.0, kS},
        {SvgXPathVerb::ConicTo, c.x - r, c.y - r, c.x, c.y - r, 0.0, 0.0, kS},
        {SvgXPathVerb::ConicTo, c.x + r, c.y - r, c.x + r, c.y, 0.0, 0.0, kS},
        {SvgXPathVerb::Close},
    };
    p.fill.present = true;
    p.fill.paint.kind = SvgXPaintKind::Color;
    p.fill.paint.color = fillCol;
    if (strokeW > 0.0) {
        p.stroke.present = true;
        p.stroke.width = strokeW;
        p.stroke.paint.kind = SvgXPaintKind::Color;
        p.stroke.paint.color = strokeCol;
    }
    n.skia.alpha = clamp01(alpha);
    n.payload = std::move(p);
    return n;
}

} // namespace

int main(int argc, char** argv) {
    const std::string outPath = (argc > 1)
        ? std::string(argv[1])
        : std::string("/home/friendships666/StuCanvas-Reborn/video1/rasterization_demo_8k60.mp4");

    bool previewMode = false;
    double previewTimeSec = 31.0;
    for (int i = 2; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--preview") {
            previewMode = true;
            if (i + 1 < argc) {
                previewTimeSec = std::stod(argv[++i]);
            }
        }
    }

    constexpr int kGridCols = 34;
    constexpr int kGridRows = 19;
    constexpr double kBaseCell = 50.0;
    constexpr double kBaseGridW = kGridCols * kBaseCell; // 1700
    constexpr double kBaseGridH = kGridRows * kBaseCell; // 950

    // 4 distinct 4x MSAA sample-point distributions
    constexpr SamplePattern4 kPatternUniform{{
        {0.25, 0.25}, {0.75, 0.25}, {0.25, 0.75}, {0.75, 0.75},
    }};
    constexpr SamplePattern4 kPatternRgss{{
        {0.375, 0.125}, {0.875, 0.375}, {0.125, 0.625}, {0.625, 0.875},
    }};
    constexpr SamplePattern4 kPatternDiagonal{{
        {0.15, 0.15}, {0.38, 0.38}, {0.62, 0.62}, {0.85, 0.85},
    }};
    constexpr SamplePattern4 kPatternHalton{{
        {0.50, 0.333}, {0.25, 0.667}, {0.75, 0.111}, {0.125, 0.444},
    }};

    auto renderFrame = [&](double tSec) -> SvgXDocument {
        // Global fade-in & fade-out (zero hard cuts)
        const double fadeIn = bezierExpoOut(0.0, 1.2, tSec);
        const double fadeOut = 1.0 - bezierSmooth(34.6, 36.0, tSec);
        const double masterAlpha = fadeIn * fadeOut;

        const double vPop0 = bezierBackOut(0.25, 0.95, tSec);
        const double vPop1 = bezierBackOut(0.40, 1.10, tSec);
        const double vPop2 = bezierBackOut(0.55, 1.25, tSec);

        const double triEdgeDraw = bezierQuartInOut(0.8, 2.6, tSec);
        const double bboxAlpha = bezierExpoOut(2.4, 3.3, tSec) * (1.0 - bezierSmooth(11.0, 12.2, tSec));
        const double sweepT = bezierQuartInOut(2.9, 6.0, tSec);
        const double interpBlend = bezierSmooth(5.3, 7.2, tSec);

        // Orbital motion across Parts 1, 2, 3, and 4
        const double orbit1 = bezierQuartInOut(5.6, 7.2, tSec) * (1.0 - bezierQuartInOut(10.0, 11.4, tSec));
        const double segA1 = bezierQuartInOut(5.6, 7.5, tSec);
        const double segA2 = bezierQuartInOut(7.3, 9.2, tSec);
        const double segA3 = bezierQuartInOut(9.0, 11.2, tSec);

        const double orbit2 = bezierQuartInOut(15.6, 17.0, tSec) * (1.0 - bezierQuartInOut(18.0, 19.2, tSec));
        const double segB1 = bezierQuartInOut(15.6, 17.2, tSec);
        const double segB2 = bezierQuartInOut(17.0, 18.8, tSec);

        const double orbit3 = bezierQuartInOut(21.4, 22.8, tSec) * (1.0 - bezierQuartInOut(25.2, 26.4, tSec));
        const double segC1 = bezierQuartInOut(21.4, 23.6, tSec);
        const double segC2 = bezierQuartInOut(23.4, 25.8, tSec);

        const double orbit4 = bezierQuartInOut(28.2, 29.8, tSec);
        const double segD1 = bezierQuartInOut(28.2, 30.5, tSec);
        const double segD2 = bezierQuartInOut(30.3, 32.8, tSec);
        const double segD3 = bezierQuartInOut(32.5, 34.8, tSec);

        const double orbitBlend = std::max({orbit1, orbit2, orbit3, orbit4});
        const double phase = (segA1 + segA2 + segA3) * 2.15
                           + (segB1 + segB2) * 1.95
                           + (segC1 + segC2) * 1.85
                           + (segD1 + segD2 + segD3) * 2.05;

        // Normalized triangle vertices in [0..1] x [0..1] grid space
        const Vec2 nv0{
            0.50 + orbitBlend * 0.17 * std::sin(phase),
            0.14 + orbitBlend * 0.06 * std::cos(phase * 1.25),
        };
        const Vec2 nv1{
            0.84 + orbitBlend * 0.06 * std::cos(phase * 0.9),
            0.83 + orbitBlend * 0.07 * std::sin(phase * 1.1),
        };
        const Vec2 nv2{
            0.16 + orbitBlend * 0.07 * std::sin(phase * 0.85 + 1.1),
            0.78 + orbitBlend * 0.08 * std::cos(phase * 1.15),
        };

        const double z0 = 1.2 + 0.38 * orbitBlend * std::sin(phase);
        const double z1 = 1.85 + 0.32 * orbitBlend * std::cos(phase * 0.75);
        const double z2 = 2.35 - 0.35 * orbitBlend * std::sin(phase * 0.95);

        // MSAA envelopes (10.8s..36.0s)
        const double msaaSplit = bezierBackOut(10.8, 12.5, tSec);
        const double msaaSweepNorm = bezierQuartInOut(12.6, 16.0, tSec);
        const double msaaSweepBeamAlpha = bezierSmooth(12.4, 12.9, tSec) * (1.0 - bezierSmooth(15.8, 16.3, tSec));
        const double subGridAlpha = bezierSmooth(11.0, 12.6, tSec);

        // Part 3: Side-by-side 1x vs 4x (19.0s..27.6s), then smooth handoff to Part 4
        const double shrinkT = bezierQuartInOut(19.0, 21.4, tSec);
        const double part3FadeOut = 1.0 - bezierSmooth(26.0, 27.6, tSec);
        const double leftPanelAlpha = bezierExpoOut(19.4, 21.4, tSec) * part3FadeOut;
        const double miniAlpha = bezierExpoOut(21.4, 22.8, tSec) * part3FadeOut;
        const double mainPanelAlpha = masterAlpha * part3FadeOut;

        // Part 4: 4 MSAA distribution types simultaneously on screen (26.6s..36.0s)
        const double part4In = bezierExpoOut(26.6, 28.6, tSec);

        SvgXDocument logical{};
        logical.width = 1920.0;
        logical.height = 1080.0;
        logical.root.payload = SvgXGroup{};
        auto& ch = logical.root.asGroup().children;

        // Deep studio backdrop
        ch.push_back(makeRect(0.0, 0.0, 1920.0, 1080.0, {9, 13, 24, 255}, true));

        // Helper to draw a complete rasterized grid panel with an arbitrary 4-sample pattern
        auto drawPanel = [&](double centerX, double centerY, double scale,
                             double panelAlpha, double sweepFracMsaa,
                             double splitAmt, double subGridAmt,
                             double scanYFrac, double bboxAmt,
                             bool showDetails, bool showWireOverlay,
                             SvgXColor borderCol,
                             const SamplePattern4& pattern) {
            if (panelAlpha <= 0.002) return;

            const double gridW = kBaseGridW * scale;
            const double gridH = kBaseGridH * scale;
            const double gridX = centerX - 0.5 * gridW;
            const double gridY = centerY - 0.5 * gridH;
            const double cell = kBaseCell * scale;

            const Vec2 v0{gridX + nv0.x * gridW, gridY + nv0.y * gridH};
            const Vec2 v1{gridX + nv1.x * gridW, gridY + nv1.y * gridH};
            const Vec2 v2{gridX + nv2.x * gridW, gridY + nv2.y * gridH};

            double area2 = edgeFunc(v0, v1, v2);
            const double sign = (area2 >= 0.0) ? 1.0 : -1.0;
            area2 = std::abs(area2);

            auto isInside = [&](Vec2 pt) -> bool {
                if (area2 <= 1e-9) return false;
                return sign * edgeFunc(v0, v1, pt) >= 0.0
                    && sign * edgeFunc(v1, v2, pt) >= 0.0
                    && sign * edgeFunc(v2, v0, pt) >= 0.0;
            };

            auto evalColorAt = [&](Vec2 pt) -> std::array<double, 3> {
                const double e12 = sign * edgeFunc(v1, v2, pt);
                const double e20 = sign * edgeFunc(v2, v0, pt);
                const double l0 = std::clamp(e12 / std::max(1e-9, area2), 0.0, 1.0);
                const double l1 = std::clamp(e20 / std::max(1e-9, area2), 0.0, 1.0);
                const double l2 = std::clamp(1.0 - l0 - l1, 0.0, 1.0);

                const double w0 = l0 / z0;
                const double w1 = l1 / z1;
                const double w2 = l2 / z2;
                const double wSum = std::max(1e-9, w0 + w1 + w2);
                const double p0 = w0 / wSum;
                const double p1 = w1 / wSum;
                const double p2 = w2 / wSum;

                return {
                    (1.0 - interpBlend) * 0.14 + interpBlend * (p0 * 1.00 + p1 * 0.18 + p2 * 0.22),
                    (1.0 - interpBlend) * 0.68 + interpBlend * (p0 * 0.24 + p1 * 0.88 + p2 * 0.55),
                    (1.0 - interpBlend) * 0.92 + interpBlend * (p0 * 0.28 + p1 * 0.36 + p2 * 1.00),
                };
            };

            ch.push_back(makeRect(
                gridX, gridY, gridW, gridH,
                {13, 19, 34, 255}, true, borderCol, showDetails ? 2.0 : 1.5,
                10.0 * scale, panelAlpha));

            const double sweepY = gridY + scanYFrac * gridH;
            const double sweepX = gridX + sweepFracMsaa * gridW;

            for (int r = 0; r < kGridRows; ++r) {
                for (int c = 0; c < kGridCols; ++c) {
                    const double px = gridX + static_cast<double>(c) * cell;
                    const double py = gridY + static_cast<double>(r) * cell;
                    const Vec2 center{px + 0.5 * cell, py + 0.5 * cell};

                    const bool centerInside = isInside(center);
                    const double rowReveal = bezierSmooth(py - 0.55 * cell, py + 0.55 * cell, sweepY);
                    const double msaaActive = (sweepFracMsaa >= 1.0)
                        ? 1.0
                        : (sweepFracMsaa <= 0.0 ? 0.0 : bezierSmooth(px - 0.6 * cell, px + 0.6 * cell, sweepX));

                    int hitCount = 0;
                    Vec2 hitSum{0.0, 0.0};
                    std::array<bool, 4> subHits{};
                    for (std::size_t s = 0; s < 4; ++s) {
                        const Vec2 sp{px + pattern[s].x * cell, py + pattern[s].y * cell};
                        subHits[s] = isInside(sp);
                        if (subHits[s]) {
                            ++hitCount;
                            hitSum.x += sp.x;
                            hitSum.y += sp.y;
                        }
                    }

                    const double cov1x = centerInside ? 1.0 : 0.0;
                    const double covMsaa = static_cast<double>(hitCount) * 0.25;
                    const double coverage = (1.0 - msaaActive) * cov1x + msaaActive * covMsaa;

                    if (coverage > 0.005 && rowReveal > 0.01) {
                        const Vec2 shadePt = (hitCount > 0 && msaaActive > 0.2)
                            ? Vec2{hitSum.x / static_cast<double>(hitCount), hitSum.y / static_cast<double>(hitCount)}
                            : center;
                        const auto rgb = evalColorAt(shadePt);
                        const double cellAlpha = panelAlpha * rowReveal * coverage * (0.45 + 0.48 * interpBlend);
                        const double pad = showDetails ? 2.5 * scale : 0.0;
                        ch.push_back(makeRect(
                            px + pad, py + pad, cell - 2.0 * pad, cell - 2.0 * pad,
                            {toByte(rgb[0]), toByte(rgb[1]), toByte(rgb[2]), 255}, true,
                            showDetails ? SvgXColor{226, 232, 240, static_cast<std::uint8_t>(std::lround(85.0 * coverage))} : SvgXColor{},
                            showDetails ? 0.9 * scale : 0.0,
                            showDetails ? 4.0 * scale : 0.0,
                            cellAlpha));
                    }

                    if (showDetails) {
                        if (splitAmt <= 0.01) {
                            const SvgXColor dotCol = (centerInside && rowReveal > 0.2)
                                ? SvgXColor{250, 204, 21, 255}
                                : SvgXColor{71, 85, 105, 145};
                            ch.push_back(makeCircle(center, (centerInside ? 3.6 : 2.0) * scale, dotCol, {}, 0.0, panelAlpha * 0.85));
                        } else {
                            const double splitT = clamp01(splitAmt);
                            for (std::size_t s = 0; s < 4; ++s) {
                                const Vec2 target{px + pattern[s].x * cell, py + pattern[s].y * cell};
                                const Vec2 pos{
                                    center.x + (target.x - center.x) * splitT,
                                    center.y + (target.y - center.y) * splitT,
                                };
                                const bool hit = (msaaActive > 0.35) ? subHits[s] : centerInside;
                                const SvgXColor dotCol = (hit && rowReveal > 0.2)
                                    ? SvgXColor{250, 204, 21, 255}
                                    : SvgXColor{71, 85, 105, 140};
                                const double rDot = ((1.0 - splitT) * (centerInside ? 3.6 : 2.0)
                                                   + splitT * (hit ? 3.1 : 1.7)) * scale;
                                ch.push_back(makeCircle(pos, rDot, dotCol, {}, 0.0, panelAlpha * 0.90));
                            }
                        }
                    }
                }
            }

            if (showDetails) {
                if (subGridAmt > 0.005) {
                    for (int c = 0; c < kGridCols; ++c) {
                        const double hx = gridX + (static_cast<double>(c) + 0.5) * cell;
                        ch.push_back(makeLine({hx, gridY}, {hx, gridY + gridH}, {45, 62, 92, 60}, 0.7 * scale, panelAlpha * subGridAmt));
                    }
                    for (int r = 0; r < kGridRows; ++r) {
                        const double hy = gridY + (static_cast<double>(r) + 0.5) * cell;
                        ch.push_back(makeLine({gridX, hy}, {gridX + gridW, hy}, {45, 62, 92, 60}, 0.7 * scale, panelAlpha * subGridAmt));
                    }
                }
                for (int c = 1; c < kGridCols; ++c) {
                    const double x = gridX + static_cast<double>(c) * cell;
                    ch.push_back(makeLine({x, gridY}, {x, gridY + gridH}, {45, 62, 92, 125}, 1.0 * scale, panelAlpha));
                }
                for (int r = 1; r < kGridRows; ++r) {
                    const double y = gridY + static_cast<double>(r) * cell;
                    ch.push_back(makeLine({gridX, y}, {gridX + gridW, y}, {45, 62, 92, 125}, 1.0 * scale, panelAlpha));
                }
            }

            if (bboxAmt > 0.005) {
                const double minX = std::min({v0.x, v1.x, v2.x});
                const double maxX = std::max({v0.x, v1.x, v2.x});
                const double minY = std::min({v0.y, v1.y, v2.y});
                const double maxY = std::max({v0.y, v1.y, v2.y});
                ch.push_back(makeRect(
                    minX, minY, maxX - minX, maxY - minY,
                    {}, false, {251, 191, 36, 225}, 2.4 * scale, 3.0 * scale, panelAlpha * bboxAmt * 0.85));
            }

            if (showWireOverlay) {
                auto drawPartialEdge = [&](Vec2 a, Vec2 b, double frac) {
                    if (frac <= 0.001) return;
                    const double easedFrac = cubicBezier(0.65, 0.0, 0.35, 1.0, frac);
                    const Vec2 end{a.x + (b.x - a.x) * easedFrac, a.y + (b.y - a.y) * easedFrac};
                    ch.push_back(makeLine(a, end, {248, 250, 252, 245}, 4.2 * scale, panelAlpha));
                };
                drawPartialEdge(v0, v1, clamp01(triEdgeDraw * 3.0));
                drawPartialEdge(v1, v2, clamp01((triEdgeDraw - 0.33) * 3.0));
                drawPartialEdge(v2, v0, clamp01((triEdgeDraw - 0.66) * 3.0));

                if (vPop0 > 0.01) ch.push_back(makeCircle(v0, 12.0 * vPop0 * scale, {255, 107, 107, 255}, {255, 255, 255, 255}, 2.8 * scale, panelAlpha));
                if (vPop1 > 0.01) ch.push_back(makeCircle(v1, 12.0 * vPop1 * scale, {81, 207, 102, 255}, {255, 255, 255, 255}, 2.8 * scale, panelAlpha));
                if (vPop2 > 0.01) ch.push_back(makeCircle(v2, 12.0 * vPop2 * scale, {77, 171, 247, 255}, {255, 255, 255, 255}, 2.8 * scale, panelAlpha));
            }
        };

        // ---- Parts 1, 2, 3 (0.0s .. 27.6s) ----
        if (mainPanelAlpha > 0.002) {
            const double rightScale = 1.0 - shrinkT * (1.0 - 0.46);
            const double rightCX = 960.0 + shrinkT * (1410.0 - 960.0);
            const double rightCY = 540.0 - shrinkT * 125.0;
            const SvgXColor rightBorder{
                static_cast<std::uint8_t>(std::lround(48.0 + shrinkT * (52.0 - 48.0))),
                static_cast<std::uint8_t>(std::lround(68.0 + shrinkT * (211.0 - 68.0))),
                static_cast<std::uint8_t>(std::lround(104.0 + shrinkT * (153.0 - 104.0))),
                220
            };

            // Left Panel (1x Aliased)
            if (leftPanelAlpha > 0.002) {
                const double leftScale = 0.34 + 0.12 * leftPanelAlpha;
                const double leftCX = 510.0 - (1.0 - leftPanelAlpha) * 60.0;
                drawPanel(leftCX, 415.0, leftScale, masterAlpha * leftPanelAlpha,
                          0.0, 0.0, 0.0, 1.0, 0.0, true, true, {248, 113, 113, 210}, kPatternRgss);
            }

            // Right / Main Panel (4x RGSS MSAA)
            drawPanel(rightCX, rightCY, rightScale, mainPanelAlpha,
                      msaaSweepNorm, msaaSplit, subGridAlpha, sweepT, bboxAlpha,
                      true, true, rightBorder, kPatternRgss);

            // Scanline sweep beams
            const double mainGridW = kBaseGridW * rightScale;
            const double mainGridH = kBaseGridH * rightScale;
            const double mainGridX = rightCX - 0.5 * mainGridW;
            const double mainGridY = rightCY - 0.5 * mainGridH;
            const double beamAlpha = bezierSmooth(2.7, 3.2, tSec) * (1.0 - bezierSmooth(5.8, 6.3, tSec));
            if (beamAlpha > 0.005) {
                const double sy = mainGridY + sweepT * mainGridH;
                ch.push_back(makeLine({mainGridX, sy}, {mainGridX + mainGridW, sy}, {56, 189, 248, 235}, 3.5 * rightScale, mainPanelAlpha * beamAlpha));
            }
            if (msaaSweepBeamAlpha > 0.005) {
                const double sx = mainGridX + msaaSweepNorm * mainGridW;
                ch.push_back(makeLine({sx, mainGridY}, {sx, mainGridY + mainGridH}, {52, 211, 153, 240}, 4.0 * rightScale, mainPanelAlpha * msaaSweepBeamAlpha));
            }

            // Miniature downsampled previews (1x vs 4x)
            if (miniAlpha > 0.002) {
                const double miniScale = 0.19 * (0.85 + 0.15 * miniAlpha);
                const double miniY = 825.0 + (1.0 - miniAlpha) * 28.0;
                drawPanel(510.0, miniY, miniScale, masterAlpha * miniAlpha,
                          0.0, 0.0, 0.0, 1.0, 0.0, false, false, {248, 113, 113, 210}, kPatternRgss);
                drawPanel(1410.0, miniY, miniScale, masterAlpha * miniAlpha,
                          1.0, 0.0, 0.0, 1.0, 0.0, false, false, {52, 211, 153, 220}, kPatternRgss);
            }
        }

        // ---- Part 4: 4 MSAA Sample-Point Distribution Types Simultaneously (26.6s .. 36.0s) ----
        if (part4In > 0.002) {
            struct PatternCard {
                double qx;
                double qy;
                SvgXColor border;
                SamplePattern4 pattern;
            };
            const std::array<PatternCard, 4> cards{{
                {495.0, 295.0, {251, 191, 36, 220},  kPatternUniform},   // Top-Left: Regular 2x2 Grid
                {1425.0, 295.0, {52, 211, 153, 220}, kPatternRgss},      // Top-Right: 4x Rotated Grid (RGSS)
                {495.0, 785.0, {244, 114, 182, 220}, kPatternDiagonal},  // Bottom-Left: 4x Diagonal
                {1425.0, 785.0, {56, 189, 248, 220}, kPatternHalton},    // Bottom-Right: 4x Halton(2,3)
            }};

            const double p4Alpha = masterAlpha * part4In;
            const double cardScale = 0.90 + 0.10 * part4In;
            const double gridScale = 0.34 * cardScale;
            const double miniScale = 0.155 * cardScale;

            for (const auto& card : cards) {
                // Outer quadrant card
                const double cw = 870.0 * cardScale;
                const double chH = 445.0 * cardScale;
                ch.push_back(makeRect(
                    card.qx - 0.5 * cw, card.qy - 0.5 * chH, cw, chH,
                    {12, 17, 30, 255}, true, {card.border.r, card.border.g, card.border.b, 110}, 1.5, 12.0, p4Alpha));

                // Left inside quadrant: zoomed pixel grid with exact 4x sample-point distribution
                drawPanel(card.qx - 140.0 * cardScale, card.qy, gridScale, p4Alpha,
                          1.0, 1.0, 1.0, 1.0, 0.0, true, true, card.border, card.pattern);

                // Right inside quadrant: resolved downsampled result showing visual impact
                drawPanel(card.qx + 292.0 * cardScale, card.qy, miniScale, p4Alpha,
                          1.0, 0.0, 0.0, 1.0, 0.0, false, false, card.border, card.pattern);
            }
        }

        // Scale cleanly from 1920x1080 logical units to native 7680x4320 (8K)
        const SvgX2d scaled = SvgX2d(std::move(logical)).transform(
            {.sx = kScale8K, .sy = kScale8K, .tx = 0.0, .ty = 0.0}, "", true);
        SvgXDocument outDoc = scaled.document();
        outDoc.width = static_cast<double>(kWidth);
        outDoc.height = static_cast<double>(kHeight);
        return outDoc;
    };

    GraphicsHub hub;
    if (previewMode) {
        const GpuImageHandle img = hub.cmdDraw(DrawRequest{
            .width = kWidth,
            .height = kHeight,
            .items = { {.geometry = SvgX2d(renderFrame(previewTimeSec))} },
        });
        hub.exportPng(img, outPath);
        hub.submitAndReclaim();
        std::cout << "Exported 8K preview PNG (" << kWidth << "x" << kHeight
                  << ") at t=" << previewTimeSec << "s to: " << outPath << '\n';
        return 0;
    }

    const VideoEncoder encoder = hub.createVideoEncoder(VideoEncodeConfig{
        .outputPath = outPath,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 65000000,
        .gopSize = kFps,
        .codec = VideoCodecKind::HEVC,
    });

    for (std::uint32_t f = 0; f < kTotalFrames; ++f) {
        const double tSec = static_cast<double>(f) / static_cast<double>(kFps);
        const GpuImageHandle img = hub.cmdDraw(DrawRequest{
            .width = kWidth,
            .height = kHeight,
            .items = { {.geometry = SvgX2d(renderFrame(tSec))} },
        });
        hub.cmdEncodeVideoFrame(encoder, img, static_cast<std::int64_t>(f));
        hub.submitAndReclaim();
        if (f % kFps == 0U) {
            std::cerr << "Frame " << f << " / " << kTotalFrames << '\n';
        }
    }

    std::cout << "Rendered text-free 8K60 Bezier Rasterization + MSAA + 4-Pattern Comparison (" << kTotalFrames
              << " frames @ " << kFps << " fps) to: " << outPath << '\n';
    return 0;
}
