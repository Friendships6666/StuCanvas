#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <format>
#include <iostream>
#include <string>
#include <vector>

import stucanvas;

namespace {

using namespace stucanvas::shadow;
using namespace stucanvas::shadow::literals;
using namespace stucanvas::svgx;
using namespace stucanvas::graphics;
using stucanvas::modeling::SvgX2d;
using stucanvas::modeling::SvgXWriteAnimationConfig;
using stucanvas::modeling::SvgXWriteEasing;
using stucanvas::modeling::SvgXWriteOrder;

constexpr std::uint32_t kWidth = 7680U;
constexpr std::uint32_t kHeight = 4320U;
constexpr std::uint32_t kFps = 60U;
constexpr double kLogicalW = 1920.0;
constexpr double kLogicalH = 1080.0;
constexpr double kScale8K = 4.0;
constexpr double kDurationSec = 24.0;
constexpr std::uint32_t kTotalFrames = static_cast<std::uint32_t>(kFps * kDurationSec);

// Flat matte ink palette (zero neon, zero blur/glow)
constexpr SvgXColor kInkIvory{236, 239, 244, 255};
constexpr SvgXColor kInkMuted{118, 128, 145, 255};
constexpr SvgXColor kInkGrid{34, 40, 52, 255};
constexpr SvgXColor kInkBlue{122, 162, 247, 255};
constexpr SvgXColor kInkGreen{115, 201, 145, 255};
constexpr SvgXColor kInkOchre{224, 175, 104, 255};
constexpr SvgXColor kInkRed{224, 108, 117, 255};
constexpr SvgXColor kBgFill{14, 17, 23, 255};

struct Vec2 {
    double x{0.0};
    double y{0.0};
};

double clamp01(double v) {
    return std::clamp(v, 0.0, 1.0);
}

double window01(double t0, double t1, double t) {
    return clamp01((t - t0) / std::max(1e-9, t1 - t0));
}

double lerp(double a, double b, double t) {
    return a + (b - a) * t;
}

double cubicBezier(double x1, double y1, double x2, double y2, double x) {
    const double target = clamp01(x);
    if (target <= 0.0) return 0.0;
    if (target >= 1.0) return 1.0;

    auto evalAxis = [](double p1, double p2, double u) {
        const double inv = 1.0 - u;
        return 3.0 * inv * inv * u * p1 + 3.0 * inv * u * u * p2 + u * u * u;
    };

    double lo = 0.0;
    double hi = 1.0;
    for (int i = 0; i < 18; ++i) {
        const double mid = 0.5 * (lo + hi);
        if (evalAxis(x1, x2, mid) < target) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return evalAxis(y1, y2, 0.5 * (lo + hi));
}

double bezierExpoOut(double t0, double t1, double t) {
    return cubicBezier(0.16, 1.0, 0.30, 1.0, window01(t0, t1, t));
}

double bezierQuartInOut(double t0, double t1, double t) {
    return cubicBezier(0.76, 0.0, 0.24, 1.0, window01(t0, t1, t));
}

double bezierSmooth(double t0, double t1, double t) {
    return cubicBezier(0.45, 0.05, 0.55, 0.95, window01(t0, t1, t));
}

double bezierSnap(double t0, double t1, double t) {
    return cubicBezier(0.22, 1.0, 0.36, 1.0, window01(t0, t1, t));
}

double envelope(double in0, double in1, double out0, double out1, double t) {
    return bezierSmooth(in0, in1, t) * (1.0 - bezierSmooth(out0, out1, t));
}

Vec2 evalCubic(Vec2 p0, Vec2 p1, Vec2 p2, Vec2 p3, double u) {
    const double t = clamp01(u);
    const double inv = 1.0 - t;
    const double b0 = inv * inv * inv;
    const double b1 = 3.0 * inv * inv * t;
    const double b2 = 3.0 * inv * t * t;
    const double b3 = t * t * t;
    return {
        b0 * p0.x + b1 * p1.x + b2 * p2.x + b3 * p3.x,
        b0 * p0.y + b1 * p1.y + b2 * p2.y + b3 * p3.y,
    };
}

SvgXColor lerpColor(SvgXColor a, SvgXColor b, double t) {
    const double u = clamp01(t);
    return {
        static_cast<std::uint8_t>(std::lround(lerp(a.r, b.r, u))),
        static_cast<std::uint8_t>(std::lround(lerp(a.g, b.g, u))),
        static_cast<std::uint8_t>(std::lround(lerp(a.b, b.b, u))),
        static_cast<std::uint8_t>(std::lround(lerp(a.a, b.a, u))),
    };
}

SvgXNode makeStrokePath(const std::vector<Vec2>& pts, bool closed,
                        SvgXColor strokeCol, double strokeW,
                        double alpha = 1.0, std::vector<double> dash = {}) {
    SvgXNode n{};
    if (pts.size() < 2U || alpha <= 1e-3) {
        n.skia.alpha = 0.0;
        return n;
    }
    SvgXPath p{};
    for (std::size_t i = 0; i < pts.size(); ++i) {
        p.segments.push_back({i == 0U ? SvgXPathVerb::MoveTo : SvgXPathVerb::LineTo, pts[i].x, pts[i].y});
    }
    if (closed) {
        p.segments.push_back({SvgXPathVerb::Close});
    }
    p.fill.present = false;
    p.stroke.present = true;
    p.stroke.width = strokeW;
    p.stroke.lineCap = SvgXLineCap::Round;
    p.stroke.lineJoin = SvgXLineJoin::Round;
    p.stroke.paint.kind = SvgXPaintKind::Color;
    p.stroke.paint.color = strokeCol;
    p.stroke.dasharray = std::move(dash);
    n.skia.alpha = clamp01(alpha);
    n.payload = std::move(p);
    return n;
}

// Progressive polyline stroke write: draws fraction [startU, endU] of a polyline's arc length
SvgXNode makeWrittenPolyline(const std::vector<Vec2>& pts, double startU, double endU,
                             SvgXColor strokeCol, double strokeW,
                             double alpha = 1.0, std::vector<double> dash = {}) {
    const double u0 = clamp01(startU);
    const double u1 = clamp01(endU);
    if (pts.size() < 2U || u1 <= u0 + 1e-4 || alpha <= 1e-3) {
        SvgXNode empty{};
        empty.skia.alpha = 0.0;
        return empty;
    }
    std::vector<double> cumLen(pts.size(), 0.0);
    for (std::size_t i = 1; i < pts.size(); ++i) {
        cumLen[i] = cumLen[i - 1U] + std::hypot(pts[i].x - pts[i - 1U].x, pts[i].y - pts[i - 1U].y);
    }
    const double total = cumLen.back();
    if (total <= 1e-6) {
        SvgXNode empty{};
        empty.skia.alpha = 0.0;
        return empty;
    }
    const double d0 = u0 * total;
    const double d1 = u1 * total;
    std::vector<Vec2> sub;
    for (std::size_t i = 1; i < pts.size(); ++i) {
        const double aLen = cumLen[i - 1U];
        const double bLen = cumLen[i];
        if (bLen < d0 || aLen > d1) continue;
        const double segLen = std::max(1e-9, bLen - aLen);
        const double tA = std::clamp((d0 - aLen) / segLen, 0.0, 1.0);
        const double tB = std::clamp((d1 - aLen) / segLen, 0.0, 1.0);
        const Vec2 pA{lerp(pts[i - 1U].x, pts[i].x, tA), lerp(pts[i - 1U].y, pts[i].y, tA)};
        const Vec2 pB{lerp(pts[i - 1U].x, pts[i].x, tB), lerp(pts[i - 1U].y, pts[i].y, tB)};
        if (sub.empty()) sub.push_back(pA);
        sub.push_back(pB);
    }
    return makeStrokePath(sub, false, strokeCol, strokeW, alpha, std::move(dash));
}

SvgXNode makeProgressiveCurve(Vec2 p0, Vec2 p1, Vec2 p2, Vec2 p3,
                              double startU, double endU,
                              SvgXColor strokeCol, double strokeW,
                              double alpha = 1.0, std::vector<double> dash = {}) {
    const double u0 = clamp01(startU);
    const double u1 = clamp01(endU);
    if (u1 <= u0 + 1e-4 || alpha <= 1e-3) {
        SvgXNode empty{};
        empty.skia.alpha = 0.0;
        return empty;
    }
    constexpr int kSteps = 44;
    std::vector<Vec2> pts;
    pts.reserve(kSteps + 1);
    for (int i = 0; i <= kSteps; ++i) {
        const double u = lerp(u0, u1, static_cast<double>(i) / static_cast<double>(kSteps));
        pts.push_back(evalCubic(p0, p1, p2, p3, u));
    }
    return makeStrokePath(pts, false, strokeCol, strokeW, alpha, std::move(dash));
}

SvgXNode makeCircleStroke(Vec2 c, double r, double writeU,
                          SvgXColor strokeCol, double strokeW, double alpha = 1.0,
                          bool filledBg = false) {
    SvgXNode n{};
    const double u = clamp01(writeU);
    if (u <= 1e-3 || alpha <= 1e-3) {
        n.skia.alpha = 0.0;
        return n;
    }
    constexpr int kSegs = 64;
    const int count = std::max(2, static_cast<int>(std::ceil(u * kSegs)));
    SvgXPath p{};
    for (int i = 0; i <= count; ++i) {
        const double frac = std::min(u, static_cast<double>(i) / static_cast<double>(kSegs));
        const double ang = -1.5707963267948966 + frac * 6.283185307179586;
        const double x = c.x + r * std::cos(ang);
        const double y = c.y + r * std::sin(ang);
        p.segments.push_back({i == 0 ? SvgXPathVerb::MoveTo : SvgXPathVerb::LineTo, x, y});
    }
    if (u >= 0.999) {
        p.segments.push_back({SvgXPathVerb::Close});
    }
    p.fill.present = filledBg && (u >= 0.99);
    if (p.fill.present) {
        p.fill.paint.kind = SvgXPaintKind::Color;
        p.fill.paint.color = kBgFill;
    }
    p.stroke.present = true;
    p.stroke.width = strokeW;
    p.stroke.lineCap = SvgXLineCap::Round;
    p.stroke.paint.kind = SvgXPaintKind::Color;
    p.stroke.paint.color = strokeCol;
    n.skia.alpha = clamp01(alpha);
    n.payload = std::move(p);
    return n;
}

SvgXNode makeSolidDot(Vec2 c, double r, SvgXColor fillCol, double alpha) {
    SvgXNode n{};
    if (alpha <= 1e-3 || r <= 1e-3) {
        n.skia.alpha = 0.0;
        return n;
    }
    SvgXPath p{};
    constexpr double kKappa = 0.5522847498307936;
    const double k = r * kKappa;
    p.segments = {
        {SvgXPathVerb::MoveTo, c.x + r, c.y},
        {SvgXPathVerb::CubicTo, c.x + r, c.y + k, c.x + k, c.y + r, c.x, c.y + r},
        {SvgXPathVerb::CubicTo, c.x - k, c.y + r, c.x - r, c.y + k, c.x - r, c.y},
        {SvgXPathVerb::CubicTo, c.x - r, c.y - k, c.x - k, c.y - r, c.x, c.y - r},
        {SvgXPathVerb::CubicTo, c.x + k, c.y - r, c.x + r, c.y - k, c.x + r, c.y},
        {SvgXPathVerb::Close},
    };
    p.fill.present = true;
    p.fill.paint.kind = SvgXPaintKind::Color;
    p.fill.paint.color = fillCol;
    n.skia.alpha = clamp01(alpha);
    n.payload = std::move(p);
    return n;
}

struct LinkCurve {
    Vec2 p0, p1, p2, p3;
};

LinkCurve makeArc(Vec2 a, Vec2 b, double liftY) {
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    return {
        a,
        {a.x + dx * 0.30, a.y + dy * 0.30 + liftY},
        {a.x + dx * 0.70, a.y + dy * 0.70 + liftY},
        b,
    };
}

// Pure geometric packet token + crisp ink trace (zero blur/glow)
void addPacketToken(SvgXGroup& g, const LinkCurve& arc, double progress,
                    SvgXColor col, double alpha, double radius = 11.0) {
    if (alpha <= 0.01) return;
    const double u = clamp01(progress);
    const double tail = std::max(0.0, u - 0.24);
    g.children.push_back(makeProgressiveCurve(arc.p0, arc.p1, arc.p2, arc.p3, tail, u, col, 3.0, alpha * 0.85));
    const Vec2 pos = evalCubic(arc.p0, arc.p1, arc.p2, arc.p3, u);
    // Crisp hollow-center ring + solid core dot
    g.children.push_back(makeSolidDot(pos, radius, kBgFill, alpha));
    g.children.push_back(makeCircleStroke(pos, radius, 1.0, col, 3.2, alpha));
    g.children.push_back(makeSolidDot(pos, radius * 0.40, col, alpha));
}

// Pure crisp expanding geometric ripple (single clean hairline, zero blur)
void addCrispRipple(SvgXGroup& g, Vec2 center, double prog01, SvgXColor col,
                    double r0, double r1, double maxAlpha) {
    if (prog01 <= 0.001 || prog01 >= 0.999) return;
    const double e = cubicBezier(0.16, 1.0, 0.30, 1.0, prog01);
    const double fade = (1.0 - prog01) * (1.0 - prog01);
    g.children.push_back(makeCircleStroke(center, lerp(r0, r1, e), 1.0, col, lerp(2.8, 0.9, e), maxAlpha * fade));
}

SvgXWriteAnimationConfig makeFormulaWriteCfg(SvgXColor col) {
    return SvgXWriteAnimationConfig{
        .strokeRatio = 0.70,
        .fillStartRatio = 0.65,
        .order = SvgXWriteOrder::Staggered,
        .lagRatio = 0.22,
        .strokeEasing = SvgXWriteEasing::EaseInOutCubic,
        .fillEasing = SvgXWriteEasing::SmoothStep,
        .synthesizeStrokeIfMissing = true,
        .inheritFillColorForSynthesizedStroke = false,
        .synthesizedStrokeColor = col,
        .synthesizedStrokeWidth = 1.6,
        .fadeOutSynthesizedStrokeAfterFill = true,
    };
}

Element makeBareLabel(std::string_view text, double xCenter, double yCenter,
                      double fontSizePx, Color col, double alpha,
                      FontWeight weight = FontWeight::Medium) {
    constexpr double kBoxW = 220.0;
    constexpr double kBoxH = 44.0;
    return Box(
               Text(text)
                   .fontSize(Length::px(fontSizePx))
                   .fontWeight(weight)
                   .color(col)
                   .letterSpacing(1.4_px))
        .position(PositionMode::Absolute)
        .left(Length::px(xCenter - kBoxW * 0.5))
        .top(Length::px(yCenter - kBoxH * 0.5))
        .size(Length::px(kBoxW), Length::px(kBoxH))
        .align(Align::Center)
        .justify(Justify::Center)
        .opacity(clamp01(alpha));
}

} // namespace

int main(int argc, char** argv) {
    const std::string outPath = (argc > 1)
        ? std::string(argv[1])
        : std::string("/home/friendships666/StuCanvas-Reborn/video1/icmp_protocol_8k60.mp4");

    bool previewMode = false;
    double previewTimeSec = 6.2;
    for (int i = 2; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--preview") {
            previewMode = true;
            if (i + 1 < argc) {
                previewTimeSec = std::stod(argv[++i]);
            }
        }
    }

    // Pre-compile Typst vector outlines ONCE (including ICMP title + 3 concise formulas)
    const SvgXDocument titleIcmp = compileTypstMathOutlines(
        R"("ICMP")", 42.0, Color(236, 239, 244, 255), true);
    const SvgXDocument mathChecksum = compileTypstMathOutlines(
        R"(C = not (sum_(k=0)^(n-1) w_k mod (2^(16) - 1)))", 38.0, Color(236, 239, 244, 255), true);
    const SvgXDocument mathRtt = compileTypstMathOutlines(
        R"("RTT" = t_"rx" - t_"tx")", 38.0, Color(115, 201, 145, 255), true);
    const SvgXDocument mathTtl = compileTypstMathOutlines(
        R"("TTL"_(k+1) = "TTL"_k - 1, quad "TTL" = 0 arrow.r 11)", 36.0, Color(224, 175, 104, 255), true);

    auto renderFrame = [&](double tSec) -> SvgXDocument {
        const double masterAlpha = envelope(0.0, 0.8, 22.8, 24.0, tSec);

        // Smooth camera vertical drift (continuous, zero cuts)
        const double topoY = 430.0
            + lerp(0.0, -48.0, bezierQuartInOut(1.4, 2.8, tSec))
            + lerp(0.0, 18.0, bezierQuartInOut(15.2, 16.4, tSec));

        const std::array<Vec2, 4> nodes{{
            {280.0, topoY},
            {734.0, topoY - 48.0},
            {1186.0, topoY + 48.0},
            {1640.0, topoY},
        }};

        // Smooth write progresses & cross-fades
        const double titleWrite = bezierExpoOut(0.15, 1.45, tSec);

        // Act I: Frame wireframe write (1.6s .. 3.4s), holds through Checksum, dissolves 8.6s .. 9.5s
        const double frameWrite = bezierExpoOut(1.6, 3.2, tSec);
        const double frameFade = 1.0 - bezierSmooth(8.6, 9.5, tSec);
        const double frameAlpha = masterAlpha * frameFade;

        // Act II: Checksum formula write (4.2s .. 6.2s) + fold arcs (5.4s .. 7.6s)
        const double csumWrite = bezierSmooth(4.2, 6.2, tSec);
        const double csumFade = 1.0 - bezierSmooth(8.6, 9.5, tSec);
        const double csumSweep = bezierQuartInOut(5.4, 7.6, tSec);

        // Act II->III: Echo Request (8) 7.8s..11.4s -> Echo Reply (0) 11.5s..15.1s
        const double req0 = bezierQuartInOut(7.8, 9.0, tSec);
        const double req1 = bezierQuartInOut(9.0, 10.2, tSec);
        const double req2 = bezierQuartInOut(10.2, 11.4, tSec);
        const double reqAlpha = envelope(7.7, 7.95, 11.3, 11.55, tSec);

        const double rep2 = bezierQuartInOut(11.5, 12.7, tSec);
        const double rep1 = bezierQuartInOut(12.7, 13.9, tSec);
        const double rep0 = bezierQuartInOut(13.9, 15.1, tSec);
        const double repAlpha = envelope(11.4, 11.65, 15.0, 15.25, tSec);

        // Act III: RTT formula write (9.6s .. 11.4s) + ruler write (10.2s .. 11.5s)
        const double rttWrite = bezierSmooth(9.6, 11.4, tSec);
        const double rttFade = 1.0 - bezierSmooth(15.2, 16.0, tSec);
        const double rttRulerWrite = bezierExpoOut(10.0, 11.3, tSec);
        const double rttProgress = bezierSmooth(7.8, 15.1, tSec);

        // Act IV: TTL formula write (15.7s .. 17.4s) + Traceroute probes
        const double ttlWrite = bezierSmooth(15.7, 17.4, tSec);
        const double ttlFade = 1.0 - bezierSmooth(20.1, 20.9, tSec);
        const double tr1Fwd = bezierQuartInOut(16.0, 17.0, tSec);
        const double tr1Ret = bezierQuartInOut(17.1, 18.0, tSec);
        const double tr2Fwd0 = bezierQuartInOut(17.6, 18.4, tSec);
        const double tr2Fwd1 = bezierQuartInOut(18.4, 19.2, tSec);
        const double tr2Ret1 = bezierQuartInOut(19.3, 19.9, tSec);
        const double tr2Ret0 = bezierQuartInOut(19.9, 20.5, tSec);

        // Act V: Destination Unreachable (3) (20.4s .. 23.2s)
        const double unrFwd0 = bezierQuartInOut(20.4, 20.9, tSec);
        const double unrFwd1 = bezierQuartInOut(20.9, 21.4, tSec);
        const double unrFwd2 = bezierQuartInOut(21.4, 21.9, tSec);
        const double unrRet2 = bezierQuartInOut(22.0, 22.4, tSec);
        const double unrRet1 = bezierQuartInOut(22.4, 22.8, tSec);
        const double unrRet0 = bezierQuartInOut(22.8, 23.2, tSec);
        const double barrierWrite = bezierExpoOut(21.5, 22.1, tSec) * (1.0 - bezierSmooth(23.0, 23.8, tSec));

        // Pure vector geometric canvas (zero glow, zero blur, zero shadows)
        Element drawingCanvas = Canvas([=](const LayoutRect&, SvgXGroup& g) {
            // 1. Hairline drafting grid (very quiet, matte)
            const double gridAlpha = masterAlpha * bezierSmooth(0.0, 1.0, tSec) * 0.35;
            for (int gx = 1; gx < 16; ++gx) {
                const double x = static_cast<double>(gx) * 120.0;
                g.children.push_back(makeStrokePath({{x, 0.0}, {x, kLogicalH}}, false, kInkGrid, 0.9, gridAlpha));
            }
            for (int gy = 1; gy < 9; ++gy) {
                const double y = static_cast<double>(gy) * 120.0;
                g.children.push_back(makeStrokePath({{0.0, y}, {kLogicalW, y}}, false, kInkGrid, 0.9, gridAlpha));
            }

            // 2. Curved Bézier links (written progressively left-to-right)
            const std::array<LinkCurve, 3> fwdLinks{{
                makeArc(nodes[0], nodes[1], -74.0),
                makeArc(nodes[1], nodes[2], -56.0),
                makeArc(nodes[2], nodes[3], -74.0),
            }};
            const std::array<LinkCurve, 3> retLinks{{
                makeArc(nodes[1], nodes[0], 74.0),
                makeArc(nodes[2], nodes[1], 56.0),
                makeArc(nodes[3], nodes[2], 74.0),
            }};

            for (std::size_t i = 0; i < 3U; ++i) {
                const double u = bezierExpoOut(0.7 + static_cast<double>(i) * 0.28,
                                               1.7 + static_cast<double>(i) * 0.28, tSec);
                g.children.push_back(makeProgressiveCurve(
                    fwdLinks[i].p0, fwdLinks[i].p1, fwdLinks[i].p2, fwdLinks[i].p3,
                    0.0, u, kInkMuted, 2.0, masterAlpha * 0.65));
                g.children.push_back(makeProgressiveCurve(
                    retLinks[i].p0, retLinks[i].p1, retLinks[i].p2, retLinks[i].p3,
                    0.0, u, kInkMuted, 1.5, masterAlpha * 0.42, {8.0, 8.0}));
            }

            // 3. Geometric network nodes (drawn via stroke-write: circles for hosts A/B, diamonds for routers R1/R2)
            const std::array<double, 4> nWrite{{
                bezierExpoOut(0.30, 1.05, tSec),
                bezierExpoOut(0.55, 1.30, tSec),
                bezierExpoOut(0.80, 1.55, tSec),
                bezierExpoOut(1.05, 1.80, tSec),
            }};
            const SvgXColor r1Col = (tSec >= 16.95 && tSec <= 18.2) ? kInkOchre : kInkIvory;
            const SvgXColor r2Col = (tSec >= 19.15 && tSec <= 20.5) ? kInkOchre : kInkIvory;
            const SvgXColor bCol = (tSec >= 21.85 && tSec <= 23.4) ? kInkRed : kInkGreen;

            // Host A (circle)
            g.children.push_back(makeCircleStroke(nodes[0], 54.0, nWrite[0], kInkBlue, 2.8, masterAlpha, true));
            // Router R1 (diamond)
            {
                const Vec2 c = nodes[1];
                constexpr double r = 58.0;
                const std::vector<Vec2> dia{{c.x, c.y - r}, {c.x + r, c.y}, {c.x, c.y + r}, {c.x - r, c.y}, {c.x, c.y - r}};
                if (nWrite[1] >= 0.99) {
                    SvgXNode fillN{};
                    SvgXPath fp{};
                    fp.segments = {
                        {SvgXPathVerb::MoveTo, dia[0].x, dia[0].y},
                        {SvgXPathVerb::LineTo, dia[1].x, dia[1].y},
                        {SvgXPathVerb::LineTo, dia[2].x, dia[2].y},
                        {SvgXPathVerb::LineTo, dia[3].x, dia[3].y},
                        {SvgXPathVerb::Close},
                    };
                    fp.fill.present = true;
                    fp.fill.paint.kind = SvgXPaintKind::Color;
                    fp.fill.paint.color = kBgFill;
                    fillN.skia.alpha = masterAlpha;
                    fillN.payload = std::move(fp);
                    g.children.push_back(std::move(fillN));
                }
                g.children.push_back(makeWrittenPolyline(dia, 0.0, nWrite[1], r1Col, 2.6, masterAlpha));
            }
            // Router R2 (diamond)
            {
                const Vec2 c = nodes[2];
                constexpr double r = 58.0;
                const std::vector<Vec2> dia{{c.x, c.y - r}, {c.x + r, c.y}, {c.x, c.y + r}, {c.x - r, c.y}, {c.x, c.y - r}};
                if (nWrite[2] >= 0.99) {
                    SvgXNode fillN{};
                    SvgXPath fp{};
                    fp.segments = {
                        {SvgXPathVerb::MoveTo, dia[0].x, dia[0].y},
                        {SvgXPathVerb::LineTo, dia[1].x, dia[1].y},
                        {SvgXPathVerb::LineTo, dia[2].x, dia[2].y},
                        {SvgXPathVerb::LineTo, dia[3].x, dia[3].y},
                        {SvgXPathVerb::Close},
                    };
                    fp.fill.present = true;
                    fp.fill.paint.kind = SvgXPaintKind::Color;
                    fp.fill.paint.color = kBgFill;
                    fillN.skia.alpha = masterAlpha;
                    fillN.payload = std::move(fp);
                    g.children.push_back(std::move(fillN));
                }
                g.children.push_back(makeWrittenPolyline(dia, 0.0, nWrite[2], r2Col, 2.6, masterAlpha));
            }
            // Host B (circle)
            g.children.push_back(makeCircleStroke(nodes[3], 54.0, nWrite[3], bCol, 2.8, masterAlpha, true));

            // 4. Act I & II: Minimalist Wireframe ICMP Datagram Diagram (drawn via progressive stroke write)
            if (frameAlpha > 0.01 && frameWrite > 0.005) {
                const double fx = 510.0;
                const double fy = 668.0;
                const double fw = 900.0;
                const double fh = 76.0;
                const std::vector<Vec2> outerBox{{fx, fy}, {fx + fw, fy}, {fx + fw, fy + fh}, {fx, fy + fh}, {fx, fy}};
                g.children.push_back(makeWrittenPolyline(outerBox, 0.0, frameWrite, kInkIvory, 2.2, frameAlpha));
                // 4 internal vertical dividers (TYPE | CODE | CHECKSUM | ID | SEQ)
                const std::array<double, 4> divX{fx + 140.0, fx + 280.0, fx + 520.0, fx + 710.0};
                for (std::size_t k = 0; k < 4U; ++k) {
                    const double du = bezierExpoOut(2.0 + static_cast<double>(k) * 0.14,
                                                    2.7 + static_cast<double>(k) * 0.14, tSec);
                    g.children.push_back(makeWrittenPolyline(
                        {{divX[k], fy}, {divX[k], fy + fh}}, 0.0, du, kInkMuted, 1.8, frameAlpha));
                }
                // Subtle IPv4 outer dashed bracket written around ICMP frame
                const double ipv4U = bezierExpoOut(2.6, 3.8, tSec);
                const double pad = 16.0;
                const std::vector<Vec2> ipBox{
                    {fx - pad, fy - pad}, {fx + fw + pad, fy - pad},
                    {fx + fw + pad, fy + fh + pad}, {fx - pad, fy + fh + pad}, {fx - pad, fy - pad},
                };
                g.children.push_back(makeWrittenPolyline(ipBox, 0.0, ipv4U, kInkMuted, 1.5, frameAlpha * 0.75, {8.0, 8.0}));

                // Checksum 16-bit fold arcs sweeping cleanly over the 5 wireframe cells
                if (csumSweep > 0.005) {
                    const std::array<double, 5> cx{fx + 70.0, fx + 210.0, fx + 400.0, fx + 615.0, fx + 805.0};
                    for (std::size_t k = 0; k < 4U; ++k) {
                        const double segU = bezierSnap(0.18 * static_cast<double>(k),
                                                       0.18 * static_cast<double>(k) + 0.36, csumSweep);
                        if (segU <= 0.01) continue;
                        const LinkCurve fold = makeArc({cx[k], fy - 4.0}, {cx[k + 1U], fy - 4.0}, -38.0);
                        g.children.push_back(makeProgressiveCurve(
                            fold.p0, fold.p1, fold.p2, fold.p3, 0.0, segU,
                            lerpColor(kInkBlue, kInkGreen, bezierSmooth(7.1, 7.8, tSec)), 2.2, frameAlpha));
                    }
                }
            }

            // 5. Act III: Minimalist Mathematical RTT Ruler / Number Line (drawn via write)
            if (rttFade > 0.01 && rttRulerWrite > 0.005) {
                const double rx0 = 510.0;
                const double rx1 = 1410.0;
                const double ry = 832.0;
                const double a = masterAlpha * rttFade;
                g.children.push_back(makeWrittenPolyline({{rx0, ry}, {rx1, ry}}, 0.0, rttRulerWrite, kInkMuted, 2.0, a));
                // End ticks
                g.children.push_back(makeWrittenPolyline({{rx0, ry - 12.0}, {rx0, ry + 12.0}}, 0.0, rttRulerWrite, kInkIvory, 2.2, a));
                g.children.push_back(makeWrittenPolyline({{rx1, ry - 12.0}, {rx1, ry + 12.0}}, 0.0, rttRulerWrite, kInkIvory, 2.2, a));
                // Active measured interval
                const double curX = lerp(rx0, rx1, rttProgress);
                const SvgXColor barCol = lerpColor(kInkBlue, kInkGreen, clamp01((rttProgress - 0.48) * 2.0));
                g.children.push_back(makeStrokePath({{rx0, ry}, {curX, ry}}, false, barCol, 4.0, a));
                g.children.push_back(makeSolidDot({curX, ry}, 7.0, barCol, a));
            }

            // 6. Travelling Packet Tokens & Crisp Hop Ripples (zero blur/glow)
            if (reqAlpha > 0.01) {
                if (tSec >= 7.8 && tSec < 9.0) addPacketToken(g, fwdLinks[0], req0, kInkBlue, masterAlpha * reqAlpha);
                else if (tSec >= 9.0 && tSec < 10.2) addPacketToken(g, fwdLinks[1], req1, kInkBlue, masterAlpha * reqAlpha);
                else if (tSec >= 10.2 && tSec <= 11.6) addPacketToken(g, fwdLinks[2], req2, kInkBlue, masterAlpha * reqAlpha);
            }
            addCrispRipple(g, nodes[1], window01(8.95, 9.75, tSec), kInkBlue, 62.0, 118.0, masterAlpha * 0.85);
            addCrispRipple(g, nodes[2], window01(10.15, 10.95, tSec), kInkBlue, 62.0, 118.0, masterAlpha * 0.85);
            addCrispRipple(g, nodes[3], window01(11.35, 12.25, tSec), kInkGreen, 60.0, 130.0, masterAlpha * 0.90);

            if (repAlpha > 0.01) {
                if (tSec >= 11.5 && tSec < 12.7) addPacketToken(g, retLinks[2], rep2, kInkGreen, masterAlpha * repAlpha);
                else if (tSec >= 12.7 && tSec < 13.9) addPacketToken(g, retLinks[1], rep1, kInkGreen, masterAlpha * repAlpha);
                else if (tSec >= 13.9 && tSec <= 15.3) addPacketToken(g, retLinks[0], rep0, kInkGreen, masterAlpha * repAlpha);
            }
            addCrispRipple(g, nodes[2], window01(12.65, 13.45, tSec), kInkGreen, 62.0, 116.0, masterAlpha * 0.80);
            addCrispRipple(g, nodes[1], window01(13.85, 14.65, tSec), kInkGreen, 62.0, 116.0, masterAlpha * 0.80);
            addCrispRipple(g, nodes[0], window01(15.05, 15.95, tSec), kInkGreen, 60.0, 130.0, masterAlpha * 0.90);

            // Traceroute TTL=1 & TTL=2 -> TYPE 11
            if (tSec >= 16.0 && tSec <= 17.1) {
                addPacketToken(g, fwdLinks[0], tr1Fwd, kInkBlue, masterAlpha * envelope(16.0, 16.15, 16.95, 17.1, tSec), 10.0);
            }
            addCrispRipple(g, nodes[1], window01(16.95, 17.85, tSec), kInkOchre, 62.0, 128.0, masterAlpha * 0.92);
            if (tSec >= 17.05 && tSec <= 18.1) {
                addPacketToken(g, retLinks[0], tr1Ret, kInkOchre, masterAlpha * envelope(17.05, 17.2, 17.95, 18.1, tSec), 10.0);
            }
            if (tSec >= 17.6 && tSec < 18.4) {
                addPacketToken(g, fwdLinks[0], tr2Fwd0, kInkBlue, masterAlpha * envelope(17.6, 17.75, 18.35, 18.45, tSec), 10.0);
            } else if (tSec >= 18.4 && tSec <= 19.3) {
                addPacketToken(g, fwdLinks[1], tr2Fwd1, lerpColor(kInkBlue, kInkOchre, tr2Fwd1),
                               masterAlpha * envelope(18.35, 18.45, 19.15, 19.3, tSec), 10.0);
            }
            addCrispRipple(g, nodes[2], window01(19.15, 20.05, tSec), kInkOchre, 62.0, 128.0, masterAlpha * 0.92);
            if (tSec >= 19.25 && tSec < 19.9) {
                addPacketToken(g, retLinks[1], tr2Ret1, kInkOchre, masterAlpha * envelope(19.25, 19.35, 19.85, 19.95, tSec), 10.0);
            } else if (tSec >= 19.9 && tSec <= 20.6) {
                addPacketToken(g, retLinks[0], tr2Ret0, kInkOchre, masterAlpha * envelope(19.85, 19.95, 20.45, 20.6, tSec), 10.0);
            }

            // Destination Unreachable (TYPE 3): crisp geometric barrier cross at B + reflection
            if (tSec >= 20.4 && tSec < 20.9) {
                addPacketToken(g, fwdLinks[0], unrFwd0, kInkBlue, masterAlpha * envelope(20.4, 20.5, 20.85, 20.95, tSec), 10.0);
            } else if (tSec >= 20.9 && tSec < 21.4) {
                addPacketToken(g, fwdLinks[1], unrFwd1, kInkBlue, masterAlpha * envelope(20.85, 20.95, 21.35, 21.45, tSec), 10.0);
            } else if (tSec >= 21.4 && tSec <= 21.95) {
                addPacketToken(g, fwdLinks[2], unrFwd2, lerpColor(kInkBlue, kInkRed, unrFwd2),
                               masterAlpha * envelope(21.35, 21.45, 21.85, 21.95, tSec), 10.0);
            }
            if (barrierWrite > 0.01) {
                const Vec2 b = nodes[3];
                g.children.push_back(makeWrittenPolyline({{b.x - 84.0, b.y - 42.0}, {b.x - 84.0, b.y + 42.0}},
                                                         0.0, barrierWrite, kInkRed, 3.0, masterAlpha));
            }
            addCrispRipple(g, nodes[3], window01(21.85, 22.85, tSec), kInkRed, 60.0, 134.0, masterAlpha * 0.92);
            if (tSec >= 21.95 && tSec < 22.4) {
                addPacketToken(g, retLinks[2], unrRet2, kInkRed, masterAlpha * envelope(21.95, 22.05, 22.35, 22.45, tSec), 10.0);
            } else if (tSec >= 22.4 && tSec < 22.8) {
                addPacketToken(g, retLinks[1], unrRet1, kInkRed, masterAlpha * envelope(22.35, 22.45, 22.75, 22.85, tSec), 10.0);
            } else if (tSec >= 22.8 && tSec <= 23.3) {
                addPacketToken(g, retLinks[0], unrRet0, kInkRed, masterAlpha * envelope(22.75, 22.85, 23.15, 23.3, tSec), 10.0);
            }
        }).size(Length::px(kLogicalW), Length::px(kLogicalH));

        // Written Typst Title ("ICMP") at top-left
        Element writtenTitle =
            Box(Svg(titleIcmp).write(titleWrite, makeFormulaWriteCfg(kInkIvory)))
                .position(PositionMode::Absolute)
                .left(92_px)
                .top(64_px)
                .opacity(masterAlpha);

        // Bare minimalist node labels (no boxes, no cards)
        Element lblA = makeBareLabel("A", nodes[0].x, nodes[0].y, 28.0, Color(236, 239, 244, 255),
                                     masterAlpha * bezierSmooth(0.65, 1.15, tSec), FontWeight::Bold);
        Element lblR1 = makeBareLabel("R1", nodes[1].x, nodes[1].y, 26.0, Color(236, 239, 244, 255),
                                      masterAlpha * bezierSmooth(0.90, 1.40, tSec), FontWeight::Bold);
        Element lblR2 = makeBareLabel("R2", nodes[2].x, nodes[2].y, 26.0, Color(236, 239, 244, 255),
                                      masterAlpha * bezierSmooth(1.15, 1.65, tSec), FontWeight::Bold);
        Element lblB = makeBareLabel("B", nodes[3].x, nodes[3].y, 28.0, Color(236, 239, 244, 255),
                                     masterAlpha * bezierSmooth(1.40, 1.90, tSec), FontWeight::Bold);

        // Minimal wireframe cell labels (Act I & II)
        const double cellTextAlpha = frameAlpha * bezierSmooth(2.4, 3.2, tSec);
        Element fType = makeBareLabel("8", 580.0, 706.0, 24.0, Color(122, 162, 247, 255), cellTextAlpha, FontWeight::Bold);
        Element fCode = makeBareLabel("0", 720.0, 706.0, 24.0, Color(122, 162, 247, 255), cellTextAlpha, FontWeight::Bold);
        Element fCsum = makeBareLabel("C", 910.0, 706.0, 24.0,
                                      csumSweep > 0.85 ? Color(115, 201, 145, 255) : Color(236, 239, 244, 255),
                                      cellTextAlpha, FontWeight::Bold);
        Element fId = makeBareLabel("ID", 1125.0, 706.0, 22.0, Color(148, 163, 184, 255), cellTextAlpha);
        Element fSeq = makeBareLabel("SEQ", 1315.0, 706.0, 22.0, Color(148, 163, 184, 255), cellTextAlpha);
        Element fIpTag = makeBareLabel("IPv4", 538.0, 632.0, 15.0, Color(118, 128, 145, 255),
                                       frameAlpha * bezierSmooth(3.0, 3.7, tSec));

        // Written Formula 1: Checksum (centered cleanly below wireframe)
        Element formulaCsum =
            Box(Svg(mathChecksum).write(csumWrite, makeFormulaWriteCfg(kInkIvory)))
                .position(PositionMode::Absolute)
                .left(0_px)
                .top(818_px)
                .width(Length::px(kLogicalW))
                .align(Align::Center)
                .justify(Justify::Center)
                .opacity(masterAlpha * csumFade);

        // Written Formula 2: RTT + bare ms readout
        const double rttMs = 18.4 * rttProgress;
        Element formulaRtt =
            Box(Svg(mathRtt).write(rttWrite, makeFormulaWriteCfg(kInkGreen)))
                .position(PositionMode::Absolute)
                .left(0_px)
                .top(706_px)
                .width(Length::px(kLogicalW))
                .align(Align::Center)
                .justify(Justify::Center)
                .opacity(masterAlpha * rttFade);
        Element rttNum = makeBareLabel(std::format("{:.1f} ms", rttMs), 960.0, 882.0, 24.0,
                                       Color(115, 201, 145, 255), masterAlpha * rttFade * rttRulerWrite, FontWeight::SemiBold);

        // Written Formula 3: TTL decrement
        Element formulaTtl =
            Box(Svg(mathTtl).write(ttlWrite, makeFormulaWriteCfg(kInkOchre)))
                .position(PositionMode::Absolute)
                .left(0_px)
                .top(748_px)
                .width(Length::px(kLogicalW))
                .align(Align::Center)
                .justify(Justify::Center)
                .opacity(masterAlpha * ttlFade);

        // Minimal floating packet-type number annotations above active phase (bare digits only)
        Element phase8 = makeBareLabel("TYPE 8", 960.0, 224.0, 20.0, Color(122, 162, 247, 255),
                                       masterAlpha * reqAlpha, FontWeight::SemiBold);
        Element phase0 = makeBareLabel("TYPE 0", 960.0, 224.0, 20.0, Color(115, 201, 145, 255),
                                       masterAlpha * repAlpha, FontWeight::SemiBold);
        Element phase11 = makeBareLabel("TYPE 11", 960.0, 224.0, 20.0, Color(224, 175, 104, 255),
                                        masterAlpha * envelope(16.9, 17.3, 20.1, 20.6, tSec), FontWeight::SemiBold);
        Element phase3 = makeBareLabel("TYPE 3", 960.0, 224.0, 20.0, Color(224, 108, 117, 255),
                                       masterAlpha * envelope(21.7, 22.1, 23.0, 23.8, tSec), FontWeight::SemiBold);

        Element root =
            Stack(drawingCanvas, writtenTitle,
                  lblA, lblR1, lblR2, lblB,
                  fType, fCode, fCsum, fId, fSeq, fIpTag,
                  formulaCsum, formulaRtt, rttNum, formulaTtl,
                  phase8, phase0, phase11, phase3)
                .size(Length::px(kLogicalW), Length::px(kLogicalH))
                .background(Color(14, 17, 23, 255));

        const SvgX2d logicalSvg = root.toSvgX2d({
            .widthPx = kLogicalW,
            .heightPx = kLogicalH,
        });

        const SvgX2d scaled = logicalSvg.transform(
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
            .items = {{.geometry = SvgX2d(renderFrame(previewTimeSec))}},
        });
        hub.exportPng(img, outPath);
        hub.submitAndReclaim();
        std::cout << "Exported 8K ICMP preview PNG at t=" << previewTimeSec << "s to: " << outPath << '\n';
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
            .items = {{.geometry = SvgX2d(renderFrame(tSec))}},
        });
        hub.cmdEncodeVideoFrame(encoder, img, static_cast<std::int64_t>(f));
        hub.submitAndReclaim();
        if (f % kFps == 0U) {
            std::cerr << "Frame " << f << " / " << kTotalFrames << '\n';
        }
    }

    std::cout << "Rendered 8K60 ICMP Protocol video (" << kTotalFrames
              << " frames @ " << kFps << " fps) to: " << outPath << '\n';
    return 0;
}
