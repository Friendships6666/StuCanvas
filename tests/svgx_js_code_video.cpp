#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

import stucanvas;

namespace {

using namespace stucanvas::svgx;
using stucanvas::modeling::SvgX2d;
using stucanvas::modeling::SvgXWriteAnimationConfig;
using stucanvas::modeling::SvgXWriteEasing;
using stucanvas::modeling::SvgXWriteOrder;
using namespace stucanvas::graphics;

double clamp01(double x) {
    return std::clamp(x, 0.0, 1.0);
}

double smoothStep(double edge0, double edge1, double x) {
    const double t = clamp01((x - edge0) / std::max(1e-9, edge1 - edge0));
    return t * t * (3.0 - 2.0 * t);
}

double easeOutCubic(double t) {
    const double u = 1.0 - clamp01(t);
    return 1.0 - u * u * u;
}

double easeInOutCubic(double t) {
    const double x = clamp01(t);
    return x < 0.5 ? 4.0 * x * x * x : 1.0 - std::pow(-2.0 * x + 2.0, 3.0) / 2.0;
}

SvgXNode makeRectNode(double x, double y, double w, double h, SvgXColor fillCol,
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
    p.fill.present = true;
    p.fill.paint.kind = SvgXPaintKind::Color;
    p.fill.paint.color = fillCol;
    if (strokeW > 0.0) {
        p.stroke.present = true;
        p.stroke.width = strokeW;
        p.stroke.paint.kind = SvgXPaintKind::Color;
        p.stroke.paint.color = strokeCol;
    }
    n.skia.cornerRadius = cornerRadius;
    n.skia.alpha = alpha;
    n.payload = std::move(p);
    return n;
}

SvgXNode makeCircleNode(double cx, double cy, double r, SvgXColor fillCol, double alpha = 1.0) {
    constexpr double kSqrt2_2 = 0.7071067811865476;
    SvgXNode n{};
    SvgXPath p{};
    p.segments = {
        {SvgXPathVerb::MoveTo, cx + r, cy},
        {SvgXPathVerb::ConicTo, cx + r, cy + r, cx, cy + r, 0.0, 0.0, kSqrt2_2},
        {SvgXPathVerb::ConicTo, cx - r, cy + r, cx - r, cy, 0.0, 0.0, kSqrt2_2},
        {SvgXPathVerb::ConicTo, cx - r, cy - r, cx, cy - r, 0.0, 0.0, kSqrt2_2},
        {SvgXPathVerb::ConicTo, cx + r, cy - r, cx + r, cy, 0.0, 0.0, kSqrt2_2},
        {SvgXPathVerb::Close},
    };
    p.fill.present = true;
    p.fill.paint.kind = SvgXPaintKind::Color;
    p.fill.paint.color = fillCol;
    n.skia.alpha = alpha;
    n.payload = std::move(p);
    return n;
}

SvgX2d buildTypstJsCode(double targetW, double targetH) {
    const std::string typstSrc = R"(
#set page(width: auto, height: auto, margin: 4pt, fill: none)
#set text(size: 16pt)
```js
const canvas = document.querySelector("canvas");
const ctx = canvas.getContext("2d");
const { width, height } = canvas;
const pixels = ctx.getImageData(0, 0, width, height);
const sig = canvas.toDataURL("image/png").slice(0, 48);
console.log({ width, height, bytes: pixels.data.length, sig });
```
)";
    SvgXDocument doc = createSVGXFromTypstString({
        .typstUtf8 = typstSrc,
        .targetCanvasRect = {.maxX = targetW, .maxY = targetH},
    });
    return SvgX2d(std::move(doc));
}

SvgX2d buildTypstTitle(double targetW, double targetH) {
    const std::string typstSrc = R"(
#set page(width: auto, height: auto, margin: 4pt, fill: none)
#set text(fill: rgb("#c9d1d9"), size: 12pt)
*canvas_probe.js* — Browser Canvas Inspector
)";
    SvgXDocument doc = createSVGXFromTypstString({
        .typstUtf8 = typstSrc,
        .targetCanvasRect = {.maxX = targetW, .maxY = targetH},
    });
    return SvgX2d(std::move(doc));
}

} // namespace

int main(int argc, char** argv) {
    const std::string outVideoPath = (argc > 1)
        ? std::string(argv[1])
        : std::string("/home/friendships666/StuCanvas-Reborn/svgx_js_code.mp4");
    const std::string midPngPath = "/home/friendships666/StuCanvas-Reborn/svgx_js_code_mid.png";
    const std::string endPngPath = "/home/friendships666/StuCanvas-Reborn/svgx_js_code_end.png";

    constexpr std::uint32_t kWidth = 1920;
    constexpr std::uint32_t kHeight = 1080;
    constexpr std::uint32_t kFps = 60;
    constexpr std::uint32_t kTotalFrames = 360; // 6.0s @ 60fps

    constexpr double cardW = 1520.0;
    constexpr double cardH = 310.0;
    constexpr double cardX = (static_cast<double>(kWidth) - cardW) * 0.5;
    constexpr double cardY = (static_cast<double>(kHeight) - cardH) * 0.5 + 10.0;
    constexpr double titleBarH = 58.0;

    const SvgX2d codeProto = buildTypstJsCode(cardW - 120.0, cardH - titleBarH - 50.0);
    const SvgX2d titleProto = buildTypstTitle(640.0, 34.0);

    const double codeBaseX = cardX + 60.0;
    const double codeBaseY = cardY + titleBarH + 34.0;

    SvgXWriteAnimationConfig writeCfg{};
    writeCfg.strokeRatio = 0.58;
    writeCfg.fillStartRatio = 0.45;
    writeCfg.order = SvgXWriteOrder::Staggered;
    writeCfg.lagRatio = 0.16;
    writeCfg.strokeEasing = SvgXWriteEasing::EaseInOutCubic;
    writeCfg.fillEasing = SvgXWriteEasing::SmoothStep;
    writeCfg.synthesizeStrokeIfMissing = true;
    writeCfg.inheritFillColorForSynthesizedStroke = true;
    writeCfg.synthesizedStrokeWidth = 1.4;
    writeCfg.fadeOutSynthesizedStrokeAfterFill = true;
    writeCfg.enableStrokeGlow = true;
    writeCfg.strokeGlowSigma = 2.4;
    writeCfg.strokeGlowColor = {56, 189, 248, 175};

    GraphicsHub hub;
    const VideoEncoder encoder = hub.createVideoEncoder(VideoEncodeConfig{
        .outputPath = outVideoPath,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 14000000,
        .gopSize = 30,
        .codec = VideoCodecKind::H264,
    });

    for (std::uint32_t f = 0; f < kTotalFrames; ++f) {
        const double tSec = static_cast<double>(f) / static_cast<double>(kFps);

        // Continuous smooth envelopes — zero hard cuts
        const double fadeIn = smoothStep(0.0, 1.0, tSec);
        const double fadeOut = 1.0 - smoothStep(5.15, 6.0, tSec);
        const double masterAlpha = fadeIn * fadeOut;

        const double enterEase = easeOutCubic(clamp01(tSec / 1.15));
        const double exitShift = 28.0 * easeInOutCubic(smoothStep(5.15, 6.0, tSec));
        const double cardOffsetY = (1.0 - enterEase) * 44.0 - exitShift;

        const double writeProgress = easeInOutCubic(smoothStep(0.65, 4.10, tSec));
        const double scanAlpha = smoothStep(3.85, 4.35, tSec) * (1.0 - smoothStep(5.05, 5.55, tSec));
        const double scanT = easeInOutCubic(smoothStep(3.95, 5.05, tSec));

        const SvgX2d writtenCode = codeProto
            .transform({.sx = 1.0, .sy = 1.0, .tx = codeBaseX, .ty = codeBaseY + cardOffsetY}, "", true)
            .write(writeProgress, writeCfg);

        const SvgX2d placedTitle = titleProto.transform(
            {.sx = 1.0, .sy = 1.0, .tx = cardX + 108.0, .ty = cardY + cardOffsetY + 13.0}, "", true);

        SvgXDocument frameDoc{};
        frameDoc.width = static_cast<double>(kWidth);
        frameDoc.height = static_cast<double>(kHeight);
        frameDoc.root.payload = SvgXGroup{};
        auto& children = frameDoc.root.asGroup().children;

        // Deep studio backdrop
        children.push_back(makeRectNode(0.0, 0.0, frameDoc.width, frameDoc.height, {11, 15, 26, 255}));

        // Subtle ambient grid lines fading in smoothly
        for (int gx = 1; gx < 12; ++gx) {
            children.push_back(makeRectNode(
                static_cast<double>(gx) * (frameDoc.width / 12.0), 0.0, 1.0, frameDoc.height,
                {30, 41, 68, 255}, {}, 0.0, 0.0, 0.28 * masterAlpha));
        }
        for (int gy = 1; gy < 7; ++gy) {
            children.push_back(makeRectNode(
                0.0, static_cast<double>(gy) * (frameDoc.height / 7.0), frameDoc.width, 1.0,
                {30, 41, 68, 255}, {}, 0.0, 0.0, 0.28 * masterAlpha));
        }

        // Floating light editor card for crisp Typst JS syntax colors + drop shadow
        SvgXNode cardNode = makeRectNode(
            cardX, cardY + cardOffsetY, cardW, cardH,
            {246, 248, 250, 255}, {148, 163, 184, 210}, 2.0, 14.0, masterAlpha);
        cardNode.skia.dropShadow = SvgXDropShadow{
            .enabled = true,
            .dx = 0.0,
            .dy = 22.0,
            .sigmaX = 28.0,
            .sigmaY = 28.0,
            .color = {0, 0, 0, 160},
        };
        children.push_back(std::move(cardNode));

        // Dark editor title bar + macOS traffic-light dots
        children.push_back(makeRectNode(
            cardX, cardY + cardOffsetY, cardW, titleBarH,
            {22, 27, 34, 255}, {}, 0.0, 12.0, masterAlpha));
        children.push_back(makeRectNode(
            cardX, cardY + cardOffsetY + titleBarH - 14.0, cardW, 14.0,
            {22, 27, 34, 255}, {}, 0.0, 0.0, masterAlpha));
        children.push_back(makeCircleNode(cardX + 32.0, cardY + cardOffsetY + 29.0, 8.0, {255, 95, 86, 255}, masterAlpha));
        children.push_back(makeCircleNode(cardX + 56.0, cardY + cardOffsetY + 29.0, 8.0, {255, 189, 46, 255}, masterAlpha));
        children.push_back(makeCircleNode(cardX + 80.0, cardY + cardOffsetY + 29.0, 8.0, {39, 201, 63, 255}, masterAlpha));

        // Title text
        SvgXNode titleNode = placedTitle.document().root;
        titleNode.skia.alpha = masterAlpha;
        children.push_back(std::move(titleNode));

        // Smooth sliding code-line inspection highlight band (Phase 3)
        if (scanAlpha > 0.002) {
            const double bandH = 30.0;
            const double bandY = codeBaseY + 12.0 + scanT * 124.0;
            children.push_back(makeRectNode(
                cardX + 36.0, bandY, cardW - 72.0, bandH,
                {56, 189, 248, 48}, {14, 165, 233, 150}, 1.5, 6.0, scanAlpha * masterAlpha));
        }

        // Animated syntax-highlighted Typst JS code
        SvgXNode codeNode = writtenCode.document().root;
        codeNode.skia.alpha = masterAlpha;
        children.push_back(std::move(codeNode));

        const GpuImageHandle img = hub.cmdDraw(DrawRequest{
            .width = kWidth,
            .height = kHeight,
            .items = { {.geometry = SvgX2d(std::move(frameDoc))} },
        });
        if (f == 165U) {
            hub.exportPng(img, midPngPath);
        } else if (f == 275U) {
            hub.exportPng(img, endPngPath);
        }
        hub.cmdEncodeVideoFrame(encoder, img, static_cast<std::int64_t>(f));
        hub.submitAndReclaim();
    }

    std::cout << "Rendered Typst JS syntax-highlighted animation video (" << kTotalFrames
              << " frames @ " << kFps << " fps) to: " << outVideoPath << '\n';
    return 0;
}
