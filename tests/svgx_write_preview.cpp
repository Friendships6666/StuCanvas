#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

import stucanvas;

namespace {

using namespace stucanvas::svgx;
using stucanvas::geometry::SvgX2d;
using stucanvas::geometry::SvgXWriteAnimationConfig;
using stucanvas::geometry::SvgXWriteEasing;
using stucanvas::geometry::SvgXWriteOrder;
using namespace stucanvas::graphics;

SvgXNode makeRectNode(double x, double y, double w, double h, SvgXColor fillCol,
                      SvgXColor strokeCol = {}, double strokeW = 0.0) {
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
    n.payload = std::move(p);
    return n;
}

SvgX2d buildFormulaSvgX(double w, double h) {
    const std::string typstSrc = R"(
#set page(width: auto, height: auto, margin: 16pt, fill: none)
#set text(fill: rgb("#eaf6ff"), size: 22pt)
$
  nabla times bold(E) = - frac(partial bold(B), partial t), quad
  e^(i pi) + 1 = 0 \
  integral_(-infinity)^(infinity) e^(-x^2) dif x = sqrt(pi), quad
  hat(f)(xi) = integral_(-infinity)^(infinity) f(x) e^(-2 pi i x xi) dif x
$
)";
    SvgXDocument typstDoc = createSVGXFromTypstString({
        .typstUtf8 = typstSrc,
        .targetCanvasRect = {.maxX = w * 0.82, .maxY = h * 0.56},
    });
    if (typstDoc.width <= 1.0 || typstDoc.height <= 1.0) {
        return SvgX2d{};
    }
    const double scale = std::min((w * 0.80) / typstDoc.width, (h * 0.52) / typstDoc.height);
    const double tx = (w - typstDoc.width * scale) * 0.5;
    const double ty = (h - typstDoc.height * scale) * 0.5;

    SvgX2d formula(std::move(typstDoc));
    return std::move(formula).transform(
        {.sx = scale, .sy = scale, .tx = tx, .ty = ty},
        "",
        true);
}

} // namespace

int main(int argc, char** argv) {
    const std::string outVideoPath = (argc > 1)
        ? std::string(argv[1])
        : std::string("/home/friendships666/StuCanvas-Reborn/svgx_formula_write.mp4");
    const std::string midPngPath = "/home/friendships666/StuCanvas-Reborn/svgx_formula_write_mid.png";

    constexpr std::uint32_t kWidth = 1920;
    constexpr std::uint32_t kHeight = 1080;
    constexpr std::uint32_t kFps = 60;
    constexpr std::uint32_t kWriteFrames = 210; // 3.5s writing animation
    constexpr std::uint32_t kHoldFrames = 90;   // 1.5s hold on completed formula
    constexpr std::uint32_t kTotalFrames = kWriteFrames + kHoldFrames;

    const SvgX2d formula = buildFormulaSvgX(static_cast<double>(kWidth), static_cast<double>(kHeight));

    SvgXWriteAnimationConfig cfg{};
    cfg.strokeRatio = 0.65;
    cfg.fillStartRatio = 0.65;
    cfg.order = SvgXWriteOrder::Staggered;
    cfg.lagRatio = 0.22;
    cfg.strokeEasing = SvgXWriteEasing::EaseInOutCubic;
    cfg.fillEasing = SvgXWriteEasing::SmoothStep;
    cfg.synthesizeStrokeIfMissing = true;
    cfg.inheritFillColorForSynthesizedStroke = true;
    cfg.synthesizedStrokeWidth = 1.9;
    cfg.fadeOutSynthesizedStrokeAfterFill = true;
    cfg.enableStrokeGlow = true;
    cfg.strokeGlowSigma = 3.2;
    cfg.strokeGlowColor = {90, 230, 255, 220};

    GraphicsHub hub;
    const VideoEncoder encoder = hub.createVideoEncoder(VideoEncodeConfig{
        .outputPath = outVideoPath,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 12000000,
        .gopSize = 30,
        .codec = VideoCodecKind::H264,
    });

    for (std::uint32_t f = 0; f < kTotalFrames; ++f) {
        const double progress = (f < kWriteFrames)
            ? (static_cast<double>(f) / static_cast<double>(kWriteFrames - 1))
            : 1.0;

        const SvgX2d written = formula.write(progress, cfg);

        SvgXDocument frameDoc{};
        frameDoc.width = static_cast<double>(kWidth);
        frameDoc.height = static_cast<double>(kHeight);
        frameDoc.root.payload = SvgXGroup{};
        auto& children = frameDoc.root.asGroup().children;
        children.push_back(makeRectNode(0.0, 0.0, frameDoc.width, frameDoc.height, {10, 14, 28, 255}));
        children.push_back(makeRectNode(72.0, 72.0, frameDoc.width - 144.0, frameDoc.height - 144.0,
                                        {14, 20, 38, 255}, {55, 110, 165, 180}, 2.0));
        children.push_back(written.document().root);

        const GpuImageHandle img = hub.cmdDraw(DrawRequest{
            .width = kWidth,
            .height = kHeight,
            .items = { {.geometry = SvgX2d(std::move(frameDoc))} },
        });
        if (f == 95U) {
            hub.exportPng(img, midPngPath);
        }
        hub.cmdEncodeVideoFrame(encoder, img, static_cast<std::int64_t>(f));
        hub.submitAndReclaim();
    }

    std::cout << "Rendered SVGX formula writing video (" << kTotalFrames << " frames @ "
              << kFps << " fps) to: " << outVideoPath << '\n';
    return 0;
}
