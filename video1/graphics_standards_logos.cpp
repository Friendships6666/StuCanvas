#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <sstream>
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
constexpr double kDurationSec = 8.0;
constexpr std::uint32_t kTotalFrames = static_cast<std::uint32_t>(kFps * kDurationSec);
constexpr double kScale8K = 4.0;

double clamp01(double x) {
    return std::clamp(x, 0.0, 1.0);
}

double window01(double e0, double e1, double x) {
    return clamp01((x - e0) / std::max(1e-9, e1 - e0));
}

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

double bezierBackOut(double e0, double e1, double x) {
    return cubicBezier(0.34, 1.56, 0.64, 1.0, window01(e0, e1, x));
}

double bezierQuartInOut(double e0, double e1, double x) {
    return cubicBezier(0.76, 0.0, 0.24, 1.0, window01(e0, e1, x));
}

double bezierSmooth(double e0, double e1, double x) {
    return cubicBezier(0.45, 0.05, 0.55, 0.95, window01(e0, e1, x));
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

std::string readTextFile(const std::string& path) {
    std::ifstream in(path);
    if (!in) {
        throw std::runtime_error("Failed to open logo SVG: " + path);
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

struct LogoAsset {
    SvgX2d svg;
    double srcW{24.0};
    double srcH{24.0};
    SvgXColor accent{56, 189, 248, 220};
};

} // namespace

int main(int argc, char** argv) {
    const std::string outPath = (argc > 1)
        ? std::string(argv[1])
        : std::string("/home/friendships666/StuCanvas-Reborn/video1/graphics_standards_logos_8k60.mp4");

    bool previewMode = false;
    double previewTimeSec = 3.8;
    for (int i = 2; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--preview") {
            previewMode = true;
            if (i + 1 < argc) {
                previewTimeSec = std::stod(argv[++i]);
            }
        }
    }

    const std::string logoDir = "/home/friendships666/StuCanvas-Reborn/video1/logos/";
    struct LogoSpec {
        const char* file;
        SvgXColor accent;
    };
    const std::array<LogoSpec, 16> specs{{
        {"vulkan.svg",      {255, 68, 51, 220}},
        {"opengl.svg",      {85, 134, 164, 220}},
        {"webgl.svg",       {226, 58, 48, 220}},
        {"webgpu.svg",      {56, 189, 248, 220}},
        {"khronos.svg",     {226, 58, 48, 220}},
        {"nvidia.svg",      {118, 185, 0, 220}},
        {"amd.svg",         {237, 28, 36, 220}},
        {"intel.svg",       {0, 113, 197, 220}},
        {"apple_metal.svg", {226, 232, 240, 220}},
        {"threedotjs.svg",  {226, 232, 240, 220}},
        {"svg.svg",         {255, 177, 59, 220}},
        {"raylib.svg",      {226, 232, 240, 220}},
        {"blender.svg",     {245, 121, 42, 220}},
        {"unreal.svg",      {226, 232, 240, 220}},
        {"unity.svg",       {226, 232, 240, 220}},
        {"godot.svg",       {71, 140, 191, 220}},
    }};

    std::vector<LogoAsset> logos;
    logos.reserve(specs.size());
    for (const auto& s : specs) {
        SvgX2d parsed = SvgX2d::fromSvg(readTextFile(logoDir + s.file));
        const double w = parsed.document().width > 1e-3 ? parsed.document().width : 24.0;
        const double h = parsed.document().height > 1e-3 ? parsed.document().height : 24.0;
        logos.push_back(LogoAsset{std::move(parsed), w, h, s.accent});
    }

    // 4x4 grid centered in 1920x1080 logical space
    constexpr int kCols = 4;
    constexpr int kRows = 4;
    constexpr double kCardW = 360.0;
    constexpr double kCardH = 200.0;
    constexpr double kGapX = 36.0;
    constexpr double kGapY = 28.0;
    constexpr double kTotalW = kCols * kCardW + (kCols - 1) * kGapX;
    constexpr double kTotalH = kRows * kCardH + (kRows - 1) * kGapY;
    constexpr double kStartX = (1920.0 - kTotalW) * 0.5;
    constexpr double kStartY = (1080.0 - kTotalH) * 0.5;

    auto renderFrame = [&](double tSec) -> SvgXDocument {
        SvgXDocument logical{};
        logical.width = 1920.0;
        logical.height = 1080.0;
        logical.root.payload = SvgXGroup{};
        auto& ch = logical.root.asGroup().children;

        // Deep backdrop
        ch.push_back(makeRect(0.0, 0.0, 1920.0, 1080.0, {9, 13, 24, 255}, true));

        for (std::size_t idx = 0; idx < logos.size(); ++idx) {
            const int r = static_cast<int>(idx) / kCols;
            const int c = static_cast<int>(idx) % kCols;
            const double diag = static_cast<double>(r + c);

            // Staggered Bezier appear (0.2s..3.2s) & disappear (5.0s..7.8s)
            const double inStart = 0.25 + diag * 0.22;
            const double inAlpha = bezierExpoOut(inStart, inStart + 0.95, tSec);
            const double inScale = 0.72 + 0.28 * bezierBackOut(inStart, inStart + 1.05, tSec);
            const double inSlideY = (1.0 - bezierExpoOut(inStart, inStart + 0.95, tSec)) * 32.0;

            const double outStart = 5.10 + (6.0 - diag) * 0.20;
            const double outProgress = bezierQuartInOut(outStart, outStart + 1.10, tSec);
            const double outAlpha = 1.0 - bezierSmooth(outStart, outStart + 1.05, tSec);
            const double outScale = 1.0 - 0.24 * outProgress;
            const double outSlideY = -28.0 * outProgress;

            const double alpha = inAlpha * outAlpha;
            if (alpha <= 0.002) continue;

            // Gentle organic pulse during hold
            const double pulse = 1.0 + 0.015 * std::sin((tSec - 2.0) * 2.4 - diag * 0.5)
                                       * bezierSmooth(2.2, 3.0, tSec)
                                       * (1.0 - bezierSmooth(5.0, 5.8, tSec));

            const double cardScale = inScale * outScale * pulse;
            const double cx = kStartX + static_cast<double>(c) * (kCardW + kGapX) + 0.5 * kCardW;
            const double cy = kStartY + static_cast<double>(r) * (kCardH + kGapY) + 0.5 * kCardH + inSlideY + outSlideY;

            const double cw = kCardW * cardScale;
            const double chH = kCardH * cardScale;
            const auto& logo = logos[idx];

            // Card container
            ch.push_back(makeRect(
                cx - 0.5 * cw, cy - 0.5 * chH, cw, chH,
                {16, 23, 40, 255}, true,
                {logo.accent.r, logo.accent.g, logo.accent.b, 145}, 1.8 * cardScale,
                14.0 * cardScale, alpha));

            // Fit SVG inside (160 x 120) box centered in card
            const double fitScale = std::min(160.0 / logo.srcW, 120.0 / logo.srcH) * cardScale;
            const double drawW = logo.srcW * fitScale;
            const double drawH = logo.srcH * fitScale;
            const SvgX2d placed = logo.svg.transform(
                {.sx = fitScale, .sy = fitScale, .tx = cx - 0.5 * drawW, .ty = cy - 0.5 * drawH},
                "", true);
            SvgXNode logoNode = placed.document().root;
            logoNode.skia.alpha = clamp01(alpha);
            ch.push_back(std::move(logoNode));
        }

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
        std::cout << "Exported 8K logo showcase preview at t=" << previewTimeSec << "s to: " << outPath << '\n';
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

    std::cout << "Rendered 8K60 Graphics Standards & API Logos (" << kTotalFrames
              << " frames @ " << kFps << " fps) to: " << outPath << '\n';
    return 0;
}
