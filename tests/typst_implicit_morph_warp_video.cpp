import std;
import stucanvas;

namespace {

using namespace stucanvas::modeling;
using namespace stucanvas::graphics;
using namespace stucanvas::svgx;

SvgXDocument buildBackgroundDoc(double w, double h) {
    SvgXDocument doc{};
    doc.width = w;
    doc.height = h;
    SvgXGroup root{};

    SvgXPath bg{};
    bg.segments = {
        {SvgXPathVerb::MoveTo, 0.0, 0.0},
        {SvgXPathVerb::LineTo, w, 0.0},
        {SvgXPathVerb::LineTo, w, h},
        {SvgXPathVerb::LineTo, 0.0, h},
        {SvgXPathVerb::Close},
    };
    bg.fill.present = true;
    bg.fill.paint.kind = SvgXPaintKind::Color;
    bg.fill.paint.color = SvgXColor{12, 18, 34, 255};
    SvgXNode bgNode{};
    bgNode.payload = std::move(bg);
    root.children.push_back(std::move(bgNode));

    doc.root.payload = std::move(root);
    return doc;
}

SvgXDocument compileTypstDoc(const std::string& typstSrc,
                             double targetW,
                             double targetH,
                             const SvgXRect& targetRect) {
    SvgXDocument doc = createSVGXFromTypst({
        .typstSourceOrPath = typstSrc,
        .targetCanvasRect = targetRect,
    });
    doc.width = targetW;
    doc.height = targetH;
    return doc;
}

// Build a clean Cartesian coordinate grid + axes using Typst markup
std::string makeTypstCartesianGridSource(double boxPt, double range) {
    std::ostringstream oss;
    oss << "#set page(width: " << boxPt << "pt, height: " << boxPt
        << "pt, margin: 0pt, fill: none)\n"
        << "#set text(fill: rgb(\"#cbd5e1\"), size: 11pt)\n";

    const double cx = boxPt * 0.5;
    const double cy = boxPt * 0.5;
    const double pxPerUnit = (boxPt * 0.84) / (2.0 * range);

    auto toX = [&](double x) { return cx + x * pxPerUnit; };
    auto toY = [&](double y) { return cy - y * pxPerUnit; };

    // Minor grid lines (step 0.5)
    for (int i = -3; i <= 3; ++i) {
        const double v = static_cast<double>(i) * 0.5;
        if (std::abs(v) < 1e-6) continue;
        const bool major = (i % 2 == 0);
        const char* col = major ? "\"#334155\"" : "\"#1e293b\"";
        const double sw = major ? 0.9 : 0.5;
        const double xPx = toX(v);
        const double yPx = toY(v);
        oss << "#place(top + left, dx: " << xPx << "pt, dy: " << (cy - range * pxPerUnit)
            << "pt, line(angle: 90deg, length: " << (2.0 * range * pxPerUnit)
            << "pt, stroke: " << sw << "pt + rgb(" << col << ")))\n";
        oss << "#place(top + left, dx: " << (cx - range * pxPerUnit) << "pt, dy: " << yPx
            << "pt, line(length: " << (2.0 * range * pxPerUnit)
            << "pt, stroke: " << sw << "pt + rgb(" << col << ")))\n";
    }

    // Major X & Y axes
    oss << "#place(top + left, dx: " << (cx - range * pxPerUnit) << "pt, dy: " << cy
        << "pt, line(length: " << (2.0 * range * pxPerUnit)
        << "pt, stroke: 1.6pt + rgb(\"#94a3b8\")))\n";
    oss << "#place(top + left, dx: " << cx << "pt, dy: " << (cy - range * pxPerUnit)
        << "pt, line(angle: 90deg, length: " << (2.0 * range * pxPerUnit)
        << "pt, stroke: 1.6pt + rgb(\"#94a3b8\")))\n";

    // Tick labels
    for (int i : {-1, 1}) {
        oss << "#place(top + left, dx: " << (toX(i) - 6.0) << "pt, dy: " << (cy + 5.0)
            << "pt, text(size: 10pt, fill: rgb(\"#94a3b8\"))[$" << i << "$])\n";
        oss << "#place(top + left, dx: " << (cx + 6.0) << "pt, dy: " << (toY(i) - 6.0)
            << "pt, text(size: 10pt, fill: rgb(\"#94a3b8\"))[$" << i << "$])\n";
    }
    oss << "#place(top + left, dx: " << (toX(range) - 8.0) << "pt, dy: " << (cy + 6.0)
        << "pt, text(size: 12pt, fill: rgb(\"#38bdf8\"))[$x$])\n";
    oss << "#place(top + left, dx: " << (cx + 8.0) << "pt, dy: " << (toY(range) - 2.0)
        << "pt, text(size: 12pt, fill: rgb(\"#38bdf8\"))[$y$])\n";

    return oss.str();
}

void restyleAllPaths(SvgXNode& node, SvgXColor fillCol) {
    if (auto* p = node.tryPath()) {
        p->fill.present = true;
        p->fill.paint.kind = SvgXPaintKind::Color;
        p->fill.paint.color = fillCol;
        p->fill.opacity = 0.92;
        p->stroke.present = false;
        return;
    }
    if (auto* g = node.tryGroup()) {
        for (auto& ch : g->children) {
            restyleAllPaths(ch, fillCol);
        }
    }
}

double smooth01(double t) {
    t = std::clamp(t, 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

} // namespace

int main() {
    constexpr std::uint32_t kWidth = 2560U;
    constexpr std::uint32_t kHeight = 1440U;
    constexpr std::uint32_t kFps = 30U;
    constexpr std::uint64_t kTotalFrames = 300ULL; // 10 seconds

    std::filesystem::create_directories("export");
    const std::string outPath = "export/typst_implicit_morph_warp_demo.mp4";

    GeoArtDag dag{64};

    // 1. Background
    const std::uint32_t bgNode = dag.createSvgX(buildBackgroundDoc(kWidth, kHeight));

    // 2. Typst Header
    const std::uint32_t titleNode = dag.createSvgX(compileTypstDoc(
        "#set page(width: 520pt, height: 80pt, margin: 4pt, fill: none)\n"
        "#set text(fill: rgb(\"#f8fafc\"), size: 17pt)\n"
        "*StuCanvas*: Typst -> SVGX -> Morph & Warp\n"
        "#linebreak()\n"
        "#text(size: 11pt, fill: rgb(\"#94a3b8\"))[Interval Arithmetic Implicit Plot + Feature Morph]",
        kWidth, kHeight, SvgXRect{96.0, 72.0, 1180.0, 240.0}));

    // 3. Typst Formula A -> B -> C (FeatureMorph + Morph)
    const std::uint32_t fANode = dag.createSvgX(compileTypstDoc(
        "#set page(width: 480pt, height: 110pt, margin: 4pt, fill: none)\n"
        "#set text(fill: rgb(\"#38bdf8\"), size: 30pt)\n"
        "$ a + b $",
        kWidth, kHeight, SvgXRect{128.0, 350.0, 1160.0, 620.0}));

    const std::uint32_t fBNode = dag.createSvgX(compileTypstDoc(
        "#set page(width: 480pt, height: 110pt, margin: 4pt, fill: none)\n"
        "#set text(fill: rgb(\"#a78bfa\"), size: 30pt)\n"
        "$ (a + b)^2 $",
        kWidth, kHeight, SvgXRect{128.0, 350.0, 1160.0, 620.0}));

    const std::uint32_t fCNode = dag.createSvgX(compileTypstDoc(
        "#set page(width: 500pt, height: 110pt, margin: 4pt, fill: none)\n"
        "#set text(fill: rgb(\"#34d399\"), size: 22pt)\n"
        "$ (a + b)^2 = a^2 + 2 a b + b^2 $",
        kWidth, kHeight, SvgXRect{96.0, 370.0, 1200.0, 620.0}));

    const std::uint32_t fWriteNode = dag.createSvgXWrite({
        .svgxNodeId = fANode,
        .progress = 0.0,
        .config = SvgXWriteAnimationConfig{
            .order = SvgXWriteOrder::Staggered,
            .synthesizeStrokeIfMissing = true,
            .inheritFillColorForSynthesizedStroke = true,
            .synthesizedStrokeWidth = 3.5,
            .fadeOutSynthesizedStrokeAfterFill = true,
            .enableStrokeGlow = true,
            .strokeGlowSigma = 6.0,
        },
    });

    const std::uint32_t fFeatureMorphNode = dag.createSvgXFeatureMorph({
        .sourceSvgXNodeId = fANode,
        .targetSvgXNodeId = fBNode,
        .config = SvgXFeatureMorphConfig{
            .progress = 0.0,
            .samplesPerShape = 40U,
            .matchThreshold = 0.25,
            .preserveMatchedShape = true,
            .interpolateStyle = true,
        },
    });

    const std::uint32_t fGlobalMorphNode = dag.createSvgXMorph({
        .sourceSvgXNodeId = fBNode,
        .targetSvgXNodeId = fCNode,
        .config = SvgXMorphConfig{
            .progress = 0.0,
            .samplesPerPath = 40U,
            .interpolateStyle = true,
        },
    });

    const std::uint32_t fWarpNode = dag.createSvgXWarp({
        .svgxNodeId = fCNode,
        .config = SvgXWarpConfig{
            .kind = SvgXWarpKind::Wave,
            .subdivisions = 16U,
            .progress = 0.0,
            .amplitude = 26.0,
            .frequency = 0.018,
        },
    });

    // 4. Implicit Equation Label (Typst -> SVGX -> Write)
    const std::uint32_t impLabelSrc = dag.createSvgX(compileTypstDoc(
        "#set page(width: 520pt, height: 95pt, margin: 4pt, fill: none)\n"
        "#set text(fill: rgb(\"#f472b6\"), size: 21pt)\n"
        "$ (x^2 + y^2 - 1)^3 - x^2 y^3 = 0 $",
        kWidth, kHeight, SvgXRect{104.0, 820.0, 1220.0, 1040.0}));

    const std::uint32_t impLabelWrite = dag.createSvgXWrite({
        .svgxNodeId = impLabelSrc,
        .progress = 0.0,
        .config = SvgXWriteAnimationConfig{
            .order = SvgXWriteOrder::Staggered,
            .synthesizeStrokeIfMissing = true,
            .inheritFillColorForSynthesizedStroke = true,
            .synthesizedStrokeWidth = 3.0,
            .fadeOutSynthesizedStrokeAfterFill = true,
            .enableStrokeGlow = true,
            .strokeGlowSigma = 5.5,
        },
    });

    // 5. Typst Cartesian Coordinate Grid (fitted via mandatory targetCanvasRect inside 2560x1440)
    constexpr double kGridBoxPt = 600.0;
    constexpr double kGridTargetPx = 1120.0;
    constexpr double kRange = 1.65;
    constexpr double kGridX0 = 1320.0;
    constexpr double kGridY0 = 160.0;
    const std::uint32_t gridNode = dag.createSvgX(compileTypstDoc(
        makeTypstCartesianGridSource(kGridBoxPt, kRange),
        kWidth, kHeight,
        SvgXRect{kGridX0, kGridY0, kGridX0 + kGridTargetPx, kGridY0 + kGridTargetPx}));

    const std::uint32_t gridWriteNode = dag.createSvgXWrite({
        .svgxNodeId = gridNode,
        .progress = 0.0,
        .config = SvgXWriteAnimationConfig{
            .order = SvgXWriteOrder::Staggered,
            .synthesizeStrokeIfMissing = true,
            .inheritFillColorForSynthesizedStroke = true,
            .synthesizedStrokeWidth = 1.5,
            .fadeOutSynthesizedStrokeAfterFill = true,
            .enableStrokeGlow = true,
            .strokeGlowSigma = 3.0,
        },
    });

    // 6. Interval Arithmetic 2D Implicit Function -> PointCloud2d (filled circles) -> Aligned SVGX
    const std::uint32_t impPlot = dag.createImplicitPlot2({
        .func = [](const PlotInterval& x, const PlotInterval& y) {
            const PlotInterval r2 = x * x + y * y - 1.0;
            return r2 * r2 * r2 - (x * x) * (y * y * y);
        },
        .xMin = -kRange,
        .xMax = kRange,
        .yMin = -kRange,
        .yMax = kRange,
        .samplingThreshold = 0.015,
        .maxDepth = 200,
    });
    const std::uint32_t impRawSvgX = dag.createGeometry2dToSvgX({
        .geometryNodeId = impPlot,
        .canvasWidth = static_cast<double>(kWidth),
        .canvasHeight = static_cast<double>(kHeight),
    });
    dag.evaluate();

    // Align the math-space filled-circle SVGX onto the Typst Cartesian coordinate grid
    SvgXDocument alignedImpDoc = dag.assets().svgx(dag.node(impRawSvgX).output);
    const double pxPerUnit = (kGridTargetPx * 0.84) / (2.0 * kRange);
    const double plotCx = kGridX0 + kGridTargetPx * 0.5;
    const double plotCy = kGridY0 + kGridTargetPx * 0.5;
    {
        SvgXGroup alignedGrp{};
        alignedGrp.transform = SvgXTransform{
            .sx = pxPerUnit,
            .sy = -pxPerUnit,
            .tx = plotCx,
            .ty = plotCy,
        };
        restyleAllPaths(alignedImpDoc.root, SvgXColor{244, 114, 182, 255});
        alignedGrp.children.push_back(std::move(alignedImpDoc.root));
        alignedImpDoc.width = kWidth;
        alignedImpDoc.height = kHeight;
        alignedImpDoc.root.payload = std::move(alignedGrp);
    }
    const std::uint32_t impSvgXNode = dag.createSvgX(std::move(alignedImpDoc));

    const std::uint32_t impWriteNode = dag.createSvgXWrite({
        .svgxNodeId = impSvgXNode,
        .progress = 0.0,
        .config = SvgXWriteAnimationConfig{
            .order = SvgXWriteOrder::Simultaneous,
            .synthesizeStrokeIfMissing = false,
            .enableStrokeGlow = false,
        },
    });

    const std::uint32_t impWarpNode = dag.createSvgXWarp({
        .svgxNodeId = impSvgXNode,
        .config = SvgXWarpConfig{
            .kind = SvgXWarpKind::Ripple,
            .subdivisions = 12U,
            .progress = 0.0,
            .amplitude = 34.0,
            .frequency = 0.022,
            .centerX = plotCx,
            .centerY = plotCy,
            .autoCenter = false,
        },
    });

    const std::uint32_t gridWarpNode = dag.createSvgXLocalWarp({
        .svgxNodeId = gridNode,
        .config = SvgXLocalWarpConfig{
            .kind = SvgXLocalWarpKind::Twist,
            .centerX = plotCx,
            .centerY = plotCy,
            .radius = 520.0,
            .subdivisions = 16U,
            .progress = 0.0,
            .strength = 0.0,
        },
    });

    GraphicsHub hub{};
    const VideoEncoder enc = hub.createVideoEncoder(VideoEncodeConfig{
        .outputPath = outPath,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 18'000'000,
        .gopSize = kFps,
        .codec = VideoCodecKind::H264,
    });

    std::cout << "Rendering " << kTotalFrames << " frames -> " << outPath << "...\n";

    for (std::uint64_t f = 0; f < kTotalFrames; ++f) {
        const double tSec = static_cast<double>(f) / static_cast<double>(kFps);
        std::vector<DrawItem> items;
        items.push_back({.nodeId = bgNode});
        items.push_back({.nodeId = titleNode});

        // Formula timeline:
        // [0.0, 2.0)  Write a + b
        // [2.0, 3.8)  FeatureMorph: a + b -> (a + b)^2
        // [3.8, 5.8)  GlobalMorph: (a + b)^2 -> (a + b)^2 = a^2 + 2ab + b^2
        // [5.8, 7.5)  Hold expanded formula
        // [7.5, 10.0] Wave warp on expanded formula
        if (tSec < 2.0) {
            dag.modifySvgXWrite({.nodeId = fWriteNode, .progress = smooth01(tSec / 1.6)});
            items.push_back({.nodeId = fWriteNode});
        } else if (tSec < 3.8) {
            dag.modifySvgXFeatureMorph({.nodeId = fFeatureMorphNode, .progress = smooth01((tSec - 2.0) / 1.5)});
            items.push_back({.nodeId = fFeatureMorphNode});
        } else if (tSec < 5.8) {
            dag.modifySvgXMorph({.nodeId = fGlobalMorphNode, .progress = smooth01((tSec - 3.8) / 1.6)});
            items.push_back({.nodeId = fGlobalMorphNode});
        } else if (tSec < 7.5) {
            items.push_back({.nodeId = fCNode});
        } else {
            const double wt = (tSec - 7.5) / 2.5;
            const double wAmp = 26.0 * std::sin(wt * 3.14159265358979323846);
            dag.modifySvgXWarp({
                .nodeId = fWarpNode,
                .progress = 1.0,
                .config = SvgXWarpConfig{
                    .kind = SvgXWarpKind::Wave,
                    .subdivisions = 16U,
                    .progress = 1.0,
                    .amplitude = wAmp,
                    .frequency = 0.018,
                    .phase = wt * 6.283185307179586,
                },
            });
            items.push_back({.nodeId = fWarpNode});
        }

        // Coordinate grid + Implicit equation label + Interval arithmetic plot timeline:
        // [1.0, 10.0] Typst coordinate grid (twisted in [7.5, 10.0])
        // [4.0, 10.0] Implicit equation Typst label write
        // [4.5, 7.5)  ImplicitPlot2 -> SVGX Write animation
        // [7.5, 10.0] Ripple Warp on Implicit curve + Twist LocalWarp on Typst grid
        if (tSec >= 4.0) {
            dag.modifySvgXWrite({.nodeId = impLabelWrite, .progress = smooth01((tSec - 4.0) / 1.4)});
            items.push_back({.nodeId = impLabelWrite});
        }

        if (tSec < 2.2) {
            dag.modifySvgXWrite({.nodeId = gridWriteNode, .progress = smooth01(tSec / 2.0)});
            items.push_back({.nodeId = gridWriteNode});
        } else if (tSec < 7.5) {
            items.push_back({.nodeId = gridNode});
            if (tSec >= 4.5) {
                dag.modifySvgXWrite({.nodeId = impWriteNode, .progress = smooth01((tSec - 4.5) / 2.4)});
                items.push_back({.nodeId = impWriteNode});
            }
        } else {
            const double wt = (tSec - 7.5) / 2.5;
            const double env = std::sin(wt * 3.14159265358979323846);
            dag.modifySvgXLocalWarp({
                .nodeId = gridWarpNode,
                .progress = 1.0,
                .config = SvgXLocalWarpConfig{
                    .kind = SvgXLocalWarpKind::Twist,
                    .centerX = plotCx,
                    .centerY = plotCy,
                    .radius = 520.0,
                    .subdivisions = 16U,
                    .progress = 1.0,
                    .strength = 0.45 * env,
                },
            });
            dag.modifySvgXWarp({
                .nodeId = impWarpNode,
                .progress = 1.0,
                .config = SvgXWarpConfig{
                    .kind = SvgXWarpKind::Ripple,
                    .subdivisions = 12U,
                    .progress = 1.0,
                    .amplitude = 34.0 * env,
                    .frequency = 0.022,
                    .phase = wt * 8.0,
                    .centerX = plotCx,
                    .centerY = plotCy,
                    .autoCenter = false,
                },
            });
            items.push_back({.nodeId = gridWarpNode});
            items.push_back({.nodeId = impWarpNode});
        }

        const GpuImageHandle img = hub.cmdDraw(DrawRequest{
            .width = kWidth,
            .height = kHeight,
            .dag = &dag,
            .items = std::move(items),
        });
        hub.cmdEncodeVideoFrame(enc, img, static_cast<std::int64_t>(f));
        hub.submitAndReclaim();
    }

    std::cout << "Done! Encoded " << kTotalFrames << " frames to " << outPath << "\n";
    return 0;
}
