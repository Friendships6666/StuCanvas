#include <cassert>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <string>
#include <utility>
#include <variant>
#include <vector>

import stucanvas;

using namespace stucanvas::shadow;
using namespace stucanvas::shadow::literals;
using namespace stucanvas::graphics;

namespace {

bool approx(double a, double b, double eps = 1.5) {
    return std::abs(a - b) <= eps;
}

void testFbipCopyOnWrite() {
    const auto base = Text("StuCanvas")
        .id("base-text")
        .fontSize(24_px)
        .fontWeight(FontWeight::Bold);

    const auto title = base.id("title").color("#FFFFFF");
    const auto subtitle = base.id("subtitle").color("#94A3B8").fontSize(16_px);

    const auto page = Column(base, title, subtitle).width(400_px).gap(12_px);
    const auto layout = page.solve({.widthPx = 800.0, .heightPx = 600.0});

    const auto bBase = layout.boundsOf("base-text");
    const auto bTitle = layout.boundsOf("title");
    const auto bSub = layout.boundsOf("subtitle");
    assert(bBase.has_value() && bTitle.has_value() && bSub.has_value());
    assert(bTitle->heightPx > bSub->heightPx);
    assert(approx(bBase->heightPx, bTitle->heightPx));
    std::cout << "[PASS] FBIP Copy-on-Write prototype reuse\n";
}

void testFlexboxAndCalc() {
    const auto bar = Row(
        Box().id("left").size(100_px, 40_px).background("#2563EB"),
        Spacer(),
        Box().id("right").size(120_px, 40_px).background("#10B981")
    )
    .id("bar")
    .width(100_pct - 40_px)
    .height(80_px)
    .padding(10_px, 20_px)
    .alignItems(Align::Center);

    const auto layout = bar.solve({.widthPx = 1000.0, .heightPx = 400.0});
    const auto bBar = layout.boundsOf("bar");
    const auto bLeft = layout.boundsOf("left");
    const auto bRight = layout.boundsOf("right");

    assert(bBar.has_value() && bLeft.has_value() && bRight.has_value());
    assert(approx(bBar->widthPx, 960.0));
    assert(approx(bLeft->xPx, 20.0));
    assert(approx(bLeft->yPx, 20.0));
    assert(approx(bRight->rightPx(), 940.0));
    std::cout << "[PASS] Flexbox Row + Spacer + Calc(100_pct - 40_px)\n";
}

void testGridLayout() {
    const auto grid = Grid(
        Box().id("sidebar").height(200_px).background("#18181B"),
        Box().id("main").height(200_px).background("#27272A"),
        Box().id("inspector").height(200_px).background("#18181B"),
        Box().id("footer").height(60_px).columnSpan(3).background("#0F172A")
    )
    .width(1000_px)
    .gridTemplateColumns({200_px, 2_fr, 1_fr})
    .gap(20_px);

    const auto layout = grid.solve({.widthPx = 1000.0, .heightPx = 600.0});
    const auto bSide = layout.boundsOf("sidebar");
    const auto bMain = layout.boundsOf("main");
    const auto bInsp = layout.boundsOf("inspector");
    const auto bFoot = layout.boundsOf("footer");

    assert(bSide && bMain && bInsp && bFoot);
    assert(approx(bSide->widthPx, 200.0));
    assert(approx(bMain->widthPx, 760.0 * (2.0 / 3.0)));
    assert(approx(bInsp->widthPx, 760.0 * (1.0 / 3.0)));
    assert(approx(bFoot->widthPx, 1000.0));
    assert(approx(bFoot->yPx, 220.0));
    std::cout << "[PASS] CSS Grid tracks (px + fr + columnSpan + gap)\n";
}

void testStackAndAbsolute() {
    const auto scene = Stack(
        Box().id("bg").fill().background("#111827"),
        Box().id("center-box").size(200_px, 100_px).alignSelf(Align::Center).background("#3B82F6"),
        Box().id("corner").position(PositionMode::Absolute).right(16_px).bottom(16_px).size(40_px, 40_px).background("#EF4444")
    )
    .size(600_px, 400_px);

    const auto layout = scene.solve({.widthPx = 600.0, .heightPx = 400.0});
    const auto bCenter = layout.boundsOf("center-box");
    const auto bCorner = layout.boundsOf("corner");
    assert(bCenter && bCorner);
    assert(approx(bCenter->xPx, 200.0));
    assert(approx(bCenter->yPx, 150.0));
    assert(approx(bCorner->xPx, 544.0));
    assert(approx(bCorner->yPx, 344.0));
    std::cout << "[PASS] Stack overlay + Absolute positioning\n";
}

void testHtmlTableAlignment() {
    const auto tbl = Table(
        Thead({Tr(Th("Module").id("h0"), Th("Backend").id("h1"), Th("Status").id("h2"))}),
        Tbody({
            Tr(Td("Shadow").id("c00"), Td("C++23 + SkParagraph").id("c01"), Td("Ready").id("c02")),
            Tr(Td("Vortex").id("c10"), Td("Vulkan 1.4 Wavefront").id("c11"), Td("Active").id("c12"))
        })
    ).width(600_px);

    const auto layout = tbl.solve({.widthPx = 800.0, .heightPx = 400.0});
    const auto h1 = layout.boundsOf("h1");
    const auto c01 = layout.boundsOf("c01");
    const auto c11 = layout.boundsOf("c11");
    assert(h1 && c01 && c11);
    assert(approx(h1->xPx, c01->xPx) && approx(c01->xPx, c11->xPx));
    assert(approx(h1->widthPx, c01->widthPx));
    std::cout << "[PASS] HTML Table auto-column alignment\n";
}

void testNativeTextVectorizationAndSkiaFx() {
    const auto para = P(
        Span("StuCanvas Shadow ").weight(FontWeight::Bold).color("#FFFFFF"),
        Span("原生 C++23 ").color("#60A5FA"),
        Span("矢量排版引擎").color("#4ADE80")
    )
    .id("rich-para")
    .fontSize(24_px)
    .width(500_px)
    .filter({.brightness = 1.05, .contrast = 1.1, .saturate = 1.2});

    const auto doc = para.toSvgXDocument({.widthPx = 800.0, .heightPx = 200.0});
    const auto* node = doc.findById("rich-para");
    assert(node != nullptr);
    assert(node->skia.colorMatrix.has_value());

    const auto paths = doc.findAllByKind(stucanvas::svgx::SvgXNodeKind::Path);
    assert(paths.size() > 10U);
    std::cout << "[PASS] Native SkParagraph vectorization + CSS FilterSpec colorMatrix (" << paths.size() << " glyph paths)\n";
}

void testRenderArtShowcaseViaGraphicsHub() {
    auto page = Stack(
        // Ambient background orbs & procedural dot matrix
        RadialGlow(rgba(56, 189, 248, 0.34), 680_px)
            .position(PositionMode::Absolute).left(-140_px).top(-160_px),
        RadialGlow(rgba(168, 85, 247, 0.30), 640_px)
            .position(PositionMode::Absolute).right(-120_px).bottom(-140_px),
        RadialGlow(rgba(34, 197, 94, 0.18), 480_px)
            .position(PositionMode::Absolute).left(420_px).top(200_px),
        DotGrid({.spacingPx = 26.0, .dotRadiusPx = 1.15, .color = rgba(255, 255, 255, 0.08)}),

        // Main dashboard layout
        Main(
            Header(
                Column(
                    GradientText("StuCanvas Shadow", LinearGradient(Color{"#38BDF8"}, Color{"#C084FC"}, 90.0))
                        .fontSize(38_px),
                    Text("C++23 Native HTML/CSS Layout · Full Skia FX · Artistic Vector Components")
                        .fontSize(14_px).color("#A1A1AA")
                ).gap(4_px),
                Spacer(),
                Row(
                    Tag("SKIA FX", Color{"#38BDF8"}),
                    Tag("C++23 NATIVE", Color{"#A855F7"}),
                    Avatar("SC", Color{"#2563EB"}, 38_px)
                ).gap(10_px)
            ).alignItems(Align::Center),

            // Top KPI StatCards with live vector Sparklines
            Grid(
                StatCard({
                    .label = "GPU THROUGHPUT",
                    .value = "142.8 FPS",
                    .delta = "+18.4%",
                    .deltaColor = Color{"#4ADE80"},
                    .accentColor = Color{"#38BDF8"},
                    .sparklineValues = {68, 74, 71, 86, 92, 108, 104, 121, 134, 142.8},
                }),
                StatCard({
                    .label = "GLYPH CACHE HIT",
                    .value = "99.4%",
                    .delta = "0.12 ms",
                    .deltaColor = Color{"#38BDF8"},
                    .accentColor = Color{"#A855F7"},
                    .sparklineValues = {84, 91, 95, 97, 98.2, 98.9, 99.1, 99.3, 99.4},
                }),
                StatCard({
                    .label = "VECTOR PATHS",
                    .value = "4,280",
                    .delta = "SVGX",
                    .deltaColor = Color{"#FACC15"},
                    .accentColor = Color{"#4ADE80"},
                    .sparklineValues = {1200, 1800, 2100, 2900, 3100, 3600, 3950, 4280},
                })
            ).columns({1_fr, 1_fr, 1_fr}).gap(20_px),

            // Lower row: GlassCard with RingGauge + BarChart, and HTML Table + Neon + Conic swatch
            Grid(
                GlassCard(
                    Row(
                        Text("Pipeline Utilization").fontSize(16_px).fontWeight(FontWeight::Bold).color("#FFFFFF"),
                        Spacer(),
                        NeonText("LIVE", Color{"#38BDF8"}).fontSize(14_px)
                    ),
                    Row(
                        RingGauge({
                            .value01 = 0.86,
                            .diameterPx = 148.0,
                            .thicknessPx = 13.0,
                            .trackColor = Color{255, 255, 255, 24},
                            .arcStartColor = Color{"#38BDF8"},
                            .arcEndColor = Color{"#A855F7"},
                            .centerText = "86%",
                            .subText = "GPU LOAD",
                            .glowArc = true,
                        }),
                        BarChart({
                            .items = {
                                {.label = "Flex", .value = 92, .color = Color{"#38BDF8"}},
                                {.label = "Grid", .value = 84, .color = Color{"#818CF8"}},
                                {.label = "Text", .value = 96, .color = Color{"#C084FC"}},
                                {.label = "FX", .value = 78, .color = Color{"#4ADE80"}},
                            },
                        }).grow(1).height(150_px)
                    ).gap(24_px).alignItems(Align::Center)
                ).id("glass-viz"),

                GlassCard(
                    Row(
                        Text("Engine Matrix").fontSize(16_px).fontWeight(FontWeight::Bold).color("#FFFFFF"),
                        Spacer(),
                        Box().size(24_px).borderRadius(12_px).background(ConicGradient({
                            GradientStop{0.0, Color{"#38BDF8"}},
                            GradientStop{0.33, Color{"#A855F7"}},
                            GradientStop{0.66, Color{"#4ADE80"}},
                            GradientStop{1.0, Color{"#38BDF8"}},
                        }))
                    ),
                    Table(
                        Thead({Tr(Th("Layer"), Th("Implementation"), Th("Output"))}),
                        Tbody({
                            Tr(Td("Layout"), Td("Pure C++23 Flex/Grid/Table"), Td("ShadowLayout")),
                            Tr(Td("Typography"), Td("SkParagraph + Glyph Cache"), Td("SvgXPath")),
                            Tr(Td("Shaders"), Td("Conic / Noise / ColorMatrix"), Td("GraphicsHub"))
                        })
                    ),
                    Callout(CalloutKind::Tip, "Zero Scripting Engine", "C++23 acts directly as logic, layout, and vector factory.")
                ).id("glass-table")
            ).columns({1_fr, 1_fr}).gap(20_px)
        )
        .fill()
        .padding(36_px)
        .gap(22_px)
    )
    .fill()
    .background(LinearGradient(Color{"#05070E"}, Color{"#0C1120"}, 145.0));

    constexpr std::uint32_t kWidth = 1280;
    constexpr std::uint32_t kHeight = 720;

    const auto svgx = page.toSvgX2d({
        .widthPx = static_cast<double>(kWidth),
        .heightPx = static_cast<double>(kHeight),
    });

    assert(svgx.document().findById("glass-viz") != nullptr);
    assert(svgx.document().findById("glass-table") != nullptr);

    GraphicsHub hub({.enableValidation = true});
    const GpuImageHandle img = hub.cmdDraw(DrawRequest{
        .width = kWidth,
        .height = kHeight,
        .items = { {.geometry = svgx} },
    });

    const std::string outPath = "/home/friendships666/StuCanvas-Reborn/output/shadow_art_showcase.png";
    std::filesystem::create_directories("/home/friendships666/StuCanvas-Reborn/output");
    hub.exportPng(img, outPath);
    hub.submitAndReclaim();

    assert(std::filesystem::exists(outPath));
    assert(std::filesystem::file_size(outPath) > 20000U);
    std::cout << "[PASS] Rendered Shadow Art Showcase via GraphicsHub to: " << outPath << "\n";
}

void testRenderSciVizShowcaseViaGraphicsHub() {
    // Generate smooth synthetic scientific data
    std::vector<double> xs, yTrain, yVal, yBase;
    for (int i = 0; i <= 24; ++i) {
        const double t = static_cast<double>(i);
        xs.push_back(t);
        yTrain.push_back(2.4 * std::exp(-0.14 * t) + 0.14 + 0.04 * std::sin(t * 0.9));
        yVal.push_back(2.5 * std::exp(-0.11 * t) + 0.24 + 0.06 * std::cos(t * 0.7));
        yBase.push_back(2.2 * std::exp(-0.07 * t) + 0.42);
    }

    // Synthetic normal-like sample distribution for Histogram & BoxPlot
    std::vector<double> histSamples;
    for (int i = 0; i < 160; ++i) {
        const double u = (static_cast<double>((i * 37) % 100) + 0.5) / 100.0;
        const double v = (static_cast<double>((i * 73 + 19) % 100) + 0.5) / 100.0;
        const double z = std::sqrt(-2.0 * std::log(u)) * std::cos(6.2831853 * v);
        histSamples.push_back(4.2 + 0.85 * z);
    }

    auto page = Stack(
        RadialGlow(rgba(56, 189, 248, 0.26), 820_px).position(PositionMode::Absolute).left(-180_px).top(-200_px),
        RadialGlow(rgba(168, 85, 247, 0.24), 760_px).position(PositionMode::Absolute).right(-140_px).bottom(-160_px),
        DotGrid({.spacingPx = 28.0, .dotRadiusPx = 1.1, .color = rgba(255, 255, 255, 0.06)}),

        Main(
            Header(
                Column(
                    GradientText("StuCanvas Shadow · Scientific & Graph Visualization",
                                 LinearGradient(Color{"#38BDF8"}, Color{"#C084FC"}, 90.0))
                        .fontSize(30_px),
                    Text("Pure C++23 Constraint Layout · Graph Theory · Statistical Plots · Structured Lists -> SVGX")
                        .fontSize(13_px).color("#A1A1AA")
                ).gap(4_px),
                Spacer(),
                Row(
                    Tag("SCIVIZ", Color{"#38BDF8"}),
                    Tag("GRAPH THEORY", Color{"#A855F7"}),
                    Tag("STATISTICS", Color{"#4ADE80"})
                ).gap(8_px)
            ).alignItems(Align::Center),

            // Row 1: LinePlot + GraphView (Shortest Path) + Heatmap (Correlation Matrix)
            Grid(
                GlassCard(
                    LinePlot({
                        .title = "Wavefront Convergence",
                        .xLabel = "Iteration (×100)",
                        .series = {
                            {.name = "Vortex", .xs = xs, .ys = yTrain, .color = Color{"#38BDF8"}, .fillArea = true},
                            {.name = "Val", .xs = xs, .ys = yVal, .color = Color{"#C084FC"}},
                            {.name = "Ref", .xs = xs, .ys = yBase, .color = Color{"#4ADE80"}, .dashed = true},
                        },
                        .heightPx = 195.0,
                    })
                ).padding(18_px),

                GlassCard(
                    GraphView({
                        .title = "Dijkstra Shortest Path (S -> T)",
                        .nodes = {
                            {.id = "S", .label = "S", .xNorm = 0.12, .yNorm = 0.50, .radiusPx = 20.0, .color = Color{"#38BDF8"}, .highlighted = true},
                            {.id = "A", .label = "A", .xNorm = 0.38, .yNorm = 0.22, .radiusPx = 19.0, .color = Color{"#818CF8"}, .highlighted = true},
                            {.id = "B", .label = "B", .xNorm = 0.38, .yNorm = 0.78, .radiusPx = 18.0, .color = Color{"#64748B"}},
                            {.id = "C", .label = "C", .xNorm = 0.66, .yNorm = 0.24, .radiusPx = 19.0, .color = Color{"#C084FC"}, .highlighted = true},
                            {.id = "D", .label = "D", .xNorm = 0.66, .yNorm = 0.76, .radiusPx = 18.0, .color = Color{"#64748B"}},
                            {.id = "T", .label = "T", .xNorm = 0.90, .yNorm = 0.50, .radiusPx = 21.0, .color = Color{"#4ADE80"}, .highlighted = true},
                        },
                        .edges = {
                            {.from = "S", .to = "A", .label = "2", .highlighted = true, .color = Color{"#38BDF8"}},
                            {.from = "S", .to = "B", .label = "6"},
                            {.from = "A", .to = "C", .label = "3", .highlighted = true, .color = Color{"#818CF8"}},
                            {.from = "A", .to = "B", .label = "2", .curved = true, .dashed = true},
                            {.from = "B", .to = "D", .label = "4"},
                            {.from = "C", .to = "T", .label = "2", .highlighted = true, .color = Color{"#4ADE80"}},
                            {.from = "C", .to = "D", .label = "5", .dashed = true},
                            {.from = "D", .to = "T", .label = "3"},
                        },
                        .layout = GraphLayoutKind::Manual,
                        .heightPx = 220.0,
                    })
                ).padding(18_px),

                GlassCard(
                    Heatmap({
                        .title = "Attention Correlation",
                        .values = {
                            {1.00, 0.84, 0.32, 0.12},
                            {0.84, 1.00, 0.61, 0.28},
                            {0.32, 0.61, 1.00, 0.79},
                            {0.12, 0.28, 0.79, 1.00},
                        },
                        .rowLabels = {"Q1", "Q2", "Q3", "Q4"},
                        .colLabels = {"K1", "K2", "K3", "K4"},
                        .colorMap = ColorMapKind::Plasma,
                        .showValues = true,
                        .showColorBar = true,
                        .heightPx = 215.0,
                    })
                ).padding(18_px)
            ).columns({1.15_fr, 1.15_fr, 1.0_fr}).gap(18_px),

            // Row 2: Histogram + BoxPlot + RadarChart + DonutChart
            Grid(
                GlassCard(
                    Histogram({
                        .title = "Frame Time (ms)",
                        .samples = histSamples,
                        .binCount = 12,
                        .barColor = Color{"#38BDF8"},
                        .curveColor = Color{"#FACC15"},
                        .showDensityCurve = true,
                        .showSummary = true,
                        .heightPx = 175.0,
                    })
                ).padding(18_px),

                GlassCard(
                    BoxPlot({
                        .title = "Solver Distribution",
                        .groups = {
                            {.label = "Flex", .samples = {1.1, 1.3, 1.4, 1.5, 1.6, 1.7, 1.8, 2.0, 2.7}, .color = Color{"#38BDF8"}},
                            {.label = "Grid", .samples = {1.5, 1.7, 1.9, 2.0, 2.1, 2.2, 2.4, 2.6}, .color = Color{"#818CF8"}},
                            {.label = "Text", .samples = {2.0, 2.2, 2.5, 2.6, 2.8, 3.0, 3.2, 4.1}, .color = Color{"#C084FC"}},
                            {.label = "SVGX", .samples = {0.8, 0.9, 1.0, 1.1, 1.2, 1.3, 1.4}, .color = Color{"#4ADE80"}},
                        },
                        .heightPx = 175.0,
                    })
                ).padding(18_px),

                GlassCard(
                    RadarChart({
                        .title = "Engine Capabilities",
                        .axes = {"Layout", "Text", "FX", "Graph", "Speed"},
                        .series = {
                            {.name = "Shadow", .values01 = {0.95, 0.93, 0.96, 0.90, 0.98}, .color = Color{"#38BDF8"}},
                            {.name = "Typst", .values01 = {0.55, 0.92, 0.35, 0.40, 0.50}, .color = Color{"#C084FC"}},
                        },
                        .diameterPx = 205.0,
                    })
                ).padding(18_px),

                GlassCard(
                    DonutChart({
                        .title = "Render Budget",
                        .slices = {
                            {.label = "Layout", .value = 16, .color = Color{"#38BDF8"}},
                            {.label = "Shaping", .value = 24, .color = Color{"#818CF8"}},
                            {.label = "Skia GPU", .value = 42, .color = Color{"#C084FC"}},
                            {.label = "Encode", .value = 18, .color = Color{"#4ADE80"}},
                        },
                        .diameterPx = 144.0,
                        .thicknessPx = 20.0,
                        .centerValue = "4.2ms",
                        .centerLabel = "FRAME",
                    })
                ).padding(18_px)
            ).columns({1_fr, 1_fr, 1_fr, 1.15_fr}).gap(18_px),

            // Row 3: RankedList + KeyValueList + TimelineList
            Grid(
                GlassCard(
                    RankedList({
                        .title = "Top Vector Kernels",
                        .items = {
                            {.title = "SkParagraph Shaper", .subtitle = "ICU + HarfBuzz", .value = 98.4, .valueText = "98.4%", .delta = "+4.2%", .barColor = Color{"#38BDF8"}},
                            {.title = "Glyph Path Cache", .subtitle = "Lock-Free Hit", .value = 94.1, .valueText = "94.1%", .delta = "+2.8%", .barColor = Color{"#A855F7"}},
                            {.title = "Vulkan Skia Ganesh", .subtitle = "MSAA 4x", .value = 88.6, .valueText = "88.6%", .delta = "+1.5%", .barColor = Color{"#4ADE80"}},
                        },
                    })
                ).padding(18_px),

                GlassCard(
                    KeyValueList({
                        .title = "System Telemetry",
                        .items = {
                            {.key = "Layout Engine", .value = "C++23 Pure Native", .badge = "ZERO FFI", .badgeColor = Color{"#4ADE80"}},
                            {.key = "Color Pipeline", .value = "Viridis / Plasma / SkSL", .valueColor = Color{"#38BDF8"}},
                            {.key = "Vulkan Validation", .value = "0 Errors · 0 Warnings", .valueColor = Color{"#4ADE80"}, .monospace = true},
                            {.key = "Target Resolution", .value = "1920 × 1080 @ 60Hz", .monospace = true},
                        },
                    })
                ).padding(18_px),

                GlassCard(
                    TimelineList({
                        .title = "Pipeline Execution",
                        .items = {
                            {.time = "0.08 ms", .title = "Constraint Solve", .description = "Flexbox, Grid, Table & MeasureCache resolved.", .status = TimelineStatus::Completed},
                            {.time = "0.24 ms", .title = "SVGX Vector Emit", .description = "Graphs, plots & glyph outlines compiled to paths.", .status = TimelineStatus::Completed},
                            {.time = "1.12 ms", .title = "GraphicsHub Submit", .description = "Asynchronous Vulkan 1.4 Skia rasterization.", .status = TimelineStatus::Active},
                        },
                    })
                ).padding(18_px)
            ).columns({1_fr, 1_fr, 1_fr}).gap(18_px)
        )
        .fill()
        .padding(28_px)
        .gap(18_px)
    )
    .fill()
    .background(LinearGradient(Color{"#04060D"}, Color{"#0B1020"}, 150.0));

    constexpr std::uint32_t kWidth = 1920;
    constexpr std::uint32_t kHeight = 1080;

    const auto svgx = page.toSvgX2d({
        .widthPx = static_cast<double>(kWidth),
        .heightPx = static_cast<double>(kHeight),
    });

    GraphicsHub hub({.enableValidation = true});
    const GpuImageHandle img = hub.cmdDraw(DrawRequest{
        .width = kWidth,
        .height = kHeight,
        .items = { {.geometry = svgx} },
    });

    const std::string outPath = "/home/friendships666/StuCanvas-Reborn/output/shadow_sci_viz_showcase.png";
    std::filesystem::create_directories("/home/friendships666/StuCanvas-Reborn/output");
    hub.exportPng(img, outPath);
    hub.submitAndReclaim();

    assert(std::filesystem::exists(outPath));
    assert(std::filesystem::file_size(outPath) > 40000U);
    std::cout << "[PASS] Rendered Shadow SciViz Showcase (1920x1080) to: " << outPath << "\n";
}

void testStatelessAnimationsAndIncrementalCache() {
    clearShadowCache();

    const auto pulseKf = Keyframes()
        .at(0.0, Style{}.opacity(0.2).scale(0.88).background(Color{"#1E3A8A"}))
        .at(1.0, Style{}.opacity(1.0).scale(1.0).background(Color{"#2563EB"}));

    const auto morphTarget = Box().size(120_px, 120_px).radius(60_px).background("#4ADE80");

    // Static background + animated foreground elements (stateless pure function of timeSeconds)
    auto scene = Stack(
        DotGrid({.spacingPx = 28.0, .dotRadiusPx = 1.1, .color = rgba(255, 255, 255, 0.07)}),
        RadialGlow(rgba(56, 189, 248, 0.28), 620_px).position(PositionMode::Absolute).left(-100_px).top(-120_px),
        Column(
            Row(
                Heading("Shadow Stateless Write", 1)
                    .color("#FFFFFF")
                    .fontSize(42_px)
                    .writeWindow({
                        .startSeconds = 0.0,
                        .durationSeconds = 1.0,
                        .ease = Ease::InOutCubic,
                        .config = {
                            .synthesizeStrokeIfMissing = true,
                            .inheritFillColorForSynthesizedStroke = true,
                            .synthesizedStrokeWidth = 2.0,
                            .enableStrokeGlow = true,
                            .strokeGlowSigma = 3.5,
                            .strokeGlowColor = {56, 189, 248, 230},
                        },
                    }),
                Spacer(),
                Badge("t = 0.52s").animateWindow(pulseKf, 0.0, 0.8)
            ).alignItems(Align::Center),

            Grid(
                GlassCard(
                    Text("Card 1 · SlideUp").fontWeight(FontWeight::Bold).color("#38BDF8"),
                    Text("Staggered t=0.0s").fontSize(13_px).color("#A1A1AA")
                ),
                GlassCard(
                    Text("Card 2 · SlideUp").fontWeight(FontWeight::Bold).color("#A855F7"),
                    Text("Staggered t=0.18s").fontSize(13_px).color("#A1A1AA")
                ),
                GlassCard(
                    Text("Card 3 · SlideUp").fontWeight(FontWeight::Bold).color("#4ADE80"),
                    Text("Staggered t=0.36s").fontSize(13_px).color("#A1A1AA")
                )
            )
            .columns({1_fr, 1_fr, 1_fr})
            .gap(20_px)
            .staggerChildren({
                .startSeconds = 0.0,
                .stepSeconds = 0.18,
                .durationSeconds = 0.50,
                .kind = EnterKind::SlideUp,
                .ease = Ease::OutCubic,
                .distancePx = 42.0,
            }),

            Row(
                GlassCard(
                    LinePlot({
                        .title = "ClipReveal Wipe (65%)",
                        .series = {{.name = "Signal", .ys = {0.2, 0.5, 0.4, 0.9, 1.3, 1.1, 1.8, 2.2}, .color = Color{"#38BDF8"}, .fillArea = true}},
                        .heightPx = 180.0,
                    })
                ).grow(1).enter({.startSeconds = 0.1, .durationSeconds = 0.7, .kind = EnterKind::WipeRight, .ease = Ease::OutCubic}),

                GlassCard(
                    Text("Element Morph (50%)").fontWeight(FontWeight::Bold).color("#FFFFFF"),
                    Box().size(120_px, 120_px).radius(12_px).background("#38BDF8")
                        .morphTo(morphTarget, 0.5)
                        .alignSelf(Align::Center)
                ).width(260_px).alignItems(Align::Center)
            ).gap(20_px).alignItems(Align::Stretch)
        ).fill().padding(40_px).gap(26_px)
    )
    .fill()
    .background(LinearGradient(Color{"#05070E"}, Color{"#0C1120"}, 145.0));

    constexpr double kW = 1280.0;
    constexpr double kH = 720.0;

    // 1. Verify 100% statelessness: jumping t=0.52 -> t=0.95 -> t=0.52 produces identical SVGX!
    const auto docMid1 = scene.toSvgXDocument({.widthPx = kW, .heightPx = kH, .timeSeconds = 0.52});
    const auto statsAfterFirst = shadowCacheStats();
    const auto docEnd = scene.toSvgXDocument({.widthPx = kW, .heightPx = kH, .timeSeconds = 0.95});
    const auto statsAfterSecond = shadowCacheStats();
    const auto docMid2 = scene.toSvgXDocument({.widthPx = kW, .heightPx = kH, .timeSeconds = 0.52});
    const auto statsAfterThird = shadowCacheStats();

    assert(docMid1.nodeCount() == docMid2.nodeCount());
    assert(docMid1.findAllByKind(stucanvas::svgx::SvgXNodeKind::Path).size() ==
           docMid2.findAllByKind(stucanvas::svgx::SvgXNodeKind::Path).size());
    assert(docEnd.nodeCount() > 0U);
    // Static subtrees (DotGrid, RadialGlow, finished Card 1, etc.) must hit cache on frame 2,
    // and frame 3 (revisiting t=0.52) must hit cache on every single node (0 new misses)!
    assert(statsAfterSecond.subtreeHits > statsAfterFirst.subtreeHits);
    assert(statsAfterThird.subtreeHits > statsAfterSecond.subtreeHits);
    assert(statsAfterThird.subtreeMisses == statsAfterSecond.subtreeMisses);

    GraphicsHub hub({.enableValidation = true});
    const GpuImageHandle img = hub.cmdDraw(DrawRequest{
        .width = static_cast<std::uint32_t>(kW),
        .height = static_cast<std::uint32_t>(kH),
        .items = { {.geometry = stucanvas::modeling::SvgX2d(docMid1)} },
    });
    const std::string outPath = "/home/friendships666/StuCanvas-Reborn/output/shadow_anim_mid.png";
    hub.exportPng(img, outPath);
    hub.submitAndReclaim();

    assert(std::filesystem::exists(outPath));
    assert(std::filesystem::file_size(outPath) > 20000U);
    std::cout << "[PASS] Stateless Element Animations + xxHash64 Incremental Cache ("
              << statsAfterThird.subtreeHits << " hits / " << statsAfterThird.subtreeMisses
              << " misses, cached=" << statsAfterThird.cachedSubtrees << ") -> " << outPath << "\n";
}

void testModelingFbipCowZeroCopy() {
    using namespace stucanvas::modeling;

    // 1. Mesh3d: translate / rotate / scale / withMaterial must share rawPositions() with 0 copies!
    const Mesh3d protoMesh = Mesh3d::sphere(1.0, 24);
    const double* protoPtr = protoMesh.rawPositions().data();
    const Mesh3d movedMesh = protoMesh.translate({.x = 3.0, .y = -1.0}).withMaterial(7U);
    assert(movedMesh.rawPositions().data() == protoPtr);
    // Destructive topology/vertex mutation triggers CoW isolation without affecting protoMesh
    const Mesh3d deformedMesh = movedMesh.flipNormals();
    assert(deformedMesh.rawPositions().data() != protoPtr);
    assert(protoMesh.rawPositions().data() == protoPtr);

    // 2. Volume3d: withMaterial shares voxel density buffer with 0 copies!
    const Volume3d protoVol = Volume3d::sphere({}, 0.5, 0.1);
    const float* volPtr = protoVol.density().data();
    const Volume3d styledVol = protoVol.withMaterial(3U);
    assert(styledVol.density().data() == volPtr);

    // 3. SvgX2d: withVectorArt shares SvgXDocument with 0 copies!
    const SvgX2d protoSvg = Box().size(100_px, 50_px).background("#38BDF8").toSvgX2d();
    const auto* svgPtr = &protoSvg.document();
    const SvgX2d styledSvg = protoSvg.withVectorArt(5U);
    assert(&styledSvg.document() == svgPtr);

    // 4. Brep3d: rigid transform + arrayLinear succeed cleanly with zero-copy OCCT Location sharing
    const Brep3d protoBrep = Brep3d::box({.x = 1.0, .y = 1.0, .z = 1.0});
    const Brep3d movedBrep = protoBrep.rotate({.z = 45.0}).translate({.x = 2.0});
    assert(!movedBrep.empty());
    assert(approx(movedBrep.bounds().center().x, 2.0, 1e-3));
    const Brep3d arrBrep = protoBrep.arrayLinear(5U, {.x = 1.5});
    assert(!arrBrep.empty());

    std::cout << "[PASS] Modeling FBIP CoW zero-copy sharing (Mesh3d / Volume3d / SvgX2d / Brep3d)\n";
}

void testVector3dRasterizerShowcase() {
    using namespace stucanvas::modeling;
    using namespace stucanvas::art;
    using namespace stucanvas::graphics;

    // 1. Verify Vector CoW zero-copy sharing
    const Vector protoVec = Vector::fromVectorPath(VectorPath3dDesc{
        .segments = {
            VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = {-2.6, -1.1, 0.4}},
            VectorPathSegment{.verb = VectorPathVerb::CubicTo,
                              .p0 = {-1.0, -1.7, 1.2},
                              .p1 = {1.0, -0.5, 1.2},
                              .p2 = {2.6, -1.1, 0.4}},
        },
        .style = VectorPathStyle{
            .stroke = stucanvas::svgx::SvgXColor{56, 224, 255, 255},
            .strokeWidth = 4.0,
        },
    });
    const auto* vecAssetPtr = &protoVec.asset();
    const Vector styledVec = protoVec.withVectorArt(99U);
    assert(&styledVec.asset() == vecAssetPtr);

    // 2. Build ArtStore with dedicated VectorArtNodes showcasing new 3D rasterization modes
    ArtStore art;
    const auto matcapId = art.addVectorArt(VectorArtNode{
        .primaryColor = {0.22F, 0.62F, 0.98F, 1.0F},
        .secondaryColor = {0.06F, 0.14F, 0.30F, 1.0F},
        .accentColor = {0.82F, 0.96F, 1.0F, 1.0F},
        .shadingMode = VectorShadingMode::MatCap,
        .contourLines = true,
        .contourSpacingMeters = 0.18F,
        .contourLineWidthPx = 1.35F,
    });
    const auto blueprintId = art.addVectorArt(VectorArtNode{
        .primaryColor = {0.08F, 0.24F, 0.54F, 1.0F},
        .secondaryColor = {0.04F, 0.12F, 0.28F, 1.0F},
        .accentColor = {0.42F, 0.88F, 1.0F, 1.0F},
        .shadingMode = VectorShadingMode::Blueprint,
        .fresnelStrength = 0.85F,
        .wireframeOverlay = true,
    });
    const auto toonVolId = art.addVectorArt(VectorArtNode{
        .primaryColor = {0.98F, 0.42F, 0.28F, 1.0F},
        .secondaryColor = {0.45F, 0.10F, 0.24F, 1.0F},
        .accentColor = {1.0F, 0.88F, 0.50F, 1.0F},
        .shadingMode = VectorShadingMode::Toon,
        .fresnelStrength = 0.55F,
        .fresnelPower = 2.5F,
    });
    const auto vertColorId = art.addVectorArt(VectorArtNode{
        .primaryColor = {1.0F, 1.0F, 1.0F, 1.0F},
        .colorMode = VectorColorMode::VertexColor,
        .shadingMode = VectorShadingMode::Lit,
        .specularStrength = 0.55F,
        .shininess = 48.0F,
    });
    const auto curveArtId = art.addVectorArt(VectorArtNode{
        .primaryColor = {0.98F, 0.78F, 0.22F, 1.0F},
        .secondaryColor = {0.96F, 0.32F, 0.62F, 1.0F},
        .colorMode = VectorColorMode::LinearGradientU,
        .strokeWidthPx = 3.2F,
        .glowIntensity = 0.75F,
        .enableLighting = false,
    });
    const auto ptsArtId = art.addVectorArt(VectorArtNode{
        .primaryColor = {0.45F, 0.96F, 0.72F, 1.0F},
        .secondaryColor = {0.25F, 0.65F, 1.0F, 1.0F},
        .colorMode = VectorColorMode::LinearGradientU,
        .pointShape = VectorPointShape::Ring,
        .strokeWidthPx = 5.0F,
        .glowIntensity = 0.65F,
        .enableLighting = false,
    });

    // 3. Build 3D Geometry: Mesh3d (MatCap+Contours), Brep3d (Blueprint), Volume3d (Toon), Mesh3d (VertexColor), Polyline3d, PointCloud3d, Vector
    const Mesh3d matcapSphere = Mesh3d::icosphere(0.78, 3)
        .translate({.x = -2.05, .y = 0.25, .z = 0.0})
        .withVectorArt(matcapId);

    const Brep3d blueprintCad = Brep3d::box({.x = 1.15, .y = 1.15, .z = 1.15}, true)
        .fillet(0.16)
        .rotate({.x = 18.0, .y = 32.0})
        .translate({.x = -0.65, .y = 0.25, .z = 0.0})
        .withVectorArt(blueprintId);

    const Volume3d toonVolume = Volume3d::sphere({.x = 0.75, .y = 0.25, .z = 0.0}, 0.68, 0.06)
        .withVectorArt(toonVolId);

    Mesh3d coloredTorus = Mesh3d::torus(0.55, 0.22, 36);
    {
        const auto pos = coloredTorus.positions();
        const std::size_t vCount = pos.size() / 3U;
        std::vector<float> rgba(vCount * 4U, 1.0F);
        for (std::size_t i = 0; i < vCount; ++i) {
            const double angle = std::atan2(pos[i * 3U + 2U], pos[i * 3U + 0U]);
            const double t = (angle + 3.14159265358979323846) / (2.0 * 3.14159265358979323846);
            rgba[i * 4U + 0U] = static_cast<float>(0.5 + 0.5 * std::cos(6.28318 * (t + 0.0)));
            rgba[i * 4U + 1U] = static_cast<float>(0.5 + 0.5 * std::cos(6.28318 * (t + 0.33)));
            rgba[i * 4U + 2U] = static_cast<float>(0.5 + 0.5 * std::cos(6.28318 * (t + 0.67)));
            rgba[i * 4U + 3U] = 1.0F;
        }
        coloredTorus = std::move(coloredTorus)
            .withVertexColors(std::move(rgba))
            .rotate({.x = 52.0, .y = -24.0})
            .translate({.x = 2.15, .y = 0.25, .z = 0.0})
            .withVectorArt(vertColorId);
    }

    std::vector<Point3d> helixPts;
    helixPts.reserve(96);
    for (int i = 0; i < 96; ++i) {
        const double t = static_cast<double>(i) / 95.0;
        const double a = t * 4.0 * 3.14159265358979323846;
        helixPts.push_back({-2.7 + t * 5.4, 1.15 + 0.22 * std::sin(a), -0.45 + 0.28 * std::cos(a)});
    }
    const Polyline3d helix = Polyline3d::fromPoints(helixPts).withVectorArt(curveArtId);

    std::vector<Point3d> orbitPts;
    orbitPts.reserve(28);
    for (int i = 0; i < 28; ++i) {
        const double a = (static_cast<double>(i) / 28.0) * 2.0 * 3.14159265358979323846;
        orbitPts.push_back({std::cos(a) * 2.9, -0.75 + 0.15 * std::sin(a * 2.0), std::sin(a) * 0.9});
    }
    const PointCloud3d orbitCloud = PointCloud3d::fromPoints(orbitPts).withVectorArt(ptsArtId);

    GraphicsHub hub({.enableValidation = true});
    const auto img = hub.cmdDraw(DrawRequest{
        .width = 1280,
        .height = 720,
        .art = &art,
        .items = {
            {.geometry = matcapSphere},
            {.geometry = blueprintCad},
            {.geometry = toonVolume},
            {.geometry = coloredTorus},
            {.geometry = helix},
            {.geometry = orbitCloud},
            {.geometry = protoVec},
        },
        .camera = {
            .eyePositionMeters = {0.0, 1.35, 5.4},
            .targetPositionMeters = {0.0, 0.10, 0.0},
            .upDirection = {0.0, 1.0, 0.0},
            .verticalFovDegrees = 38.0,
        },
        .vectorLights = {
            {.kind = VectorLightKind::Directional, .direction = {0.55, 0.75, 0.45}, .color = {1.0F, 0.97F, 0.92F}, .intensity = 1.15F},
            {.kind = VectorLightKind::Point, .position = {-2.2, 2.0, 2.5}, .color = {0.45F, 0.72F, 1.0F}, .intensity = 1.4F, .range = 12.0F},
        },
        .clearColor = {0.035F, 0.048F, 0.075F, 1.0F},
    });
    const auto rgba = hub.readbackRgba(img);
    assert(rgba.size() == 1280U * 720U * 4U);
    std::size_t brightPixels = 0;
    for (std::size_t i = 0; i < rgba.size(); i += 4U) {
        if (rgba[i] > 40 || rgba[i + 1] > 40 || rgba[i + 2] > 40) ++brightPixels;
    }
    assert(brightPixels > 50000U);
    hub.exportPng(img, "output/vector_3d_showcase.png");
    std::cout << "[PASS] Vector unified 3D Vulkan+Slang rasterizer showcase -> output/vector_3d_showcase.png\n";
}

void testVectorFieldsAnimationsAndShaders() {
    using namespace stucanvas::modeling;
    using namespace stucanvas::art;
    using namespace stucanvas::graphics;

    // 1. Verify bidirectional ArtStore <-> Vector binding
    ArtStore art;
    const auto holoArt = VectorArtNode{
        .primaryColor = {0.15F, 0.82F, 1.0F, 0.85F},
        .secondaryColor = {0.06F, 0.25F, 0.55F, 0.85F},
        .accentColor = {0.72F, 0.98F, 1.0F, 1.0F},
        .shadingMode = VectorShadingMode::Hologram,
        .fresnelStrength = 0.95F,
        .gridScale = 6.0F,
    };
    const auto holoId = art.addVectorArt(holoArt);
    const Vector holoSphere = Mesh3d::icosphere(0.68, 3)
        .toVector()
        .translate({.x = -2.2, .y = 0.65, .z = -0.35})
        .bindVectorArt(art, holoId);
    assert(holoSphere.geometryId() != 0U);
    assert(art.boundMaterialForGeometry(holoSphere.geometryId()) == holoId);
    const auto boundIds = art.boundGeometriesForArt(holoId);
    assert(std::find(boundIds.begin(), boundIds.end(), holoSphere.geometryId()) != boundIds.end());
    assert(art.updateVectorArt(holoId, holoArt.emissive(0.18F)));

    // 2. Verify all Vector factories + FBIP style & animation chaining
    const Vector goochBrep = Vector::fromBrep(
            Brep3d::box({.x = 1.05, .y = 1.05, .z = 1.05}, true).fillet(0.14))
        .rotate({.x = 16.0, .y = 28.0})
        .placeAt({.x = -0.75, .y = 0.65, .z = -0.35})
        .withVectorArt(VectorArtNode{}
            .primary({0.96F, 0.56F, 0.28F, 1.0F})
            .secondary({0.18F, 0.34F, 0.68F, 1.0F})
            .accent({1.0F, 0.98F, 0.92F, 1.0F})
            .shading(VectorShadingMode::Gooch)
            .fresnel(0.45F, 2.5F));

    const Vector metalVol = Vector::fromVolume(
            Volume3d::sphere({}, 0.62, 0.06))
        .placeAt({.x = 0.75, .y = 0.65, .z = -0.35})
        .withVectorArt(VectorArtNode{}
            .primary({0.88F, 0.92F, 0.98F, 1.0F})
            .secondary({0.14F, 0.20F, 0.32F, 1.0F})
            .accent({0.95F, 0.98F, 1.0F, 1.0F})
            .colorModeOf(VectorColorMode::Heatmap)
            .shading(VectorShadingMode::Metallic));

    const Vector sketchTorus = Vector::fromMesh(Mesh3d::torus(0.50, 0.20, 32))
        .rotate({.x = 48.0, .y = -20.0})
        .placeAt({.x = 2.2, .y = 0.65, .z = -0.35})
        .warpWave(0.2, 0.05, 3.0)
        .withVectorArt(VectorArtNode{}
            .primary({0.96F, 0.93F, 0.86F, 1.0F})
            .secondary({0.10F, 0.12F, 0.18F, 1.0F})
            .shading(VectorShadingMode::Sketch)
            .wireframe(false, 7.0F));

    // 3. 3D Swirling Vector Field + RK4 Streamlines + Axes + Grid3d
    auto swirlField = [](Point3d p) -> Point3d {
        return {-p.z - 0.15 * p.x, 0.25 * std::sin(p.x * 1.4), p.x - 0.15 * p.z};
    };
    const Vector field = Vector::vectorField(VectorField3dDesc{
        .field = swirlField,
        .minMeters = {-1.8, -0.45, 0.45},
        .maxMeters = {1.8, 0.15, 1.95},
        .nx = 6U,
        .ny = 2U,
        .nz = 4U,
        .arrowScale = 0.24,
        .maxArrowLengthMeters = 0.36,
        .style = {
            .primaryColor = {0.16F, 0.56F, 0.98F, 1.0F},
            .secondaryColor = {0.22F, 0.92F, 0.56F, 1.0F},
            .accentColor = {0.98F, 0.38F, 0.28F, 1.0F},
            .shadingMode = VectorShadingMode::MatCap,
        },
    });
    const Vector streams = Vector::streamlines(VectorStreamlineDesc{
        .field = swirlField,
        .seedsMeters = {{1.2, -0.1, 1.1}, {-1.1, -0.1, 1.2}, {0.4, 0.05, 1.7}},
        .steps = 48U,
        .stepSizeMeters = 0.07,
        .bidirectional = true,
        .style = {
            .primaryColor = {0.35F, 0.94F, 1.0F, 1.0F},
            .secondaryColor = {0.96F, 0.45F, 0.92F, 1.0F},
            .colorMode = VectorColorMode::LinearGradientU,
            .strokeWidthPx = 2.8F,
            .glowIntensity = 0.85F,
            .enableLighting = false,
        },
    }).travelPulse(0.45, 0.20F, 1.6F);

    const Vector refGrid = Vector::grid3d(VectorGrid3dDesc{
        .centerMeters = {0.0, -0.65, 0.5},
        .sizeXMeters = 6.4,
        .sizeZMeters = 4.0,
        .divisionsX = 16U,
        .divisionsZ = 10U,
    });
    const Vector coordAxes = Vector::axes(VectorAxesDesc{
        .originMeters = {-2.85, -0.62, 1.85},
        .lengthMeters = 0.72,
        .shaftRadiusMeters = 0.018,
        .headRadiusMeters = 0.05,
        .headLengthMeters = 0.14,
    });

    // Verify stateless FBIP animations preserve original & produce valid transforms
    const Vector animCopy = holoSphere
        .growFromCenter(0.85)
        .pulseGlow(0.5)
        .animateArtTo(VectorArtNode{}.shading(VectorShadingMode::XRay), 0.3);
    assert(animCopy.art().inlineVectorArt.has_value());
    assert(!holoSphere.art().inlineVectorArt.has_value());

    GraphicsHub hub({.enableValidation = true});
    const auto img = hub.cmdDraw(DrawRequest{
        .width = 1280,
        .height = 720,
        .art = &art,
        .items = {
            {.geometry = refGrid},
            {.geometry = coordAxes},
            {.geometry = field},
            {.geometry = streams},
            {.geometry = holoSphere},
            {.geometry = goochBrep},
            {.geometry = metalVol},
            {.geometry = sketchTorus},
        },
        .camera = {
            .eyePositionMeters = {0.0, 2.25, 5.65},
            .targetPositionMeters = {0.0, 0.15, 0.35},
            .upDirection = {0.0, 1.0, 0.0},
            .verticalFovDegrees = 40.0,
        },
        .vectorLights = {
            {.kind = VectorLightKind::Directional, .direction = {0.5, 0.8, 0.45}, .color = {1.0F, 0.98F, 0.94F}, .intensity = 1.2F},
            {.kind = VectorLightKind::Point, .position = {-2.5, 2.2, 2.8}, .color = {0.42F, 0.75F, 1.0F}, .intensity = 1.3F, .range = 14.0F},
        },
        .clearColor = {0.032F, 0.044F, 0.072F, 1.0F},
    });
    const auto rgba = hub.readbackRgba(img);
    assert(rgba.size() == 1280U * 720U * 4U);
    std::size_t nonBg = 0;
    for (std::size_t i = 0; i < rgba.size(); i += 4U) {
        if (rgba[i] > 35 || rgba[i + 1] > 35 || rgba[i + 2] > 35) ++nonBg;
    }
    assert(nonBg > 80000U);
    hub.exportPng(img, "output/vector_fields_and_shaders.png");
    art.unbindGeometry(holoSphere.geometryId());
    assert(art.boundGeometriesForArt(holoId).empty());
    std::cout << "[PASS] Vector bidirectional art, 3D fields/streamlines, FBIP animations & shaders -> output/vector_fields_and_shaders.png\n";
}

void testVortexBidirectionalArtBinding() {
    using namespace stucanvas::modeling;
    using namespace stucanvas::art;

    ArtStore art;
    const auto gold = OpenPbrMaterialNode{}
        .withBaseColor({0.95F, 0.78F, 0.35F, 1.0F})
        .withMetallic(1.0F)
        .withRoughness(0.20F);
    const auto glass = OpenPbrMaterialNode{}
        .withBaseColor({0.85F, 0.96F, 1.0F, 1.0F})
        .withMetallic(0.0F)
        .withTransmission(0.95F)
        .withRoughness(0.04F);
    const auto pbrId = art.addOpenPbrMaterial(gold);

    const auto celA = AnimeMaterialNode{}.withBaseColor({0.95F, 0.40F, 0.45F}).withRim({1.0F, 0.9F, 0.8F}, 0.8F);
    const auto celB = AnimeMaterialNode{}.withBaseColor({0.25F, 0.65F, 0.98F}).withOpacity(0.75F);
    const auto animeId = art.addAnimeMaterial(celA);

    const auto volA = VolumeMaterialNode{}.withDensity(1.5F).withEmission({1.0F, 0.5F, 0.1F}, 2.0F);
    const auto volB = VolumeMaterialNode{}.withDensity(3.5F).withBlackbody(1.2F, 3200.0F);
    const auto volId = art.addVolumeMaterial(volA);

    // Bidirectional bindings on Mesh3d, Brep3d, Volume3d
    const Mesh3d m = Mesh3d::sphere(0.5).bindMaterial(art, pbrId);
    const Brep3d b = Brep3d::box({.x = 1.0, .y = 1.0, .z = 1.0}).bindMaterial(art, animeId);
    const Volume3d v = Volume3d::sphere({}, 0.5, 0.1).bindMaterial(art, volId);

    assert(m.geometryId() != 0U && b.geometryId() != 0U && v.geometryId() != 0U);
    assert(art.boundMaterialForGeometry(m.geometryId()) == pbrId);
    assert(art.boundMaterialForGeometry(b.geometryId()) == animeId);
    assert(art.boundMaterialForGeometry(v.geometryId()) == volId);
    assert(art.boundGeometriesForArt(pbrId).size() == 1U && art.boundGeometriesForArt(pbrId)[0] == m.geometryId());
    assert(art.boundGeometriesForArt(animeId).size() == 1U && art.boundGeometriesForArt(animeId)[0] == b.geometryId());
    assert(art.boundGeometriesForArt(volId).size() == 1U && art.boundGeometriesForArt(volId)[0] == v.geometryId());

    // Live updates on ArtStore + FBIP lerpTo
    const auto midPbr = gold.lerpTo(glass, 0.5F);
    assert(approx(midPbr.metallic, 0.5, 1e-4) && approx(midPbr.roughness, 0.12, 1e-4));
    assert(art.updateOpenPbrMaterial(pbrId, midPbr));
    assert(approx(art.findOpenPbrMaterial(pbrId)->metallic, 0.5, 1e-4));

    const auto midCel = celA.lerpTo(celB, 0.5F);
    assert(art.updateAnimeMaterial(animeId, midCel));
    assert(approx(art.findAnimeMaterial(animeId)->opacity, 0.875, 1e-4));

    const auto midVol = volA.lerpTo(volB, 0.5F);
    assert(art.updateVolumeMaterial(volId, midVol));
    assert(approx(art.findVolumeMaterial(volId)->densityPerMeter, 2.5, 1e-4));

    // Stateless FBIP inline Vortex material override does not mutate ArtStore or prototype
    const Mesh3d mInline = m.withOpenPbr(gold.withRoughness(0.05F));
    assert(mInline.art().inlineOpenPbr.has_value());
    assert(approx(mInline.art().inlineOpenPbr->roughness, 0.05, 1e-4));
    assert(!m.art().inlineOpenPbr.has_value());

    const Brep3d bInline = b.withAnimeMaterial(celB);
    assert(bInline.art().inlineAnime.has_value() && !b.art().inlineAnime.has_value());

    const Volume3d vInline = v.withVolumeMaterial(volB);
    assert(vInline.art().inlineVolume.has_value() && !v.art().inlineVolume.has_value());

    art.unbindGeometry(m.geometryId());
    assert(art.boundGeometriesForArt(pbrId).empty());
    std::cout << "[PASS] Vortex bidirectional ArtStore binding & FBIP OpenPBR/Anime/Volume material APIs\n";
}

void testRenderObjectResourceArtBindingDraw() {
    using namespace stucanvas::modeling;
    using namespace stucanvas::art;
    using namespace stucanvas::graphics;

    // Build stateless Resource-Art-Binding RenderObjects with zero ArtStore mutation
    const auto styleA = VectorArtNode{}.primary({0.18F, 0.72F, 1.0F, 1.0F}).shading(VectorShadingMode::MatCap);
    const auto styleB = VectorArtNode{}.primary({0.98F, 0.45F, 0.28F, 1.0F}).shading(VectorShadingMode::Gooch);

    const RenderObject proto = RenderObject::make(Mesh3d::icosphere(0.65, 3), styleA);
    const RenderObject animated = proto
        .deformWave(0.25, 0.06, 3.0)
        .animateArtTo(styleB, 0.5)
        .animateTransform(0.5, {-1.1, 0.0, 0.0}, {0.0, 40.0, 0.0})
        .pulseEmissive(0.5, 0.0F, 0.35F);

    // Original prototype remains completely untouched (pure FBIP, zero global state)
    assert(proto.modelMatrix().isIdentity());
    assert(!animated.modelMatrix().isIdentity());

    const RenderObject cadObj = Brep3d::box({.x = 0.9, .y = 0.9, .z = 0.9}, true)
        .fillet(0.12)
        .withVectorArt(VectorArtNode{}.primary({0.12F, 0.32F, 0.65F, 1.0F}).accent({0.45F, 0.92F, 1.0F, 1.0F}).shading(VectorShadingMode::Blueprint).wireframe(true))
        .toRenderObject()
        .translate({.x = 1.1, .y = 0.0, .z = 0.0})
        .rotate({.x = 18.0, .y = 30.0});

    // Submit RenderObjects directly to GraphicsHub::cmdDraw via DrawRequest.objects (no ArtStore needed!)
    GraphicsHub hub({.enableValidation = true});
    const auto img = hub.cmdDraw(DrawRequest{
        .width = 640,
        .height = 360,
        .objects = {animated, cadObj},
        .camera = {
            .eyePositionMeters = {0.0, 1.1, 4.0},
            .targetPositionMeters = {0.0, 0.0, 0.0},
            .upDirection = {0.0, 1.0, 0.0},
            .verticalFovDegrees = 42.0,
        },
        .clearColor = {0.03F, 0.04F, 0.07F, 1.0F},
    });
    const auto rgba = hub.readbackRgba(img);
    assert(rgba.size() == 640U * 360U * 4U);
    std::size_t litPixels = 0;
    for (std::size_t i = 0; i < rgba.size(); i += 4U) {
        if (rgba[i] > 40 || rgba[i + 1] > 40 || rgba[i + 2] > 40) ++litPixels;
    }
    assert(litPixels > 12000U);
    std::cout << "[PASS] RenderObject (Resource-Art-Binding) stateless FBIP animation/deform -> cmdDraw\n";
}

void testVector3dChartsShowcase() {
    using namespace stucanvas::modeling;
    using namespace stucanvas::art;
    using namespace stucanvas::graphics;

    // 1. Top-Left: 3D Sinc Surface Plot (Turbo + Contours + Coordinate Box)
    const Vector surf = Vector::surfacePlot3d(VectorSurfacePlot3dDesc{
        .heightFn = [](double x, double z) {
            const double r = std::sqrt(x * x + z * z) * 3.1;
            return (r < 1e-4) ? 1.0 : std::sin(r) / r;
        },
        .minXMeters = -1.25, .maxXMeters = 1.25,
        .minZMeters = -1.25, .maxZMeters = 1.25,
        .nx = 44U, .nz = 44U,
        .heightScaleMeters = 1.15,
        .colormap = VectorColormap::Turbo,
        .showContours = true,
        .contourSpacingMeters = 0.20F,
    }).translate({.x = -3.1, .y = 1.05, .z = -0.9});
    const Vector surfBox = Vector::coordinateBox3d(VectorCoordinateBox3dDesc{
        .bounds = surf.bounds(),
        .divisionsX = 5U, .divisionsY = 4U, .divisionsZ = 5U,
        .showAxes = true,
    });

    // 2. Top-Center: 3D Clustered Bar Chart (4x4 Matrix, Plasma)
    const Vector bars = Vector::barChart3d(VectorBarChart3dDesc{
        .values = {
            {0.35, 0.72, 1.15, 0.65},
            {0.68, 1.38, 0.92, 1.10},
            {1.12, 0.85, 1.55, 0.78},
            {0.52, 1.05, 0.74, 1.30},
        },
        .originMeters = {0.0, 0.75, -0.9},
        .barWidthMeters = 0.30,
        .barDepthMeters = 0.30,
        .gapMeters = 0.12,
        .heightScaleMeters = 0.90,
        .colormap = VectorColormap::Plasma,
        .showBaseGrid = true,
    });

    // 3. Top-Right: 3D Exploded Donut / Pie Chart (MatCap)
    const Vector donut = Vector::pieChart3d(VectorPieChart3dDesc{
        .slices = {
            {.value = 34.0, .color = {0.18F, 0.68F, 0.98F, 1.0F}},
            {.value = 22.0, .color = {0.98F, 0.38F, 0.42F, 1.0F}, .explodeOffsetMeters = 0.16},
            {.value = 18.0, .color = {0.22F, 0.88F, 0.56F, 1.0F}},
            {.value = 15.0, .color = {0.98F, 0.76F, 0.20F, 1.0F}},
            {.value = 11.0, .color = {0.70F, 0.42F, 0.98F, 1.0F}},
        },
        .centerMeters = {0.0, 0.0, 0.0},
        .outerRadiusMeters = 1.05,
        .innerRadiusMeters = 0.42,
        .thicknessMeters = 0.32,
    }).rotate({.x = 28.0, .y = 18.0}).translate({.x = 3.1, .y = 1.15, .z = -0.9});

    // 4. Bottom-Left: 3D Force-Directed Network Graph
    std::vector<VectorGraphNode3d> gNodes;
    for (int i = 0; i < 14; ++i) {
        gNodes.push_back(VectorGraphNode3d{
            .value = static_cast<double>(i) / 13.0,
            .radiusMeters = (i % 4 == 0) ? 0.11 : 0.075,
        });
    }
    const Vector net = Vector::graph3d(VectorGraph3dDesc{
        .nodes = std::move(gNodes),
        .edges = {
            {.from = 0, .to = 1, .directed = true}, {.from = 0, .to = 2}, {.from = 0, .to = 3},
            {.from = 1, .to = 4, .directed = true}, {.from = 1, .to = 5}, {.from = 2, .to = 6},
            {.from = 3, .to = 7}, {.from = 4, .to = 8, .directed = true}, {.from = 5, .to = 8},
            {.from = 6, .to = 9}, {.from = 7, .to = 10}, {.from = 8, .to = 11, .directed = true},
            {.from = 9, .to = 12}, {.from = 10, .to = 13}, {.from = 11, .to = 12}, {.from = 12, .to = 13},
            {.from = 4, .to = 9}, {.from = 5, .to = 10},
        },
        .centerMeters = {-3.1, -1.05, 0.95},
        .layoutRadiusMeters = 1.05,
        .layoutIterations = 50U,
        .edgeStrokeWidthPx = 2.2,
        .colormap = VectorColormap::Plasma,
    });

    // 5. Bottom-Center: 3D Waterfall / Ribbon Spectrum Plot (Viridis)
    std::vector<std::vector<double>> ribbons(5, std::vector<double>(28, 0.0));
    for (std::size_t s = 0; s < 5U; ++s) {
        for (std::size_t i = 0; i < 28U; ++i) {
            const double x = static_cast<double>(i) / 27.0;
            const double peak1 = std::exp(-std::pow((x - (0.28 + 0.06 * static_cast<double>(s))) * 7.5, 2.0));
            const double peak2 = 0.72 * std::exp(-std::pow((x - (0.72 - 0.04 * static_cast<double>(s))) * 9.0, 2.0));
            ribbons[s][i] = 0.08 + peak1 + peak2;
        }
    }
    const Vector ribbon = Vector::ribbonPlot3d(VectorRibbonPlot3dDesc{
        .series = std::move(ribbons),
        .originMeters = {0.0, -1.45, 0.95},
        .widthXMeters = 2.35,
        .seriesSpacingZMeters = 0.34,
        .ribbonThicknessZMeters = 0.11,
        .heightScaleMeters = 1.05,
        .colormap = VectorColormap::Viridis,
        .showBaseGrid = true,
    });

    // 6. Bottom-Right: 3D Clustered Scatter Plot + Drop Lines + Bounding Box
    std::vector<Point3d> scPts;
    std::vector<double> scVals;
    for (int i = 0; i < 42; ++i) {
        const double t = static_cast<double>(i) / 41.0;
        const double a = t * 5.0 * 3.14159265358979323846;
        const double r = 0.25 + 0.82 * t;
        const double y = 0.15 + 1.10 * (0.5 + 0.5 * std::sin(a * 0.7 + t * 3.0));
        scPts.push_back({3.1 + r * std::cos(a), -1.45 + y, 0.95 + r * std::sin(a)});
        scVals.push_back(y);
    }
    const Vector scatter = Vector::scatterPlot3d(VectorScatterPlot3dDesc{
        .pointsMeters = std::move(scPts),
        .values = std::move(scVals),
        .sphereRadiusMeters = 0.062,
        .useSpheres = true,
        .showDropLines = true,
        .basePlaneYMeters = -1.45,
        .colormap = VectorColormap::Turbo,
    });
    const Vector scBox = Vector::boundingBox(VectorBoundingBoxDesc{
        .bounds = scatter.bounds(),
        .strokeWidthPx = 1.5,
        .showCornerNodes = true,
    });

    GraphicsHub hub({.enableValidation = true});
    const auto img = hub.cmdDraw(DrawRequest{
        .width = 1920,
        .height = 1080,
        .objects = {
            surf.toRenderObject(),
            surfBox.toRenderObject(),
            bars.toRenderObject(),
            donut.toRenderObject(),
            net.toRenderObject(),
            ribbon.toRenderObject(),
            scatter.toRenderObject(),
            scBox.toRenderObject(),
        },
        .camera = {
            .eyePositionMeters = {0.0, 2.85, 8.6},
            .targetPositionMeters = {0.0, -0.05, 0.0},
            .upDirection = {0.0, 1.0, 0.0},
            .verticalFovDegrees = 40.0,
        },
        .vectorLights = {
            {.kind = VectorLightKind::Directional, .direction = {0.45, 0.82, 0.40}, .color = {1.0F, 0.98F, 0.95F}, .intensity = 1.15F},
            {.kind = VectorLightKind::Point, .position = {-3.5, 3.5, 4.0}, .color = {0.48F, 0.78F, 1.0F}, .intensity = 1.25F, .range = 18.0F},
        },
        .clearColor = {0.030F, 0.042F, 0.068F, 1.0F},
    });
    const auto rgba = hub.readbackRgba(img);
    assert(rgba.size() == 1920U * 1080U * 4U);
    std::size_t lit = 0;
    for (std::size_t i = 0; i < rgba.size(); i += 4U) {
        if (rgba[i] > 35 || rgba[i + 1] > 35 || rgba[i + 2] > 35) ++lit;
    }
    assert(lit > 180000U);
    hub.exportPng(img, "output/vector_3d_charts_showcase.png");
    std::cout << "[PASS] Vector 3D Charts & Scientific Viz Showcase (1920x1080) -> output/vector_3d_charts_showcase.png\n";
}

void testIntervalPointCloudToSvgXShadowVector() {
    using namespace stucanvas::modeling;
    using namespace stucanvas::art;
    using namespace stucanvas::graphics;

    // 1. 2D Interval-Arithmetic Implicit Plot with its own FBIP Art
    const PointCloud2d cloud2 = PointCloud2d::fromImplicit(
        [](const PlotInterval& x, const PlotInterval& y) {
            return x * x + y * y - PlotInterval(1.0);
        },
        Rectangle2d{{-1.4, -1.4}, {1.4, 1.4}}, 40)
        .withPointColor({0.22F, 0.88F, 1.0F, 1.0F})
        .withPointSize(4.5F)
        .withPointShape(VectorPointShape::Diamond)
        .withGlow(0.75F);
    assert(!cloud2.empty());
    assert(cloud2.art().inlineVectorArt.has_value());
    assert(cloud2.art().inlineVectorArt->pointShape == VectorPointShape::Diamond);

    // 2. 3D Interval-Arithmetic Implicit Plot with its own FBIP Art
    const PointCloud3d cloud3 = PointCloud3d::fromImplicit(
        [](const PlotInterval& x, const PlotInterval& y, const PlotInterval& z) {
            return x * x + y * y + z * z - PlotInterval(0.8);
        },
        Point3d{-1.1, -1.1, -1.1}, Point3d{1.1, 1.1, 1.1}, 12)
        .withPointColor({0.98F, 0.45F, 0.72F, 1.0F})
        .withPointSize(5.0F)
        .withPointShape(VectorPointShape::Ring)
        .withGlow(0.6F);
    assert(!cloud3.empty());
    assert(cloud3.art().inlineVectorArt.has_value());

    // 3. Build SvgX2d, Shadow Element, and Vector directly from PointCloud2d & PointCloud3d
    const SvgX2d svgFrom2 = SvgX2d::fromPointCloud(cloud2);
    const SvgX2d svgFrom3 = SvgX2d::fromPointCloud(cloud3);
    assert(svgFrom2.document().nodeCount() > 0 && svgFrom3.document().nodeCount() > 0);

    const Element shadowCard = Row(
        Element::fromPointCloud(cloud2, {.title = "2D Interval: x^2 + y^2 = 1", .widthPx = 280.0, .heightPx = 220.0}),
        Element::fromPointCloud(cloud3, {.title = "3D Interval: x^2 + y^2 + z^2 = 0.8", .widthPx = 280.0, .heightPx = 220.0})
    ).gap(16_px).padding(20_px).background("#09090B");
    const SvgX2d shadowSvg = shadowCard.toSvgX2d({.widthPx = 680.0, .heightPx = 320.0});
    assert(shadowSvg.document().nodeCount() > 5);

    const Vector vecFrom2 = Vector::fromPointCloud(cloud2, -0.4);
    const Vector vecFrom3 = Vector::fromPointCloud(cloud3);
    assert(!vecFrom2.empty() && !vecFrom3.empty());
    assert(vecFrom2.asset().pointClouds.front().style.pointShape == VectorPointShape::Diamond);
    assert(vecFrom3.asset().pointClouds.front().style.pointShape == VectorPointShape::Ring);

    // 4. Verify GPU rendering of both Shadow SvgX and Vector 3D
    GraphicsHub hub({.enableValidation = true});
    const auto shadowImg = hub.cmdDraw({.width = 680, .height = 320, .items = {{.geometry = shadowSvg}}});
    const auto vecImg = hub.cmdDraw(DrawRequest{
        .width = 640,
        .height = 360,
        .objects = {vecFrom2.toRenderObject(), vecFrom3.toRenderObject()},
        .camera = {.eyePositionMeters = {0.0, 0.8, 3.8}, .targetPositionMeters = {0.0, 0.0, 0.0}},
        .clearColor = {0.03F, 0.04F, 0.07F, 1.0F},
    });
    assert(hub.readbackRgba(shadowImg).size() == 680U * 320U * 4U);
    assert(hub.readbackRgba(vecImg).size() == 640U * 360U * 4U);
    std::cout << "[PASS] Interval-Arithmetic PointCloud2d/3d own Art -> SvgX2d / Shadow / Vector\n";
}

void testTextureCanvasBranches() {
    using stucanvas::art::TextureCanvas;
    assert(TextureCanvas{}.rgbaBytes().empty());
    const TextureCanvas base(131, 67);
    const auto original = base.rgbaBytes();
    auto edit = base;
    assert(edit.rgbaBytes().data() == base.rgbaBytes().data());

    // Cross both tile boundaries, then clip against the partial bottom-right tile.
    edit = edit.fillRect(63, 63, 70, 8, {1, 0, 0, 0.5f});
    auto expected = original;
    for (unsigned y = 63; y < 67; ++y)
        for (unsigned x = 63; x < 131; ++x)
            expected[(y * 131 + x) * 4] = 128;
    assert(edit.rgbaBytes() == expected);
    assert(edit.toRgba8Desc().rgba == expected);
    assert(base.rgbaBytes() == original);

    const auto branch = edit.setPixel(64, 64, {0, 1, 0, 1});
    const auto offset = (64 * 131 + 64) * 4;
    assert(branch.rgbaBytes()[offset + 1] == 255);
    assert(edit.rgbaBytes() == expected);
    edit = std::move(edit).setPixel(64, 64, {0, 0, 1, 1});
    assert(edit.rgbaBytes()[offset + 2] == 255);
    assert(branch.rgbaBytes()[offset + 2] == 0);
    assert(edit.fill({0, 0, 0, 1}).rgbaBytes() == original);
    assert(edit.rgbaBytes()[offset + 2] == 255);

    // Bilinear sampling must read adjacent tiles without requiring a flat readback.
    const auto edge = TextureCanvas(128, 128).setPixel(64, 64, {1, 0, 0, 1});
    assert(approx(edge.sampleBilinear(0.5f, 0.5f)[0], 0.25, 1e-6));
    std::cout << "[PASS] TextureCanvas tiled edits, branch isolation and readback\n";
}

void testProceduralModelingTexturesAndPostProcess() {
    using namespace stucanvas::modeling;
    using namespace stucanvas::art;
    using namespace stucanvas::graphics;

    // 1. Procedural Mesh3d UVs, flatShaded, beam, loftProfiles, arrays, MeshBuilder
    const Mesh3d sphere = Mesh3d::icosphere(0.85, 2).flatShaded().withSphericalUV();
    assert(!sphere.uvs().empty() && sphere.uvs().size() == (sphere.rawPositions().size() / 3U) * 2U);

    const Mesh3d strut = Mesh3d::beam({.x = -1.6, .y = -0.5, .z = 0.0}, {.x = -0.6, .y = 0.9, .z = 0.0}, 0.07, 12)
                             .withCylindricalUV();
    assert(!strut.indices().empty() && strut.uvs().size() == (strut.rawPositions().size() / 3U) * 2U);

    const Mesh3d grid = Mesh3d::box({.x = 0.28, .y = 0.28, .z = 0.28}, true)
                            .withBoxUV()
                            .arrayGrid(3U, 2U, 1U, {.x = 0.42, .y = 0.42, .z = 0.42})
                            .translate({.x = 1.25, .y = -0.1, .z = 0.0});
    assert(grid.indices().size() == Mesh3d::box({.x = 0.28, .y = 0.28, .z = 0.28}, true).indices().size() * 6U);
    assert(grid.uvs().size() == (grid.rawPositions().size() / 3U) * 2U);

    // Tapered hexagonal spire via loftProfiles
    std::vector<std::vector<Point3d>> profiles;
    for (int ring = 0; ring < 4; ++ring) {
        const double y = -0.7 + static_cast<double>(ring) * 0.55;
        const double rad = 0.48 * (1.0 - static_cast<double>(ring) * 0.22);
        std::vector<Point3d> pts;
        for (int s = 0; s < 6; ++s) {
            const double ang = static_cast<double>(s) * (6.283185307179586 / 6.0);
            pts.push_back({.x = std::cos(ang) * rad, .y = y, .z = std::sin(ang) * rad});
        }
        profiles.push_back(std::move(pts));
    }
    const Mesh3d lofted = Mesh3d::loftProfiles(profiles, true).withPlanarUV(1.0, 1.0);
    assert(!lofted.indices().empty() && lofted.uvs().size() == (lofted.rawPositions().size() / 3U) * 2U);

    MeshBuilder mb{};
    mb.addBox({.x = 0.0, .y = -0.95, .z = 0.0}, {.x = 4.6, .y = 0.14, .z = 2.6});
    mb.addBeam({.x = -1.6, .y = -0.88, .z = -0.8}, {.x = 1.6, .y = -0.88, .z = -0.8}, 0.05, 8);
    const Mesh3d baseMesh = mb.build();
    assert(!baseMesh.indices().empty() && baseMesh.uvs().size() == (baseMesh.rawPositions().size() / 3U) * 2U);

    // 2. Volume3d::fromField + valueNoise3d + fbm3d
    const double n0 = valueNoise3d({.x = 1.25, .y = 2.5, .z = 0.75});
    const double f0 = fbm3d({.x = 1.25, .y = 2.5, .z = 0.75}, 4);
    assert(n0 >= 0.0 && n0 <= 1.0);
    assert(f0 >= 0.0 && f0 <= 1.0);
    const Volume3d vol = Volume3d::fromField(
        8U, 8U, 8U,
        {.x = -1.0, .y = -1.0, .z = -1.0},
        {.x = 1.0, .y = 1.0, .z = 1.0},
        [](Point3d p) { return static_cast<float>(fbm3d({.x = p.x * 2.0, .y = p.y * 2.0, .z = p.z * 2.0}, 3)); },
        VolumeFieldKind::Fog);
    assert(vol.density().size() == 8U * 8U * 8U);

    // 3. TextureCanvas + ArtStore::addTextureCanvas
    const TextureCanvas canvas = TextureCanvas(64U, 64U)
        .fillGradientY({0.05F, 0.08F, 0.16F, 1.0F}, {0.20F, 0.45F, 0.85F, 1.0F})
        .fillRect(8.0F, 8.0F, 20.0F, 12.0F, {0.95F, 0.72F, 0.18F, 1.0F})
        .strokeRect(6.0F, 6.0F, 24.0F, 16.0F, 1.0F, {1.0F, 1.0F, 1.0F, 1.0F})
        .fillCircle(44.0F, 40.0F, 10.0F, {0.95F, 0.30F, 0.55F, 1.0F})
        .drawLine(4.0F, 58.0F, 60.0F, 4.0F, 2.0F, {0.35F, 0.95F, 0.75F, 1.0F})
        .fillNoise(0.08F, 3U, 99U, {0.0F, 0.0F, 0.0F, 0.0F}, {1.0F, 1.0F, 1.0F, 0.12F});
    const auto sampled = canvas.sampleBilinear(0.5F, 0.5F);
    assert(sampled[3] > 0.9F);
    ArtStore art{};
    const std::uint32_t texId = art.addTextureCanvas(canvas, true);
    assert(texId != 0U && art.findTexture(texId) != nullptr);

    // 4. Photographic PostProcessConfig FBIP + GraphicsHub::cmdPostProcess
    const PostProcessConfig pp = PostProcessConfig{}
        .withExposure(0.35F)
        .withTonemap(ToneMapOperator::AgX)
        .withBloom(0.55F, 0.55F, 14.0F)
        .withGlare(0.28F, 0.75F)
        .withVignette(0.32F)
        .withChromaticAberration(0.10F)
        .withFilmGrain(0.014F, 77U)
        .withColorGrade(1.08F, 1.12F, 0.06F, 0.0F);
    assert(pp.enabled && pp.tonemap == ToneMapOperator::AgX);

    GraphicsHub hub({.enableValidation = true});
    const auto rawImg = hub.cmdDraw(DrawRequest{
        .width = 768,
        .height = 432,
        .objects = {
            RenderObject::make(baseMesh, VectorArtNode{}.primary({0.14F, 0.18F, 0.26F, 1.0F}).shading(VectorShadingMode::Metallic).wireframe(true)),
            RenderObject::make(lofted, VectorArtNode{}.primary({0.98F, 0.65F, 0.22F, 1.0F}).emissive(0.75F).shading(VectorShadingMode::MatCap)),
            RenderObject::make(sphere.translate({.x = -1.35, .y = 0.25, .z = 0.0}), VectorArtNode{}.primary({0.25F, 0.85F, 1.0F, 1.0F}).emissive(0.55F).shading(VectorShadingMode::Hologram)),
            RenderObject::make(strut, VectorArtNode{}.primary({0.95F, 0.35F, 0.65F, 1.0F}).emissive(0.45F).shading(VectorShadingMode::Gooch)),
            RenderObject::make(grid, VectorArtNode{}.primary({0.32F, 0.92F, 0.68F, 1.0F}).emissive(0.40F).shading(VectorShadingMode::XRay)),
        },
        .camera = {
            .eyePositionMeters = {0.0, 1.35, 4.4},
            .targetPositionMeters = {0.0, -0.05, 0.0},
            .upDirection = {0.0, 1.0, 0.0},
            .verticalFovDegrees = 42.0,
        },
        .clearColor = {0.02F, 0.03F, 0.06F, 1.0F},
    });
    const auto rawRgba = hub.readbackRgba(rawImg);
    const auto gradedImg = hub.cmdPostProcess(rawImg, pp);
    const auto gradedRgba = hub.readbackRgba(gradedImg);
    assert(gradedRgba.size() == rawRgba.size());

    std::size_t diffPixels = 0;
    for (std::size_t i = 0; i < rawRgba.size(); i += 4U) {
        if (std::abs(static_cast<int>(rawRgba[i]) - static_cast<int>(gradedRgba[i])) > 4 ||
            std::abs(static_cast<int>(rawRgba[i + 1]) - static_cast<int>(gradedRgba[i + 1])) > 4 ||
            std::abs(static_cast<int>(rawRgba[i + 2]) - static_cast<int>(gradedRgba[i + 2])) > 4) {
            ++diffPixels;
        }
    }
    assert(diffPixels > 10000U);
    hub.exportPng(gradedImg, "output/postprocess_showcase.png");
    std::cout << "[PASS] Procedural Modeling (UV/Beam/Loft/Array/MeshBuilder/Noise/Volume) + TextureCanvas + Photographic PostProcess\n";
}

void testDecoupledFbipPhysicsAndCrossProcessCache() {
    using namespace stucanvas::modeling;
    using namespace stucanvas::storm;

    // 1. Default cache directory lives under hidden ~/.StuCanvas/cache/storm
    const std::string defDir = defaultPhysicsCacheDir();
    assert(defDir.find(".StuCanvas/cache/storm") != std::string::npos);

    // Use a dedicated isolated subdirectory inside ~/.StuCanvas/cache/storm for deterministic cache assertions
    const std::string testCacheDir = defDir + "/_unit_test_fbip";
    clearPhysicsCache(testCacheDir);

    const PhysicsCachePolicy policy{
        .enabled = true,
        .cacheDirectory = testCacheDir,
        .maxCacheBytes = 64ULL * 1024ULL * 1024ULL,
        .maxAgeDays = 14U,
        .zstdCompressionLevel = 3,
        .autoPruneOnWrite = true,
    };

    // 2. Decoupled Modeling -> Physics Bridge + FBIP CoW Prototype Branching (3D Jolt)
    const Mesh3d floorMesh = Mesh3d::box({.x = 8.0, .y = 0.5, .z = 8.0}, true);
    const Mesh3d ballMesh = Mesh3d::icosphere(0.45, 2);

    const PhysicsScene3D proto3d = PhysicsScene3D{}
        .withGravity({0.0, -9.81, 0.0})
        .withFixedTimeStep(1.0 / 60.0)
        .withCache(policy)
        .addBody("floor", makeRigidBodyFromMesh(floorMesh, BodyMotionType::Static, Shape3DKind::TriangleMesh))
        .addBody("ball", makeRigidBodyFromMesh(ballMesh, BodyMotionType::Dynamic, Shape3DKind::ConvexHull, {0.0, 3.5, 0.0}, 1.0, 0.5, 0.3));

    const PhysicsScene3D branched3d = proto3d.applyImpulseAt(5U, "ball", {3.0, 0.0, 0.0});
    assert(proto3d.contentHashHex(40U) != branched3d.contentHashHex(40U));

    // First simulate: cache miss -> writes Zstd-compressed .scpc blob
    const PhysicsTrajectory3D traj3dA = branched3d.simulate(40U);
    assert(!traj3dA.fromDiskCache);
    assert(traj3dA.frameCount() == 40U);
    const BodyState3D* ballEndA = traj3dA.findBody(39U, "ball");
    assert(ballEndA != nullptr && ballEndA->position[1] < 3.0 && ballEndA->position[0] > 0.2);

    // Bridge back to Mesh3d via FBIP applyBodyState
    const Mesh3d movedBall = applyBodyState(ballMesh, *ballEndA);
    assert(movedBall.center().x > 0.2);

    // Second simulate (simulates fresh process reading ~/.StuCanvas/cache/storm): zero-solver cache hit!
    const PhysicsTrajectory3D traj3dB = branched3d.simulate(40U);
    assert(traj3dB.fromDiskCache);
    const BodyState3D* ballEndB = traj3dB.findBody(39U, "ball");
    assert(ballEndB != nullptr);
    assert(approx(ballEndA->position[0], ballEndB->position[0], 1e-12));
    assert(approx(ballEndA->position[1], ballEndB->position[1], 1e-12));

    // 3. 2D Box2D FBIP Scene + Disk Cache Hit
    const PhysicsScene2D scene2d = PhysicsScene2D{}
        .withGravity({0.0, -9.81})
        .withCache(policy)
        .addBody("ground", {.motionType = BodyMotionType::Static, .shape = {.kind = Shape2DKind::Box, .halfWidth = 5.0, .halfHeight = 0.5}})
        .addBody("disk", {.motionType = BodyMotionType::Dynamic, .shape = {.kind = Shape2DKind::Circle, .radius = 0.4}, .position = {0.0, 3.0}});
    const PhysicsTrajectory2D traj2dA = scene2d.simulate(30U);
    const PhysicsTrajectory2D traj2dB = scene2d.simulate(30U);
    assert(!traj2dA.fromDiskCache && traj2dB.fromDiskCache);
    assert(approx(traj2dA.findBody(29U, "disk")->position[1], traj2dB.findBody(29U, "disk")->position[1], 1e-12));

    // 4. 3D Fluid (NVIDIA Flow 2) FBIP Scene + Zstd Disk Cache Hit + Volume3d Bridge
    const FluidScene3D fluidScene = FluidScene3D{}
        .withCellSize(0.08)
        .withCombustion(true)
        .withCache(policy)
        .addSphereEmitter("burner", {.position = {0.0, 0.2, 0.0}, .radius = 0.25, .velocity = {0.0, 1.4, 0.0}, .temperature = 1.0, .fuel = 0.9, .smoke = 0.7});
    const FluidTrajectory3D fluidA = fluidScene.simulate(6U, 1.0 / 60.0, 32U, 3U);
    const FluidTrajectory3D fluidB = fluidScene.simulate(6U, 1.0 / 60.0, 32U, 3U);
    assert(!fluidA.fromDiskCache && fluidB.fromDiskCache);
    assert(fluidA.frameCount() == 2U && fluidB.frameCount() == 2U);
    const Volume3d vol = volumeFromFluidGrid(fluidB.finalFrame().grid);
    assert(vol.width() == fluidB.finalFrame().grid.width);

    // 5. Cache inspection & LRU pruning
    const PhysicsCacheStats stats = inspectPhysicsCache(testCacheDir);
    assert(stats.rigid3dEntries == 1U && stats.rigid2dEntries == 1U && stats.fluid3dEntries == 1U);
    assert(stats.totalBytes > 0U);
    clearPhysicsCache(testCacheDir);
    assert(inspectPhysicsCache(testCacheDir).entryCount == 0U);
    std::cout << "[PASS] Decoupled FBIP Physics (3D/2D/Fluid) + ~/.StuCanvas Zstd Cross-Process Cache\n";
}

void testPhysicsJointsForceFieldsClothAndRaycast() {
    using namespace stucanvas::modeling;
    using namespace stucanvas::storm;

    const std::string testCacheDir = defaultPhysicsCacheDir() + "/_unit_test_ext";
    clearPhysicsCache(testCacheDir);
    const PhysicsCachePolicy policy{
        .enabled = true,
        .cacheDirectory = testCacheDir,
        .maxCacheBytes = 64ULL * 1024ULL * 1024ULL,
        .maxAgeDays = 14U,
    };

    // 1. 3D Distance/Spring + Hinge Joint in FBIP PhysicsScene3D
    const auto pendulum = PhysicsScene3D{}
        .withGravity({0.0, -9.81, 0.0})
        .withCache(policy)
        .addBody("bob", {
            .motionType = BodyMotionType::Dynamic,
            .shape = {.kind = Shape3DKind::Sphere, .radius = 0.2},
            .position = {1.0, 2.0, 0.0},
        })
        .addJoint("", "bob", {
            .kind = Joint3DKind::Distance,
            .anchorAMeters = {0.0, 2.0, 0.0},
            .anchorBMeters = {1.0, 2.0, 0.0},
            .enableLimits = true,
            .limitMin = 0.95,
            .limitMax = 1.05,
        });
    const auto pendTrajA = pendulum.simulate(45U);
    const auto pendTrajB = pendulum.simulate(45U);
    assert(!pendTrajA.fromDiskCache && pendTrajB.fromDiskCache);
    const auto* bobEnd = pendTrajB.findBody(44U, "bob");
    assert(bobEnd != nullptr);
    // Distance constraint keeps bob near radius ~1.0m from anchor (0,2,0) while swinging down
    const double dx = bobEnd->position[0] - 0.0;
    const double dy = bobEnd->position[1] - 2.0;
    const double dist = std::sqrt(dx * dx + dy * dy);
    assert(dist > 0.85 && dist < 1.20 && bobEnd->position[1] < 1.9);

    // 2. 2D Revolute Joint in FBIP PhysicsScene2D
    const auto mech2d = PhysicsScene2D{}
        .withGravity({0.0, -9.81})
        .withCache(policy)
        .addBody("pivot", {.motionType = BodyMotionType::Static, .shape = {.kind = Shape2DKind::Circle, .radius = 0.1}, .position = {0.0, 2.0}})
        .addBody("arm", {.motionType = BodyMotionType::Dynamic, .shape = {.kind = Shape2DKind::Box, .halfWidth = 0.5, .halfHeight = 0.08}, .position = {0.5, 2.0}})
        .addJoint("pivot", "arm", {.kind = Joint2DKind::Revolute, .anchorAMeters = {0.0, 2.0}});
    const auto traj2d = mech2d.simulate(30U);
    assert(traj2d.findBody(29U, "arm") != nullptr && traj2d.findBody(29U, "arm")->position[1] < 1.95);

    // 3. Cloth Simulation with Silk Preset + Pinning + Spatial Wind & Turbulence Force Fields
    const Mesh3d curtain = Mesh3d::grid(1.0, 1.0, 8, 8);
    const SoftBody3DDesc clothDesc = pinVerticesByHeight(
        applyClothPreset(makeSoftBodyFromMesh(curtain), ClothMaterialPreset::Silk),
        0.44, 0.56);
    const auto clothSim = PhysicsScene3D{}
        .withGravity({0.0, -9.81, 0.0})
        .withWind({0.0, 0.0, 1.0}, 12.0, 0.25, 0.8)
        .withTurbulenceField(1.2, 2.0)
        .withCache(policy)
        .addSoftBody("curtain", clothDesc)
        .simulate(30U);
    const auto* clothEnd = clothSim.findSoftBody(29U, "curtain");
    assert(clothEnd != nullptr && !clothEnd->vertexPositions.empty());
    double maxBottomZ = -1e9;
    for (std::size_t i = 0; i + 2U < clothEnd->vertexPositions.size(); i += 3U) {
        if (clothEnd->vertexPositions[i + 1U] < 0.0) {
            maxBottomZ = std::max(maxBottomZ, clothEnd->vertexPositions[i + 2U]);
        }
    }
    assert(maxBottomZ > 0.08); // Wind blew the lower cloth forward along +Z

    // 4. 3D Raycast Query
    PhysicsWorld3D world({.enableCache = false});
    const std::uint32_t floorId = world.addBody({
        .motionType = BodyMotionType::Static,
        .shape = {.kind = Shape3DKind::Box, .halfExtents = {4.0, 0.5, 4.0}},
        .position = {0.0, -0.5, 0.0},
    });
    const RaycastHit3D hit = world.raycast({0.0, 5.0, 0.0}, {0.0, -1.0, 0.0}, 20.0);
    assert(hit.hit && hit.bodyId == floorId);
    assert(approx(hit.positionMeters[1], 0.0, 1e-3));
    assert(hit.normal[1] > 0.99);

    clearPhysicsCache(testCacheDir);
    std::cout << "[PASS] Physics Extensions: 3D/2D Joints, Spatial Wind/Turbulence on Cloth, Silk Preset & Raycast\n";
}

void testMultiphysicsSixBackendFbipPipeline() {
    using namespace stucanvas::storm;

    const std::string testCacheDir = defaultPhysicsCacheDir() + "/_unit_test_mp6";
    clearPhysicsCache(testCacheDir);
    const PhysicsCachePolicy policy{
        .enabled = true,
        .cacheDirectory = testCacheDir,
        .maxCacheBytes = 64ULL * 1024ULL * 1024ULL,
        .maxAgeDays = 14U,
    };

    double drivenSpeed = 0.981;

    // 1. Project Chrono (RTLD_LOCAL C-ABI plugin) -> free-fall + spring-damper + Zstd cache
    if (chronoBackendAvailable()) {
        const auto chronoScene = ChronoScene3D{}
            .withGravity({0.0, -9.81, 0.0})
            .withTimeStep(0.001)
            .withCache(policy)
            .addBody("drop", {.massKg = 1.0, .positionMeters = {0.0, 2.0, 0.0}})
            .addBody("springMass", {.massKg = 1.0, .positionMeters = {1.0, 1.0, 0.0}})
            .addSpringDamper("", "springMass", {1.0, 2.0, 0.0}, {1.0, 1.0, 0.0}, 40.0, 2.0, 0.8);
        const auto cTrajA = chronoScene.simulate(100U);
        const auto cTrajB = chronoScene.simulate(100U);
        assert(!cTrajA.fromDiskCache && cTrajB.fromDiskCache);
        const auto* dropEnd = cTrajB.findBody(99U, "drop");
        assert(dropEnd != nullptr && approx(-dropEnd->velocityMps[1], 0.981, 1e-3));
        drivenSpeed = -dropEnd->velocityMps[1];
    }

    // 2. Periodic shear mode initial velocity field (8 x 16)
    constexpr std::uint32_t kNx = 8U, kNy = 16U;
    constexpr double kDx = 0.01, kDt = 0.0005, kNu = 0.02;
    std::vector<double> initUx(kNx * kNy, 0.0);
    for (std::uint32_t y = 0; y < kNy; ++y) {
        const double mode = std::sin(2.0 * 3.14159265358979323846 * (static_cast<double>(y) + 0.5) / static_cast<double>(kNy));
        for (std::uint32_t x = 0; x < kNx; ++x) {
            initUx[y * kNx + x] = drivenSpeed * mode;
        }
    }

    VelocityField2D handoffField{
        .nx = kNx, .ny = kNy, .dxMeters = kDx,
        .uxMps = initUx, .uyMps = std::vector<double>(kNx * kNy, 0.0),
    };

    // 3. OpenFOAM 2D FVM (isolated subprocess) -> Zstd cache
    if (openFoamBackendAvailable()) {
        const auto foamScene = OpenFoamScene2D{}
            .withGrid(kNx, kNy, kDx)
            .withTimeStep(kDt)
            .withViscosity(kNu)
            .withInitialField(handoffField)
            .withCache(policy);
        const auto foamA = foamScene.simulate(20U);
        const auto foamB = foamScene.simulate(20U);
        assert(!foamA.fromDiskCache && foamB.fromDiskCache);
        assert(foamB.peakSpeedMps() > 0.5 && foamB.peakSpeedMps() < drivenSpeed);
        handoffField = foamB;
    }

    // 4. OpenLB D2Q9 LBM (RTLD_LOCAL C-ABI plugin) consuming OpenFOAM field -> Zstd cache
    if (openLbBackendAvailable()) {
        const auto lbmScene = LatticeBoltzmann2D{}
            .withTimeStep(kDt)
            .withViscosity(kNu)
            .withPeriodicity(true, true)
            .withInitialField(handoffField)
            .withCache(policy);
        const auto lbmA = lbmScene.simulate(20U);
        const auto lbmB = lbmScene.simulate(20U);
        assert(!lbmA.fromDiskCache && lbmB.fromDiskCache);
        assert(lbmB.peakSpeedMps() > 0.3 && lbmB.peakSpeedMps() < handoffField.peakSpeedMps());
        handoffField = lbmB;
    }

    // 5. Jolt + IPC FBIP anti-penetration driven by CFD airflow peak speed
    SoftBody3DDesc fixedWall{};
    fixedWall.meshPositions = {0.01, -1.0, -1.0, 0.01, 1.0, -1.0, 0.01, 0.0, 1.0};
    fixedWall.meshIndices = {0, 1, 2};
    fixedWall.vertexInvMasses = {0.0, 0.0, 0.0};

    SoftBody3DDesc movingPatch{};
    movingPatch.meshPositions = {0.0, -0.1, -0.1, 0.0, 0.1, -0.1, 0.0, 0.0, 0.1};
    movingPatch.meshIndices = {0, 1, 2};

    const auto ipcTraj = PhysicsScene3D{}
        .withGravity({0.0, 0.0, 0.0})
        .withFixedTimeStep(0.005)
        .withWorkerThreads(1U)
        .withCache(policy)
        .withSoftBodyContact({.backend = SoftBodyContact::JoltIPC, .activationDistanceMeters = 0.003, .minimumGapMeters = 0.001})
        .withAirflow({1.0, 0.0, 0.0}, handoffField.peakSpeedMps())
        .addSoftBody("wall", fixedWall)
        .addSoftBody("patch", movingPatch)
        .simulate(60U);
    const auto* patchEnd = ipcTraj.findSoftBody(59U, "patch");
    assert(patchEnd != nullptr);
    double maxPatchX = -1e9;
    for (std::size_t i = 0; i < patchEnd->vertexPositions.size(); i += 3U) {
        maxPatchX = std::max(maxPatchX, patchEnd->vertexPositions[i]);
    }
    assert(maxPatchX > 0.002 && maxPatchX <= 0.0091); // IPC prevents penetration past 0.01m wall

    const auto stats = inspectPhysicsCache(testCacheDir);
    assert(stats.entryCount >= 1U);
    if (chronoBackendAvailable()) assert(stats.chrono3dEntries == 1U);
    if (openFoamBackendAvailable()) assert(stats.foam2dEntries == 1U);
    if (openLbBackendAvailable()) assert(stats.lbm2dEntries == 1U);
    clearPhysicsCache(testCacheDir);

    std::cout << "[PASS] 6-Backend FBIP Multiphysics (Chrono=" << chronoBackendAvailable()
              << " OpenFOAM=" << openFoamBackendAvailable()
              << " OpenLB=" << openLbBackendAvailable()
              << " Jolt+IPC maxX=" << maxPatchX << "m) + RTLD_LOCAL Isolation & Zstd Cache\n";
}

void testStormIndustrialFeaAndStressCloud() {
    using namespace stucanvas::modeling;
    using namespace stucanvas::storm;
    using namespace stucanvas::graphics;

    if (!calculixBackendAvailable()) {
        std::cout << "[SKIP] CalculiX 2.23 not installed\n";
        return;
    }

    const std::string testCacheDir = defaultPhysicsCacheDir() + "/_unit_test_storm_fea";
    clearPhysicsCache(testCacheDir);
    const PhysicsCachePolicy policy{
        .enabled = true,
        .cacheDirectory = testCacheDir,
        .maxCacheBytes = 64ULL * 1024ULL * 1024ULL,
        .maxAgeDays = 14U,
    };

    // 1. Industrial Cantilever Beam (Steel A36, J2 Elastoplasticity + NLGEOM) on structured C3D4 mesh
    // L = 1.0 m, h = 0.12 m, b = 0.12 m, F = -15000 N -> Euler-Bernoulli tip deflection ~ FL^3/(3EI) = 1.45 mm
    const auto beamScene = FeaScene3D{}
        .withBoxMesh(12U, 3U, 3U, {0.0, -0.06, -0.06}, {1.0, 0.06, 0.06})
        .withMaterialPreset(FeaMaterialPreset::SteelA36)
        .withAnalysis(FeaAnalysisKind::StaticNonlinear)
        .withFixedBox({-0.01, -0.1, -0.1}, {0.01, 0.1, 0.1})
        .withForceBox({0.99, -0.1, -0.1}, {1.01, 0.1, 0.1}, {0.0, -15000.0, 0.0})
        .withCache(policy);
    const FeaResult3D resA = beamScene.solve();
    const FeaResult3D resB = beamScene.solve();
    assert(!resA.fromDiskCache && resB.fromDiskCache);
    assert(resB.maxDisplacementMeters > 0.0005 && resB.maxDisplacementMeters < 0.005);
    assert(resB.maxVonMisesPa > 10.0e6 && resB.minSafetyFactor > 0.5);

    // 2. Modal Eigenfrequency Analysis on the same prototype (FBIP branching!)
    const FeaResult3D modalRes = beamScene
        .withAnalysis(FeaAnalysisKind::ModalFrequencies)
        .withModalCount(4U)
        .solve();
    assert(modalRes.eigenFrequenciesHz.size() >= 3U);
    assert(modalRes.eigenFrequenciesHz[0] > 30.0 && modalRes.eigenFrequenciesHz[0] < 300.0);

    // 3. CGAL Tetrahedral Meshing directly from an OCCT CAD Brep3d + Hyperelastic Silicone Rubber
    const Brep3d cadBracket = Brep3d::box({.x = 0.6, .y = 0.14, .z = 0.14}, true).fillet(0.015);
    const TetMesh3D cgalTet = tetMeshFromBrep(cadBracket, 0.045);
    assert(cgalTet.tetCount() > 50U && cgalTet.surfaceTriCount() > 40U);

    const FeaResult3D rubberRes = FeaScene3D{}
        .withTetMesh(cgalTet)
        .withMaterialPreset(FeaMaterialPreset::SiliconeRubber)
        .withAnalysis(FeaAnalysisKind::StaticNonlinear)
        .withFixedBox({-0.32, -0.1, -0.1}, {-0.26, 0.1, 0.1})
        .withForceBox({0.26, -0.1, -0.1}, {0.32, 0.1, 0.1}, {0.0, -25.0, 0.0})
        .withCache(policy)
        .solve();
    assert(rubberRes.maxDisplacementMeters > 0.001 && rubberRes.maxVonMisesPa > 1000.0);

    // 4. Render Industrial Von Mises Stress Cloud via Vector 3D + GraphicsHub
    const Mesh3d stressMesh = stressColoredMeshFromFea(resB, /*deformationScale=*/45.0, FieldColormap::Turbo);
    const Vector stressVec = Vector::fromMesh(
        stressMesh,
        stucanvas::art::VectorArtNode{}
            .primary({1.0f, 1.0f, 1.0f, 1.0f})
            .colorModeOf(stucanvas::art::VectorColorMode::VertexColor)
            .shading(stucanvas::art::VectorShadingMode::Lit)
            .emissive(0.45f)
            .wireframe(true)
            .accent({0.06f, 0.08f, 0.12f, 1.0f}));
    GraphicsHub hub({.enableValidation = true});
    const auto img = hub.cmdDraw(DrawRequest{
        .width = 960,
        .height = 540,
        .objects = {stressVec.toRenderObject()},
        .camera = {
            .eyePositionMeters = {0.55, 0.35, 1.35},
            .targetPositionMeters = {0.50, -0.04, 0.0},
            .upDirection = {0.0, 1.0, 0.0},
            .verticalFovDegrees = 38.0,
        },
        .clearColor = {0.04F, 0.05F, 0.08F, 1.0F},
    });
    hub.exportPng(img, "output/storm_fea_stress_cloud.png");
    clearPhysicsCache(testCacheDir);

    std::cout << "[PASS] Storm Industrial FEA (CalculiX 2.23 + CGAL TetMesh: Steel disp="
              << (resB.maxDisplacementMeters * 1000.0) << "mm, maxVM="
              << (resB.maxVonMisesPa / 1e6) << "MPa, f1="
              << modalRes.eigenFrequenciesHz[0] << "Hz, Rubber disp="
              << (rubberRes.maxDisplacementMeters * 1000.0) << "mm) -> output/storm_fea_stress_cloud.png\n";
}

void testStormHBeamAluminum6061Fea() {
    using namespace stucanvas::modeling;
    using namespace stucanvas::storm;
    using namespace stucanvas::shadow;
    using namespace stucanvas::shadow::literals;
    using namespace stucanvas::graphics;

    if (!calculixBackendAvailable()) {
        std::cout << "[SKIP] CalculiX 2.23 not installed\n";
        return;
    }

    const std::string testCacheDir = defaultPhysicsCacheDir() + "/_unit_test_hbeam";
    clearPhysicsCache(testCacheDir);
    const PhysicsCachePolicy policy{
        .enabled = true,
        .cacheDirectory = testCacheDir,
        .maxCacheBytes = 64ULL * 1024ULL * 1024ULL,
        .maxAgeDays = 14U,
    };

    // 1. Model authentic 12-vertex H-section (I-beam) Aluminum 6061-T6 CAD solid via OCCT Brep3d
    // Profile in XY: width W=0.16m, height H=0.20m, flange tf=0.024m, web tw=0.020m, extruded L=1.20m
    constexpr double hw = 0.080;  // half flange width
    constexpr double hh = 0.100;  // half total height
    constexpr double tf = 0.024;  // flange thickness
    constexpr double htw = 0.010; // half web thickness
    const std::vector<Point2d> hProfile = {
        {.x = -hw,  .y = -hh},
        {.x =  hw,  .y = -hh},
        {.x =  hw,  .y = -hh + tf},
        {.x =  htw, .y = -hh + tf},
        {.x =  htw, .y =  hh - tf},
        {.x =  hw,  .y =  hh - tf},
        {.x =  hw,  .y =  hh},
        {.x = -hw,  .y =  hh},
        {.x = -hw,  .y =  hh - tf},
        {.x = -htw, .y =  hh - tf},
        {.x = -htw, .y = -hh + tf},
        {.x = -hw,  .y = -hh + tf},
    };
    const Brep3d hBeamBrep = Brep3d::extrudePolygon(hProfile, 1.20, true)
        .rotate({.y = 90.0})
        .translate({.x = 0.60, .y = 0.0, .z = 0.0});

    // 2. CGAL 3D Tetrahedral Volume Mesh directly from OCCT H-Beam CAD solid
    const TetMesh3D hTet = tetMeshFromBrep(hBeamBrep, 0.055, 0.015);
    assert(hTet.tetCount() > 100U && hTet.surfaceTriCount() > 80U);

    // 3. Storm Industrial Nonlinear FEA (Aluminum 6061-T6, C3D10 quadratic tets, J2 Elastoplasticity + NLGEOM)
    const auto hScene = FeaScene3D{}
        .withTetMesh(hTet)
        .withMaterialPreset(FeaMaterialPreset::Aluminum6061)
        .withAnalysis(FeaAnalysisKind::StaticNonlinear)
        .withQuadraticElements(true)
        .withGravity({0.0, -9.81, 0.0})
        .withFixedBox({-0.02, -0.15, -0.15}, {0.03, 0.15, 0.15})
        .withForceBox({1.15, -0.15, -0.15}, {1.22, 0.15, 0.15}, {0.0, -28000.0, 0.0})
        .withCache(policy);

    const FeaResult3D hRes = hScene.solve();
    const FeaResult3D hResCached = hScene.solve();
    assert(!hRes.fromDiskCache && hResCached.fromDiskCache);
    assert(hRes.maxDisplacementMeters > 0.001 && hRes.maxVonMisesPa > 20.0e6);

    // 4. Thermal-Mechanical Expansion check (+80 K) on the same H-beam prototype
    const FeaResult3D thermalRes = hScene
        .withAnalysis(FeaAnalysisKind::ThermalMechanical)
        .withTemperatureDelta(80.0)
        .solve();
    assert(thermalRes.maxDisplacementMeters > 0.001);

    // 5. Render 1280x720 Industrial Von Mises Stress Cloud + Shadow Engineering HUD Legend
    const Mesh3d stressMesh = stressColoredMeshFromFea(hRes, /*deformationScale=*/24.0, FieldColormap::Turbo);
    const Vector stressVec = Vector::fromMesh(
        stressMesh,
        stucanvas::art::VectorArtNode{}
            .primary({1.0f, 1.0f, 1.0f, 1.0f})
            .colorModeOf(stucanvas::art::VectorColorMode::VertexColor)
            .shading(stucanvas::art::VectorShadingMode::Lit)
            .emissive(0.45f)
            .wireframe(false));
    GraphicsHub hub({.enableValidation = true});
    const auto bg3d = hub.cmdDraw(DrawRequest{
        .width = 1280,
        .height = 720,
        .objects = {stressVec.toRenderObject()},
        .camera = {
            .eyePositionMeters = {0.92, 0.42, 1.38},
            .targetPositionMeters = {0.58, -0.05, 0.0},
            .upDirection = {0.0, 1.0, 0.0},
            .verticalFovDegrees = 36.0,
        },
        .clearColor = {0.05F, 0.07F, 0.11F, 1.0F},
    });

    const double maxVmMpa = hRes.maxVonMisesPa / 1.0e6;
    const double maxDispMm = hRes.maxDisplacementMeters * 1000.0;
    const auto fmt1 = [](double v) {
        char buf[32]{};
        std::snprintf(buf, sizeof(buf), "%.2f", v);
        return std::string(buf);
    };

    const Element hud = Box(
        Column(
            Text("STORM FEA  |  H-BEAM ALUMINUM 6061-T6 (C3D10 NONLINEAR)")
                .fontSize(20_px).fontWeight(FontWeight::Bold).color("#F8FAFC"),
            Text("CalculiX 2.23 + CGAL TetMesh (" + std::to_string(hTet.tetCount()) +
                 " C3D10 tets)  |  Tip Load: -28.0 kN  |  Deform Scale: 24x")
                .fontSize(13_px).color("#94A3B8"),
            Row(
                Box(Column(
                    Text("MAX VON MISES").fontSize(11_px).color("#94A3B8"),
                    Text(fmt1(maxVmMpa) + " MPa").fontSize(22_px).fontWeight(FontWeight::Bold).color("#F97316")
                ).gap(2_px)).padding(10_px).radius(8_px).background("#0F172ACC").border(1_px, "#334155"),
                Box(Column(
                    Text("MAX DEFLECTION").fontSize(11_px).color("#94A3B8"),
                    Text(fmt1(maxDispMm) + " mm").fontSize(22_px).fontWeight(FontWeight::Bold).color("#38BDF8")
                ).gap(2_px)).padding(10_px).radius(8_px).background("#0F172ACC").border(1_px, "#334155"),
                Box(Column(
                    Text("SAFETY FACTOR (Sy=276 MPa)").fontSize(11_px).color("#94A3B8"),
                    Text(fmt1(hRes.minSafetyFactor) + "x").fontSize(22_px).fontWeight(FontWeight::Bold).color("#4ADE80")
                ).gap(2_px)).padding(10_px).radius(8_px).background("#0F172ACC").border(1_px, "#334155")
            ).gap(12_px),
            Spacer(),
            Row(
                Text("0 MPa").fontSize(12_px).color("#CBD5E1"),
                Box().width(640_px).height(16_px).radius(4_px)
                    .background(LinearGradient(90.0, {
                        {0.00, Color("#0F38E0")},
                        {0.25, Color("#0AB8F5")},
                        {0.50, Color("#1EE057")},
                        {0.75, Color("#FAE619")},
                        {1.00, Color("#F51414")},
                    }))
                    .border(1_px, "#475569"),
                Text(fmt1(maxVmMpa) + " MPa").fontSize(12_px).color("#F8FAFC").fontWeight(FontWeight::Bold)
            ).gap(10_px).align(Align::Center)
        ).gap(10_px).padding(24_px).fill()
    ).fill();

    const SvgX2d hudSvg = hud.toSvgX2d({.widthPx = 1280.0, .heightPx = 720.0});
    const auto hudImg = hub.cmdDraw({.width = 1280, .height = 720, .items = {{.geometry = hudSvg}}});
    const auto composed = hub.cmdBlendImages(bg3d, {{.image = hudImg, .opacity = 1.0F}});
    hub.exportPng(composed, "output/storm_h_beam_al6061_fea.png");
    clearPhysicsCache(testCacheDir);

    std::cout << "[PASS] Storm H-Beam Aluminum 6061 FEA (C3D10 tets=" << hTet.tetCount()
              << ", disp=" << maxDispMm << "mm, maxVM=" << maxVmMpa
              << "MPa, SF=" << hRes.minSafetyFactor << "x) -> output/storm_h_beam_al6061_fea.png\n";
}

void testStormFluidGasCfdAndKarmanVortex() {
    using namespace stucanvas::art;
    using namespace stucanvas::graphics;
    using namespace stucanvas::storm;

    const std::string testCacheDir = defaultPhysicsCacheDir() + "/_unit_test_fluid_cfd";
    clearPhysicsCache(testCacheDir);
    const PhysicsCachePolicy policy{
        .enabled = true,
        .cacheDirectory = testCacheDir,
        .maxCacheBytes = 64ULL * 1024ULL * 1024ULL,
        .maxAgeDays = 14U,
    };

    // 1. OpenLB 2D Wind Tunnel Kármán Vortex Street (Cylinder obstacle + Vorticity/Speed visualization + Zstd cache)
    if (openLbBackendAvailable()) {
        const auto tunnel = LatticeBoltzmann2D::karmanVortexStreet(160U, 64U, 0.01, 1.2, 160.0)
            .withCache(policy);
        const VelocityField2D flowA = tunnel.simulate(2400U);
        const VelocityField2D flowB = tunnel.simulate(2400U);
        assert(!flowA.fromDiskCache && flowB.fromDiskCache);
        assert(flowA.nx == 160U && flowA.ny == 64U);
        assert(flowA.solidMask.size() == 160U * 64U);
        assert(flowA.pressurePa.size() == 160U * 64U);
        assert(flowA.vorticityPerSec.size() == 160U * 64U);
        assert(flowA.peakSpeedMps() > 1.0 && flowA.peakVorticityPerSec() > 5.0);
        assert(approx(flowA.peakVorticityPerSec(), flowB.peakVorticityPerSec(), 1e-9));

        // Storm bridge emits ONLY renderer-agnostic color data & Mesh3d; user picks their own art & rendering engine!
        const VelocityFieldColorData vortColors = velocityFieldColors(flowA, VelocityFieldVizMode::Vorticity);
        assert(vortColors.cellColorsRgba.size() == 160U * 64U);

        const auto cfdArt = VectorArtNode{}
            .primary({1.0f, 1.0f, 1.0f, 1.0f})
            .colorModeOf(VectorColorMode::VertexColor)
            .shading(VectorShadingMode::Unlit);
        const auto vortVec = stucanvas::modeling::Vector::fromMesh(
            meshFromVelocityField(flowA, VelocityFieldVizMode::Vorticity), cfdArt)
            .translate({.x = 0.0, .y = 0.36, .z = 0.0});
        const auto speedVec = stucanvas::modeling::Vector::fromMesh(
            meshFromVelocityField(flowA, VelocityFieldVizMode::Speed), cfdArt)
            .translate({.x = 0.0, .y = -0.36, .z = 0.0});

        GraphicsHub hub({.enableValidation = true});
        const auto rendered = hub.cmdDraw(DrawRequest{
            .width = 1280,
            .height = 960,
            .objects = {vortVec.toRenderObject(), speedVec.toRenderObject()},
            .camera = {
                .eyePositionMeters = {0.0, 0.0, 2.15},
                .targetPositionMeters = {0.0, 0.0, 0.0},
                .upDirection = {0.0, 1.0, 0.0},
                .verticalFovDegrees = 40.0,
            },
            .clearColor = {0.05F, 0.07F, 0.11F, 1.0F},
        });
        hub.exportPng(rendered, "output/storm_karman_vortex_2d.png");
    }

    // 2. OpenFOAM 2D Lid-Driven Cavity FVM + Zstd cache
    if (openFoamBackendAvailable()) {
        const auto cavity = OpenFoamScene2D{}
            .withGrid(16U, 16U, 0.01)
            .withTimeStep(0.005)
            .withViscosity(0.01)
            .withBoundaryMode(FoamBoundaryMode::LidDrivenCavity)
            .withLidVelocity(1.0)
            .withCache(policy);
        const VelocityField2D cavA = cavity.simulate(25U);
        const VelocityField2D cavB = cavity.simulate(25U);
        assert(!cavA.fromDiskCache && cavB.fromDiskCache);
        assert(cavA.peakSpeedMps() > 0.15 && cavA.peakVorticityPerSec() > 1.0);
        assert(approx(cavA.peakSpeedMps(), cavB.peakSpeedMps(), 1e-9));
    }

    // 3. NVIDIA Flow 2 3D Gas/Fire/Smoke/Explosion Presets + Velocity Readback + Zstd cache
    const auto fireA = FluidScene3D::firePlume({0.0, 0.15, 0.0}, 0.22, 1.2)
        .withReadbackVelocity(true)
        .withCache(policy)
        .simulate(8U, 1.0 / 60.0, 32U, 4U);
    const auto fireB = FluidScene3D::firePlume({0.0, 0.15, 0.0}, 0.22, 1.2)
        .withReadbackVelocity(true)
        .withCache(policy)
        .simulate(8U, 1.0 / 60.0, 32U, 4U);
    assert(!fireA.fromDiskCache && fireB.fromDiskCache);
    assert(fireA.frameCount() == 2U && fireB.frameCount() == 2U);
    assert(fireB.finalFrame().originVelocityMps.has_value());

    const auto expA = FluidScene3D::explosionBurst({0.0, 0.2, 0.0}, 0.22, 4U)
        .withCache(policy)
        .simulate(10U, 1.0 / 60.0, 32U, 5U);
    const auto expB = FluidScene3D::explosionBurst({0.0, 0.2, 0.0}, 0.22, 4U)
        .withCache(policy)
        .simulate(10U, 1.0 / 60.0, 32U, 5U);
    assert(!expA.fromDiskCache && expB.fromDiskCache);
    assert(expA.frameCount() == 2U && expB.frameCount() == 2U);

    clearPhysicsCache(testCacheDir);
    std::cout << "[PASS] Storm Fluid/Gas CFD (OpenLB Karman Vortex Street + OpenFOAM Lid-Driven Cavity + Flow3D Fire/Explosion) -> output/storm_karman_vortex_2d.png\n";
}

void testStormLiquidTurbulenceThermalAndBlast() {
    using namespace stucanvas::graphics;
    using namespace stucanvas::storm;

    const std::string testCacheDir = defaultPhysicsCacheDir() + "/_unit_test_liq_therm";
    clearPhysicsCache(testCacheDir);
    const PhysicsCachePolicy policy{
        .enabled = true,
        .cacheDirectory = testCacheDir,
        .maxCacheBytes = 64ULL * 1024ULL * 1024ULL,
        .maxAgeDays = 14U,
    };

    // 1. OpenLB 2D Smagorinsky LES Turbulence + Thermal Buoyancy Plume + 2D Blast Shockwave
    if (openLbBackendAvailable()) {
        const auto plume = LatticeBoltzmann2D::thermalPlume(96U, 128U, 0.01, 1100.0, 300.0)
            .withCache(policy)
            .simulate(500U);
        const auto plumeCached = LatticeBoltzmann2D::thermalPlume(96U, 128U, 0.01, 1100.0, 300.0)
            .withCache(policy)
            .simulate(500U);
        assert(!plume.fromDiskCache && plumeCached.fromDiskCache);
        assert(plume.peakTemperatureK() > 900.0 && plume.peakSpeedMps() > 0.2);

        const auto blast2d = LatticeBoltzmann2D::blastWave2D(112U, 112U, 0.01, 9.0, 2400.0)
            .addBoxObstacle(0.70, 0.30, 0.82, 0.72)
            .withCache(policy)
            .simulate(160U);
        assert(blast2d.peakTemperatureK() > 600.0 && blast2d.peakSpeedMps() > 0.5);

        // User chooses Vector art & GraphicsHub::cmdDraw from renderer-agnostic Mesh3d!
        const auto thermArt = stucanvas::art::VectorArtNode{}
            .primary({1.0f, 1.0f, 1.0f, 1.0f})
            .colorModeOf(stucanvas::art::VectorColorMode::VertexColor)
            .shading(stucanvas::art::VectorShadingMode::Unlit);
        const auto plumeVec = stucanvas::modeling::Vector::fromMesh(
            meshFromVelocityField(plume, VelocityFieldVizMode::Temperature), thermArt)
            .translate({.x = -0.62, .y = 0.0, .z = 0.0});
        const auto blastVec = stucanvas::modeling::Vector::fromMesh(
            meshFromVelocityField(blast2d, VelocityFieldVizMode::Temperature), thermArt)
            .translate({.x = 0.62, .y = 0.0, .z = 0.0});
        GraphicsHub hub({.enableValidation = true});
        const auto img = hub.cmdDraw(DrawRequest{
            .width = 1280,
            .height = 720,
            .objects = {plumeVec.toRenderObject(), blastVec.toRenderObject()},
            .camera = {
                .eyePositionMeters = {0.0, 0.0, 2.25},
                .targetPositionMeters = {0.0, 0.0, 0.0},
                .upDirection = {0.0, 1.0, 0.0},
                .verticalFovDegrees = 42.0,
            },
            .clearColor = {0.04F, 0.06F, 0.10F, 1.0F},
        });
        hub.exportPng(img, "output/storm_thermal_blast_2d.png");
    }

    // 2. Storm 3D OpenFOAM interFoam VOF Liquid: Dam Break + Thermal Mixing + Blast Splash + Zstd Cache
    if (openFoamBackendAvailable()) {
        const auto damA = LiquidScene3D::damBreak(0.08, LiquidMaterialPreset::Water)
            .withCache(policy)
            .simulate(30U, 15U);
        const auto damB = LiquidScene3D::damBreak(0.08, LiquidMaterialPreset::Water)
            .withCache(policy)
            .simulate(30U, 15U);
        assert(!damA.fromDiskCache && damB.fromDiskCache);
        assert(damA.frameCount() == 2U && damA.finalFrame().particleCount() > 100U);
        assert(damA.finalFrame().peakSpeedMps() > 0.3);

        const auto mix = LiquidScene3D::thermalMixingTank(0.09, 370.0, 280.0)
            .withCache(policy)
            .simulate(15U, 15U);
        assert(mix.finalFrame().maxTemperatureK() > 330.0 && mix.finalFrame().minTemperatureK() < 310.0);

        const auto splash = LiquidScene3D::liquidBlastSplash(0.09, 6.0, 750.0)
            .withCache(policy)
            .simulate(16U, 8U);
        assert(splash.finalFrame().peakSpeedMps() > 0.5 && splash.finalFrame().maxTemperatureK() > 350.0);

        // User binds renderer-agnostic liquid Mesh3d to Vector art & renders via GraphicsHub::cmdDraw
        const auto liqArt = stucanvas::art::VectorArtNode{}
            .primary({1.0f, 1.0f, 1.0f, 1.0f})
            .colorModeOf(stucanvas::art::VectorColorMode::VertexColor)
            .shading(stucanvas::art::VectorShadingMode::Lit)
            .emissive(0.38f);
        const auto damVec = stucanvas::modeling::Vector::fromMesh(
            meshFromLiquidFrame(damA.finalFrame(), LiquidVizMode::Speed, 0.036), liqArt)
            .translate({.x = -0.88, .y = -0.25, .z = 0.0});
        const auto splashVec = stucanvas::modeling::Vector::fromMesh(
            meshFromLiquidFrame(splash.finalFrame(), LiquidVizMode::Temperature, 0.036), liqArt)
            .translate({.x = 0.88, .y = -0.25, .z = 0.0});
        GraphicsHub hub({.enableValidation = true});
        const auto img = hub.cmdDraw(DrawRequest{
            .width = 1280,
            .height = 720,
            .objects = {damVec.toRenderObject(), splashVec.toRenderObject()},
            .camera = {
                .eyePositionMeters = {0.0, 0.95, 3.05},
                .targetPositionMeters = {0.0, 0.15, 0.0},
                .upDirection = {0.0, 1.0, 0.0},
                .verticalFovDegrees = 38.0,
            },
            .clearColor = {0.04F, 0.06F, 0.10F, 1.0F},
        });
        hub.exportPng(img, "output/storm_liquid_3d_showcase.png");
    }

    // 3. NVIDIA Flow 2 3D Turbulent Jet, Thermal Convection & Shockwave Blast
    const auto jet = FluidScene3D::turbulentJet().withCache(policy).simulate(6U, 1.0 / 60.0, 32U, 6U);
    const auto conv = FluidScene3D::thermalConvection().withCache(policy).simulate(6U, 1.0 / 60.0, 32U, 6U);
    const auto shock = FluidScene3D::shockwaveBlast().withCache(policy).simulate(8U, 1.0 / 60.0, 32U, 8U);
    assert(!jet.empty() && !conv.empty() && !shock.empty());

    clearPhysicsCache(testCacheDir);
    std::cout << "[PASS] Storm Liquid WCSPH (DamBreak/ThermalMix/BlastSplash) + OpenLB Smagorinsky LES Thermal/Blast + Flow3D Jet/Convection/Shockwave\n";
}

void testStormCharacterSkeletonSkinHairIpc() {
    using namespace stucanvas::graphics;
    using namespace stucanvas::storm;

    const std::string testCacheDir = defaultPhysicsCacheDir() + "/_unit_test_character";
    clearPhysicsCache(testCacheDir);
    const PhysicsCachePolicy policy{
        .enabled = true,
        .cacheDirectory = testCacheDir,
        .maxCacheBytes = 64ULL * 1024ULL * 1024ULL,
        .maxAgeDays = 14U,
    };

    // 10-bone Humanoid Ragdoll + Jolt Native Skeletal Skinning + Cosserat Rod Hair + IPC Codimensional Barrier & Friction
    const auto scene = CharacterScene3D::humanoidWithHair(24U, 7U)
        .withWind({3.2, 0.2, 0.5})
        .withIpcContact(true, 0.012, 0.0, 0.25)
        .withTargetPoseAt(8U, 4U, {0.0, 0.2588, 0.0, 0.9659}) // Turn head 30 deg via Jolt motor
        .withCache(policy);

    const CharacterTrajectory3D trajA = scene.simulate(30U, 10U);
    const CharacterTrajectory3D trajB = scene.simulate(30U, 10U);
    assert(!trajA.fromDiskCache && trajB.fromDiskCache);
    assert(trajA.frameCount() == 3U && trajA.boneNames.size() == 11U);
    const auto& finalF = trajA.finalFrame();
    assert(finalF.boneCount() == 11U);
    assert(finalF.skinnedVertexCount() > 100U);
    assert(finalF.hairVertexCount() == 24U * 7U);
    assert(finalF.ipcCollisionFree);
    assert(finalF.minHairBodyDistanceMeters > 1e-4);

    // Renderer-agnostic Mesh3d from Storm -> user picks Vector (or Vortex) & fills their own art!
    const auto skelVec = stucanvas::modeling::Vector::fromMesh(
        skeletonMeshFromCharacterFrame(finalF, trajA.boneParents, 0.022),
        stucanvas::art::VectorArtNode{}
            .primary({0.36f, 0.82f, 0.98f, 1.0f})
            .colorModeOf(stucanvas::art::VectorColorMode::Solid)
            .shading(stucanvas::art::VectorShadingMode::Lit)
            .emissive(0.25f));
    const auto skinVec = stucanvas::modeling::Vector::fromMesh(
        skinnedMeshFromCharacterFrame(finalF),
        stucanvas::art::VectorArtNode{}
            .primary({0.88f, 0.74f, 0.66f, 1.0f})
            .colorModeOf(stucanvas::art::VectorColorMode::Solid)
            .shading(stucanvas::art::VectorShadingMode::Lit)
            .emissive(0.18f));
    const auto hairVec = stucanvas::modeling::Vector::fromMesh(
        hairMeshFromCharacterFrame(finalF, 0.006),
        stucanvas::art::VectorArtNode{}
            .primary({0.95f, 0.65f, 0.22f, 1.0f})
            .colorModeOf(stucanvas::art::VectorColorMode::Solid)
            .shading(stucanvas::art::VectorShadingMode::Lit)
            .emissive(0.28f));

    GraphicsHub hub({.enableValidation = true});
    const auto img = hub.cmdDraw(DrawRequest{
        .width = 1280,
        .height = 720,
        .objects = {skelVec.toRenderObject(), skinVec.toRenderObject(), hairVec.toRenderObject()},
        .camera = {
            .eyePositionMeters = {0.45, 1.55, 1.45},
            .targetPositionMeters = {0.0, 1.38, 0.0},
            .upDirection = {0.0, 1.0, 0.0},
            .verticalFovDegrees = 38.0,
        },
        .clearColor = {0.05F, 0.07F, 0.11F, 1.0F},
    });
    hub.exportPng(img, "output/storm_character_hair_ipc.png");

    clearPhysicsCache(testCacheDir);
    std::cout << "[PASS] Storm Character Physics (Jolt Skeleton/Ragdoll + Native Skinning + Cosserat Rod Hair + IPC Zero-Penetration Contact, minDist="
              << (finalF.minHairBodyDistanceMeters * 1000.0) << "mm) -> output/storm_character_hair_ipc.png\n";
}

void testStormVehicleAndOpenFoamIndustrialSolvers() {
    using namespace stucanvas::storm;

    const std::string testCacheDir = defaultPhysicsCacheDir() + "/_unit_test_veh_foam";
    clearPhysicsCache(testCacheDir);
    const PhysicsCachePolicy policy{
        .enabled = true,
        .cacheDirectory = testCacheDir,
        .maxCacheBytes = 64ULL * 1024ULL * 1024ULL,
        .maxAgeDays = 14U,
    };

    // 1. Jolt Native Wheeled Vehicle Dynamics (Suspension + Engine + Auto Gearbox + 4WD Differential + Zstd Cache)
    const auto carScene = VehicleScene3D::sportsCar({0.0, 0.85, 0.0})
        .withControlAt(0U, 1.0, 0.0)
        .withControlAt(40U, 0.8, 0.25)
        .withCache(policy);
    const auto driveA = carScene.simulate(90U, 30U);
    const auto driveB = carScene.simulate(90U, 30U);
    assert(!driveA.fromDiskCache && driveB.fromDiskCache);
    assert(driveA.frameCount() == 3U && driveA.finalFrame().wheels.size() == 4U);
    assert(driveA.finalFrame().speedMps() > 3.0);
    assert(driveA.finalFrame().chassisPositionMeters[2] > 2.0);
    assert(vehicleChassisMeshFromFrame(driveA.finalFrame()).vertexCount() > 0U);
    assert(vehicleWheelsMeshFromFrame(driveA.finalFrame()).vertexCount() > 0U);

    // 2. OpenFOAM Industrial Multi-Solvers: buoyantBoussinesqPimpleFoam + rhoCentralFoam + pimpleFoam LES
    if (openFoamBackendAvailable()) {
        const auto thermal = OpenFoamScene2D::thermalConvectionCavity(16U, 16U, 0.01, 350.0, 290.0)
            .withCache(policy)
            .simulate(15U);
        assert(!thermal.temperatureK.empty() && thermal.peakTemperatureK() > 315.0 && thermal.peakSpeedMps() > 1e-4);

        const auto shock = OpenFoamScene2D::compressibleBlastWave(24U, 24U, 0.02, 3.5e5, 1200.0)
            .withCache(policy)
            .simulate(20U);
        assert(!shock.pressurePa.empty() && !shock.temperatureK.empty());
        assert(shock.peakSpeedMps() > 10.0 && shock.peakTemperatureK() > 400.0);

        const auto turb = OpenFoamScene2D{}
            .withGrid(16U, 16U, 0.01)
            .withTimeStep(0.005)
            .withViscosity(0.001)
            .withBoundaryMode(FoamBoundaryMode::LidDrivenCavity)
            .withSolver(FoamSolverKind::PimpleFoam)
            .withTurbulence(FoamTurbulenceModel::SmagorinskyLES)
            .withLidVelocity(1.5)
            .withCache(policy)
            .simulate(15U);
        assert(turb.peakSpeedMps() > 0.2);
    }

    clearPhysicsCache(testCacheDir);
    std::cout << "[PASS] Storm Industrial Solvers (Jolt Vehicle speed=" << driveA.finalFrame().speedMps()
              << "m/s + OpenFOAM interFoam/buoyantBoussinesqPimpleFoam/rhoCentralFoam/pimpleFoam-LES)\n";
}

void testStormMechanicalMechanismsChronoAndJolt() {
    using namespace stucanvas::storm;

    const std::string testCacheDir = defaultPhysicsCacheDir() + "/_unit_test_mech";
    clearPhysicsCache(testCacheDir);
    const PhysicsCachePolicy policy{
        .enabled = true,
        .cacheDirectory = testCacheDir,
        .maxCacheBytes = 64ULL * 1024ULL * 1024ULL,
        .maxAgeDays = 14U,
    };

    // 1. Project Chrono 10.0.0 Industrial Mechanisms (RTLD_LOCAL plugin + Zstd Cache)
    if (chronoBackendAvailable()) {
        // 1a. Crank-Slider Mechanism (ChLinkMotorRotationSpeed + ChLinkDistance + ChLinkLockPrismatic)
        const auto crankA = ChronoScene3D::crankSliderMechanism(0.25, 0.70, 6.283185307179586)
            .withCache(policy)
            .simulate(120U);
        const auto crankB = ChronoScene3D::crankSliderMechanism(0.25, 0.70, 6.283185307179586)
            .withCache(policy)
            .simulate(120U);
        assert(!crankA.fromDiskCache && crankB.fromDiskCache);
        const auto* p0 = crankA.findBody(0U, "piston");
        const auto* pEnd = crankA.findBody(119U, "piston");
        assert(p0 != nullptr && pEnd != nullptr);
        // Piston reciprocates strictly along X (Y/Z stay ~0) and retracts as crank rotates
        assert(std::abs(pEnd->positionMeters[1]) < 1e-3 && std::abs(pEnd->positionMeters[2]) < 1e-3);
        assert(pEnd->positionMeters[0] < p0->positionMeters[0] - 0.15);

        // 1b. Gear Train Mechanism (ChLinkMotorRotationSpeed + ChLinkLockGear ratio=2.0)
        const auto gears = ChronoScene3D::gearTrainMechanism(2.0, 6.0)
            .withCache(policy)
            .simulate(80U);
        const auto* gIn = gears.findBody(79U, "gearIn");
        const auto* gOut = gears.findBody(79U, "gearOut");
        assert(gIn != nullptr && gOut != nullptr);
        // Input spins at ~6 rad/s, output driven at ratio 2.0 (~3 rad/s in opposite direction)
        assert(std::abs(gIn->angularVelocityRadPerSec[2]) > 5.0);
        assert(std::abs(gOut->angularVelocityRadPerSec[2]) > 2.5);

        // 1c. Four-Bar Linkage + Universal Joint Driveshaft + Screw + Linear Motor + RSDA
        const auto fourBar = ChronoScene3D::fourBarLinkage().withCache(policy).simulate(80U);
        const auto* rockerEnd = fourBar.findBody(79U, "rocker");
        assert(rockerEnd != nullptr && std::abs(rockerEnd->angularVelocityRadPerSec[2]) > 0.1);

        const auto ujoint = ChronoScene3D::universalJointDriveshaft(8.0).withCache(policy).simulate(60U);
        const auto* shOut = ujoint.findBody(59U, "shaftOut");
        assert(shOut != nullptr && std::abs(shOut->angularVelocityRadPerSec[0]) > 6.0);

        const auto actuator = ChronoScene3D{}
            .withGravity({0.0, 0.0, 0.0})
            .withTimeStep(0.002)
            .withCache(policy)
            .addBody("carriage", {.massKg = 2.0, .positionMeters = {0.0, 0.0, 0.0}})
            .addLinearMotorSpeed("", "carriage", {0.0, 0.0, 0.0}, 1.5, {1.0, 0.0, 0.0})
            .simulate(100U);
        const auto* carEnd = actuator.findBody(99U, "carriage");
        assert(carEnd != nullptr && carEnd->positionMeters[0] > 0.25);
    }

    // 2. Jolt Physics Native Mechanical Constraints: Pulley + Gear + RackAndPinion + Cone + SwingTwist
    const auto pulley = PhysicsScene3D{}
        .withGravity({0.0, -9.81, 0.0})
        .withCache(policy)
        .addBody("light", {.motionType = BodyMotionType::Dynamic, .shape = {.kind = Shape3DKind::Box, .halfExtents = {0.1, 0.1, 0.1}}, .position = {-0.5, 1.0, 0.0}, .massKg = 1.0})
        .addBody("heavy", {.motionType = BodyMotionType::Dynamic, .shape = {.kind = Shape3DKind::Box, .halfExtents = {0.1, 0.1, 0.1}}, .position = {0.5, 1.0, 0.0}, .massKg = 3.0})
        .addJoint("light", "heavy", {
            .kind = Joint3DKind::Pulley,
            .anchorAMeters = {-0.5, 1.1, 0.0},
            .anchorBMeters = {0.5, 1.1, 0.0},
            .fixedPointAMeters = {-0.5, 2.5, 0.0},
            .fixedPointBMeters = {0.5, 2.5, 0.0},
            .ratio = 1.0,
        })
        .simulate(35U);
    const auto* lightEnd = pulley.findBody(34U, "light");
    const auto* heavyEnd = pulley.findBody(34U, "heavy");
    assert(lightEnd != nullptr && heavyEnd != nullptr);
    // Heavy mass (3 kg) pulls light mass (1 kg) UPWARDS through the Jolt PulleyConstraint!
    assert(lightEnd->position[1] > 1.2 && heavyEnd->position[1] < 0.8);

    const auto rackPinion = PhysicsScene3D{}
        .withGravity({0.0, 0.0, 0.0})
        .withCache(policy)
        .addBody("pinion", {.motionType = BodyMotionType::Dynamic, .shape = {.kind = Shape3DKind::Cylinder, .radius = 0.2, .halfHeight = 0.05}, .position = {0.0, 0.0, 0.0}, .massKg = 1.0})
        .addBody("rack", {.motionType = BodyMotionType::Dynamic, .shape = {.kind = Shape3DKind::Box, .halfExtents = {0.5, 0.06, 0.06}}, .position = {0.0, -0.35, 0.0}, .massKg = 1.0})
        .addJoint("", "pinion", {.kind = Joint3DKind::Hinge, .anchorAMeters = {0.0, 0.0, 0.0}, .axis = {0.0, 0.0, 1.0}, .enableMotor = true, .motorTargetVelocity = 6.0, .motorMaxForceOrTorque = 50.0})
        .addJoint("", "rack", {.kind = Joint3DKind::Slider, .anchorAMeters = {0.0, -0.35, 0.0}, .axis = {1.0, 0.0, 0.0}})
        .addJoint("pinion", "rack", {.kind = Joint3DKind::RackAndPinion, .axis = {0.0, 0.0, 1.0}, .axisB = {1.0, 0.0, 0.0}, .ratio = 5.0})
        .simulate(40U);
    const auto* rackEnd = rackPinion.findBody(39U, "rack");
    assert(rackEnd != nullptr && std::abs(rackEnd->position[0]) > 0.25);

    clearPhysicsCache(testCacheDir);
    std::cout << "[PASS] Storm Mechanical Mechanisms (Chrono Crank-Slider/GearTrain/FourBar/U-Joint/LinearMotor + Jolt Pulley/RackAndPinion)\n";
}

void testVectorModelingFactoryAndShadowInlineMath() {
    using namespace stucanvas::modeling;
    using namespace stucanvas::art;
    using namespace stucanvas::graphics;
    using namespace stucanvas::shadow;
    using namespace stucanvas::shadow::literals;

    // 1. Test all 16 general-purpose Vector 2D/3D modeling & scientific visualization factories
    const Vector grid = Vector::planeGrid({
        .centerMeters = {0.0, 0.0, -1.0},
        .halfWidthMeters = 7.5,
        .halfHeightMeters = 4.0,
        .minorStepMeters = 1.0,
        .majorEvery = 2U,
    });
    const Vector ring = Vector::circle({
        .centerMeters = {-4.8, 1.6, 0.0},
        .radiusMeters = 0.95,
        .innerRadiusMeters = 0.42,
        .showOutline = true,
        .spokeCount = 6U,
        .spokeAngleDeg = 20.0,
        .fillColor = {0.18F, 0.76F, 0.98F, 1.0F},
    });
    const Vector curvedArrow = Vector::arc({
        .centerMeters = {-4.8, 1.6, 0.05},
        .radiusMeters = 1.18,
        .startAngleDeg = -25.0,
        .endAngleDeg = 135.0,
        .arrowEnd = true,
        .color = {1.0F, 0.78F, 0.22F, 1.0F},
    });
    const Vector rrect = Vector::rect({
        .centerMeters = {-2.2, 1.6, 0.0},
        .widthMeters = 1.5,
        .heightMeters = 0.9,
        .angleDeg = 12.0,
        .cornerRadiusMeters = 0.18,
        .showOutline = true,
        .fillColor = {0.95F, 0.36F, 0.58F, 1.0F},
    });
    const Vector hex = Vector::polygon({
        .centerMeters = {-0.1, 1.6, 0.0},
        .sides = 6U,
        .radiusMeters = 0.72,
        .fillColor = {0.25F, 0.88F, 0.56F, 1.0F},
    });
    const Vector dashed = Vector::line({
        .startMeters = {-6.0, 0.15, 0.0},
        .endMeters = {-2.5, 0.15, 0.0},
        .dashed = true,
        .arrowStart = true,
        .arrowEnd = true,
    });
    const Vector coil = Vector::spring({
        .startMeters = {-2.0, 0.15, 0.0},
        .endMeters = {0.6, 0.15, 0.0},
        .coils = 8U,
        .radiusMeters = 0.22,
    });
    const Vector spiral = Vector::torsionSpring({
        .centerMeters = {1.9, 1.6, 0.0},
        .innerRadiusMeters = 0.12,
        .outerRadiusMeters = 0.72,
        .turns = 3.2,
    });
    const Vector dim = Vector::dimension({
        .startMeters = {-2.0, 0.15, 0.0},
        .endMeters = {0.6, 0.15, 0.0},
        .offsetMeters = -0.45,
    });
    const Vector arrows = Vector::vectorArrows({
        .arrows = {
            {.startMeters = {1.2, 0.0, 0.0}, .endMeters = {2.4, 0.6, 0.0}},
            {.startMeters = {1.2, 0.0, 0.0}, .endMeters = {2.2, -0.5, 0.0}, .color = std::array<float, 4>{1.0F, 0.5F, 0.2F, 1.0F}},
        },
        .flat2d = true,
    });

    // Scalar field for heatmap2d + contourPlot2d
    constexpr std::uint32_t kRows = 12U, kCols = 16U;
    std::vector<double> field(static_cast<std::size_t>(kRows) * kCols, 0.0);
    for (std::uint32_t r = 0; r < kRows; ++r) {
        for (std::uint32_t c = 0; c < kCols; ++c) {
            const double x = (static_cast<double>(c) / static_cast<double>(kCols - 1U)) * 2.0 - 1.0;
            const double y = (static_cast<double>(r) / static_cast<double>(kRows - 1U)) * 2.0 - 1.0;
            field[static_cast<std::size_t>(r) * kCols + c] = std::exp(-(x * x + y * y) * 2.2) + 0.35 * std::sin(x * 3.0) * std::cos(y * 3.0);
        }
    }
    const Vector heat = Vector::heatmap2d({
        .values = field, .rows = kRows, .cols = kCols,
        .originMeters = {-6.2, -3.2, 0.0}, .widthMeters = 2.8, .heightMeters = 2.1,
        .colormap = VectorColormap::Viridis, .showGridLines = true,
    });
    const Vector contours = Vector::contourPlot2d({
        .values = field, .rows = kRows, .cols = kCols,
        .originMeters = {-6.2, -3.2, 0.05}, .widthMeters = 2.8, .heightMeters = 2.1,
        .levelCount = 6U, .colormap = VectorColormap::Turbo,
    });
    const Vector hist = Vector::histogram({
        .samples = {1.1, 1.4, 1.6, 2.0, 2.1, 2.2, 2.5, 2.6, 2.7, 3.0, 3.1, 3.5, 4.0, 4.2},
        .binCount = 6U, .originMeters = {-2.8, -3.2, 0.0}, .widthMeters = 2.5, .maxHeightMeters = 2.0,
    });
    const Vector boxp = Vector::boxPlot({
        .groups = {{1.0, 1.5, 2.0, 2.4, 3.1}, {1.8, 2.2, 2.9, 3.5, 4.2}, {0.6, 1.2, 1.7, 2.1, 2.6}},
        .originMeters = {0.2, -3.2, 0.0}, .widthMeters = 2.4, .heightMeters = 2.0,
    });
    std::vector<double> pAng, pRad;
    for (int i = 0; i < 96; ++i) {
        const double a = (static_cast<double>(i) / 96.0) * 6.283185307179586;
        pAng.push_back(a);
        pRad.push_back(0.55 + 0.45 * std::cos(3.0 * a));
    }
    const Vector polar = Vector::polarPlot({
        .series = {{.anglesRad = pAng, .radii = pRad}},
        .centerMeters = {4.3, 1.5, 0.0}, .maxRadiusMeters = 1.15,
    });
    const Vector radar = Vector::radarChart({
        .series = {
            {.values = {0.9, 0.75, 0.85, 0.65, 0.95}, .color = {0.20F, 0.82F, 1.0F, 1.0F}},
            {.values = {0.6, 0.88, 0.55, 0.92, 0.70}, .color = {1.0F, 0.48F, 0.65F, 1.0F}},
        },
        .centerMeters = {4.5, -2.1, 0.0}, .radiusMeters = 1.15,
    });

    assert(!grid.empty() && !ring.empty() && !curvedArrow.empty() && !rrect.empty() && !hex.empty());
    assert(!dashed.empty() && !coil.empty() && !spiral.empty() && !dim.empty() && !arrows.empty());
    assert(!heat.empty() && !contours.empty() && !hist.empty() && !boxp.empty() && !polar.empty() && !radar.empty());

    // 2. Test Shadow single-line Typst InlineMath + tight outline extraction + caching
    const auto outlineDoc = compileTypstMathOutlines("I = sum_(i=1)^n m_i r_i^2", 30.0, Color(56, 189, 248, 255), true);
    assert(outlineDoc.width > 10.0 && outlineDoc.height > 10.0);
    const auto* outlineGrp = std::get_if<stucanvas::svgx::SvgXGroup>(&outlineDoc.root.payload);
    assert(outlineGrp != nullptr && !outlineGrp->children.empty());
    // Every extracted child MUST be a pure vector SvgXPath outline
    for (const auto& child : outlineGrp->children) {
        assert(std::holds_alternative<stucanvas::svgx::SvgXPath>(child.payload));
    }
    // Cached second call should return identical dimensions
    const auto outlineCached = compileTypstMathOutlines("I = sum_(i=1)^n m_i r_i^2", 30.0, Color(56, 189, 248, 255), true);
    assert(outlineCached.width == outlineDoc.width && outlineCached.height == outlineDoc.height);

    // InlineMath inside a Shadow Row alongside native SkParagraph Text
    const auto hudRow = Row(
        Text("转动惯量 ").fontSize(26_px).fontWeight(FontWeight::Bold).color("#F8FAFC"),
        InlineMath("I = sum_(i=1)^n m_i r_i^2").fontSize(28_px).color("#38BDF8"),
        Text("   |   动能 ").fontSize(26_px).fontWeight(FontWeight::Bold).color("#F8FAFC"),
        InlineMath("E_k = 1/2 I omega^2").fontSize(28_px).color("#FBBF24")
    )
    .align(Align::Center)
    .gap(10_px)
    .padding(16_px, 28_px)
    .background("#0A1324E6")
    .border(1_px, "#2A3E5E")
    .radius(12_px)
    .fontFamily("Noto Sans CJK SC");

    const auto hudDoc = hudRow.toSvgXDocument({.widthPx = 1280.0, .heightPx = 120.0});
    assert(hudDoc.width > 0.0 && hudDoc.height > 0.0);

    // 3. Render combined Vector factory + Shadow InlineMath HUD showcase via GraphicsHub
    GraphicsHub hub({.enableValidation = false});
    const auto vecImg = hub.cmdDraw(DrawRequest{
        .width = 1280U,
        .height = 720U,
        .items = {
            {.geometry = grid}, {.geometry = ring}, {.geometry = curvedArrow},
            {.geometry = rrect}, {.geometry = hex}, {.geometry = dashed},
            {.geometry = coil}, {.geometry = spiral}, {.geometry = dim},
            {.geometry = arrows}, {.geometry = heat}, {.geometry = contours},
            {.geometry = hist}, {.geometry = boxp}, {.geometry = polar}, {.geometry = radar},
        },
        .camera = {
            .projection = CameraProjection::Orthographic,
            .eyePositionMeters = {0.0, 0.0, 10.0},
            .targetPositionMeters = {0.0, 0.0, 0.0},
            .upDirection = {0.0, 1.0, 0.0},
            .orthoLeftMeters = -7.2,
            .orthoRightMeters = 7.2,
            .orthoBottomMeters = -4.05,
            .orthoTopMeters = 4.05,
            .orthographicViewHeightMeters = 8.1,
        },
        .clearColor = {0.032F, 0.048F, 0.082F, 1.0F},
    });
    auto fullHudDoc = Column(hudRow, Spacer()).width(1280_px).height(720_px).padding(16_px).toSvgXDocument({.widthPx = 1280.0, .heightPx = 720.0});
    fullHudDoc.width = 1280.0;
    fullHudDoc.height = 720.0;
    const auto hudImg = hub.cmdDraw(DrawRequest{
        .width = 1280U,
        .height = 720U,
        .items = {{.geometry = SvgX2d(std::move(fullHudDoc))}},
        .clearColor = {0.0F, 0.0F, 0.0F, 0.0F},
    });
    const auto composite = hub.cmdBlendImages(vecImg, {{.image = hudImg, .opacity = 1.0F}}, 1280U, 720U);
    hub.exportPng(composite, "output/vector_factory_and_inline_math.png");

    std::cout << "[PASS] Vector 2D/3D Modeling & Viz Factory (16 builders) + Shadow InlineMath Typst Outlines ("
              << outlineGrp->children.size() << " paths, "
              << outlineDoc.width << "x" << outlineDoc.height << "px) -> output/vector_factory_and_inline_math.png\n";
}

void testStormCalculixAll8IndustrialCapabilities() {
    using namespace stucanvas::storm;
    if (!calculixBackendAvailable()) {
        std::cout << "[SKIP] CalculiX 2.23 not installed\n";
        return;
    }

    const std::string testCacheDir = (std::filesystem::temp_directory_path() / "stucanvas_fea8_cache").string();
    clearPhysicsCache(testCacheDir);
    const PhysicsCachePolicy policy{.enabled = true, .cacheDirectory = testCacheDir};

    // 1. Buckling (*BUCKLE) on slender steel column
    const auto buckle = FeaScene3D{}
        .withHexBoxMesh(8U, 1U, 1U, {0.0, -0.02, -0.02}, {1.0, 0.02, 0.02}, true)
        .withMaterialPreset(FeaMaterialPreset::SteelA36)
        .withAnalysis(FeaAnalysisKind::Buckling)
        .withModalCount(2U)
        .withFixedBox({-0.01, -0.05, -0.05}, {0.01, 0.05, 0.05})
        .withForceBox({0.99, -0.05, -0.05}, {1.01, 0.05, 0.05}, {-1000.0, 0.0, 0.0})
        .withCache(policy)
        .solve();
    // Euler cantilever, effective length 2 m, square section with equal bending inertias.
    const double eulerFactor = std::pow(std::acos(-1.0),2)*200e9*std::pow(0.04,4)/(12*4*1000);
    assert(buckle.solvedElementKind==FeaElementKind::HexC3D20);
    assert(buckle.bucklingLoadFactors.size()==2);
    for (double factor : buckle.bucklingLoadFactors)
        assert(std::abs(factor/eulerFactor-1)<0.03);
    assert(std::abs(buckle.bucklingLoadFactors[1]/buckle.bucklingLoadFactors[0]-1)<1e-4);

    // 2. Dynamic Transient (*DYNAMIC) + Steady-State Harmonic Sweep (*STEADY STATE DYNAMICS)
    const auto dyn = FeaScene3D{}
        .withHexBoxMesh(4U, 1U, 1U, {0.0, -0.03, -0.03}, {0.5, 0.03, 0.03}, false)
        .withMaterialPreset(FeaMaterialPreset::Aluminum6061)
        .withAnalysis(FeaAnalysisKind::DynamicTransient)
        .withDynamicTime(0.004, 0.016)
        .withRayleighDamping(2.0, 1e-5)
        .withFixedBox({-0.01, -0.05, -0.05}, {0.01, 0.05, 0.05})
        .withForceBox({0.49, -0.05, -0.05}, {0.51, 0.05, 0.05}, {0.0, -500.0, 0.0})
        .withCache(policy)
        .solve();
    assert(dyn.dynamicFrames.size() >= 3U && dyn.maxDisplacementMeters > 1e-6);

    const auto harm = FeaScene3D{}
        .withHexBoxMesh(4U, 1U, 1U, {0.0, -0.03, -0.03}, {0.5, 0.03, 0.03}, false)
        .withMaterialPreset(FeaMaterialPreset::Aluminum6061)
        .withAnalysis(FeaAnalysisKind::SteadyStateDynamics)
        .withModalCount(4U)
        .withHarmonicSweep(20.0, 200.0, 5U)
        .withFixedBox({-0.01, -0.05, -0.05}, {0.01, 0.05, 0.05})
        .withForceBox({0.49, -0.05, -0.05}, {0.51, 0.05, 0.05}, {0.0, -100.0, 0.0})
        .withCache(policy)
        .solve();
    assert(!harm.eigenFrequenciesHz.empty() && harm.maxDisplacementMeters > 0.0);

    // 3. Heat Transfer (*HEAT TRANSFER + *FILM + *RADIATE) & Coupled Thermo-Mechanical (*COUPLED TEMPERATURE-DISPLACEMENT)
    const auto heat = FeaScene3D{}
        .withHexBoxMesh(4U, 2U, 2U, {0.0, 0.0, 0.0}, {0.2, 0.05, 0.05}, false)
        .withMaterialPreset(FeaMaterialPreset::Aluminum6061)
        .withAnalysis(FeaAnalysisKind::HeatTransfer)
        .withTemperatureBox({-0.01, -0.01, -0.01}, {0.01, 0.06, 0.06}, 450.0)
        .withConvectionFilmBox({0.19, -0.01, -0.01}, {0.21, 0.06, 0.06}, 80.0, 300.0)
        .withRadiationBox({0.19, -0.01, -0.01}, {0.21, 0.06, 0.06}, 0.85, 300.0)
        .withCache(policy)
        .solve();
    assert(!heat.temperaturesK.empty() && heat.maxTemperatureK > 445.0 && heat.minTemperatureK < 445.0);

    const auto coupled = FeaScene3D{}
        .withHexBoxMesh(4U, 2U, 2U, {0.0, 0.0, 0.0}, {0.2, 0.05, 0.05}, false)
        .withMaterialPreset(FeaMaterialPreset::Aluminum6061)
        .withAnalysis(FeaAnalysisKind::ThermalMechanical)
        .withInitialTemperature(300.0)
        .withFixedBox({-0.01, -0.01, -0.01}, {0.01, 0.06, 0.06})
        .withTemperatureBox({-0.01, -0.01, -0.01}, {0.01, 0.06, 0.06}, 300.0)
        .withTemperatureBox({0.19, -0.01, -0.01}, {0.21, 0.06, 0.06}, 420.0)
        .withCache(policy)
        .solve();
    assert(coupled.maxTemperatureK > 415.0 && coupled.maxDisplacementMeters > 1e-5);

    // 4. Multi-Part Assembly + *TIE + *CONTACT PAIR + Pre-Tension
    const auto partA = TetMesh3D::boxGrid(2U, 2U, 2U, {0.0, 0.0, 0.0}, {0.1, 0.1, 0.1});
    const auto partB = TetMesh3D::boxGrid(2U, 2U, 2U, {0.1, 0.0, 0.0}, {0.2, 0.1, 0.1});
    const auto tieRes = FeaScene3D{}
        .withQuadraticElements(false)
        .addPart("base", partA, makeFeaMaterial(FeaMaterialPreset::SteelA36))
        .addPart("cap", partB, makeFeaMaterial(FeaMaterialPreset::Aluminum6061))
        .withTieContact("cap", "base", 0.02)
        .withFixedBox({-0.01, -0.01, -0.01}, {0.01, 0.11, 0.11})
        .withPretensionBox({0.08, -0.01, -0.01}, {0.12, 0.11, 0.11}, {1.0, 0.0, 0.0}, 2000.0)
        .withForceBox({0.19, -0.01, -0.01}, {0.21, 0.11, 0.11}, {0.0, -3000.0, 0.0})
        .withCache(policy)
        .solve();
    assert(tieRes.maxDisplacementMeters > 1e-7 && tieRes.maxVonMisesPa > 1e5);

    const auto contactRes = FeaScene3D{}
        .withQuadraticElements(false)
        .addPart("lower", TetMesh3D::boxGrid(2U, 2U, 2U, {0.0, 0.0, 0.0}, {0.1, 0.05, 0.1}), makeFeaMaterial(FeaMaterialPreset::SteelA36))
        .addPart("upper", TetMesh3D::boxGrid(2U, 2U, 2U, {0.0, 0.05, 0.0}, {0.1, 0.10, 0.1}), makeFeaMaterial(FeaMaterialPreset::Aluminum6061))
        .withSurfaceContact("upper", "lower", 0.25, 1.0e10)
        .withFixedBox({-0.01, -0.01, -0.01}, {0.11, 0.005, 0.11})
        .withForceBox({-0.01, 0.095, -0.01}, {0.11, 0.11, 0.11}, {0.0, -5000.0, 0.0})
        .withCache(policy)
        .solve();
    assert(contactRes.maxDisplacementMeters > 1e-8 && contactRes.maxVonMisesPa > 1e4);

    // 5. Advanced Materials: Orthotropic Carbon Fiber Composite + Arruda-Boyce Hyperelastic + Norton Creep
    const auto cfrp = FeaScene3D{}
        .withHexBoxMesh(4U, 1U, 1U, {0.0, -0.02, -0.02}, {0.4, 0.02, 0.02}, true)
        .withMaterialPreset(FeaMaterialPreset::CarbonFiberComposite)
        .withFixedBox({-0.01, -0.05, -0.05}, {0.01, 0.05, 0.05})
        .withForceBox({0.39, -0.05, -0.05}, {0.41, 0.05, 0.05}, {0.0, -1000.0, 0.0})
        .withCache(policy)
        .solve();
    assert(cfrp.maxDisplacementMeters > 1e-6 && cfrp.maxVonMisesPa > 1e5);

    auto arrudaMat = makeFeaMaterial(FeaMaterialPreset::SiliconeRubber);
    arrudaMat.kind = FeaMaterialKind::HyperelasticArrudaBoyce;
    arrudaMat.mooneyC10Pa = 0.6e6;
    arrudaMat.arrudaLambdaM = 5.0;
    const auto arrudaRes = FeaScene3D{}
        .withHexBoxMesh(3U, 1U, 1U, {0.0, -0.03, -0.03}, {0.2, 0.03, 0.03}, false)
        .withMaterial(arrudaMat)
        .withFixedBox({-0.01, -0.05, -0.05}, {0.01, 0.05, 0.05})
        .withForceBox({0.19, -0.05, -0.05}, {0.21, 0.05, 0.05}, {0.0, -40.0, 0.0})
        .withCache(policy)
        .solve();
    assert(arrudaRes.maxDisplacementMeters > 1e-4);

    auto creepMat = makeFeaMaterial(FeaMaterialPreset::SteelA36);
    creepMat.kind = FeaMaterialKind::ViscoplasticCreep;
    creepMat.creepA = 1.0e-26;
    creepMat.creepN = 3.0;
    const auto creepRes = FeaScene3D{}
        .withHexBoxMesh(3U, 1U, 1U, {0.0, -0.02, -0.02}, {0.2, 0.02, 0.02}, false)
        .withMaterial(creepMat)
        .withFixedBox({-0.01, -0.05, -0.05}, {0.01, 0.05, 0.05})
        .withForceBox({0.19, -0.05, -0.05}, {0.21, 0.05, 0.05}, {20000.0, 0.0, 0.0})
        .withCache(policy)
        .solve();
    assert(creepRes.maxDisplacementMeters > 1e-7);

    // 6. Industrial Element Types: S8R Thin Shell + B32 Timoshenko Beam + *RIGID BODY
    const auto shellRes = FeaScene3D{}
        .withShellGridMesh(4U, 4U, {0.0, 0.0}, {0.4, 0.4}, 0.0, 0.008)
        .withMaterialPreset(FeaMaterialPreset::Aluminum6061)
        .withFixedBox({-0.01, -0.01, -0.05}, {0.01, 0.41, 0.05})
        .withPressureBox({0.0, 0.0, -0.05}, {0.4, 0.4, 0.05}, {0.0, 0.0, 1.0}, 15000.0)
        .withCache(policy)
        .solve();
    assert(shellRes.maxDisplacementMeters > 1e-5);

    const auto beamRes = FeaScene3D{}
        .withBeamChain({{0.0, 0.0, 0.0}, {0.25, 0.0, 0.0}, {0.5, 0.0, 0.0}, {0.75, 0.0, 0.0}, {1.0, 0.0, 0.0}}, 0.04, 0.06)
        .withMaterialPreset(FeaMaterialPreset::SteelA36)
        .withFixedBox({-0.01, -0.05, -0.05}, {0.01, 0.05, 0.05})
        .withForceBox({0.99, -0.05, -0.05}, {1.01, 0.05, 0.05}, {0.0, -800.0, 0.0})
        .withCache(policy)
        .solve();
    assert(beamRes.maxDisplacementMeters > 1e-5);

    // 7. Complex Loads & Constraints: Centrifugal (*DLOAD CENTRIF) + Symmetry Plane + *RIGID BODY + *EQUATION MPC
    const auto centrifRes = FeaScene3D{}
        .withHexBoxMesh(4U, 1U, 1U, {0.05, -0.02, -0.02}, {0.35, 0.02, 0.02}, true)
        .withMaterialPreset(FeaMaterialPreset::TitaniumTi6Al4V)
        .withFixedBox({0.04, -0.05, -0.05}, {0.06, 0.05, 0.05})
        .withSymmetryPlane(2U, 0.0, 0.002)
        .withCentrifugalLoad({0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 600.0)
        .withRigidBodyBox({0.34, -0.05, -0.05}, {0.36, 0.05, 0.05}, {0.35, 0.0, 0.0}, {100.0, 0.0, 0.0})
        .withCache(policy)
        .solve();
    assert(centrifRes.maxDisplacementMeters > 1e-6 && centrifRes.maxVonMisesPa > 1e5);

    // 8. One-Way OpenFOAM -> CalculiX FSI
    if (openFoamBackendAvailable()) {
        const auto foam = OpenFoamScene2D{}
            .withGrid(12U, 12U, 0.01)
            .withBoundaryMode(FoamBoundaryMode::LidDrivenCavity)
            .withLidVelocity(8.0)
            .withCache(policy)
            .simulate(6U);
        const auto fsiRes = FeaScene3D{}
            .withHexBoxMesh(4U, 2U, 1U, {0.0, 0.0, -0.02}, {0.2, 0.4, 0.02}, false)
            .withMaterialPreset(FeaMaterialPreset::AbsPlastic)
            .withFixedBox({-0.01, -0.01, -0.05}, {0.21, 0.01, 0.05})
            .withFluidLoadFromOpenFoam(foam, {0.0, 0.2, -0.05}, {0.2, 0.41, 0.05}, 1.225, 20.0)
            .withCache(policy)
            .solve();
        assert(fsiRes.maxDisplacementMeters > 1e-8);
    }

    clearPhysicsCache(testCacheDir);
    std::cout << "[PASS] Storm CalculiX 2.23 Full Industrial FEA (All 8 Capabilities: Buckling="
              << buckle.bucklingLoadFactors[0] << "x, Dynamic=" << dyn.dynamicFrames.size()
              << " frames, Heat=" << heat.minTemperatureK << "-" << heat.maxTemperatureK
              << "K, Contact/Tie, CFRP/Arruda/Creep, C3D20R/S8R/B32, Centrifugal, OpenFOAM-FSI)\n";
}

void testGraphicsMsaaAndEpochGc() {
    using namespace stucanvas::modeling;
    using namespace stucanvas::art;
    using namespace stucanvas::graphics;
    using namespace stucanvas::shadow;
    using namespace stucanvas::shadow::literals;

    GraphicsHub hub({.enableValidation = true});
    const std::uint8_t maxMsaa = hub.maxSupportedMsaaSamples();
    assert(maxMsaa >= 1U);
    assert(hub.defaultMsaaSamples() == std::min<std::uint8_t>(8U, maxMsaa));

    const auto triMesh = Mesh3d::box({.x = 1.0, .y = 1.0, .z = 1.0}, true).rotate({.x = 22.0, .y = 35.0});
    const auto triArt = VectorArtNode{}.primary({0.25F, 0.78F, 0.98F, 1.0F}).shading(VectorShadingMode::Lit);
    const auto vecObj = Vector::fromMesh(triMesh, triArt).toRenderObject();
    const auto shadowDoc = Box(Text("MSAA 8x").fontSize(28_px).color("#F8FAFC"))
        .padding(16_px).radius(12_px).background("#1E293B").toSvgX2d({.widthPx = 320.0, .heightPx = 180.0});

    // Test user-adjustable MSAA across 8x, 4x, 2x, 1x for both Vector 3D and Skia SVGX
    for (std::uint8_t s : std::array<std::uint8_t, 4>{8U, 4U, 2U, 1U}) {
        hub.setDefaultMsaaSamples(s);
        assert(hub.defaultMsaaSamples() == std::min<std::uint8_t>(s, maxMsaa));
        const GpuImageHandle vImg = hub.cmdDraw({
            .width = 320U,
            .height = 180U,
            .objects = {vecObj},
            .camera = {.eyePositionMeters = {0.0, 0.8, 3.0}, .targetPositionMeters = {0.0, 0.0, 0.0}},
            .clearColor = {0.04F, 0.06F, 0.12F, 1.0F},
        });
        const GpuImageHandle sImg = hub.cmdDraw({
            .width = 320U,
            .height = 180U,
            .items = {{.geometry = shadowDoc}},
            .msaaSamples = s,
        });
        const GpuImageHandle comp = hub.cmdBlendImages(vImg, {{.image = sImg, .opacity = 1.0F}}, 320U, 180U);
        assert(static_cast<bool>(comp));
        hub.submitAndReclaim();
    }

    // Verify Epoch-delayed GC pool reuse across 40 consecutive 8x MSAA frames (steady-state bounded pool, zero leak)
    hub.setDefaultMsaaSamples(8U);
    std::uint64_t totalAfter15 = 0ULL;
    for (int f = 0; f < 40; ++f) {
        const GpuImageHandle vImg = hub.cmdDraw({
            .width = 320U,
            .height = 180U,
            .objects = {vecObj},
            .camera = {.eyePositionMeters = {0.0, 0.8, 3.0}, .targetPositionMeters = {0.0, 0.0, 0.0}},
            .clearColor = {0.04F, 0.06F, 0.12F, 1.0F},
        });
        const GpuImageHandle sImg = hub.cmdDraw({
            .width = 320U,
            .height = 180U,
            .items = {{.geometry = shadowDoc}},
        });
        const auto frame = hub.cmdBlendImages(vImg, {{.image = sImg, .opacity = 1.0F}}, 320U, 180U);
        hub.submitAndReclaim();
        // Compare completed frames. graphics_pool_stress separately exercises the async queue.
        const auto pixels = hub.readbackRgba(frame);
        assert(pixels.size() == 320U * 180U * 4U);
        if (f == 14) {
            const VramStats mid = hub.vramStats();
            totalAfter15 = mid.activeImages + mid.pooledImages;
        }
    }

    const VramStats stats = hub.vramStats();
    const std::uint64_t totalAfter40 = stats.activeImages + stats.pooledImages;
    assert(stats.validationErrors == 0ULL);
    // Each frame uses 6 GPU images (Vector 1x+MSAA+Depth, Skia 1x+MSAA, Blend 1x); allow 1 in-flight batch jitter
    assert(totalAfter40 <= totalAfter15 + 8ULL);
    std::cout << "[PASS] GraphicsHub Rasterizer MSAA (default=" << static_cast<int>(hub.defaultMsaaSamples())
              << "x, max=" << static_cast<int>(maxMsaa) << "x, Vector+Skia->1x resolve, Epoch GC steady-state="
              << totalAfter15 << "->" << totalAfter40 << " imgs, validationErrors=0)\n";
}

} // namespace

int main() {
    testFbipCopyOnWrite();
    testFlexboxAndCalc();
    testGridLayout();
    testStackAndAbsolute();
    testHtmlTableAlignment();
    testNativeTextVectorizationAndSkiaFx();
    testRenderArtShowcaseViaGraphicsHub();
    testRenderSciVizShowcaseViaGraphicsHub();
    testStatelessAnimationsAndIncrementalCache();
    testModelingFbipCowZeroCopy();
    testVector3dRasterizerShowcase();
    testVectorFieldsAnimationsAndShaders();
    testVortexBidirectionalArtBinding();
    testRenderObjectResourceArtBindingDraw();
    testVector3dChartsShowcase();
    testIntervalPointCloudToSvgXShadowVector();
    testTextureCanvasBranches();
    testProceduralModelingTexturesAndPostProcess();
    testDecoupledFbipPhysicsAndCrossProcessCache();
    testPhysicsJointsForceFieldsClothAndRaycast();
    testMultiphysicsSixBackendFbipPipeline();
    testStormIndustrialFeaAndStressCloud();
    testStormHBeamAluminum6061Fea();
    testStormFluidGasCfdAndKarmanVortex();
    testStormLiquidTurbulenceThermalAndBlast();
    testStormCharacterSkeletonSkinHairIpc();
    testStormVehicleAndOpenFoamIndustrialSolvers();
    testStormMechanicalMechanismsChronoAndJolt();
    testVectorModelingFactoryAndShadowInlineMath();
    testStormCalculixAll8IndustrialCapabilities();
    testGraphicsMsaaAndEpochGc();
    std::cout << "All Shadow tests passed!\n";
    return 0;
}
