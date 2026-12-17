#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <format>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

import stucanvas;

namespace {
using namespace stucanvas::art;
using namespace stucanvas::geometry;
using namespace stucanvas::graphics;
using namespace stucanvas::svgx;
using Interval = StuPlot::IntervalSet<double>;
constexpr unsigned fps = 60, frames = 24 * fps;
constexpr double axisX = 380, axisY = 826, dx = 244, dy = 132;
constexpr auto blue = "#83abff";
constexpr auto teal = "#5dddcd";
constexpr auto white = "#eaf2f9";

double ease(double x) {
    x = std::clamp(x, 0.0, 1.0);
    return x*x*(3.0-2.0*x);
}

struct Track { std::uint32_t node; double start, duration, end; };

class Scene {
public:
    explicit Scene(unsigned scale) : scale_(scale), w_(1920*scale), h_(1080*scale) {
        background_ = svg("<path fill='#070d14' d='M0 0H1920V1080H0Z'/>");
        composite_ = dag_.createSvgX(background_);
        label("E", 245, 220, 55, teal, 0.1, 8.0);
        label("$(00000000)_2$", 540, 220, 54, teal, 0.5, 8.0);
        label("$0$", 540, 305, 42, white, 1.2, 8.0);
        label("$(11111111)_2$", 1380, 220, 54, teal, 0.9, 8.0);
        label("$255$", 1380, 305, 42, white, 1.5, 8.0);
        path("M780 254H1140", teal, 2, 0.8, 8.0);
        label("F", 245, 490, 55, blue, 2.0, 8.0);
        label("$(00000000000000000000000)_2$", 540, 505, 36, blue, 2.3, 8.0);
        label("$0$", 540, 578, 42, white, 3.2, 8.0);
        label("$(11111111111111111111111)_2$", 1380, 505, 36, blue, 2.7, 8.0);
        label("$8388607$", 1380, 578, 42, white, 3.5, 8.0);
        path("M840 530H1080", blue, 2, 2.6, 8.0);
        label("Min positive", 540, 746, 28, white, 4.6, 8.0);
        label("Max finite", 1380, 746, 28, white, 4.6, 8.0);
        label("$1.40129846 times 10^(-45)$", 540, 800, 58, white, 5.0, 8.0);
        label("$3.40282347 times 10^38$", 1380, 800, 58, white, 5.4, 8.0);

        constexpr std::array base{1048576, 2097152, 4194304};
        for (int row = 0; row < 3; ++row) {
            const int y = 265 + 245*row;
            const int subdivisions = 8 >> row;
            const double start = 8.4 + 1.25*row;
            path(std::format("M440 {}H1450", y), "#48617a", 2.0, start, 15.2);
            for (int i = 0; i <= subdivisions; ++i) {
                const int x = 440 + i*1010/subdivisions;
                path(std::format("M{} {}v34", x, y-17), blue, 4, start+0.25+0.075*i, 15.2);
            }
            label(std::format("${}$", base[static_cast<std::size_t>(row)]), 440, y+42, 35, white, start+0.5, 15.2);
            label(std::format("${}$", base[static_cast<std::size_t>(row)]+1), 1450, y+42, 35, white, start+0.5, 15.2);
            label(std::array{"$0.125$", "$0.25$", "$0.5$"}[static_cast<std::size_t>(row)],
                  1620, y-14, 40, blue, start+0.8, 15.2);
        }
        label("Gap", 1620, 165, 29, white, 8.4, 15.2);

        path("M380 190V826H1600", "#718398", 2, 15.5, 30);
        for (int i = 0; i < 5; ++i) {
            const auto x = axisX + dx*i;
            const auto y = axisY - dy*i;
            path(std::format("M380 {}H1600", y), "#263645", 1.5, 15.8+0.12*i, 30);
            path(std::format("M{} 190V826", x+244), "#263645", 1.5, 15.8+0.12*i, 30);
            label(std::format("$2^{}$", 20+i), static_cast<int>(x), 851, 37, white, 16+0.12*i, 30);
            label(std::array{"$0.125$", "$0.25$", "$0.5$", "$1$", "$2$"}[static_cast<std::size_t>(i)],
                  290, static_cast<int>(y)-22, 36, white, 16+0.12*i, 30);
        }
        label("Gap (log scale)", 295, 127, 28, blue, 16.1, 30);
        label("Magnitude (log scale)", 1010, 941, 29, white, 16.1, 30);
        label("$2^25$", 1600, 851, 37, white, 16.7, 30);

        // Equal width in log2 magnitude; each bin is a binary32 spacing plateau.
        plot_ = dag_.createParametricPlot2({
            .xFunc = [](const Interval& t) { return t * dx + axisX; },
            .yFunc = [](const Interval& t) {
                const auto& interval = t.intervals.front();
                const auto level = [](double x) { return std::floor(x); };
                return Interval(StuPlot::Interval<double>(axisY-dy*level(std::nextafter(interval.upper, interval.lower)),
                                                          axisY-dy*level(interval.lower)));
            },
            .tMin = 0, .tMax = 8, .xMin = axisX, .xMax = 1599.75,
            .yMin = axisY-4*dy, .yMax = axisY, .pointSpacing = 0.5, .maxDepth = 20,
        });
        dag_.modifyArt(plot_, dag_.createArt(ArtPayload{VectorArtNode{
            .primaryColor = {0.514f, 0.671f, 1.f, 1.f}, .shadingMode = VectorShadingMode::Unlit,
            .strokeWidthPx = 2.6f * static_cast<float>(scale), .aaFeatherPx = 0.8f * static_cast<float>(scale),
            .enableLighting = false, .depthTest = false, .depthWrite = false,
        }}));
        dag_.evaluate();
        const auto count = dag_.assets().pointCloud2(dag_.node(plot_).output).count;
        // StuPlot snaps to the half-pixel lattice and deduplicates coincident samples.
        if (count < 2400) throw std::runtime_error("Incomplete high-depth ULP plot");
        std::cerr << "DAG plot: " << count << " points at depth 20\n";
    }

    GpuImageHandle frame(GraphicsHub& hub, double t) {
        auto doc = background_;
        auto& children = doc.root.asGroup().children;
        std::vector<std::pair<std::uint32_t,double>> visible;
        for (const auto& track : tracks_) {
            if (t <= track.start || t >= track.end) continue;
            dag_.modifySvgXWrite({.nodeId = track.node, .progress = std::clamp((t-track.start)/track.duration,0.0,1.0)});
            visible.emplace_back(track.node, ease((track.end-t)/0.65));
        }
        dag_.evaluate();
        for (const auto& [node, opacity] : visible) {
            auto root = dag_.svgx(node).root;
            root.asGroup().opacity *= opacity;
            children.push_back(std::move(root));
        }
        doc.width *= scale_;
        doc.height *= scale_;
        doc.root.asGroup().transform.sx *= scale_;
        doc.root.asGroup().transform.sy *= scale_;
        dag_.modifySvgX(composite_, std::move(doc));
        auto image = hub.cmdDraw({.width=w_, .height=h_, .dag=&dag_, .items={{.nodeId=composite_}}});
        if (t <= 17.0) return image;
        if (!graph_) {
            const Mat4dColMajor projection{.cols={2.0/1920,0,0,0, 0,2.0/1080,0,0, 0,0,1,0, -1,-1,0.5,1}};
            graph_ = hub.cmdDraw({.width=w_, .height=h_, .dag=&dag_, .items={{.nodeId=plot_}},
                .viewProjectionMatrixColMajor=projection, .useExplicitViewProjection=true, .clearColor={0,0,0,0}});
        }
        return hub.cmdBlendImages(image, {{.image=graph_, .opacity=static_cast<float>(ease((t-17.0)/1.05))}}, w_, h_);
    }

private:
    GeoArtDag dag_;
    unsigned scale_, w_, h_;
    SvgXDocument background_;
    std::uint32_t composite_{}, plot_{};
    GpuImageHandle graph_;
    std::vector<Track> tracks_;

    static SvgXDocument svg(std::string_view body) {
        return parseSvgX(std::format("<svg xmlns='http://www.w3.org/2000/svg' width='1920' height='1080'>{}</svg>",body));
    }

    void add(SvgXDocument doc, double start, double duration, double end, bool stroke) {
        const auto src = dag_.createSvgX(std::move(doc));
        const auto writer = dag_.createSvgXWrite({.svgxNodeId=src, .config={
            .strokeRatio=stroke ? 1.0 : 0.74, .fillStartRatio=0.55,
            .order=SvgXWriteOrder::Staggered, .lagRatio=0.35,
            .strokeEasing=SvgXWriteEasing::Linear, .synthesizedStrokeWidth=1.25,
        }});
        tracks_.push_back({writer,start,duration,end});
    }

    void label(std::string_view body, int x, int y, int size, std::string_view color, double start, double end) {
        const auto typ = std::format("#set page(width: 1920pt, height: 1080pt, margin: 0pt, fill: none)\n"
            "#set text(size: {}pt, fill: rgb(\"{}\"))\n#place(top + center, dx: {}pt, dy: {}pt)[{}]",
            size,color,x-960,y,body);
        add(createSVGXFromTypstString({.typstUtf8=typ,.targetCanvasRect={.maxX=1920,.maxY=1080}}),start,0.85,end,false);
    }

    void path(std::string_view d, std::string_view color, double width, double start, double end) {
        add(svg(std::format("<path fill='none' stroke='{}' stroke-width='{}' d='{}'/>", color,width,d)),start,0.45,end,true);
    }
};
} // namespace

int main(int argc, char** argv) try {
    if (argc < 2 || argc > 3) throw std::invalid_argument("usage: stucanvas_f32_range_video OUTPUT [PREVIEW_SECONDS]");
    const bool preview = argc == 3;
    const double t = preview ? std::stod(argv[2]) : 0.0;
    if (!std::isfinite(t)) throw std::invalid_argument("preview time must be finite");
    GraphicsHub hub({.enableValidation=false});
    Scene scene(preview ? 1u : 4u);
    if (preview) {
        hub.exportPng(scene.frame(hub,t),argv[1]);
        hub.submitAndReclaim();
        return 0;
    }
    const auto encoder = hub.createVideoEncoder({.outputPath=argv[1], .width=7680, .height=4320,
        .fps=fps, .bitrate=65000000, .gopSize=fps, .codec=VideoCodecKind::HEVC});
    for (unsigned i=0; i<frames; ++i) {
        hub.cmdEncodeVideoFrame(encoder,scene.frame(hub,static_cast<double>(i)/fps),i);
        hub.submitAndReclaim();
        if (i%fps==0) std::cerr << "Frame " << i << " / " << frames << '\n';
    }
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
