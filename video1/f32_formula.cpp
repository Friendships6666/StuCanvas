#include <algorithm>
#include <array>
#include <bit>
#include <bitset>
#include <cmath>
#include <cstdint>
#include <format>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

import stucanvas;

namespace {
using namespace stucanvas::modeling;
using namespace stucanvas::graphics;
using namespace stucanvas::svgx;
constexpr unsigned fps = 60;
constexpr double fadeStart = 19.0;
constexpr double demoStart = 20.0;
constexpr double fractionHighlight = 22.0;
constexpr double highlightDuration = 2.0;
constexpr double fractionStart = fractionHighlight + highlightDuration;
constexpr int stepsUp = 16;
constexpr int changes = 2 * stepsUp;
static_assert(changes >= 30);
constexpr double stepSeconds = 0.4;
constexpr double sweepDuration = changes * stepSeconds;
constexpr double exponentHighlight = fractionStart + sweepDuration + 1.0;
constexpr double exponentStart = exponentHighlight + highlightDuration;
constexpr unsigned frames = static_cast<unsigned>((exponentStart + sweepDuration + 2.0) * fps + 0.5);
constexpr int baseExponent = 128;
constexpr int baseFraction = 4788176;
constexpr auto bits = std::bit_cast<std::uint32_t>(3.14159f);
static_assert(bits == 0x40490fd0u && ((bits >> 23) & 255u) == 128u && (bits & 0x7fffffu) == 4788176u);

constexpr auto preamble = R"typ(#set page(width: 1920pt, height: 1080pt, margin: 0pt, fill: none)
#set text(fill: rgb("#eaf2f9"))
#let sg(body) = text(fill: rgb("#ffb072"), body)
#let ex(body) = text(fill: rgb("#5dddcd"), body)
#let fr(body) = text(fill: rgb("#83abff"), body)
)typ";

struct Row {
    std::string_view symbolic, substituted, result;
};
constexpr std::array<Row, 4> rows{{
    {R"($(-1)^(#sg[$s$])$)", R"($(-1)^(#sg[$0$])$)", "$1$"},
    {R"($#ex[$E$] - 127$)", R"($#ex[$(10000000)_2$] - 127$)", "$1$"},
    {R"($1 + frac(#fr[$F$], 2^23)$)", R"($1 + frac(#fr[$(10010010000111111010000)_2$], 2^23)$)", "$1.5707950592041015625$"},
    {R"($(-1)^(#sg[$s$]) times 2^(#ex[$E$] - 127) times M$)",
     "$1 times 2^1 times 1.5707950592041015625$", "$3.141590118408203125$"},
}};

double evaluate(int exponent, int fraction) {
    return std::ldexp(1.0 + std::ldexp(static_cast<double>(fraction), -23), exponent - 127);
}

double ease(double t) {
    t = std::clamp(t, 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

std::string demoFormula(double t) {
    const bool exponentSweep = t >= exponentStart;
    const double elapsed = t - (exponentSweep ? exponentStart : fractionStart);
    const double phase = std::clamp(elapsed / stepSeconds, 0.0, static_cast<double>(changes));
    const int step = std::min(changes, static_cast<int>(phase + 1e-9));
    const auto offset = [](int i) { return i <= stepsUp ? i : changes - i; };
    const auto exponent = [&](int i) { return baseExponent + (exponentSweep ? offset(i) : 0); };
    const auto fraction = [&](int i) { return baseFraction + (exponentSweep ? 0 : offset(i)); };
    const auto value = [&](int i) { return evaluate(exponent(i), fraction(i)); };
    const bool moving = elapsed >= 0.0 && step < changes;
    const int direction = moving ? offset(step + 1) - offset(step) : 0;
    const auto rate = [&](int i) { return i < changes ? std::abs(value(i + 1) - value(i)) / stepSeconds : 0.0; };
    const double speed = moving ? std::lerp(rate(step), rate(step + 1), std::clamp(phase - step, 0.0, 1.0)) : 0.0;
    const double peak = evaluate(baseExponent + stepsUp - 1, baseFraction) / stepSeconds;
    const double mix = std::round(32.0 * std::clamp(std::log1p(speed) / std::log1p(peak), 0.0, 1.0)) / 32.0;
    const auto color = [mix](int green, int red) { return static_cast<int>(std::lround(std::lerp(double(green), double(red), mix))); };
    const auto rgb = std::format("{:02x}{:02x}{:02x}", color(100,255), color(224,91), color(143,95));
    const auto arrow = [&](bool active) -> std::string_view {
        if (!active || direction == 0) return "";
        return direction > 0 ? "$arrow.t$" : "$arrow.b$";
    };
    return std::format(
        "#place(top + center, dy: 442pt)[$(-1)^(#sg[$0$]) times "
        "2^(#ex[${}$#box(width: 26pt)[{}]] - 127) times "
        "(1 + frac(#fr[$({})_2$#box(width: 28pt)[{}]], 2^23))$]\n"
        "#place(top + center, dy: 704pt)[$= #text(fill: rgb(\"#{}\"))[$ {:.9f} $]$]",
        exponent(step), arrow(exponentSweep), std::bitset<23>(static_cast<unsigned>(fraction(step))).to_string(),
        arrow(!exponentSweep), rgb, value(step));
}

struct Track {
    std::uint32_t node;
    double start, duration, eraseAt;
};

class Sequence {
public:
    explicit Sequence(double scale) : scale_(scale) {
        composite_ = dag.createSvgX(background());
        add(R"typ($
  (-1)^(underbrace(#sg[$s$], #sg[#text(size: 25pt)[Sign bit]]))
  times 2^(underbrace(#ex[$E$], #ex[#text(size: 25pt)[Biased exponent]]) - 127)
  times (1 + frac(underbrace(#fr[$F$], #fr[#text(size: 25pt)[Fraction field]]), 2^23))
$)typ", 0, 103, 67, 0.1, 3.5, true);
        for (std::size_t i = 0; i < rows.size(); ++i) {
            const auto& row = rows[i];
            const double n = static_cast<double>(i);
            const int y = 357 + static_cast<int>(i) * 129;
            const double start = 8.2 + 1.88*n;
            add(row.symbolic, 230, y, 49, 3.85 + 0.73*n, 0.70, false, start);
            add(row.substituted, 230, y, 49, start + 0.32, 0.80);
            add("$=$", 1030, y, 49, start + 0.99, 0.22);
            add(row.result, 1110, y, 49, start + 1.18, i + 1 == rows.size() ? 1.20 : 0.58);
        }
        demoBody_ = demoFormula(demoStart);
        demoSource_ = dag.createSvgX(typeset(demoBody_, 58));
        demoWriter_ = writer(demoSource_);
        fractionBox_ = outline(960, 410, 1560, 476, "#83abff");
        exponentBox_ = outline(541, 421, 627, 474, "#5dddcd");
    }

    GpuImageHandle frame(GraphicsHub& hub, unsigned w, unsigned h, double t) {
        auto doc = background();
        struct Layer { std::uint32_t node; double opacity; };
        std::vector<Layer> visible;
        for (const Track& track : tracks_) {
            const double sceneOpacity = track.node == tracks_.front().node ? 1.0
                : 1.0 - ease((t - fadeStart) / (demoStart - fadeStart));
            const double opacity = sceneOpacity * (track.eraseAt < 0 ? 1.0 : 1.0 - ease((t - track.eraseAt) / 0.32));
            const double p = (t - track.start) / track.duration;
            if (p <= 0 || opacity <= 0) continue;
            dag.modifySvgXWrite({.nodeId = track.node, .progress = std::min(1.0, p)});
            visible.push_back({track.node, opacity});
        }
        if (t >= demoStart) {
            auto body = demoFormula(t);
            if (body != demoBody_) {
                dag.modifySvgX(demoSource_, typeset(body, 58));
                demoBody_ = std::move(body);
            }
            dag.modifySvgXWrite({.nodeId = demoWriter_, .progress = std::min(1.0, (t - demoStart) / 1.6)});
            visible.push_back({demoWriter_, 1.0});
            const auto highlight = [&](std::uint32_t node, double elapsed) {
                if (elapsed <= 0.0 || elapsed >= highlightDuration) return;
                constexpr double strokeDuration = 0.70;
                const double progress = std::min({1.0, elapsed / strokeDuration,
                    (highlightDuration - elapsed) / strokeDuration});
                dag.modifySvgXWrite({.nodeId = node, .progress = progress});
                visible.push_back({node, 1.0});
            };
            highlight(fractionBox_, t - fractionHighlight);
            highlight(exponentBox_, t - exponentHighlight);
        }
        dag.evaluate();
        auto& children = doc.root.asGroup().children;
        for (const auto& layer : visible) {
            auto root = dag.svgx(layer.node).root;
            if (layer.opacity < 1.0) root.asGroup().opacity *= layer.opacity;
            children.push_back(std::move(root));
        }
        dag.modifySvgX(composite_, std::move(doc));
        return hub.cmdDraw({.width = w, .height = h, .dag = &dag, .items = {{.nodeId = composite_}}});
    }

private:
    GeoArtDag dag;
    double scale_;
    std::uint32_t composite_{}, demoSource_{}, demoWriter_{};
    std::uint32_t fractionBox_{}, exponentBox_{};
    std::string demoBody_;
    std::vector<Track> tracks_;

    SvgXDocument background() const {
        auto doc = parseSvgX("<svg xmlns='http://www.w3.org/2000/svg' width='1920' height='1080'><path fill='#070d14' d='M0 0H1920V1080H0Z'/></svg>");
        doc.width *= scale_;
        doc.height *= scale_;
        doc.root.asGroup().transform.sx *= scale_;
        doc.root.asGroup().transform.sy *= scale_;
        return doc;
    }

    std::uint32_t outline(int left, int top, int right, int bottom, std::string_view color) {
        const auto source = dag.createSvgX(parseSvgX(std::format(
            "<svg xmlns='http://www.w3.org/2000/svg' width='1920' height='1080'>"
            "<path fill='none' stroke='{}' stroke-width='2.5' "
            "d='M{} {} H{} V{} H{} Z'/></svg>", color, left, top, right, bottom, left)));
        return dag.createSvgXWrite({.svgxNodeId = source, .config = {
            .strokeRatio = 1.0, .strokeEasing = SvgXWriteEasing::Linear,
        }});
    }

    static SvgXDocument typeset(std::string_view body, int size) {
        std::string typst = preamble;
        typst += std::format("#set text(size: {}pt)\n", size);
        typst += body;
        return createSVGXFromTypstString({.typstUtf8 = typst,
            .targetCanvasRect = {.maxX = 1920, .maxY = 1080}});
    }

    static SvgXDocument layout(std::string_view body, int x, int y, int size, bool centered) {
        return typeset(std::format("#place(top + {}, dx: {}pt, dy: {}pt)[{}]",
            centered ? "center" : "left", x, y, body), size);
    }

    std::uint32_t writer(std::uint32_t source) {
        return dag.createSvgXWrite({.svgxNodeId = source, .config = {
            .strokeRatio = 0.74, .fillStartRatio = 0.56, .order = SvgXWriteOrder::Staggered,
            .lagRatio = 0.38, .strokeEasing = SvgXWriteEasing::Linear, .synthesizedStrokeWidth = 1.25,
        }});
    }

    void add(std::string_view body, int x, int y, int size, double start, double duration,
             bool centered = false, double eraseAt = -1.0) {
        const auto source = dag.createSvgX(layout(body, x, y, size, centered));
        tracks_.push_back({writer(source), start, duration, eraseAt});
    }
};
} // namespace

int main(int argc, char** argv) try {
    if (argc < 2 || argc > 3) throw std::invalid_argument("usage: stucanvas_f32_formula_video OUTPUT [PREVIEW_SECONDS]");
    const bool preview = argc == 3;
    const double t = preview ? std::stod(argv[2]) : 0.0;
    if (!std::isfinite(t)) throw std::invalid_argument("preview time must be finite");
    const unsigned scale = preview ? 1u : 4u;
    const unsigned w = 1920u * scale, h = 1080u * scale;
    GraphicsHub hub({.enableValidation = false});
    Sequence sequence(scale);
    if (preview) {
        hub.exportPng(sequence.frame(hub, w, h, t), argv[1]);
        hub.submitAndReclaim();
        return 0;
    }
    const auto encoder = hub.createVideoEncoder({.outputPath = argv[1], .width = w, .height = h,
        .fps = fps, .bitrate = 65000000, .gopSize = fps, .codec = VideoCodecKind::HEVC});
    for (unsigned i = 0; i < frames; ++i) {
        hub.cmdEncodeVideoFrame(encoder, sequence.frame(hub, w, h, static_cast<double>(i) / fps), i);
        hub.submitAndReclaim();
        if (i % fps == 0) std::cerr << "Frame " << i << " / " << frames << '\n';
    }
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
