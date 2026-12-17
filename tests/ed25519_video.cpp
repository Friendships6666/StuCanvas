#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

import stucanvas;

namespace {
using namespace stucanvas::geometry;
using namespace stucanvas::graphics;
using namespace stucanvas::svgx;
namespace fs = std::filesystem;
constexpr std::uint32_t width = 3840, height = 2160;
constexpr int samples = 49;

struct Scene { std::string tag, title, equation, caption, narration; };

std::vector<Scene> readStory(const fs::path& path) {
    std::ifstream input(path);
    std::vector<Scene> story;
    for (std::string line; std::getline(input, line);) {
        if (line.empty()) continue;
        std::istringstream parts(line);
        Scene s;
        for (auto* field : {&s.tag, &s.title, &s.equation, &s.caption, &s.narration}) {
            if (!std::getline(parts, *field, '\t') || field->empty()) throw std::runtime_error("Invalid story row");
        }
        if (parts.peek() != std::char_traits<char>::eof()) throw std::runtime_error("Unexpected story field");
        story.push_back(std::move(s));
    }
    if (story.empty()) throw std::runtime_error("Empty story");
    return story;
}

std::string quote(std::string_view text) {
    std::string out = "\"";
    for (char c : text) {
        if (c == '"' || c == '\\') out += '\\';
        out += c;
    }
    return out + '"';
}

std::string_view accent(int i) {
    constexpr std::array palette{"#59F4CB", "#FF966E", "#6BCAFF", "#FAD37C", "#59F4CB", "#6BCAFF",
        "#FF966E", "#C7B6FF", "#FAD37C", "#6BCAFF", "#59F4CB"};
    return palette[static_cast<std::size_t>(i) % palette.size()];
}

std::string svgStart() {
    return "<svg xmlns='http://www.w3.org/2000/svg' width='3840' height='2160' viewBox='0 0 1920 1080'>";
}

std::string backdrop(int i, int total) {
    std::ostringstream s;
    s << svgStart() << R"(<defs><linearGradient id='base' x2='100%' y2='100%'><stop stop-color='#071419'/><stop offset='1' stop-color='#0D2125'/></linearGradient><radialGradient id='glow'><stop stop-color='#1D5154' stop-opacity='.5'/><stop offset='1' stop-color='#10262B' stop-opacity='0'/></radialGradient></defs><rect width='1920' height='1080' fill='url(#base)'/><ellipse cx='1100' cy='590' rx='930' ry='500' fill='url(#glow)'/>)";
    for (int x = 96; x < 1900; x += 48) {
        for (int y = 300; y < 863; y += 48) s << "<circle cx='" << x << "' cy='" << y << "' r='1.1' fill='#5F969E' opacity='.24'/>";
    }
    s << "<path d='M112 88H1808 M112 842H1808 M112 988H1808' fill='none' stroke='#41636C' stroke-width='1'/>";
    const double slot = 1696.0 / total;
    for (int j = 0; j < total; ++j) {
        s << "<rect x='" << 112 + j * slot << "' y='1018' width='" << slot - 10 << "' height='3' fill='"
          << (j <= i ? accent(i) : "#2E494D") << "'/>";
    }
    return s.str() + "</svg>";
}

std::string typeSource(const Scene& s, int i) {
    std::ostringstream t;
    t << "#set page(width: 1920pt, height: 1080pt, margin: 0pt, fill: none)\n"
      << "#set text(font: (\"Noto Sans CJK SC\", \"DejaVu Sans\"), fill: rgb(\"#E9F7F6\"))\n"
      << "#let at(x, y, body) = place(top + left, dx: x, dy: y, body)\n"
      << "#at(112pt, 43pt)[#text(size: 19pt, tracking: 2pt, fill: rgb(\"#A4BBBC\"), \"FIELD NOTES  /  APPLIED CRYPTOGRAPHY\")]\n"
      << "#at(1470pt, 43pt)[#text(size: 19pt, tracking: 2pt, fill: rgb(\"#A4BBBC\"), \"ED25519   /   RFC 8032\")]\n"
      << "#at(116pt, 121pt)[#text(size: 23pt, tracking: 3pt, weight: \"bold\", fill: rgb(\"" << accent(i) << "\"), "
      << quote((i < 9 ? "0" : "") + std::to_string(i + 1) + "   /   " + s.tag) << ")]\n"
      << "#at(109pt, 154pt)[#block[#text(size: 78pt, weight: \"bold\", " << quote(s.title) << ")] <headline>]\n"
      << "#at(112pt, 857pt)[#block[#text(size: 42pt, weight: \"bold\", " << quote(s.equation) << ")] <equation>]\n"
      << "#at(114pt, 931pt)[#text(size: 29pt, fill: rgb(\"#A4BBBC\"), " << quote(s.caption) << ")]\n";
    return t.str();
}

std::string trace(int i) {
    std::ostringstream s;
    s << svgStart() << "<g fill='none' stroke='" << accent(i) << "' stroke-width='3' stroke-linecap='round'>";
    switch (i) {
    case 0: case 6:
        s << "<path d='M210 575H575Q630 575 660 520T755 465H1000Q1060 465 1090 520T1180 575H1710'/>"
             "<path opacity='.28' d='M210 602H590Q650 602 675 552T755 495H1000Q1040 495 1070 552T1180 602H1710'/>";
        break;
    case 2: case 3:
        s << "<path d='M270 565H1660 M960 352V780' opacity='.25'/><path d='M446 655C563 658 590 392 759 400C934 406 1006 729 1197 721C1415 711 1446 412 1528 415'/>"
             "<path opacity='.38' d='M628 580C628 371 1300 371 1300 580S628 789 628 580Z'/>";
        break;
    case 4: case 5:
        s << "<path d='M254 435H507Q568 435 610 488L681 569Q716 605 790 605H1560 M254 714H507Q568 714 610 661L681 580'/>"
             "<path opacity='.35' d='M842 574H1570M842 636H1570'/>";
        break;
    case 7: case 8:
        s << "<path d='M360 730V440H890 M360 730H1550V440H1050 M560 674H1360 M960 390V778'/>";
        break;
    default:
        s << "<path d='M200 590H710L786 503H1118L1200 590H1720'/>"
             "<path opacity='.32' d='M200 614H727L797 530H1105L1184 614H1720 M200 566H691L773 479H1130L1218 566H1720'/>";
        break;
    }
    return s.str() + "</g></svg>";
}

std::string sceneArt(int i) {
    std::ostringstream s;
    const auto color = accent(i);
    s << svgStart();
    const auto text = [&](int x, int y, int size, std::string_view value, std::string_view fill = "#E0F3F2") {
        s << "<text x='" << x << "' y='" << y << "' text-anchor='middle' font-family='DejaVu Sans Mono' font-size='"
          << size << "' fill='" << fill << "'>" << value << "</text>";
    };
    const auto ring = [&](int x, int y, int radius) {
        s << "<circle cx='" << x << "' cy='" << y << "' r='" << radius << "' fill='#102C32' stroke='" << color << "' stroke-width='2'/>";
    };
    switch (i) {
    case 0: case 6:
        ring(285, 575, 85); ring(1625, 575, 85);
        text(285, 585, 26, "SIGN"); text(1625, 585, 26, "REJECT", color);
        s << "<rect x='776' y='386' width='368' height='155' rx='14' fill='#142E33' stroke='" << color << "' stroke-width='2'/>";
        text(960, 450, 34, i == 0 ? "PAY 100  →  900" : "PAY 900");
        text(960, 505, 21, "ORIGINAL SIGNATURE", color);
        break;
    case 1:
        ring(365, 590, 92); ring(960, 516, 116); ring(1570, 590, 95);
        text(365, 604, 30, "SEED"); text(960, 529, 29, "SHA-512", color); text(1570, 604, 30, "a | prefix");
        break;
    case 2: case 3:
        ring(748, 402, 43); ring(1192, 715, 43);
        text(748, 414, 28, "B"); text(1192, 726, 28, i == 2 ? "A" : "R");
        text(1490, 746, 27, i == 2 ? "PUBLIC POINT" : "TEMPORARY POINT", color); break;
    case 4: case 5:
        ring(840, 605, 95); text(840, 620, 47, i == 4 ? "H" : "=");
        text(307, 412, 26, i == 4 ? "PREFIX" : "[S]B"); text(310, 761, 26, i == 4 ? "MESSAGE" : "R + [k]A");
        text(1498, 531, 28, i == 4 ? "R  ∥  S" : "VERIFY", color); break;
    case 7: case 8:
        for (int j = 0; j < 3; ++j) { ring(565 + j * 395, 564, 94); }
        if (i == 7) { text(565, 579, 28, "SIGN"); text(960, 579, 28, "CIPHER"); text(1355, 579, 28, "X25519"); }
        else { text(565, 579, 37, "32 B"); text(960, 579, 37, "32 B"); text(1355, 579, 37, "64 B");
               text(565, 700, 20, "SEED"); text(960, 700, 20, "PUBLIC"); text(1355, 700, 20, "SIGNATURE"); }
        break;
    default:
        ring(960, 588, 129); text(960, 579, 33, i == 9 ? "RFC 8032" : "TRUST");
        text(960, 626, 19, i == 9 ? "MODE MATTERS" : "VERIFY THE KEY", color); break;
    }
    return s.str() + "</svg>";
}

double smooth(double t) {
    const double u = std::clamp(t, 0.0, 1.0);
    return u*u*(3.0 - 2.0*u);
}

std::string frameName(int n) {
    std::ostringstream out;
    out << "frame-" << std::setw(3) << std::setfill('0') << n << ".png";
    return out.str();
}

void render(GraphicsHub& hub, const Scene& scene, int i, int count, const fs::path& dst, bool preview) {
    GeoArtDag dag;
    const auto background = dag.createSvgXFromSvg(backdrop(i, count));
    const auto rail = dag.createSvgXFromSvg(trace(i));
    const auto writing = dag.createSvgXWrite({.svgxNodeId = rail, .config = {
        .strokeRatio = 1.0, .fillStartRatio = 1.0, .order = SvgXWriteOrder::Simultaneous,
        .strokeEasing = SvgXWriteEasing::SmoothStep}});
    const auto graphic = dag.createSvgXFromSvg(sceneArt(i));
    const auto moving = dag.createSvgXTransform({.svgxNodeId = graphic});
    const auto words = dag.createSvgX(createSVGXFromTypstString({
        .typstUtf8 = typeSource(scene, i), .targetCanvasRect = {.maxX = width, .maxY = height}}));
    if (!dag.svgx(words).containsId("headline") || !dag.svgx(words).containsId("equation")) {
        throw std::runtime_error("Typst labels did not survive SvgX import");
    }
    const auto signal = dag.createSvgXFromSvg(svgStart() +
        "<g><circle cx='0' cy='0' r='23' fill='none' stroke='" + std::string(accent(i)) +
        "' opacity='.35' stroke-width='2'/><circle r='8' fill='" + std::string(accent(i)) + "'/></g></svg>");
    const auto traveling = dag.createSvgXTransform({.svgxNodeId = signal});
    fs::create_directories(dst);
    for (int f = preview ? samples - 1 : 0; f < samples; ++f) {
        const auto u = static_cast<double>(f) / (samples - 1);
        const double settle = 1.0 - smooth(u * 4.0);
        const double p = smooth(u);
        dag.modifySvgXTransform({.nodeId = moving, .tx = 12.0 * settle, .ty = 54.0 * settle});
        dag.modifySvgXWrite({.nodeId = writing, .progress = smooth(u * 1.65)});
        const double x = 215.0 + 1490.0 * p;
        const double y = i < 2 || i == 6 ? 575.0 - 112.0 * smooth((x - 590.0) / 170.0) * (1.0 - smooth((x - 1010.0) / 170.0))
            : 580.0 + 112.0 * std::sin(p * 6.283185307179586) * (1.0 - p * 0.5);
        dag.modifySvgXTransform({.nodeId = traveling, .tx = x * 2.0, .ty = y * 2.0});
        if (f < 15 || preview) {
            dag.modifySvgX(words, [u, preview](auto& doc) {
                doc.requireById("headline").setOpacity(preview ? 1.0 : smooth(u * 4.8));
            });
        }
        auto image = hub.cmdDraw({.width = width, .height = height, .dag = &dag,
            .items = {{.nodeId = background}, {.nodeId = writing}, {.nodeId = moving}, {.nodeId = traveling}, {.nodeId = words}}});
        hub.exportPng(image, (dst / frameName(f)).string());
    }
}
} // namespace

int main(int argc, char** argv) try {
    if (argc != 3 && argc != 4) throw std::invalid_argument("usage: stucanvas_ed25519_video STORY FRAME_DIR [SCENE_INDEX]");
    const auto story = readStory(argv[1]);
    const int count = static_cast<int>(story.size());
    const int first = argc == 4 ? std::stoi(argv[3]) : 0;
    if (first < 0 || first >= count) throw std::out_of_range("Scene index");
    GraphicsHub hub({.enableValidation = false});
    for (int i = first; i < (argc == 4 ? first + 1 : count); ++i) {
        std::cerr << "Rendering shot " << i + 1 << '/' << count << '\n';
        render(hub, story[static_cast<std::size_t>(i)], i, count, fs::path(argv[2]) / std::to_string(i), argc == 4);
    }
} catch (const std::exception& err) {
    std::cerr << err.what() << '\n';
    return 1;
}
