#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

import stucanvas;

namespace {
using namespace stucanvas::graphics;
using namespace stucanvas::svgx;
using V = SvgXPathVerb;
constexpr unsigned fps = 60;
constexpr int frames = 660;
constexpr double W = 1920, H = 1080;
static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
constexpr auto bits = std::bit_cast<std::uint32_t>(3.14159f);
static_assert(bits == 0x40490FD0u);
constexpr SvgXColor ink{234, 242, 249, 255};
constexpr SvgXColor sign{255, 176, 114, 255};
constexpr SvgXColor exponent{93, 221, 205, 255};
constexpr SvgXColor fraction{131, 171, 255, 255};
constexpr SvgXColor frameInk{100, 128, 151, 255};
constexpr SvgXColor seamInk{48, 66, 83, 255};

double ease(double t) {
    t = std::clamp(t, 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

struct Sheet {
    SvgXDocument doc{};
    explicit Sheet(double s) {
        doc.width = W * s;
        doc.height = H * s;
        doc.root.payload = SvgXGroup{};
        doc.root.asGroup().transform = {.sx = s, .sy = s};
    }

    void path(std::initializer_list<SvgXPathSegment> points, SvgXColor color, double width,
              double reveal = 1.0, bool filled = false) {
        if (reveal <= 0.0) return;
        SvgXPath p{};
        p.segments.assign(points);
        if (filled) {
            p.fill.present = true;
            p.fill.paint.kind = SvgXPaintKind::Color;
            p.fill.paint.color = color;
        } else {
            p.stroke.present = true;
            p.stroke.paint.kind = SvgXPaintKind::Color;
            p.stroke.paint.color = color;
            p.stroke.width = width;
            p.stroke.lineCap = SvgXLineCap::Round;
            p.stroke.lineJoin = SvgXLineJoin::Round;
        }
        SvgXNode node{};
        node.payload = std::move(p);
        if (!filled && reveal < 1.0) node.skia.trimPath = {.enabled = true, .stopT = reveal, .strokeOnly = true};
        doc.root.asGroup().children.push_back(std::move(node));
    }

    void box(double x, double y, double w, double h, SvgXColor color, double width,
             double reveal = 1.0, bool filled = false) {
        path({{V::MoveTo, x, y}, {V::LineTo, x + w, y}, {V::LineTo, x + w, y + h},
              {V::LineTo, x, y + h}, {V::Close}}, color, width, reveal, filled);
    }

    void digit(char c, double x, double y, double h, SvgXColor color, double reveal) {
        const auto p = [=](V v, double a, double b) { return SvgXPathSegment{v, x + a*h, y + b*h}; };
        const auto q = [=](double a, double b, double d, double e) {
            return SvgXPathSegment{V::QuadTo, x+a*h, y+b*h, x+d*h, y+e*h};
        };
        const double width = 0.073 * h;
        switch (c) {
        case '0':
            path({p(V::MoveTo,.31,.05),q(.56,.05,.56,.50),q(.56,.95,.31,.95),
                  q(.06,.95,.06,.50),q(.06,.05,.31,.05),{V::Close}},color,width,reveal); break;
        case '1':
            path({p(V::MoveTo,.13,.24),p(V::LineTo,.32,.06),p(V::LineTo,.32,.94)},color,width,reveal); break;
        case '3':
            path({p(V::MoveTo,.08,.16),q(.22,.01,.42,.08),q(.63,.18,.46,.39),
                  q(.39,.48,.23,.49),q(.55,.48,.57,.71),q(.57,.99,.28,.96),q(.12,.95,.06,.85)},color,width,reveal); break;
        case '4':
            path({p(V::MoveTo,.45,.06),p(V::LineTo,.05,.65),p(V::LineTo,.57,.65)},color,width,reveal);
            path({p(V::MoveTo,.45,.27),p(V::LineTo,.45,.95)},color,width,std::clamp((reveal-.45)/.55,0.0,1.0)); break;
        case '5':
            path({p(V::MoveTo,.54,.08),p(V::LineTo,.14,.08),p(V::LineTo,.09,.48),q(.28,.37,.43,.48),
                  q(.64,.60,.56,.79),q(.45,1.04,.16,.92),q(.09,.89,.06,.84)},color,width,reveal); break;
        case '9':
            path({p(V::MoveTo,.55,.47),q(.44,.61,.25,.56),q(.03,.52,.06,.30),q(.08,.04,.31,.06),
                  q(.59,.06,.57,.49),q(.57,.87,.24,.95)},color,width,reveal); break;
        case '.':
            path({p(V::MoveTo,.14,.92),p(V::LineTo,.155,.92)},color,width,reveal); break;
        }
    }
};

SvgXColor fieldColor(int i) { return i == 0 ? sign : (i < 9 ? exponent : fraction); }
double fieldCenter(int i) { return 179.0 + 49.0*i + (i >= 1 ? 20.0 : 0.0) + (i >= 9 ? 22.0 : 0.0); }
double byteLeft(int b) { return 222.0 + 374.0*b; }
double cellCenter(int i) { return byteLeft(i/8) + 22.5 + 45.0*(i%8); }

SvgXDocument scene(double t, double scale) {
    Sheet s(scale);
    s.box(0,0,W,H,{7,13,20,255},0,1,true);

    const double titleMove = ease((t-1.55)/0.85);
    const double h = std::lerp(165.0,112.0,titleMove);
    const double y = std::lerp(420.0,157.0,titleMove);
    constexpr std::string_view number = "3.14159";
    double x = (W-4.39*h)/2.0;
    for (std::size_t i = 0; i < number.size(); ++i) {
        s.digit(number[i],x,y,h,ink,ease((t-0.14*i)/0.62));
        x += (number[i] == '.' ? .31 : .68)*h;
    }

    const double guideFade = 1.0 - ease((t-7.45)/0.5);
    for (const auto [first,last] : std::array{std::pair{0,0},std::pair{1,8},std::pair{9,31}}) {
        auto color = fieldColor(first);
        color.a = static_cast<std::uint8_t>(210 * guideFade);
        const double left = fieldCenter(first)-19, right = fieldCenter(last)+19;
        s.path({{V::MoveTo,left,382},{V::LineTo,left,370},{V::LineTo,right,370},{V::LineTo,right,382}},
               color,2.6,ease((t-2.15-0.025*first)/0.62));
    }

    const double byteY = std::lerp(636.0,532.0,ease((t-8.3)/0.8));
    for (int b = 0; b < 4; ++b) {
        const double left = byteLeft(b);
        const double start = 3.45 + 0.18*b;
        s.box(left,byteY,360,108,frameInk,3,ease((t-start)/0.78));
        for (int k = 1; k < 8; ++k) {
            const double xx = left + 45*k;
            s.path({{V::MoveTo,xx,byteY},{V::LineTo,xx,byteY+108}},
                   seamInk,1.5,ease((t-start-0.42-0.031*k)/0.46));
        }
    }

    for (int i = 0; i < 32; ++i) {
        const double life = t-4.75-0.062*i;
        const double move = ease(life/0.75);
        const double xBit = std::lerp(fieldCenter(i),cellCenter(i),move);
        const double yBit = std::lerp(409.0,byteY+32.0,move)-46.0*4.0*move*(1.0-move);
        const char value = ((bits >> (31-i)) & 1u) ? '1' : '0';
        s.digit(value,xBit-13.6,yBit,44,fieldColor(i),ease((t-2.25-0.046*i)/0.46));
    }
    return std::move(s.doc);
}
} // namespace

int main(int argc, char** argv) try {
    if (argc < 2 || argc > 3) throw std::invalid_argument("usage: stucanvas_f32_video OUTPUT [PREVIEW_SECONDS]");
    const bool preview = argc == 3;
    const double t = preview ? std::stod(argv[2]) : 0;
    if (!std::isfinite(t)) throw std::invalid_argument("preview time must be finite");
    const auto scale = preview ? 1u : 4u;
    const auto w = 1920u*scale, h = 1080u*scale;
    GraphicsHub hub({.enableValidation = false});
    stucanvas::geometry::GeoArtDag dag;
    const auto node = dag.createSvgX(scene(t,scale));
    const auto draw = [&] {
        return hub.cmdDraw({.width = w, .height = h, .dag = &dag, .items = {{.nodeId = node}}});
    };
    if (preview) {
        hub.exportPng(draw(),argv[1]);
        hub.submitAndReclaim();
        return 0;
    }
    const auto encoder = hub.createVideoEncoder({.outputPath = argv[1], .width = w, .height = h,
        .fps = fps, .bitrate = 65000000, .gopSize = fps, .codec = VideoCodecKind::HEVC});
    for (unsigned f = 0; f < frames; ++f) {
        if (f != 0) dag.modifySvgX(node,scene(static_cast<double>(f)/fps,scale));
        hub.cmdEncodeVideoFrame(encoder,draw(),f);
        hub.submitAndReclaim();
        if (f % fps == 0) std::cerr << "Frame " << f << " / " << frames << '\n';
    }
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
