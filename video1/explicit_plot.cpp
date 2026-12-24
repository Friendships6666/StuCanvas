#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <format>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

import stucanvas;

namespace {
using namespace stucanvas::modeling;
using namespace stucanvas::graphics;
using namespace stucanvas::svgx;
constexpr unsigned fps = 60, frames = 31 * fps;
constexpr double px(double x) { return 662.0 + 99.0 * x; }
constexpr double py(double y) { return 606.0 - 108.0 * y; }
constexpr auto ink = "#eaf2f9";
constexpr auto input = "#ffbc87";

double ease(double x) {
    x = std::clamp(x, 0.0, 1.0);
    return x*x*(3.0 - 2.0*x);
}

struct Track {
    std::uint32_t node;
    double start, duration, end, fade, progress{-1};
    bool write;
};

class Sequence {
public:
    explicit Sequence(unsigned scale) : scale_(scale) {
        background_ = svg("<path fill='#070d14' d='M0 0H1920V1080H0Z'/>");
        composite_ = dag_.createSvgX(background_);
        constexpr double forever = std::numeric_limits<double>::infinity();
        for (int x = -5; x <= 5; ++x) if (x != 0) {
            stroke(std::format("M{} 201V960", px(x)), "#263748", 1.4, .12+.025*std::abs(x), 1.15, forever);
            label(std::format("${}$", x), px(x), 972, 25, "#869bb0", .82, .8, forever);
        }
        for (int y = -3; y <= 3; ++y) if (y != 0) {
            stroke(std::format("M128 {}H1196", py(y)), "#263748", 1.4, .12+.025*std::abs(y), 1.15, forever);
            label(std::format("${}$", y), 103, py(y)-15, 25, "#869bb0", .82, .8, forever);
        }
        stroke("M128 606H1206l-13 -8m13 8l-13 8", "#849ab2", 2.6, .28, 1.0, forever);
        stroke("M662 960V188l-8 13m8 -13l8 13", "#849ab2", 2.6, .30, 1.0, forever);
        label("$x$", 1230, 587, 33, ink, .95, .55, forever);
        label("$y$", 662, 150, 33, ink, .95, .55, forever);

        const std::array linear{-4.,-2.,0.,2.,4.};
        const std::array quadratic{-3.,-2.,0.,2.,3.};
        constexpr double h = std::numbers::pi / 2;
        const std::array sine{-3*h,-2*h,-h,0.,h,2*h,3*h};
        section(1.25, 10.6, "$y = x/2 + 1$", "#63dfc8", linear, -4.9,4.9,
            [](double x){return x/2+1;}, [](int i,double x){return std::format("$({})/2 + 1 = {}$", x,i-1);});
        section(10.6, 19.7, "$y = x^2/2 - 2$", "#aebaff", quadratic, -3.19,3.19,
            [](double x){return x*x/2-2;}, [](int i,double x){
                return std::format("$({})^2/2 - 2 = {}$", x,std::array{2.5,0.,-2.,0.,2.5}[static_cast<unsigned>(i)]);
            });
        section(19.7, forever, "$y = sin(x)$", "#ff91ad", sine, -5.1,5.1,
            [](double x){return std::sin(x);}, [](int i,double){
                constexpr std::array args{"-3 pi/2","-pi","-pi/2","0","pi/2","pi","3 pi/2"};
                return std::format("$sin({}) = {}$",args[static_cast<unsigned>(i)],std::array{1,0,-1,0,1,0,-1}[static_cast<unsigned>(i)]);
            });
    }

    GpuImageHandle frame(GraphicsHub& hub, double t) {
        auto doc = background_;
        auto& children = doc.root.asGroup().children;
        std::vector<std::pair<std::uint32_t,double>> layers;
        for (auto& track : tracks_) {
            if (t <= track.start || t >= track.end) continue;
            const double p = ease((t-track.start)/track.duration);
            if (track.write && p != track.progress) {
                dag_.modifySvgXWrite({.nodeId=track.node,.progress=p});
                track.progress=p;
            }
            const double alpha = ease((track.end-t)/track.fade) * (track.write ? 1.0 : p);
            layers.emplace_back(track.node,alpha);
        }
        dag_.evaluate();
        for (const auto& [id,alpha] : layers) {
            auto root = dag_.svgx(id).root;
            root.asGroup().opacity *= alpha;
            children.push_back(std::move(root));
        }
        doc.width *= scale_;
        doc.height *= scale_;
        doc.root.asGroup().transform.sx *= scale_;
        doc.root.asGroup().transform.sy *= scale_;
        dag_.modifySvgX(composite_,std::move(doc));
        return hub.cmdDraw({.width=1920*scale_,.height=1080*scale_,.dag=&dag_,.items={{.nodeId=composite_}}});
    }

private:
    GeoArtDag dag_;
    unsigned scale_;
    SvgXDocument background_;
    std::uint32_t composite_{};
    std::vector<Track> tracks_;

    template<std::size_t N, typename Function, typename Substitution>
    void section(double start,double end,std::string_view formula,std::string_view color,
                 const std::array<double,N>& samples,double left,double right,Function f,Substitution substitution) {
        label(formula,1538,199,68,color,start,1.32,end);
        for (unsigned i=0;i<N;++i) {
            const double x=samples[i], y=f(x);
            const double t=start+1.56+0.91*i;
            const double row=343+77.0*i;
            dot(px(x),py(0),5.0,input,t,.19,t+.74,.20);
            label(substitution(static_cast<int>(i),x),1538,row,43,ink,t+.05,.61,end);
            if (std::abs(y)>1e-9)
                stroke(std::format("M{} {}V{}",px(x),py(0),py(y)),input,2.8,t+.21,.29,t+1.19,.36);
            if (std::abs(x)>1e-9 && std::abs(y)>1e-9)
                stroke(std::format("M{} {}H{}",px(0),py(y),px(x)),color,2.1,t+.34,.33,t+1.19,.36);
            dot(px(x),py(y),7.0,color,t+.63,.24,end,.8);
            dot(px(x),py(y),17.0,color,t+.64,.14,t+1.02,.30,false);
        }
        std::string curve=std::format("M{:.3f} {:.3f}",px(left),py(f(left)));
        for (int i=1;i<=192;++i) {
            const double x=std::lerp(left,right,i/192.0);
            curve+=std::format("L{:.3f} {:.3f}",px(x),py(f(x)));
        }
        stroke(curve,color,5.0,start+1.90+0.91*N,1.7,end);
    }

    static SvgXDocument svg(std::string_view body) {
        return parseSvgX(std::format("<svg xmlns='http://www.w3.org/2000/svg' width='1920' height='1080'>{}</svg>",body));
    }
    void add(SvgXDocument doc,double start,double duration,double end,bool write,bool line,double fade=.8) {
        auto node=dag_.createSvgX(std::move(doc));
        if (write) node=dag_.createSvgXWrite({.svgxNodeId=node,.config={
            .strokeRatio=line ? 1.0 : .76,.fillStartRatio=.56,.order=SvgXWriteOrder::Staggered,
            .lagRatio=.38,.strokeEasing=SvgXWriteEasing::Linear,.synthesizedStrokeWidth=1.35,
        }});
        tracks_.push_back({node,start,duration,end,fade,-1,write});
    }
    void label(std::string_view body,double x,double y,int size,std::string_view color,double start,double duration,double end) {
        const auto typ=std::format("#set page(width:1920pt,height:1080pt,margin:0pt,fill:none)\n"
            "#set text(size:{}pt,fill:rgb(\"{}\"))\n#place(top + center,dx:{}pt,dy:{}pt)[{}]",
            size,color,x-960,y,body);
        add(createSVGXFromTypstString({.typstUtf8=typ,.targetCanvasRect={.maxX=1920,.maxY=1080}}),start,duration,end,true,false);
    }
    void stroke(std::string_view path,std::string_view color,double width,double start,double duration,double end,double fade=.8) {
        add(svg(std::format("<path d='{}' stroke='{}' stroke-width='{}' stroke-linecap='round' stroke-linejoin='round' fill='none'/>",
            path,color,width)),start,duration,end,true,true,fade);
    }
    void dot(double x,double y,double r,std::string_view color,double start,double duration,double end,double fade,bool fill=true) {
        const auto paint=fill ? std::format("fill='{}'",color)
                              : std::format("fill='none' stroke='{}' stroke-width='2'",color);
        add(svg(std::format("<circle cx='{}' cy='{}' r='{}' {}/>",x,y,r,paint)),start,duration,end,false,false,fade);
    }
};
} // namespace

int main(int argc,char** argv) try {
    if (argc<2||argc>3) throw std::invalid_argument("usage: stucanvas_explicit_plot_video OUTPUT [PREVIEW_SECONDS]");
    const bool preview=argc==3;
    const double t=preview ? std::stod(argv[2]) : 0.0;
    if (!std::isfinite(t)) throw std::invalid_argument("preview time must be finite");
    GraphicsHub hub({.enableValidation=false});
    Sequence sequence(preview ? 1u : 4u);
    if (preview) {
        hub.exportPng(sequence.frame(hub,t),argv[1]);
        hub.submitAndReclaim();
        return 0;
    }
    const auto encoder=hub.createVideoEncoder({.outputPath=argv[1],.width=7680,.height=4320,
        .fps=fps,.bitrate=65000000,.gopSize=fps,.codec=VideoCodecKind::HEVC});
    for (unsigned i=0;i<frames;++i) {
        hub.cmdEncodeVideoFrame(encoder,sequence.frame(hub,static_cast<double>(i)/fps),i);
        hub.submitAndReclaim();
        if (i%fps==0) std::cerr<<"Frame "<<i<<" / "<<frames<<'\n';
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
