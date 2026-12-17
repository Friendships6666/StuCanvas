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
using namespace stucanvas::geometry;
using namespace stucanvas::graphics;
using namespace stucanvas::svgx;
using IA = StuPlot::IntervalSet<double>;
constexpr unsigned fps=60, sectionSeconds=16, frames=3*sectionSeconds*fps;
constexpr int maxDepth=10;
constexpr double gx=138, gy=206, side=752;
constexpr auto white="#eaf2f9", mint="#83efd1", orange="#fa987e", yellow="#ffdf95";
constexpr std::array formulas{"$F(x,y) = x^2 + y^2 - 9$", "$F(x,y) = 4x^2 + 9y^2 - 36$",
    "$F(x,y) = (x-0.5)(y-0.5)-0.08$"};
constexpr std::array accents{"#83efd1", "#aebaff", "#ff9fb7"};

double ease(double t) { t=std::clamp(t,0.,1.); return t*t*(3-2*t); }
IA field(unsigned i,const IA& x,const IA& y) {
    if (i==0) return pow(x,2)+pow(y,2)-9.;
    if (i==1) return 4.*pow(x,2)+9.*pow(y,2)-36.;
    return (x-.5)*(y-.5)-.08;
}
struct Box { double x,y,size; }; // World coordinates of the lower-left corner.
Box around(Point2d p,int depth) {
    const double w=std::ldexp(8.,-depth);
    return {p.x-w/2,p.y-w/2,w};
}
std::array<Box,4> split(Box p) {
    const double w=p.size/2;
    return {{{p.x,p.y+w,w},{p.x+w,p.y+w,w},{p.x,p.y,w},{p.x+w,p.y,w}}};
}
struct Range { double lo,hi; bool keep() const {return lo<=0 && hi>=0;} };
Range evaluate(unsigned i,Box b) {
    const auto v=field(i,IA(StuPlot::Interval<double>(b.x,b.x+b.size)),
                        IA(StuPlot::Interval<double>(b.y,b.y+b.size)));
    if (v.intervals.size()!=1) throw std::logic_error("Expected a single bounded interval");
    return {v.intervals.front().lower,v.intervals.front().upper};
}
std::string rect(double x,double y,double w,double h,std::string_view fill,std::string_view stroke,double width) {
    return std::format("<rect x='{}' y='{}' width='{}' height='{}' fill='{}' stroke='{}' stroke-width='{}'/>",x,y,w,h,fill,stroke,width);
}
std::string world(Box b,std::string_view fill,std::string_view stroke,double width=1.8) {
    return rect(gx+(b.x+4)*side/8,gy+(4-b.y-b.size)*side/8,b.size*side/8,b.size*side/8,fill,stroke,width);
}
std::string path(std::string_view d,std::string_view color,double width) {
    return std::format("<path d='{}' fill='none' stroke='{}' stroke-width='{}' stroke-linecap='round'/>",d,color,width);
}
std::string dot(double x,double y,double r,std::string_view color) {
    return std::format("<circle cx='{}' cy='{}' r='{}' fill='{}'/>",x,y,r,color);
}
SvgXDocument svg(std::string_view body) {
    return parseSvgX(std::format("<svg xmlns='http://www.w3.org/2000/svg' width='1920' height='1080'>{}</svg>",body));
}

struct Track { std::uint32_t id; double in,rise,out,fall,p=-1; bool write; };
class Scene {
public:
    explicit Scene(unsigned scale):scale_(scale) {
        bg_=svg(rect(0,0,1920,1080,"#070d14","none",0));
        composed_=dag_.createSvgX(bg_);
        std::array<std::array<std::uint32_t,maxDepth+1>,3> nodes{};
        for (unsigned f=0;f<3;++f) for (int d=0;d<=maxDepth;++d) {
            nodes[f][static_cast<unsigned>(d)]=dag_.createImplicitPlot2({
                .func=[f](const IA& x,const IA& y){return field(f,x,y);},
                .xMin=-4,.xMax=4,.yMin=-4,.yMax=4,.samplingThreshold=1e-6,.maxDepth=static_cast<unsigned>(d),
            });
        }
        dag_.evaluate();
        for (unsigned f=0;f<3;++f) {
            std::array<std::vector<Point2d>,maxDepth+1> levels;
            for (unsigned d=0;d<levels.size();++d) {
                const auto& cloud=dag_.assets().pointCloud2(dag_.node(nodes[f][d]).output);
                if (!cloud.count) throw std::logic_error("Empty contour cloud");
                const auto* p=dag_.assets().pointCloud2Points(cloud);
                levels[d].assign(p,p+cloud.count);
                std::ranges::sort(levels[d],[](const Point2d& a,const Point2d& b){return a.y>b.y || (a.y==b.y && a.x<b.x);});
            }
            std::cerr<<"Field "<<f+1<<": "<<levels.back().size()<<" depth-"<<maxDepth<<" candidates\n";
            example(f,levels);
        }
    }
    GpuImageHandle frame(GraphicsHub& hub,double t) {
        auto doc=bg_;
        std::vector<std::pair<std::uint32_t,double>> layers;
        for (auto& k:tracks_) {
            if (t<=k.in || t>=k.out) continue;
            const double p=ease((t-k.in)/k.rise);
            if (k.write && p!=k.p) {
                dag_.modifySvgXWrite({.nodeId=k.id,.progress=p});
                k.p=p;
            }
            layers.emplace_back(k.id,ease((k.out-t)/k.fall)*(k.write?1.:p));
        }
        dag_.evaluate();
        auto& root=doc.root.asGroup();
        for (const auto& [id,alpha]:layers) {
            auto n=dag_.svgx(id).root;
            n.asGroup().opacity*=alpha;
            root.children.push_back(std::move(n));
        }
        doc.width*=scale_; doc.height*=scale_;
        root.transform.sx*=scale_; root.transform.sy*=scale_;
        dag_.modifySvgX(composed_,std::move(doc));
        return hub.cmdDraw({.width=1920*scale_,.height=1080*scale_,.dag=&dag_,.items={{.nodeId=composed_}}});
    }
private:
    GeoArtDag dag_;
    unsigned scale_;
    SvgXDocument bg_;
    std::uint32_t composed_{};
    std::vector<Track> tracks_;

    void add(SvgXDocument doc,double start,double rise,double end,double fall,bool write=false,bool stroke=false) {
        auto id=dag_.createSvgX(std::move(doc));
        if (write) id=dag_.createSvgXWrite({.svgxNodeId=id,.config={
            .strokeRatio=stroke?1.:.74,.fillStartRatio=.55,.order=SvgXWriteOrder::Staggered,
            .lagRatio=.34,.strokeEasing=SvgXWriteEasing::Linear,.synthesizedStrokeWidth=1.25,
        }});
        tracks_.push_back({id,start,rise,end,fall,-1,write});
    }
    void label(std::string_view body,double x,double y,int size,std::string_view ink,double in,double out,double rise=.55,double fall=.35) {
        const auto src=std::format("#set page(width:1920pt,height:1080pt,margin:0pt,fill:none)\n"
            "#set text(size:{}pt,fill:rgb(\"{}\"))\n#place(top + center,dx:{}pt,dy:{}pt)[{}]",
            size,ink,x-960,y,body);
        add(createSVGXFromTypstString({.typstUtf8=src,.targetCanvasRect={.maxX=1920,.maxY=1080}}),in,rise,out,fall,true);
    }
    void draw(std::string_view svgBody,double in,double rise,double out,double fall=.35,bool write=false) {
        add(svg(svgBody),in,rise,out,fall,write,write);
    }
    void example(unsigned f,const std::array<std::vector<Point2d>,maxDepth+1>& levels) {
        const double s=sectionSeconds*f, end=s+sectionSeconds;
        const auto color=accents[f];
        label(formulas[f],514,77,52,white,s+.08,end,1.2,.65);
        label("$0 in F(X,Y)$",1450,78,48,mint,s+.4,end,1,.65);
        draw(world({-4,-4,8},"none","#41617c",2.8),s+.34,.75,end,.65,true);
        draw(world({-4,-4,8},"#14283a","none"),s+.72,.55,s+2.85,.4);
        constexpr std::array starts{2.1,4.32,6.54,8.76,10.45,11.25,12.05,12.85,13.65,14.45};
        for (int d=1;d<=maxDepth;++d) {
            const auto ix=static_cast<unsigned>(d-1);
            const double in=s+starts[ix], next=d<maxDepth?s+starts[ix+1]:end;
            const double out=d<maxDepth?next+.42:end;
            label(std::format("${} times {}$",1<<d,1<<d),514,979,30,white,in,next,.35,.24);
            std::string kept;
            for (const auto& p:levels[static_cast<unsigned>(d)]) {
                if (d<=5) kept+=world(around(p,d),"#17384a",color,d<4?1.35:.65);
                else kept+=dot(gx+(p.x+4)*side/8,gy+(4-p.y)*side/8,d==10?1.2:2.1,color);
            }
            draw(kept,in+(d<=4?1.53:.16),.50,out,d<maxDepth?.42:.65);
            if (d>4) continue;
            const auto& parents=levels[ix];
            std::string rejected, childGrid;
            std::size_t retained=0;
            for (const auto& p:parents) for (const auto& b:split(around(p,d-1))) {
                childGrid+=world(b,"none","#50728b",1.35);
                if (evaluate(f,b).keep()) ++retained;
                else rejected+=world(b,"#492a31",orange,1.15);
            }
            if (retained!=levels[static_cast<unsigned>(d)].size()) throw std::logic_error("Visual and DAG subdivisions disagree");
            draw(childGrid,in,.42,in+1.96,.32,true);
            if (!rejected.empty()) draw(rejected,in+.93,.36,in+1.95,.48);
            // Pick a parent with a visible rejection when possible.
            auto selected=around(parents.front(),d-1);
            for (auto p:parents) {
                const auto candidate=around(p,d-1);
                const auto children=split(candidate);
                if (std::ranges::any_of(children,[&](Box b){return !evaluate(f,b).keep();})) {selected=candidate;break;}
            }
            draw(world(selected,"none",yellow,3),in,.34,next,.3,true);
            const auto children=split(selected);
            std::array<Range,4> v{};
            double bound=1e-6;
            for (unsigned i=0;i<4;++i) {
                v[i]=evaluate(f,children[i]);
                bound=std::max({bound,std::abs(v[i].lo),std::abs(v[i].hi)});
            }
            draw(path("M1075 366H1255V546H1075Z M1165 366V546 M1075 456H1255", "#708da7",2.4),in,.46,next,.31,true);
            draw(path("M1555 282V735",yellow,2.2),in+.32,.5,next,.31,true);
            label("$0$",1555,228,30,yellow,in+.34,next,.4);
            for (unsigned i=0;i<4;++i) {
                const auto r=v[i];
                const auto ink=r.keep()?mint:orange;
                const double t=in+.49+.18*i, y=334.+100.*i;
                const double a=1555.+215.*r.lo/bound, b=1555.+215.*r.hi/bound;
                draw(rect(1078+90*(i%2),369+90*(i/2),84,84,r.keep()?"#214a49":"#522f39",ink,1.5),t,.26,next,.35);
                label(std::format("${}$",i+1),1120+90*(i%2),392+90*(i/2),28,white,t,next,.26);
                label(std::format("${}$",i+1),1295,y-20,29,white,t,next,.26);
                std::string bar=path(std::format("M{} {}H{}",a,y,b),ink,5);
                bar+=dot(a,y,5,ink)+dot(b,y,5,ink);
                draw(bar,t,.32,next,.35,true);
                label(std::format("$[{:.2f}, {:.2f}]$",r.lo,r.hi),1555,y+13,26,ink,t+.2,next,.32);
            }
        }
        label("$F(x,y)=0$",1450,490,54,color,s+11.85,end,1.1,.65);
    }
};
} // namespace

int main(int argc,char** argv) try {
    if (argc<2 || argc>3) throw std::invalid_argument("usage: stucanvas_interval_plot_video OUTPUT [PREVIEW_SECONDS]");
    const bool preview=argc==3;
    const double t=preview?std::stod(argv[2]):0;
    if (!std::isfinite(t)) throw std::invalid_argument("Preview time must be finite");
    GraphicsHub hub({.enableValidation=false});
    Scene scene(preview?1u:4u);
    if (preview) {
        hub.exportPng(scene.frame(hub,t),argv[1]);
        hub.submitAndReclaim();
        return 0;
    }
    const auto encoder=hub.createVideoEncoder({.outputPath=argv[1],.width=7680,.height=4320,
        .fps=fps,.bitrate=65000000,.gopSize=fps,.codec=VideoCodecKind::HEVC});
    for (unsigned i=0;i<frames;++i) {
        hub.cmdEncodeVideoFrame(encoder,scene.frame(hub,static_cast<double>(i)/fps),i);
        hub.submitAndReclaim();
        if (i%fps==0) std::cerr<<"Frame "<<i<<" / "<<frames<<'\n';
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
