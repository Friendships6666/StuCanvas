#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <format>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

import stucanvas;

namespace {
using namespace stucanvas::geometry;
using namespace stucanvas::graphics;
using namespace stucanvas::svgx;

constexpr unsigned fps = 60, exampleSeconds = 39, interpolationSeconds = 7;
constexpr unsigned frames = (3 * exampleSeconds + interpolationSeconds) * fps;
constexpr double zoomIn = 4.75, zoomOut = zoomIn + interpolationSeconds;
enum class Field { Circle, Ellipse, Hyperbola };
constexpr double gridX = 140, gridY = 216, side = 768;
constexpr auto white = "#eaf2f9", gridInk = "#34506a", positive = "#69d9fc", negative = "#ff9278";
constexpr auto contour = "#8aefd1", focus = "#ffe09a";

struct Point { double x, y; };
using Cell = std::array<Point,4>;
using Values = std::array<double,4>;
using Segment = std::array<Point,2>;

constexpr Cell cell(double x,double y,double w) {
    return {{{x,y},{x+w,y},{x+w,y+w},{x,y+w}}};
}

double field(Field kind, Point p) {
    const double x = (p.x - gridX - side/2)/96.0;
    const double y = (gridY + side/2 - p.y)/96.0;
    switch (kind) {
    case Field::Circle: return x*x + y*y - 9.0;
    case Field::Ellipse: return 4*x*x + 9*y*y - 36.0;
    case Field::Hyperbola: return (x-.5)*(y-.5) - .08;
    }
    throw std::logic_error("Unknown field");
}

Values sample(Field kind, const Cell& c) {
    return {field(kind,c[0]),field(kind,c[1]),field(kind,c[2]),field(kind,c[3])};
}

std::vector<Segment> march(const Cell& c,const Values& v) {
    std::array<Point,4> hit{};
    unsigned n = 0;
    for (unsigned i=0;i<4;++i) {
        const unsigned j=(i+1)%4;
        if ((v[i]<0)==(v[j]<0)) continue;
        const double t=v[i]/(v[i]-v[j]);
        hit[n++]={std::lerp(c[i].x,c[j].x,t),std::lerp(c[i].y,c[j].y,t)};
    }
    if (n==2) return {{hit[0],hit[1]}};
    // Bilinear asymptotic decider for alternating corner signs.
    if (n==4) return v[0]*v[2]>=v[1]*v[3]
        ? std::vector<Segment>{{hit[0],hit[1]},{hit[2],hit[3]}}
        : std::vector<Segment>{{hit[0],hit[3]},{hit[1],hit[2]}};
    return {};
}

double ease(double t) {
    t=std::clamp(t,0.0,1.0);
    return t*t*(3.0-2.0*t);
}

struct Track {
    std::uint32_t node;
    double start, duration, until, out, progress=-1;
    bool write;
};

class Sequence {
public:
    explicit Sequence(unsigned scale):scale_(scale) {
        background_=svg("<path fill='#070d14' d='M0 0H1920V1080H0Z'/>");
        composite_=dag_.createSvgX(background_);
        example(Field::Circle, "$F(x,y) = x^2 + y^2 - 9$",1,2,0);
        example(Field::Ellipse, "$F(x,y) = 4x^2 + 9y^2 - 36$",1,2,exampleSeconds+interpolationSeconds);
        example(Field::Hyperbola, "$F(x,y) = (x - 0.5)(y - 0.5) - 0.08$",4,3,2*exampleSeconds+interpolationSeconds);
        interpolation();
    }

private:
    void example(Field kind,std::string_view formula,int detailX,int detailY,double offset) {
        const auto first=tracks_.size();
        const bool saddle=kind==Field::Hyperbola;
        const double end=saddle ? std::numeric_limits<double>::infinity() : exampleSeconds;
        label(formula,524,84,49,white,.15,1.7,end);
        label("$F(x,y) = 0$",1450,84,49,contour,4.5,1.35,end);

        constexpr int coarse=8;
        constexpr double w=side/coarse;
        const auto selected=cell(gridX+detailX*w,gridY+detailY*w,w);
        const auto vals=sample(kind,selected);
        if (kind==Field::Circle) edgeValues_={vals[0],vals[1]};
        // The inset uses the same corner values, so its edge intersections are exactly scaled up.
        const auto inset=cell(1240,338,420);
        path(outline(selected),focus,3,2.2,.65,8.4,.6);
        path(std::format("M{} {}H1020L1240 338 M{} {}H1020L1240 758",
            selected[1].x,selected[1].y,selected[2].x,selected[2].y),gridInk,2,2.5,.9,8.4,.65);
        constexpr double scanStart=8.35, coarseStep=.24, fineStart=25.0, fineStep=.13;
        path(outline(inset),"#68829c",3,2.6,1.0,end);
        for (unsigned i=0;i<4;++i) {
            const auto p=inset[i];
            const auto color=vals[i]<0?negative:positive;
            const auto value=saddle?std::format("${:+.2f}$",vals[i]):std::format("${:+.0f}$",vals[i]);
            dot(p,10,color,3.1+.30*i,.35,scanStart);
            label(value,p.x,p.y+(i<2?-65:28),34,color,3.15+.30*i,.7,scanStart);
        }
        const auto local=march(inset,vals);
        if (local.size()!=(saddle?2U:1U)) throw std::logic_error("Unexpected illustrative cell");
        label("$t = f_0 / (f_0 - f_1)$",1450,866,43,white,4.9,1.1,end);
        for (const auto& segment:local) for (const auto& q:segment) dot(q,10,focus,5.6,.5,scanStart);
        for (std::size_t i=0;i<local.size();++i) {
            path(line(local[i]),contour,5,6.35+.45*static_cast<double>(i),1.1,scanStart);
        }

        const auto visit=[&](const Cell& c,const Values& v,double t,double stop,double contourEnd,double width) {
            const double duration=stop-t;
            path(outline(c),focus,2.8,t,.045,stop,.035);
            for (unsigned i=0;i<4;++i) {
                const auto p=inset[i];
                const auto color=v[i]<0?negative:positive;
                dot(p,10,color,t,.035,stop,.025);
                label(std::format("${:+.2f}$",v[i]),p.x,p.y+(i<2?-65:28),34,color,t,.035,stop,false,.025);
                const unsigned j=(i+1)%4;
                if ((v[i]<0)==(v[j]<0)) continue;
                const double u=v[i]/(v[i]-v[j]);
                constexpr std::array<Point,4> tags{{{1450,226},{1755,530},{1450,812},{1145,530}}};
                const auto tag=tags[i];
                label(std::format("$t={:.2f}$",u),tag.x,tag.y,29,focus,t,.045,stop,false,.025);
            }
            for (const auto& segment:march(inset,v)) {
                for (const auto& q:segment) dot(q,10,focus,t,.05,stop,.025);
                path(line(segment),contour,5,t+.02,duration*.6,stop,.035);
            }
            for (const auto& segment:march(c,v)) {
                for (const auto& q:segment) dot(q,4,focus,t,.05,stop,.035);
                path(line(segment),contour,width,t+.02,duration*.6,contourEnd,1.05);
            }
        };

        grid(coarse,.6,25.1);
        for (int j=0;j<=coarse;++j) for (int i=0;i<=coarse;++i) {
            const Point p{gridX+i*w,gridY+j*w};
            dot(p,3.6,field(kind,p)<0?negative:positive,1.35+.035*(i+j),.44,25.0);
        }
        for (int j=0;j<coarse;++j) for (int i=0;i<coarse;++i) {
            const auto c=cell(gridX+i*w,gridY+j*w,w);
            const int n=j*coarse+i;
            visit(c,sample(kind,c),scanStart+n*coarseStep,scanStart+(n+1)*coarseStep,25.9,5);
        }
        label("$8 times 8$",524,1005,32,white,8.2,.8,24.8);
        constexpr int fine=24;
        constexpr double wf=side/fine;
        grid(fine,24.1,end);
        label("$24 times 24$",524,1005,32,white,24.8,.8,end);
        unsigned fineVisits=0;
        for (int j=0;j<fine;++j) for (int i=0;i<fine;++i) {
            const auto c=cell(gridX+i*wf,gridY+j*wf,wf);
            const auto v=sample(kind,c);
            if (march(c,v).empty()) continue;
            const unsigned n=fineVisits++;
            visit(c,v,fineStart+n*fineStep,fineStart+(n+1)*fineStep,end,4.3);
        }
        if (fineStart+fineVisits*fineStep>exampleSeconds-1) throw std::logic_error("Fine scan exceeds timeline");
        for (auto i=first;i<tracks_.size();++i) {
            auto& track=tracks_[i];
            if (kind==Field::Circle) {
                if (track.start>=zoomIn) track.start+=interpolationSeconds;
                if (track.until>=zoomIn) track.until+=interpolationSeconds;
            }
            track.start+=offset;
            track.until+=offset;
        }
        if (kind==Field::Circle) {
            const double z=edgeValues_[0]/(edgeValues_[0]-edgeValues_[1]);
            const Segment edge{selected[0],selected[1]};
            path(line(edge),focus,4,zoomIn-.35,.45,zoomOut+.55,.4);
            dot({std::lerp(edge[0].x,edge[1].x,z),edge[0].y},6,focus,zoomIn+4.35,.4,zoomOut+1.1);
        }
    }

    void interpolation() {
        transparent_=svg("");
        overlay_=dag_.createSvgX(transparent_);
        marker_=svg("<circle cx='0' cy='0' r='11' fill='#ffe09a'/>");
        tracks_.swap(interpolationTracks_);
        constexpr double forever=std::numeric_limits<double>::infinity();
        const double x=std::lerp(plotLeft,plotRight,zeroT());
        const double y0=plotY(edgeValues_[0]), y1=plotY(edgeValues_[1]);
        add(svg("<rect x='1040' y='228' width='800' height='734' rx='14' fill='#102130' stroke='#34506a' stroke-width='2'/>"),0,.4,forever,false,false,1);
        path("M1150 333V689 M1150 600H1748l-11 -7m11 7l-11 7",gridInk,2,.48,.85,forever);
        label("$F$",1150,286,31,white,.5,.75,forever);
        path("M1190 740H1700",white,4,.62,.78,forever);
        dot({plotLeft,740},8,positive,.87,.35,forever);
        dot({plotRight,740},8,negative,.87,.35,forever);
        label("$0$",plotLeft,766,32,positive,.9,.62,forever);
        label("$1$",plotRight,766,32,negative,.9,.62,forever);
        label("$t$",1750,724,32,white,.9,.62,forever);
        path(std::format("M{} 740V{} M{} 740V{}",plotLeft,y0,plotRight,y1),gridInk,2,1.15,.72,forever);
        dot({plotLeft,y0},8,positive,1.62,.35,forever);
        dot({plotRight,y1},8,negative,1.62,.35,forever);
        label(std::format("${:+.0f}$",edgeValues_[0]),plotLeft,y0-58,34,positive,1.58,.6,forever);
        label(std::format("${:+.0f}$",edgeValues_[1]),plotRight,y1+16,34,negative,1.58,.6,forever);
        path(line({Point{plotLeft,y0},Point{plotRight,y1}}),contour,5,2.08,.86,forever);
        path(std::format("M1150 600H{}",x),focus,2.3,3.7,.62,forever);
        label("$0$",1116,579,32,focus,3.75,.6,forever);
        path(std::format("M{} 600V740",x),focus,3,4.24,.58,forever);
        dot({x,740},10,focus,4.72,.35,forever);
        label(std::format("${:.1f}$",zeroT()),x,766,36,focus,4.78,.65,forever);
        label("$t = 4/5 = 0.8$",1445,861,41,white,5.0,1.05,forever);
        tracks_.swap(interpolationTracks_);
    }

public:
    GpuImageHandle frame(GraphicsHub& hub,double t) {
        const auto base=draw(hub,background_,tracks_,composite_,t,false);
        if (t<=zoomIn || t>=zoomOut) return base;
        const double local=t-zoomIn;
        const double alpha=ease(std::min(local,zoomOut-t)/.65);
        const auto layer=draw(hub,transparent_,interpolationTracks_,overlay_,local,true);
        const float s=static_cast<float>(.91+.09*alpha);
        const auto scale=static_cast<float>(scale_);
        return hub.cmdBlendImages(base,{{.image=layer,.destTopLeftX=(1-s)*1445*scale,
            .destTopLeftY=(1-s)*500*scale,.scaleX=s,.scaleY=s,.opacity=static_cast<float>(alpha)}},1920*scale_,1080*scale_);
    }

private:
    GpuImageHandle draw(GraphicsHub& hub,SvgXDocument doc,std::vector<Track>& tracks,std::uint32_t target,double t,bool overlay) {
        std::vector<std::pair<std::uint32_t,double>> visible;
        for (auto& k:tracks) {
            if (t<=k.start || t>=k.until) continue;
            const double p=ease((t-k.start)/k.duration);
            if (k.write && p!=k.progress) {
                dag_.modifySvgXWrite({.nodeId=k.node,.progress=p});
                k.progress=p;
            }
            visible.emplace_back(k.node,ease((k.until-t)/k.out)*(k.write?1.0:p));
        }
        dag_.evaluate();
        auto& group=doc.root.asGroup();
        group.children.reserve(group.children.size()+visible.size());
        for (const auto& [node,alpha]:visible) {
            auto root=dag_.svgx(node).root;
            root.asGroup().opacity*=alpha;
            group.children.push_back(std::move(root));
        }
        if (overlay && t>=2.94) {
            const double p=zeroT()*ease((t-2.94)/1.3);
            auto root=marker_.root;
            auto& marker=root.asGroup();
            marker.transform.tx=std::lerp(plotLeft,plotRight,p);
            marker.transform.ty=plotY(std::lerp(edgeValues_[0],edgeValues_[1],p));
            marker.opacity=ease((t-2.94)/.24);
            group.children.push_back(std::move(root));
        }
        doc.width*=scale_; doc.height*=scale_;
        group.transform.sx*=scale_; group.transform.sy*=scale_;
        dag_.modifySvgX(target,std::move(doc));
        return hub.cmdDraw({.width=1920*scale_,.height=1080*scale_,.dag=&dag_,.items={{.nodeId=target}},.clearColor={0,0,0,0}});
    }

    GeoArtDag dag_;
    unsigned scale_;
    SvgXDocument background_, transparent_, marker_;
    std::uint32_t composite_{}, overlay_{};
    std::vector<Track> tracks_, interpolationTracks_;
    std::array<double,2> edgeValues_{};
    static constexpr double plotLeft=1190., plotRight=1700.;
    static double plotY(double value) { return 600.-55.*value; }
    double zeroT() const { return edgeValues_[0]/(edgeValues_[0]-edgeValues_[1]); }

    static SvgXDocument svg(std::string_view body) {
        return parseSvgX(std::format("<svg xmlns='http://www.w3.org/2000/svg' width='1920' height='1080'>{}</svg>",body));
    }
    static std::string line(const Segment& seg) {
        return std::format("M{} {}L{} {}",seg[0].x,seg[0].y,seg[1].x,seg[1].y);
    }
    static std::string outline(const Cell& c) {
        return std::format("M{} {}H{}V{}H{}Z",c[0].x,c[0].y,c[2].x,c[2].y,c[0].x);
    }
    void add(SvgXDocument doc,double start,double duration,double until,bool write,bool stroke,double out) {
        auto node=dag_.createSvgX(std::move(doc));
        if (write) node=dag_.createSvgXWrite({.svgxNodeId=node,.config={
            .strokeRatio=stroke?1.0:.76,.fillStartRatio=.55,.order=SvgXWriteOrder::Staggered,
            .lagRatio=.37,.strokeEasing=SvgXWriteEasing::Linear,.synthesizedStrokeWidth=1.3,
        }});
        tracks_.push_back({node,start,duration,until,out,-1,write});
    }
    void path(std::string_view d,std::string_view color,double width,double start,double duration,double until,double out=.85) {
        add(svg(std::format("<path d='{}' fill='none' stroke='{}' stroke-width='{}' stroke-linecap='round' stroke-linejoin='round'/>",
            d,color,width)),start,duration,until,true,true,out);
    }
    void dot(Point p,double r,std::string_view color,double start,double duration,double until,double out=.26) {
        add(svg(std::format("<circle cx='{}' cy='{}' r='{}' fill='{}'/>",p.x,p.y,r,color)),
            start,duration,until,false,false,out);
    }
    void label(std::string_view body,double x,double y,int size,std::string_view color,double start,double duration,double until,bool write=true,double out=.8) {
        const auto typ=std::format("#set page(width:1920pt,height:1080pt,margin:0pt,fill:none)\n"
            "#set text(size:{}pt,fill:rgb(\"{}\"))\n#place(top + center,dx:{}pt,dy:{}pt)[{}]",size,color,x-960,y,body);
        add(createSVGXFromTypstString({.typstUtf8=typ,.targetCanvasRect={.maxX=1920,.maxY=1080}}),
            start,duration,until,write,false,out);
    }
    void grid(int n,double start,double until) {
        for (int i=0;i<=n;++i) {
            const auto pos=side*i/n;
            const auto color=n==8?gridInk:"#24394d";
            path(std::format("M{} {}v{}",gridX+pos,gridY,side),color,1.35,start+.035*i,.9,until);
            path(std::format("M{} {}h{}",gridX,gridY+pos,side),color,1.35,start+.035*i,.9,until);
        }
    }
};
} // namespace

int main(int argc,char** argv) try {
    if (argc<2||argc>3) throw std::invalid_argument("usage: stucanvas_marching_squares_video OUTPUT [PREVIEW_SECONDS]");
    const bool preview=argc==3;
    const double t=preview?std::stod(argv[2]):0;
    if (!std::isfinite(t)) throw std::invalid_argument("preview time must be finite");
    GraphicsHub hub({.enableValidation=false});
    Sequence sequence(preview?1u:4u);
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
