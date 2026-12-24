#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <format>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

import stucanvas;

namespace {
using namespace stucanvas::modeling;
using namespace stucanvas::graphics;
using namespace stucanvas::svgx;
using IA = stucanvas::modeling::interval::IntervalSet<double>;
constexpr unsigned fps = 60, seconds = 60, populationSize = 28, generations = 96, detailed = 10;
constexpr double detailStart = 2.5, roundSeconds = 5.0;
constexpr double detailEnd = detailStart + detailed * roundSeconds;
constexpr double fastEnd = detailEnd + 5.5;
constexpr unsigned frames = 3 * seconds * fps;
constexpr auto ink = "#eaf2f9", sky = "#75d4fa", mint = "#87efd4", gold = "#ffcf86", pink = "#ffa0b2";
constexpr double left = 150, top = 235, side = 728;
constexpr double gx = 1105, gy = 886, gw = 638, gh = 300;
constexpr std::array formulas{"$F(x,y)=x^2+y^2-9$", "$F(x,y)=4x^2+9y^2-36$", "$F(x,y)=(x-0.5)(y-0.5)-0.08$"};

template<class T> T field(unsigned i,const T& x,const T& y) {
    if (i == 0) return x*x+y*y-9.;
    if (i == 1) return 4.*x*x+9.*y*y-36.;
    return (x-.5)*(y-.5)-.08;
}
struct Point { double x,y; };
Point lerp(Point a,Point b,double t) {return {std::lerp(a.x,b.x,t),std::lerp(a.y,b.y,t)};}
Point pixel(Point p) {return {left+(p.x+4)*side/8,top+(4-p.y)*side/8};}
double ease(double t) { t=std::clamp(t,0.,1.); return t*t*(3-2*t); }
using Population = std::array<Point,populationSize>;
struct Trial { unsigned target,a,b,c; Point donor,candidate; bool accepted,mixed,inBounds; };
struct Run {
    std::array<Population,generations+1> populations;
    std::array<double,generations+1> best;
    std::array<Trial,detailed> lessons{};
};

Run evolve(unsigned f) {
    Run run{};
    std::mt19937 random(17+f);
    const auto unit=[&] {return std::generate_canonical<double,32>(random);};
    const auto pick=[&] {return std::uniform_int_distribution<unsigned>(0,populationSize-1)(random);};
    const auto score=[&](Point p) {return std::abs(field(f,p.x,p.y));};
    for (auto& p:run.populations[0]) p={8*unit()-4,8*unit()-4};
    for (unsigned g=0;g<generations;++g) {
        bool found=false;
        const auto& old=run.populations[g];
        auto& next=run.populations[g+1];
        for (unsigned i=0;i<populationSize;++i) {
            unsigned a,b,c;
            do { a=pick(); } while (a==i);
            do { b=pick(); } while (b==i || b==a);
            do { c=pick(); } while (c==i || c==a || c==b);
            const Point raw{old[a].x+.72*(old[b].x-old[c].x),old[a].y+.72*(old[b].y-old[c].y)};
            const Point donor{std::clamp(raw.x,-4.,4.),std::clamp(raw.y,-4.,4.)};
            const bool forceX=unit()<.5;
            const bool takeX=forceX || unit()<.65, takeY=!forceX || unit()<.65;
            const Point candidate{takeX?donor.x:old[i].x,takeY?donor.y:old[i].y};
            const bool accepted=score(candidate)<=score(old[i]);
            const Trial trial{i,a,b,c,donor,candidate,accepted,takeX!=takeY,raw.x==donor.x && raw.y==donor.y};
            // Alternate outcomes when both occurred in the current generation.
            if (g<detailed && trial.mixed && trial.inBounds &&
                (!found || (accepted==(g%2==0) && run.lessons[g].accepted!=(g%2==0)))) {
                run.lessons[g]=trial;
                found=true;
            }
            next[i]=accepted?candidate:old[i];
        }
        if (g<detailed && !found) throw std::logic_error("Missing illustrative crossover trial");
    }
    for (unsigned g=0;g<=generations;++g) {
        run.best[g]=std::numeric_limits<double>::infinity();
        for (Point p:run.populations[g]) run.best[g]=std::min(run.best[g],score(p));
        if (g && run.best[g]>run.best[g-1]) throw std::logic_error("Best residual increased after selection");
    }
    std::cerr<<"Example "<<f+1<<": "<<run.best.front()<<" -> "<<run.best.back()<<'\n';
    return run;
}

std::string path(std::string_view d,std::string_view color,double w,double opacity=1.) {
    return std::format("<path d='{}' fill='none' stroke='{}' stroke-width='{}' stroke-linecap='round' stroke-linejoin='round' opacity='{}'/>",d,color,w,opacity);
}
std::string line(Point a,Point b,std::string_view col,double w,double alpha=1.) {
    return path(std::format("M{} {}L{} {}",a.x,a.y,b.x,b.y),col,w,alpha);
}
std::string arrow(Point a,Point b,std::string_view col,double alpha) {
    const double length=std::hypot(b.x-a.x,b.y-a.y);
    if (length<10) return line(a,b,col,3,alpha);
    const double x=(b.x-a.x)/length,y=(b.y-a.y)/length;
    return path(std::format("M{} {}L{} {}l{} {}m{} {}l{} {}",a.x,a.y,b.x,b.y,-12*x+6*y,-12*y-6*x,
        12*x-6*y,12*y+6*x,-12*x-6*y,-12*y+6*x),col,3,alpha);
}
std::string dot(Point p,double r,std::string_view col,double alpha=1.,bool ring=false) {
    return std::format("<circle cx='{}' cy='{}' r='{}' fill='{}' stroke='{}' stroke-width='2' opacity='{}'/>",
        p.x,p.y,r,ring?"none":col,ring?col:"none",alpha);
}
SvgXDocument svg(std::string_view body) {
    return parseSvgX(std::format("<svg xmlns='http://www.w3.org/2000/svg' width='1920' height='1080'>{}</svg>",body));
}
Point chart(unsigned g,double r) {
    return {gx+gw*g/generations,gy-gh*std::clamp((std::log10(std::max(r,1e-8))+8)/9,0.,1.)};
}
struct Label { std::uint32_t id; double start,end,progress=-1; };

class Scene {
public:
    explicit Scene(unsigned scale):scale_(scale) {
        std::string ground="<rect width='1920' height='1080' fill='#070d14'/>";
        for (int i=-4;i<=4;++i) {
            const auto a=pixel({double(i),4}), b=pixel({-4,double(i)});
            const auto color=i==0?"#526982":"#233647";
            ground+=line(a,{a.x,top+side},color,1.4)+line(b,{left+side,b.y},color,1.4);
        }
        ground_=svg(ground);
        composite_=dag_.createSvgX(ground_);
        std::array<std::uint32_t,3> plots{};
        for (unsigned f=0;f<3;++f) {
            runs_[f]=evolve(f);
            plots[f]=dag_.createImplicitPlot2({.func=[f](const IA& x,const IA& y){return field(f,x,y);},
                .xMin=-4,.xMax=4,.yMin=-4,.yMax=4,.samplingThreshold=1e-5,.maxDepth=9});
        }
        dag_.evaluate();
        for (unsigned f=0;f<3;++f) {
            const auto& cloud=dag_.assets().pointCloud2(dag_.node(plots[f]).output);
            const auto* p=dag_.assets().pointCloud2Points(cloud);
            std::string body;
            for (unsigned i=0;i<cloud.count;++i) body+=dot(pixel({p[i].x,p[i].y}),1.6,"#386071");
            guide_[f]=svg(body);
            auto& list=labels_[f];
            label(list,formulas[f],514,82,48,ink,.12,seconds);
            label(list,"$min_(x,y) |F(x,y)|$",1414,79,48,mint,.33,seconds);
            label(list,"Population",1414,262,34,sky,.55,detailStart);
            for (unsigned g=0;g<detailed;++g) {
                const double s=detailStart+g*roundSeconds;
                const auto& trial=runs_[f].lessons[g];
                const auto parent=runs_[f].populations[g][trial.target];
                label(list,std::format("Generation {}",g+1),1414,177,31,ink,s,s+roundSeconds);
                label(list,"Mutation",1414,262,34,gold,s,s+1.75);
                label(list,"$v=a+0.72(b-c)$",1414,350,45,gold,s+.13,s+1.75);
                label(list,"Crossover",1414,262,34,pink,s+1.75,s+3.05);
                const bool donorX=trial.candidate.x==trial.donor.x;
                label(list,donorX?"$u=(v_x,p_y)$":"$u=(p_x,v_y)$",1414,350,43,pink,s+1.83,s+3.05);
                label(list,"Selection",1414,262,34,mint,s+3.05,s+roundSeconds);
                label(list,std::format("${:.4f} {} {:.4f}$",std::abs(field(f,trial.candidate.x,trial.candidate.y)),
                    trial.accepted?"<=":">",std::abs(field(f,parent.x,parent.y))),1414,345,43,
                    trial.accepted?mint:pink,s+3.14,s+roundSeconds);
                label(list,trial.accepted?"Accept":"Reject",1414,424,32,trial.accepted?mint:pink,s+3.77,s+roundSeconds);
            }
            label(list,"$min |F|$ (log)",1414,506,34,mint,detailStart,seconds);
            label(list,"Generation",1424,919,28,ink,detailStart,seconds);
            label(list,"$10^1$",1060,gy-gh-16,27,ink,detailStart,seconds);
            label(list,"$10^(-8)$",1060,gy-16,27,ink,detailStart,seconds);
            for (unsigned g=0;g<=generations;g+=24) {
                label(list,std::format("${}$",g),chart(g,1).x,887,22,ink,detailStart,seconds);
            }
        }
    }

    GpuImageHandle frame(GraphicsHub& hub,double time) {
        const auto f=std::min(2u,static_cast<unsigned>(std::max(0.,time)/seconds));
        const double t=time-seconds*f;
        const double alpha=ease(t/.45)*ease((seconds-t)/.65);
        const auto& run=runs_[f];
        const double elapsed=std::max(0.,t-detailStart);
        const bool explaining=t>=detailStart && t<detailEnd;
        const auto q=t<detailEnd ? std::floor(elapsed/roundSeconds)
            : detailed+(generations-detailed)*std::clamp((t-detailEnd)/(fastEnd-detailEnd),0.,1.);
        const auto g=static_cast<unsigned>(q);
        const auto next=std::min(g+1,generations);
        const double local=elapsed-g*roundSeconds;
        const double move=explaining ? ease((local-4.18)/.77) : ease(q-g);
        std::string body;
        for (unsigned i=0;i<populationSize;++i) {
            const auto p=lerp(run.populations[g][i],run.populations[next][i],move);
            body+=dot(pixel(p),5.6,sky,ease((t-.44-.026*i)/.42));
        }
        if (explaining) {
            const auto& demo=run.lessons[g];
            const auto& pop=run.populations[g];
            const auto a=pixel(pop[demo.a]),b=pixel(pop[demo.b]),c=pixel(pop[demo.c]);
            const auto parent=pixel(pop[demo.target]), donor=pixel(demo.donor), trial=pixel(demo.candidate);
            const double mutation=ease(local/.25)*(1-ease((local-1.5)/.25));
            if (mutation>0) {
                for (auto p:{a,b,c}) body+=dot(p,12,gold,mutation,true);
                body+=arrow(c,lerp(c,b,ease((local-.14)/.56)),gold,mutation);
                body+=arrow(a,lerp(a,donor,ease((local-.76)/.64)),gold,mutation);
            }
            const double cross=ease((local-1.75)/.34)*(1-ease((local-4.0)/.22));
            if (cross>0) {
                const double p=ease((local-1.95)/.63);
                body+=dot(parent,12,ink,cross,true)+dot(donor,10,gold,cross,true);
                body+=line(parent,lerp(parent,trial,p),ink,2,cross*.6)
                    +line(donor,lerp(donor,trial,p),gold,2,cross*.6);
                body+=dot(trial,9,pink,cross*ease((local-2.48)/.26));
            }
            const double select=ease((local-3.72)/.23)*(1-ease((local-4.68)/.3));
            if (select>0) body+=dot(demo.accepted?trial:parent,16,mint,select,true);
        }
        const double bestAlpha=ease((t-fastEnd)/.45);
        if (bestAlpha>0) {
            const auto best=std::ranges::min_element(run.populations.back(),{},[f](Point p){
                return std::abs(field(f,p.x,p.y));
            });
            body+=dot(pixel(*best),15,mint,bestAlpha,true);
        }
        const double chartAlpha=ease((t-detailStart)/.64);
        if (chartAlpha>0) {
            body+=path(std::format("M{} {}V{}H{}",gx,gy-gh,gy,gx+gw),"#56718a",1.8,chartAlpha);
            const auto completed=explaining && move>=1.0 ? next : g;
            for (unsigned i=1;i<=completed;++i) {
                const auto a=chart(i-1,run.best[i-1]), b=chart(i,run.best[i]);
                body+=line(a,{b.x,a.y},mint,3,chartAlpha)+line({b.x,a.y},b,mint,3,chartAlpha);
            }
            body+=dot(chart(completed,run.best[completed]),5,mint,chartAlpha);
        }
        auto doc=ground_;
        auto& root=doc.root.asGroup();
        auto guide=guide_[f].root;
        guide.asGroup().opacity=alpha*ease((t-.4)/1.3);
        root.children.push_back(std::move(guide));
        auto dynamic=svg(body).root;
        dynamic.asGroup().opacity=alpha;
        root.children.push_back(std::move(dynamic));
        for (auto& l:labels_[f]) {
            if (t<=l.start || t>=l.end) continue;
            const double p=ease((t-l.start)/.68);
            if (p!=l.progress) {
                dag_.modifySvgXWrite({.nodeId=l.id,.progress=p});
                l.progress=p;
            }
        }
        dag_.evaluate();
        for (const auto& l:labels_[f]) if (t>l.start && t<l.end) {
            auto node=dag_.svgx(l.id).root;
            node.asGroup().opacity=alpha*ease((l.end-t)/.28);
            root.children.push_back(std::move(node));
        }
        doc.width*=scale_; doc.height*=scale_;
        root.transform.sx*=scale_; root.transform.sy*=scale_;
        dag_.modifySvgX(composite_,std::move(doc));
        return hub.cmdDraw({.width=1920*scale_,.height=1080*scale_,.dag=&dag_,.items={{.nodeId=composite_}}});
    }
private:
    unsigned scale_;
    GeoArtDag dag_;
    std::uint32_t composite_{};
    SvgXDocument ground_;
    std::array<SvgXDocument,3> guide_;
    std::array<Run,3> runs_;
    std::array<std::vector<Label>,3> labels_;
    void label(std::vector<Label>& list,std::string_view text,double x,double y,int size,std::string_view color,double start,double end) {
        const auto source=std::format("#set page(width:1920pt,height:1080pt,margin:0pt,fill:none)\n"
            "#set text(size:{}pt,fill:rgb(\"{}\"))\n#place(top + center,dx:{}pt,dy:{}pt)[{}]",size,color,x-960,y,text);
        const auto id=dag_.createSvgX(createSVGXFromTypstString({.typstUtf8=source,.targetCanvasRect={.maxX=1920,.maxY=1080}}));
        const auto writer=dag_.createSvgXWrite({.svgxNodeId=id,.config={.order=SvgXWriteOrder::Staggered,
            .lagRatio=.4,.strokeEasing=SvgXWriteEasing::Linear,.synthesizedStrokeWidth=1.2}});
        list.push_back({writer,start,end});
    }
};
} // namespace

int main(int argc,char** argv) try {
    if (argc<2 || argc>3) throw std::invalid_argument("usage: stucanvas_de_video OUTPUT [PREVIEW_SECONDS]");
    const bool preview=argc==3;
    const double t=preview?std::stod(argv[2]):0.;
    if (!std::isfinite(t) || t<0 || t>=3*seconds) throw std::invalid_argument("Preview time outside clip");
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
        hub.cmdEncodeVideoFrame(encoder,scene.frame(hub,double(i)/fps),i);
        hub.submitAndReclaim();
        if (i%fps==0) std::cerr<<"Frame "<<i<<" / "<<frames<<'\n';
    }
    return 0;
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
