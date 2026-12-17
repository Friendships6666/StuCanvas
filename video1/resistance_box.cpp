#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <format>
#include <iostream>
#include <numbers>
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
constexpr unsigned width = 426, height = 240, fps = 30, frames = 156, sampleRate = 48000;
constexpr double tickAngle = 2.0 * std::numbers::pi / 10.0;
constexpr std::array weights{100000, 10000, 1000, 100, 10, 1}; // Hundredths of an ohm.
constexpr std::array labels{"1000", "100", "10", "1", "0.1", "0.01"};
struct Event { unsigned dial, snap; };
constexpr auto events = [] {
    std::array<Event, 12> result{};
    for (unsigned i = 0; i < result.size(); ++i) result[i] = {5-i/2, 18+10*i};
    return result;
}();

Mat4dColMajor pose(double x, double y, double z, double angle = 0) {
    const double c = std::cos(angle), s = std::sin(angle);
    return {.cols = {c,s,0,0, -s,c,0,0, 0,0,1,0, x,y,z,1}};
}

struct State { double position{}; int detent{}; };
State state(unsigned dial, unsigned frame) {
    State out;
    for (auto e : events) if (e.dial == dial) {
        const double t = std::clamp((double(frame)-double(e.snap)+6.0)/6.0,0.0,1.0);
        out.position += t*t*(3-2*t);
        if (frame >= e.snap) ++out.detent;
    }
    return out;
}

class Box {
public:
    GeoArtDag dag;
    Box() {
        const auto body = material({.baseColor={.018f,.021f,.025f,1},.roughness=.33f});
        const auto panel = material({.baseColor={.038f,.043f,.049f,1},.roughness=.48f});
        const auto knobArt = material({.baseColor={.70f,.72f,.71f,1},.roughness=.31f});
        const auto print = material({.baseColor={.75f,.77f,.75f,1},.roughness=.62f,.emissive={.6f,.64f,.62f},.emissiveIntensity=.19f});
        const auto lcd = material({.baseColor={.015f,.031f,.026f,1},.roughness=.35f});
        const auto led = material({.baseColor={.35f,.85f,.6f,1},.roughness=.65f,.emissive={.28f,1.f,.57f},.emissiveIntensity=1.4f});
        const auto bench = material({.baseColor={.14f,.18f,.21f,1},.roughness=.87f});
        place(block(20,14,.12,bench),0,0,-.7);
        place(block(6.55,4.0,.66,body),0,0,0);
        place(block(6.39,3.84,.12,panel),0,0,.35);
        place(block(3.90,.61,.12,body),0,1.46,.43);
        place(block(3.72,.47,.10,lcd),0,1.46,.46);
        const auto collar = disk(.45,.075,panel);
        knob_ = disk(.36,.215,knobArt);
        cap_ = disk(.32,.055,knobArt);
        pointer_ = block(.047,.245,.023,body);
        rib_ = block(.055,.085,.16,knobArt);
        const auto dash = block(.033,.107,.012,print);
        const auto screw = disk(.069,.036,body);
        const auto slot = block(.072,.013,.012,print);
        for (double x : {-2.99,2.99}) for (double y : {-1.72,1.72}) {
            place(screw,x,y,.437); place(slot,x,y,.461,.4);
        }
        const auto socket = disk(.137,.071,body);
        const auto ring = disk(.101,.032,print);
        const auto hole = disk(.066,.019,lcd);
        for (double x : {-2.56,2.56}) {
            place(socket,x,1.42,.45); place(ring,x,1.42,.50); place(hole,x,1.42,.52);
        }
        std::string typst = "#set page(width: 655pt, height: 400pt, margin: 0pt, fill: none)\n"
                            "#set text(size: 21pt, font: \"DejaVu Sans\")\n";
        for (unsigned i=0; i<6; ++i) {
            const auto [x,y]=center(i);
            place(collar,x,y,.443);
            for (int k=0; k<10; ++k) {
                const auto a = k*tickAngle;
                place(dash,x+.524*std::sin(a),y+.524*std::cos(a),.425,-a);
            }
            typst += std::format("#place(top + center, dx: {}pt, dy: {}pt)[×{}]\n", x*100,(2-y)*100+58,labels[i]);
        }
        const auto text = [&](std::string_view textSource, std::uint32_t art, double depth) {
            const auto svg = dag.createSvgX(createSVGXFromTypstString({.typstUtf8=textSource,
                .targetCanvasRect={.maxX=655,.maxY=400}}));
            const auto mesh = dag.createSvgXToMesh3d({.svgxNodeId=svg,.height=.8,.curveSubdivisions=6});
            dag.modifyArt(mesh,art);
            static_.push_back({.nodeId=mesh,.modelMatrixColMajor={.cols={.01,0,0,0,0,-.01,0,0,0,0,.01,0,-3.275,2,depth,1}}});
        };
        text(typst,print,.419);
        text("#set page(width:655pt,height:400pt,margin:0pt,fill:none)\n#set text(size:24pt)\n#place(top + left,dx:461pt,dy:42pt)[Ω]",led,.517);
        segH_ = block(.226,.044,.011,led);
        segV_ = block(.044,.123,.011,led);
        dot_ = block(.048,.048,.011,led);
        for (const auto& [pos,power,color] : std::array{
                 Light{{-3,4,6},490000,{1.f,.92f,.82f}},Light{{4,1,5},260000,{.77f,.87f,1.f}}}) {
            static_cast<void>(dag.createLight({.kind=LightKind::Point,.position=pos,.color=color,.intensity=power,.castShadows=true}));
        }
        dag.evaluate();
    }

    GpuImageHandle draw(GraphicsHub& hub, unsigned frame, unsigned spp) {
        auto items=static_;
        const auto part=[&](std::uint32_t id,double x,double y,double z,double a=0) {
            items.push_back({.nodeId=id,.modelMatrixColMajor=pose(x,y,z,a)});
        };
        int total=0;
        for (unsigned i=0;i<6;++i) {
            const auto [x,y]=center(i);
            const auto dial=state(i,frame);
            total += dial.detent*weights[i];
            const double a=-dial.position*tickAngle;
            part(knob_,x,y,.567,a); part(cap_,x,y,.697,a);
            part(pointer_,x-.155*std::sin(a),y+.155*std::cos(a),.732,a);
            for (int k=0;k<24;++k) {
                const double r=a+k*std::numbers::pi/12;
                part(rib_,x+.342*std::cos(r),y+.342*std::sin(r),.583,r-std::numbers::pi/2);
            }
        }
        constexpr std::array mask{0x3f,0x06,0x5b,0x4f,0x66,0x6d,0x7d,0x07,0x7f,0x6f};
        constexpr std::array<std::array<double,2>,7> segments{{{0,.164},{.133,.083},{.133,-.083},{0,-.164},{-.133,-.083},{-.133,.083},{0,0}}};
        const auto digits=std::format("{:4d}.{:02d}",total/100,total%100);
        double pos=-1.29;
        for (const char digit : digits) {
            if (digit=='.') { part(dot_,pos-.085,1.297,.517); pos+=.15; continue; }
            if (digit!=' ') for (unsigned k=0;k<segments.size();++k) if (mask[static_cast<unsigned>(digit-'0')]&(1<<k)) {
                part(k==0||k==3||k==6?segH_:segV_,pos+segments[k][0],1.46+segments[k][1],.517);
            }
            pos+=.37;
        }
        return hub.cmdDraw({.width=width,.height=height,.dag=&dag,.items=std::move(items),
            .camera={.eye={.29,-.80,9.6},.target={0,0,.22},.fovDegrees=28.0},
            .clearColor={.10f,.13f,.16f,1},.rayTraceSamples=spp,.rayTraceMaxBounces=3,.rayTraceDenoise=true});
    }

private:
    std::vector<DrawItem> static_;
    std::uint32_t knob_{},cap_{},pointer_{},rib_{},segH_{},segV_{},dot_{};
    struct Light { std::array<double,3> pos; double power; std::array<float,3> color; };
    static std::array<double,2> center(unsigned i) { return {(double(i%3)-1)*2.06,i<3?.53:-.92}; }
    std::uint32_t material(const CyclesPrincipledDesc& d) { return dag.createArt(ArtPayload{makeCyclesPrincipled(d)}); }
    std::uint32_t block(double x,double y,double z,std::uint32_t art) {
        const auto n=dag.createBoxMesh3({.size={x,y,z},.centered=true}); dag.modifyArt(n,art); return n;
    }
    std::uint32_t disk(double r,double h,std::uint32_t art) {
        const auto n=dag.createCylinderMesh3({.height=h,.radiusLow=r,.radiusHigh=r,.circularSegments=48,.centered=true});
        dag.modifyArt(n,art); return n;
    }
    void place(std::uint32_t n,double x,double y,double z,double a=0) { static_.push_back({.nodeId=n,.modelMatrixColMajor=pose(x,y,z,a)}); }
};

std::vector<float> soundtrack() {
    std::vector<float> audio(frames*(sampleRate/fps));
    for (auto event : events) {
        const auto start=event.snap*(sampleRate/fps);
        std::uint32_t noise=0x1272u+event.snap;
        for (unsigned i=0;i<1100;++i) {
            const double t=double(i)/sampleRate;
            noise=noise*1664525u+1013904223u;
            const double n=double(noise>>16)/32768.0-1.0;
            const double attack=std::min(1.0,t/.00055);
            audio[start+i]=static_cast<float>(attack*(.29*n*std::exp(-167*t)
                +.24*std::sin(2*std::numbers::pi*1950*t)*std::exp(-225*t)
                +.18*std::sin(2*std::numbers::pi*490*t)*std::exp(-185*t)));
        }
    }
    return audio;
}
} // namespace

int main(int argc,char** argv) try {
    if (argc<2||argc>3) throw std::invalid_argument("usage: stucanvas_resistance_box_video OUTPUT [PREVIEW_FRAME]");
    GraphicsHub hub({.enableValidation=false});
    Box box;
    if (argc==3) {
        const auto frame=std::min(frames-1,static_cast<unsigned>(std::stoul(argv[2])));
        hub.exportPng(box.draw(hub,frame,24),argv[1]); hub.submitAndReclaim(); return 0;
    }
    const auto pcm=soundtrack();
    const auto encoder=hub.createVideoEncoder({.outputPath=argv[1],.width=width,.height=height,.fps=fps,
        .bitrate=1800000,.gopSize=fps,.codec=VideoCodecKind::H264,.enableAudio=true,.audioSampleRate=sampleRate,.audioChannels=1});
    GpuImageHandle image;
    for (unsigned f=0;f<frames;++f) {
        const bool moving=std::ranges::any_of(events,[f](Event e){return f>e.snap-6&&f<=e.snap;});
        if (!image||moving) image=box.draw(hub,f,12);
        hub.submitVideoEncoderAudioSamples(encoder.sessionId(),pcm.data()+f*(sampleRate/fps),sampleRate/fps,sampleRate,1);
        hub.cmdEncodeVideoFrame(encoder,image,f);
        hub.submitAndReclaim();
        if (f%fps==0) std::cerr<<"Frame "<<f<<" / "<<frames<<'\n';
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr<<e.what()<<'\n'; return 1;
}
