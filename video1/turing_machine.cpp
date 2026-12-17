#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <format>
#include <iostream>
#include <map>
#include <random>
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

enum Symbol { Zero, One, Blank };
enum State { Scan, Carry, Halt };
struct Rule { State from; Symbol read, write; int direction; State to; };
constexpr std::array rules{
    Rule{Scan,Zero,Zero,1,Scan}, Rule{Scan,One,One,1,Scan},
    Rule{Scan,Blank,Blank,-1,Carry}, Rule{Carry,One,Zero,-1,Carry},
    Rule{Carry,Zero,One,0,Halt}, Rule{Carry,Blank,One,0,Halt},
};
struct Machine {
    std::array<Symbol,11> tape{Blank,Blank,Blank,One,Zero,One,One,Blank,Blank,Blank,Blank};
    int head=3;
    State state=Scan;
};
struct Step { Machine before, after; unsigned rule; };

constexpr auto trace() {
    std::array<Step,8> out{};
    Machine machine;
    for (auto& step : out) {
        unsigned i=0;
        while (i<rules.size() && (rules[i].from!=machine.state || rules[i].read!=machine.tape.at(machine.head))) ++i;
        const auto& r=rules.at(i);
        step.before=machine;
        machine.tape.at(machine.head)=r.write;
        machine.head+=r.direction;
        machine.state=r.to;
        step.after=machine;
        step.rule=i;
    }
    return out;
}
constexpr auto steps=trace();
static_assert(steps.back().after.state==Halt && steps.back().after.head==4);
static_assert(std::array{steps.back().after.tape[3],steps.back().after.tape[4],
                         steps.back().after.tape[5],steps.back().after.tape[6]}==std::array{One,One,Zero,Zero});
constexpr unsigned fps=60, frames=63*fps;
constexpr double expandAt=24., randomAt=27., splitDuration=2.;
constexpr std::array splitAt{37.,43.,49.,55.};
constexpr unsigned stateCount=8, panelCount=256;
constexpr double runStart=4.0, stepTime=2.1, done=runStart+steps.size()*stepTime;
constexpr auto white="#eaf2f9", sky="#7bd8fa", mint="#8aefd1", gold="#ffd38d", muted="#9bb0c3";
constexpr std::array symbols{"0","1","square"};
constexpr std::array states{"q_0","q_1","q_H"};
constexpr double cellX(double i) { return 210+150*i; }
constexpr double tapeY=296, tapeHeight=116;
constexpr auto paperInk="#212b31", paperMark="#766d59";
constexpr double rowY(unsigned i) { return 570+65*i; }

double smooth(double x) {x=std::clamp(x,0.,1.); return x*x*(3.-2.*x);}
SvgXDocument svg(std::string_view body) {
    return parseSvgX(std::format("<svg xmlns='http://www.w3.org/2000/svg' width='1920' height='1080'>{}</svg>",body));
}
std::string rect(double x,double y,double w,double h,std::string_view fill,std::string_view stroke,double sw,double opacity=1) {
    return std::format("<rect x='{}' y='{}' width='{}' height='{}' rx='5' fill='{}' stroke='{}' stroke-width='{}' opacity='{}'/>",x,y,w,h,fill,stroke,sw,opacity);
}
std::string line(double x,double y,double x2,double y2,std::string_view color,double width,double alpha=1) {
    return std::format("<path d='M{} {}L{} {}' fill='none' stroke='{}' stroke-width='{}' stroke-linecap='round' opacity='{}'/>",x,y,x2,y2,color,width,alpha);
}

std::string circle(double x,double y,double radius,std::string_view fill,std::string_view stroke,double sw) {
    return std::format("<circle cx='{}' cy='{}' r='{}' fill='{}' stroke='{}' stroke-width='{}'/>",x,y,radius,fill,stroke,sw);
}

std::string tapeBed(double reveal,double travel,double pitch) {
    const double angle=travel/37.;
    std::string s=std::format("<g opacity='{}'>",reveal);
    s+=rect(88,383,1744,47,"#253746","#40596b",2);
    s+=rect(89,tapeY,1742,tapeHeight,"#e8ddbe","#b0a383",2);
    s+=line(131,309,1789,309,"#a99a75",2)+line(131,397,1789,397,"#a99a75",2);
    for (double x:{92.,1828.}) {
        s+=circle(x,354,48,"#1c2a36","#718a9a",3);
        s+=circle(x,354,37,"#3b5363","#abc0cb",2);
        for (int i=0;i<4;++i) {
            const double a=angle+i*1.57079632679;
            s+=line(x+13*std::cos(a),354+13*std::sin(a),x+31*std::cos(a),354+31*std::sin(a),"#a3bac7",5);
        }
        s+=circle(x,354,10,"#9aafb9","#192b37",3);
    }
    for (double x=154-std::fmod(travel,pitch);x<1780;x+=pitch) {
        if (x<145) continue;
        s+=circle(x,309,3.5,"#645a46","none",0)+circle(x,398,3.5,"#645a46","none",0);
    }
    return s+"</g>";
}

std::string carriage(double x,double contact,std::string_view color,double opacity) {
    std::string s=std::format("<g opacity='{}'>",opacity);
    s+=rect(125,179,1670,39,"#354a5c","#829baa",2);
    s+=line(148,188,1772,188,"#b0c2cd",3)+line(148,209,1772,209,"#192935",3);
    for (double end:{125.,1795.}) s+=rect(end-11,167,22,62,"#8097a6","#b0c3ce",2);
    s+=rect(x-53,164,106,76,"#516d80","#a8bfcb",3);
    s+=rect(x-35,182,70,39,"#192d3a","#7c9bac",2);
    s+=circle(x,201,9,color,"none",0);
    const double tip=270+26*contact;
    s+=rect(x-8,240,16,tip-240,"#a4b7c1","#455c6b",2);
    s+=std::format("<path d='M{} {}h28l-14 14Z' fill='{}'/>",x-14,tip-12,color);
    return s+"</g>";
}

struct Instruction { unsigned write, next; int move; };
struct Snapshot {
    std::array<unsigned,25> cells{}; // Includes one guard cell on each side.
    unsigned state{}, read{};
    int head{};
};
constexpr std::array palette{"#81dfc2", "#89c9ff", "#ffd38d", "#faa5a5", "#b8b1ff", "#72d9f3", "#f4b1d9", "#a8e59e"};
constexpr double width=1920, height=1080;

struct Program {
    std::array<Instruction,stateCount*3> rules{};
    std::vector<Snapshot> steps;
    SvgXDocument table;
    double birth{}, period{};
};

// Small vector glyphs stay legible in the smallest 8K tiles.
void glyph(std::string& d,unsigned digit,double x,double y,double size) {
    constexpr std::array masks{0x3fu,0x06u,0x5bu,0x4fu,0x66u,0x6du,0x7du,0x07u,0x7fu,0x6fu};
    constexpr std::array<std::array<int,4>,7> edges{{{0,0,2,0},{2,0,2,2},{2,2,2,4},
        {0,4,2,4},{0,2,0,4},{0,0,0,2},{0,2,2,2}}};
    if (digit==10) {
        d+=std::format("M{:.2f} {:.2f}h{:.2f}v{:.2f}h{:.2f}Z",x,y+size,2*size,2*size,-2*size);
        return;
    }
    for (unsigned i=0;i<edges.size();++i) if (masks.at(digit)&(1u<<i)) {
        const auto& e=edges[i];
        d+=std::format("M{:.2f} {:.2f}L{:.2f} {:.2f}",x+e[0]*size,y+e[1]*size,x+e[2]*size,y+e[3]*size);
    }
}
std::string inkPath(std::string_view d,std::string_view color,double w,double alpha=1) {
    return std::format("<path d='{}' fill='none' stroke='{}' stroke-width='{}' stroke-linecap='round' opacity='{}'/>",d,color,w,alpha);
}

constexpr unsigned tapeGlyph(unsigned s) {return s==Blank?10:s;}
constexpr double ruleY(unsigned state) {return 527+state*60;}

Program generate(unsigned id) {
    Program p;
    std::mt19937 random(0x6139a2u+id*7919u);
    unsigned encoded=id;
    for (unsigned i=0;i<p.rules.size();++i) {
        auto& r=p.rules[i];
        // Encode an ID in six write rules so programs can never be identical.
        r.write=i<6?encoded%3:static_cast<unsigned>(random()%3);
        if (i<6) encoded/=3;
        r.next=(i/3+1+static_cast<unsigned>(random()%(stateCount-1)))%stateCount;
        r.move=random()%2?1:-1;
    }
    unsigned level=0;
    for (auto i=id;i>0;i/=4) ++level;
    p.birth=id==0?randomAt:splitAt[level-1];
    p.period=.28+.013*(id%13);
    std::map<int,unsigned> tape;
    for (int i=-11;i<=11;++i) if (random()%3) tape[i]=static_cast<unsigned>(random()%2);
    int head=0;
    unsigned state=id%stateCount;
    if (id==0) {
        state=0;
        for (int i=-5;i<=5;++i) tape[i]=steps.back().after.tape[static_cast<unsigned>(i+5)];
        head=steps.back().after.head-5;
    }
    const auto at=[&](int i){const auto it=tape.find(i);return it==tape.end()?unsigned(Blank):it->second;};
    for (unsigned n=0;n<=140;++n) {
        Snapshot s;
        s.state=state; s.head=head; s.read=at(head);
        // Keep the full starting tape in view until the head nears its edge.
        const int center=head-std::clamp(head,-8,8);
        for (unsigned i=0;i<s.cells.size();++i) s.cells[i]=at(center-12+int(i));
        p.steps.push_back(s);
        const auto r=p.rules[state*3+s.read];
        tape[head]=r.write;
        head+=r.move;
        state=r.next;
    }
    std::string plate, whiteGlyphs, writes, moves, nexts;
    for (unsigned q=0;q<stateCount;++q) {
        const double y=ruleY(q);
        plate+=line(646,y+49,1759,y+49,"#284458",2);
        glyph(whiteGlyphs,q,661,y+3,10);
        for (unsigned s=0;s<3;++s) {
            const auto r=p.rules[q*3+s];
            const double x=798+s*323;
            glyph(writes,tapeGlyph(r.write),x,y,10);
            glyph(nexts,r.next,x+150,y,10);
            const double a=x+(r.move>0?56:110), b=x+(r.move>0?110:56);
            moves+=std::format("M{} {}H{}l{} -10M{} {}l{} 10",a,y+20,b,-r.move*12,b,y+20,-r.move*12);
        }
    }
    for (unsigned s=0;s<3;++s) glyph(whiteGlyphs,tapeGlyph(s),901+s*323,463,10);
    p.table=svg(plate+inkPath(whiteGlyphs,muted,4)+inkPath(writes,gold,4)
        +inkPath(moves,sky,4)+inkPath(nexts,mint,4));
    return p;
}

struct PanelRect { double x,y,w,h; };
PanelRect position(unsigned id,unsigned level) {
    unsigned x=0,y=0;
    for (unsigned i=0;i<level;++i) {
        x=2*x+(id&1u); y=2*y+((id>>1)&1u); id>>=2;
    }
    const double n=double(1u<<level);
    return {x*width/n,y*height/n,width/n,height/n};
}
PanelRect mix(PanelRect a,PanelRect b,double t) {
    return {std::lerp(a.x,b.x,t),std::lerp(a.y,b.y,t),std::lerp(a.w,b.w,t),std::lerp(a.h,b.h,t)};
}

struct Label {std::uint32_t node; double start,duration,progress=-1;};
class Scene {
public:
    explicit Scene(unsigned scale):scale_(scale) {
        background_=svg(rect(0,0,1920,1080,"#090f17","none",0));
        composite_=dag_.createSvgX(background_);
        labels_.push_back(write("Tape",960,440,26,muted,.25,.72));

        expression_=labels_.size();
        labels_.push_back(write("$1011_2 + 1$",960,62,61,white,.20,1.22));
        for (unsigned i=0;i<programs_.size();++i) programs_[i]=generate(i);
        atlas_=dag_.createSvgX(svg(""));
        overlay_=dag_.createSvgX(svg(""));
        labels_.push_back(write("Read / Write Head",960,130,26,sky,1.3,.8));
        labels_.push_back(write("$delta(q,s) = (q',s',d)$",1354,458,39,white,.74,1.05));
        labels_.push_back(write("$1011_2 + 1 = 1100_2$",960,62,61,mint,done+.35,1.45));
        const std::array columns{"State", "Read", "Write", "Move", "Next"};
        for (unsigned i=0;i<columns.size();++i) labels_.push_back(write(columns[i],col(i),524,26,muted,1.15+i*.09,.68));
        for (unsigned i=0;i<rules.size();++i) {
            const auto& r=rules[i];
            const auto dir=r.direction>0?"R":r.direction<0?"L":"N";
            const std::array values{states[r.from],symbols[r.read],symbols[r.write],dir,states[r.to]};
            for (unsigned j=0;j<values.size();++j) {
                labels_.push_back(write(std::format("${}$",values[j]),col(j),rowY(i),32,j==2?gold:j==4?mint:white,1.72+.18*i,.55));
            }
        }
        for (unsigned i=0;i<glyphs_.size();++i) glyphs_[i]=typeset(std::format("${}$",symbols[i]),0,0,60,paperInk);
        for (unsigned i=0;i<stateGlyphs_.size();++i) stateGlyphs_[i]=typeset(std::format("${}$",states[i]),0,0,62,mint);
        const std::array phases{"Read","Write","Move","Halt"};
        for (unsigned i=0;i<phases_.size();++i) phases_[i]=typeset(phases[i],0,0,35,i==1?gold:i==3?mint:sky);
        labels_.push_back(write("State",492,535,26,muted,1.01,.7));
    }

    GpuImageHandle frame(GraphicsHub& hub,double t) {
        if (t<=expandAt) return intro(hub,t);
        if (t<randomAt) {
            const double p=smooth((t-expandAt)/(randomAt-expandAt));
            const auto base=intro(hub,expandAt);
            const auto expanded=renderAtlas(hub,t,0,0.0,false,p);
            return blend(hub,base,expanded,p);
        }
        unsigned level=0;
        while (level<splitAt.size() && t>=splitAt[level]+splitDuration) ++level;
        if (level<splitAt.size() && t>=splitAt[level]) {
            const double p=smooth((t-splitAt[level])/splitDuration);
            const auto base=renderAtlas(hub,t,level,p,false,1);
            const auto additions=renderAtlas(hub,t,level,p,true,1);
            return blend(hub,base,additions,smooth(p/.8));
        }
        return renderAtlas(hub,t,level,0,false,1);
    }

private:
    GpuImageHandle intro(GraphicsHub& hub,double t) {
        const bool finished=t>=done, running=t>=runStart && !finished;
        const auto index=running?static_cast<unsigned>((t-runStart)/stepTime):finished?7u:0u;
        const auto& step=steps[index];
        const auto& active=finished?step.after:step.before;
        const double local=running?t-runStart-stepTime*index:0.;
        const auto& rule=rules[step.rule];
        const double written=running?smooth((local-.63)/.34):0.;
        const double moved=running?smooth((local-1.12)/.62):0.;
        const double head=std::lerp(double(active.head),double(step.after.head),moved);
        const double showHead=smooth((t-1.25)/.65);
        const double showRules=smooth((t-1.25)/.65);
        const double hit=running?smooth(local/.22)*(1-smooth((local-1.91)/.19)):0.;
        const double tapeAlpha=smooth((t-.15)/.58);
        const double read=running?smooth(local/.18)*(1-smooth((local-.43)/.16)):0.;
        const double press=running?smooth((local-.55)/.18)*(1-smooth((local-.94)/.18)):0.;
        std::string shapes=tapeBed(tapeAlpha,0,150)+ellipsis(27,354,tapeAlpha)+ellipsis(1893,354,tapeAlpha);
        for (unsigned i=1;i<active.tape.size();++i) {
            const double x=cellX(i)-75;
            shapes+=line(x,315,x,393,paperMark,1.6,tapeAlpha*.56);
        }
        shapes+=rect(cellX(head)-69,312,138,83,"none",paperMark,2,showHead);
        shapes+=carriage(cellX(head),std::max(read*.7,press),press>.5?gold:sky,showHead);
        shapes+=rect(287,575,410,356,"#0f1b28","#30485d",2,showRules);
        for (unsigned i=0;i<rules.size();++i) shapes+=line(980,rowY(i)+47,1745,rowY(i)+47,"#263b4e",1.3,showRules);
        shapes+=rect(980,rowY(step.rule)-8,765,57,"#183c48",mint,1.8,hit*.88);
        if (running) {
            const double pulse=smooth((local-.61)/.18)*(1-smooth((local-1.04)/.14));
            shapes+=rect(cellX(active.head)-62,315,124,78,"#e6aa54","#8c5027",2,pulse*.72);
        }
        auto doc=background_;
        auto& root=doc.root.asGroup();
        root.children.push_back(svg(shapes).root);
        for (unsigned i=0;i<active.tape.size();++i) {
            const auto a=smooth((t-.42-.055*i)/.5);
            if (running && int(i)==active.head && rule.read!=rule.write) {
                place(root,glyphs_[rule.read],cellX(i),322,a*(1-written));
                place(root,glyphs_[rule.write],cellX(i),322,a*written);
            } else place(root,glyphs_[active.tape[i]],cellX(i),322,a*(active.tape[i]==Blank?.56:1.));
        }
        if (running && rule.to!=active.state) {
            const double change=smooth((local-1.68)/.27);
            place(root,stateGlyphs_[active.state],492,624,showRules*(1-change));
            place(root,stateGlyphs_[rule.to],492,624,showRules*change);
        } else place(root,stateGlyphs_[active.state],492,624,showRules);
        if (running) {
            place(root,phases_[0],492,778,smooth(local/.14)*(1-smooth((local-.47)/.16)));
            place(root,phases_[1],492,778,smooth((local-.61)/.16)*(1-smooth((local-1.02)/.13)));
            if (rule.direction) place(root,phases_[2],492,778,smooth((local-1.1)/.15)*(1-smooth((local-1.85)/.25)));
        }
        if (finished) place(root,phases_[3],492,778,smooth((t-done)/.45));
        for (auto& l:labels_) {
            const auto p=smooth((t-l.start)/l.duration);
            if (p!=l.progress) {dag_.modifySvgXWrite({.nodeId=l.node,.progress=p}); l.progress=p;}
        }
        dag_.evaluate();
        for (unsigned i=0;i<labels_.size();++i) {
            const auto& l=labels_[i];
            if (l.progress<=0) continue;
            auto n=dag_.svgx(l.node).root;
            if (i==expression_) n.asGroup().opacity*=1-smooth((t-done)/.32);
            root.children.push_back(std::move(n));
        }
        doc.width*=scale_; doc.height*=scale_;
        root.transform.sx*=scale_; root.transform.sy*=scale_;
        dag_.modifySvgX(composite_,std::move(doc));
        return hub.cmdDraw({.width=1920*scale_,.height=1080*scale_,.dag=&dag_,.items={{.nodeId=composite_}}});
    }
private:
    static std::string ellipsis(double x,double y,double alpha=1) {
        std::string d;
        for (int i=-1;i<=1;++i) d+=std::format("<circle cx='{}' cy='{}' r='2.8' fill='{}' opacity='{}'/>",x+i*10,y,muted,alpha);
        return d;
    }
    SvgXNode panel(unsigned id,double t,PanelRect r,double expansion) const {
        const auto& p=programs_[id];
        const double tick=std::max(0.,(t-p.birth)/p.period);
        const unsigned index=std::min(static_cast<unsigned>(tick),static_cast<unsigned>(p.steps.size()-2));
        const double u=tick-index;
        const double moving=smooth((u-.48)/.46), writing=smooth((u-.17)/.28);
        const auto& s=p.steps[index];
        const auto& next=p.steps[index+1];
        const auto& rule=p.rules[s.state*3+s.read];
        const int oldCenter=s.head-std::clamp(s.head,-8,8), newCenter=next.head-std::clamp(next.head,-8,8);
        const double center=std::lerp(double(oldCenter),double(newCenter),moving);
        const double step=std::lerp(150.,69.,expansion);
        const double head=960+(std::lerp(double(s.head),double(next.head),moving)-center)*step;
        const auto color=palette[s.state];
        const double readX=798+s.read*323;
        const double row=ruleY(s.state);
        const double contact=smooth(u/.13)*(1-smooth((u-.38)/.1));
        const bool live=t>=p.birth;
        std::string dynamic=rect(7,7,1906,1066,"#090f17","#40596b",4)
            +tapeBed(1,center*step,step)+ellipsis(27,354)+ellipsis(1893,354)
            +rect(164,520,340,412,"#0f1b28","#30485d",2)
            +rect(630,450,1145,552,"#0d1824","#30485d",2)
            +rect(readX-24,row-5,245,51,"#233b49",color,3,live?1.:0.);
        std::string marks, bits, blanks, oldBit, newBit, stateGlyph;
        for (unsigned i=0;i<s.cells.size();++i) {
            const int address=oldCenter-12+int(i);
            const double x=960+(address-center)*step;
            const double edge=x-step/2;
            if (edge>145 && edge<1775) marks+=std::format("M{:.2f} 315V393",edge);
            if (x<146 || x>1774) continue;
            if (live && address==s.head && rule.write!=s.read) {
                glyph(oldBit,tapeGlyph(s.read),x-10,334,10);
                glyph(newBit,tapeGlyph(rule.write),x-10,334,10);
            } else glyph(s.cells[i]==Blank?blanks:bits,tapeGlyph(s.cells[i]),x-10,334,10);
        }
        dynamic+=inkPath(marks,paperMark,2,.58);
        if (contact>0 && live) {
            dynamic+=rect(head-step/2+5,313,step-10,82,"#e6aa54","#8c5027",2,contact*.55);
        }
        dynamic+=carriage(head,live?contact:0.,contact>.66?gold:sky,1);
        dynamic+=inkPath(bits,paperInk,6)+inkPath(blanks,paperMark,4,.73);
        if (!oldBit.empty()) dynamic+=inkPath(oldBit,paperInk,6,1-writing)+inkPath(newBit,"#8c5027",6,writing);
        glyph(stateGlyph,s.state,296,605,37);
        dynamic+=inkPath(stateGlyph,color,11);
        for (unsigned i=0;i<stateCount;++i)
            dynamic+=circle(204+i*37,825,8,i==s.state?color:"#30485d","none",0);
        dynamic+=line(204,870,464,870,"#30485d",3)+line(204,870,204+260*std::clamp(u,0.,1.),870,color,4);
        SvgXNode wrapper{};
        wrapper.payload=SvgXGroup{};
        auto& group=wrapper.asGroup();
        group.transform={.sx=r.w/width,.sy=r.h/height,.tx=r.x,.ty=r.y};
        group.children.push_back(svg(dynamic).root);
        group.children.push_back(p.table.root);
        return wrapper;
    }
    GpuImageHandle blend(GraphicsHub& hub,GpuImageHandle base,GpuImageHandle above,double p) const {
        return hub.cmdBlendImages(base,{{.image=above,.opacity=static_cast<float>(p)}},1920*scale_,1080*scale_);
    }
    GpuImageHandle renderAtlas(GraphicsHub& hub,double t,unsigned level,double p,bool additions,double expansion) {
        auto doc=additions?svg(""):background_;
        auto& root=doc.root.asGroup();
        const unsigned count=1u<<(level*2);
        for (unsigned i=0;i<count;++i) {
            const auto parent=position(i,level);
            if (additions) {
                for (unsigned j=1;j<4;++j) {
                    const auto id=i+j*count;
                    const auto dest=position(id,level+1);
                    const PanelRect spawn{dest.x+dest.w/2,dest.y+dest.h/2,0,0};
                    const double progress=smooth((p-.09*j)/(1-.09*j));
                    if (progress>0) root.children.push_back(panel(id,t,mix(spawn,dest,progress),1));
                }
            } else {
                const auto r=p>0?mix(parent,position(i,level+1),p):parent;
                root.children.push_back(panel(i,t,r,expansion));
            }
        }
        doc.width*=scale_; doc.height*=scale_;
        root.transform.sx*=scale_; root.transform.sy*=scale_;
        const auto node=additions?overlay_:atlas_;
        dag_.modifySvgX(node,std::move(doc));
        return hub.cmdDraw({.width=1920*scale_,.height=1080*scale_,.dag=&dag_,.items={{.nodeId=node}},.clearColor={0,0,0,0}});
    }
    static constexpr double col(unsigned i) {return 1058+151*i;}
    static SvgXDocument typeset(std::string_view text,double x,double y,int size,std::string_view color) {
        const auto src=std::format("#set page(width:1920pt,height:1080pt,margin:0pt,fill:none)\n"
            "#set text(size:{}pt,fill:rgb(\"{}\"))\n#place(top + center,dx:{}pt,dy:{}pt)[{}]",size,color,x-960,y,text);
        return createSVGXFromTypstString({.typstUtf8=src,.targetCanvasRect={.maxX=1920,.maxY=1080}});
    }
    static void place(SvgXGroup& parent,const SvgXDocument& doc,double x,double y,double alpha) {
        if (alpha<=0) return;
        SvgXNode wrapper{};
        wrapper.payload=SvgXGroup{};
        auto& group=wrapper.asGroup();
        group.transform.tx=x; group.transform.ty=y; group.opacity=alpha;
        group.children.push_back(doc.root);
        parent.children.push_back(std::move(wrapper));
    }
    Label write(std::string_view text,double x,double y,int size,std::string_view color,double start,double duration) {
        const auto src=dag_.createSvgX(typeset(text,x,y,size,color));
        const auto node=dag_.createSvgXWrite({.svgxNodeId=src,.config={.strokeRatio=.76,.fillStartRatio=.55,
            .order=SvgXWriteOrder::Staggered,.lagRatio=.38,.strokeEasing=SvgXWriteEasing::Linear,.synthesizedStrokeWidth=1.25}});
        return {node,start,duration};
    }
    unsigned scale_;
    GeoArtDag dag_;
    SvgXDocument background_;
    std::uint32_t composite_{}, atlas_{}, overlay_{};
    std::size_t expression_{};
    std::array<Program,panelCount> programs_;
    std::array<SvgXDocument,3> glyphs_,stateGlyphs_;
    std::array<SvgXDocument,4> phases_;
    std::vector<Label> labels_;
};
} // namespace

int main(int argc,char** argv) try {
    if (argc<2 || argc>3) throw std::invalid_argument("usage: stucanvas_turing_machine_video OUTPUT [PREVIEW_SECONDS]");
    const bool preview=argc==3;
    const double t=preview?std::stod(argv[2]):0.;
    if (!std::isfinite(t) || t<0 || t>=double(frames)/fps) throw std::invalid_argument("Preview time outside clip");
    GraphicsHub hub({.enableValidation=false});
    Scene scene(preview?1u:4u);
    if (preview) {hub.exportPng(scene.frame(hub,t),argv[1]); hub.submitAndReclaim(); return 0;}
    const auto encoder=hub.createVideoEncoder({.outputPath=argv[1],.width=7680,.height=4320,
        .fps=fps,.bitrate=65000000,.gopSize=fps,.codec=VideoCodecKind::HEVC});
    for (unsigned i=0;i<frames;++i) {
        hub.cmdEncodeVideoFrame(encoder,scene.frame(hub,double(i)/fps),i);
        hub.submitAndReclaim();
        if (i%fps==0) std::cerr<<"Frame "<<i<<" / "<<frames<<'\n';
    }
    return 0;
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n'; return 1;
}
