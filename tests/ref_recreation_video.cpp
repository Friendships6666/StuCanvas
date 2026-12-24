import std;
import stucanvas;

namespace {

using namespace stucanvas::modeling;
using namespace stucanvas::graphics;
using namespace stucanvas::svgx;

constexpr std::uint32_t kWidth = 1920;
constexpr std::uint32_t kHeight = 1080;
constexpr std::uint32_t kFps = 30;
constexpr std::uint64_t kTotalFrames = 2100; // 70s (3:50 -> 5:00)

constexpr float kWorldW = 3600.0f;
constexpr float kWorldH = 2400.0f;

double clamp01(double v) { return std::clamp(v, 0.0, 1.0); }

double easeInOutCubic(double t) {
    const double x = clamp01(t);
    return (x < 0.5) ? (4.0 * x * x * x) : (1.0 - std::pow(-2.0 * x + 2.0, 3.0) * 0.5);
}

// Damped spring overshoot for snappy pop-ins
double springPop(double t) {
    const double x = clamp01(t);
    if (x <= 0.0) return 0.0;
    if (x >= 1.0) return 1.0;
    const double decay = std::exp(-7.5 * x);
    return 1.0 - decay * std::cos(10.5 * x);
}

struct Vec2 {
    float x{0.0f};
    float y{0.0f};
};

// Exact mirror of BlendLayer's perspective projection in stucanvas.graphics.cpp
Vec2 projectWorldToScreen(float wx,
                          float wy,
                          float camWorldX,
                          float camWorldY,
                          float camZoom,
                          float pitchRad) {
    const float dispW = kWorldW * camZoom;
    const float dispH = kWorldH * camZoom;
    const float u = wx / kWorldW;
    const float v = wy / kWorldH;
    const float ax = camWorldX / kWorldW;
    const float ay = camWorldY / kWorldH;
    const float lx = (u - ax) * dispW;
    const float ly = (v - ay) * dispH;
    const float cosP = std::cos(pitchRad);
    const float sinP = std::sin(pitchRad);
    const float y2 = ly * cosP;
    const float z2 = ly * sinP;
    const float invF = 1.0f / 1150.0f;
    const float w = std::max(0.15f, 1.0f + z2 * invF);
    const float pivotX = static_cast<float>(kWidth) * 0.5f;
    const float pivotY = static_cast<float>(kHeight) * 0.52f;
    return {pivotX + lx / w, pivotY + y2 / w};
}

float perspectiveScaleAt(float wy, float camWorldY, float camZoom, float pitchRad) {
    const float ly = (wy - camWorldY) * camZoom;
    const float z2 = ly * std::sin(pitchRad);
    const float w = std::max(0.25f, 1.0f + z2 / 1150.0f);
    return camZoom / w;
}

GpuImageHandle renderTypst(GraphicsHub& hub,
                           GeoArtDag& dag,
                           const std::string& src,
                           std::uint32_t w,
                           std::uint32_t h) {
    SvgXDocument doc = createSVGXFromTypst({
        .typstSourceOrPath = src,
        .targetCanvasRect = {.maxX = static_cast<double>(w), .maxY = static_cast<double>(h)},
    });
    doc.width = static_cast<double>(w);
    doc.height = static_cast<double>(h);
    const std::uint32_t node = dag.createSvgX(std::move(doc));
    return hub.cmdDraw(DrawRequest{.width = w, .height = h, .dag = &dag, .items = {{.nodeId = node}}});
}

GpuImageHandle renderSvg(GraphicsHub& hub,
                         GeoArtDag& dag,
                         const std::string& svgXml,
                         std::uint32_t w,
                         std::uint32_t h) {
    SvgXDocument doc = parseSvgX(svgXml);
    const std::uint32_t node = dag.createSvgX(std::move(doc));
    return hub.cmdDraw(DrawRequest{.width = w, .height = h, .dag = &dag, .items = {{.nodeId = node}}});
}

// 3600x2400 shared paper world (grid + ZONE 05 frame + bottom comparison + PART 02 timeline)
std::string makeWorldGroundTypst() {
    std::ostringstream o;
    o << "#set page(width: 3600pt, height: 2400pt, margin: 0pt, fill: rgb(\"#f4f5f2\"))\n"
      << "#set text(font: (\"HarmonyOS Sans SC\", \"Noto Sans CJK SC\"), fill: rgb(\"#14181f\"))\n";

    // Subtle graph paper grid
    for (int x = 0; x <= 3600; x += 90) {
        o << "#place(top + left, dx: " << x << "pt, dy: 0pt)[#line(length: 2400pt, angle: 90deg, stroke: 1pt + rgb(\"#e3e6e0\"))]\n";
    }
    for (int y = 0; y <= 2400; y += 90) {
        o << "#place(top + left, dx: 0pt, dy: " << y << "pt)[#line(length: 3600pt, stroke: 1pt + rgb(\"#e3e6e0\"))]\n";
    }

    // Main ZONE 05 card: x=1060..2740 (w=1680), y=360..1460 (h=1100)
    o << "#place(top + left, dx: 1060pt, dy: 360pt)[\n"
      << "  #rect(width: 1680pt, height: 1100pt, radius: 26pt, fill: rgb(\"#fafbf9\"), stroke: 3.5pt + rgb(\"#14181f\"))[]\n"
      << "]\n";

    // 4 dashed model slots inside ZONE 05 (y=410..790, w=360, h=380)
    const int slotX[4] = {1110, 1520, 1930, 2340};
    const char* slotStroke[4] = {"#10b981", "#64748b", "#64748b", "#ef4444"};
    const char* slotTitles[4] = {
        "T0 · Claude 小姐",
        "T1 · Gemini 4 Neon",
        "T2 · 国产阵营",
        "T3 · GPT 6.2 Astra"
    };
    for (int i = 0; i < 4; ++i) {
        o << "#place(top + left, dx: " << slotX[i] << "pt, dy: 410pt)[\n"
          << "  #rect(width: 360pt, height: 380pt, radius: 18pt, fill: rgb(\"#ffffff\"), stroke: (paint: rgb(\""
          << slotStroke[i] << "\"), thickness: 2pt, dash: \"dashed\"))[]\n"
          << "]\n"
          << "#place(top + left, dx: " << slotX[i] << "pt, dy: 600pt)[\n"
          << "  #box(width: 360pt)[#align(center)[#text(size: 23pt, weight: \"bold\", fill: rgb(\""
          << (i == 0 ? "#0f766e" : "#111827") << "\"))[" << slotTitles[i] << "]]]\n"
          << "]\n";
    }

    // ZONE 05 tag bar
    o << "#place(top + left, dx: 1110pt, dy: 822pt)[\n"
      << "  #grid(columns: (auto, auto), gutter: 14pt, align: horizon,\n"
      << "    rect(inset: (x: 12pt, y: 5pt), radius: 6pt, stroke: 1.5pt + rgb(\"#14181f\"), fill: rgb(\"#ffffff\"))[\n"
      << "      #text(size: 14pt, weight: \"bold\")[ZONE 05]\n"
      << "    ],\n"
      << "    text(size: 16pt, fill: rgb(\"#475569\"))[模型阵营逐一介绍 · T0 -> T3 主峰阅兵]\n"
      << "  )\n"
      << "]\n";

    // Divider dashed line + bottom 2-column prompt comparison
    o << "#place(top + left, dx: 1110pt, dy: 895pt)[#line(length: 1580pt, stroke: (paint: rgb(\"#cbd5e1\"), thickness: 2pt, dash: \"dashed\"))]\n"
      << "#place(top + left, dx: 1898pt, dy: 895pt)[#line(length: 510pt, angle: 90deg, stroke: (paint: rgb(\"#cbd5e1\"), thickness: 2pt, dash: \"dashed\"))]\n"
      << "#place(top + left, dx: 1290pt, dy: 935pt)[#text(size: 28pt, weight: \"bold\", fill: rgb(\"#dc2626\"))[× 繁琐精确的参数提示词]]\n"
      << "#place(top + left, dx: 1210pt, dy: 1015pt)[\n"
      << "  #rect(width: 480pt, height: 220pt, radius: 14pt, fill: rgb(\"#ffffff\"), stroke: 2pt + rgb(\"#334155\"), inset: 22pt)[\n"
      << "    #text(size: 14pt, weight: \"bold\", fill: rgb(\"#dc2626\"))[× EXACT_CURVE_PROMPT.md]\\ \n"
      << "    #v(6pt)\n"
      << "    #text(size: 13pt, fill: rgb(\"#334155\"))[\"我要 100 100 的速度曲线，cubic-bezier(1,0,0,1)，起始延迟 0.14s，X 轴从 -120px 位移至 400px，总时长 0.48s，第 22 帧叠加 0.04s 阻尼过冲，字重 900...\"]\n"
      << "    #v(14pt)\n"
      << "    #rect(width: 100%, height: 48pt, radius: 10pt, stroke: 2pt + rgb(\"#dc2626\"), fill: rgb(\"#fef2f2\"))[\n"
      << "      #align(center + horizon)[#text(size: 20pt, weight: \"bold\", fill: rgb(\"#dc2626\"))[× 太繁琐 · 费心！]]\n"
      << "    ]\n"
      << "  ]\n"
      << "]\n"
      << "#place(top + left, dx: 2040pt, dy: 935pt)[#text(size: 28pt, weight: \"bold\", fill: rgb(\"#059669\"))[✓ 一句简短提示词]]\n"
      << "#place(top + left, dx: 2020pt, dy: 1010pt)[\n"
      << "  #rect(width: 520pt, height: 110pt, radius: 14pt, fill: rgb(\"#ffffff\"), stroke: 2.5pt + rgb(\"#14181f\"), inset: 18pt)[\n"
      << "    #text(size: 12pt, weight: \"bold\", fill: rgb(\"#059669\"))[PROMPT · ONE SENTENCE]\\ \n"
      << "    #v(4pt)\n"
      << "    #text(size: 21pt, weight: \"bold\", fill: rgb(\"#111827\"))[\"我想要这个动画更具力量感！\"]\n"
      << "  ]\n"
      << "]\n"
      << "#place(top + left, dx: 2020pt, dy: 1150pt)[\n"
      << "  #rect(width: 520pt, height: 185pt, radius: 14pt, fill: rgb(\"#ffffff\"), stroke: 2pt + rgb(\"#14181f\"), inset: 16pt)[\n"
      << "    #text(size: 13pt, weight: \"bold\", fill: rgb(\"#059669\"))[C100_100 · KINETIC CURVE · LIVE OUTPUT]\\ \n"
      << "    #v(10pt)\n"
      << "    #rect(width: 100%, height: 110pt, radius: 10pt, fill: rgb(\"#ecfdf5\"), stroke: 1.5pt + rgb(\"#10b981\"))[\n"
      << "      #align(center + horizon)[#text(size: 18pt, weight: \"bold\", fill: rgb(\"#059669\"))[自动匹配冲量与利落制动曲线]]\n"
      << "    ]\n"
      << "  ]\n"
      << "]\n";

    // Bottom formula pill & green PART 02 timeline (y=1720)
    o << "#place(top + left, dx: 1560pt, dy: 1520pt)[\n"
      << "  #rect(width: 680pt, height: 76pt, radius: 16pt, fill: rgb(\"#ffffff\"), stroke: 2.5pt + rgb(\"#14181f\"))[\n"
      << "    #align(center + horizon)[#text(size: 24pt, weight: \"bold\")[审美能力 ≠ 代码能力]]\n"
      << "  ]\n"
      << "]\n"
      << "#place(top + left, dx: 200pt, dy: 1840pt)[#line(length: 3200pt, stroke: 5pt + rgb(\"#10b981\"))]\n"
      << "#place(top + left, dx: 2780pt, dy: 1785pt)[#text(size: 22pt, weight: \"bold\", fill: rgb(\"#64748b\"))[PART 02]]\n"
      << "#place(top + left, dx: 2816pt, dy: 1833pt)[#circle(radius: 7pt, fill: rgb(\"#14181f\"))]\n"
      << "#place(top + left, dx: 2823pt, dy: 1840pt)[#line(length: 80pt, angle: 90deg, stroke: 3pt + rgb(\"#14181f\"))]\n";

    return o.str();
}

// Standee card with pure BLACK image placeholder as requested
GpuImageHandle makeStandeeCard(GraphicsHub& hub,
                               GeoArtDag& dag,
                               const std::string& tierTag,
                               const std::string& label,
                               const std::string& accentHex,
                               int w = 310,
                               int h = 390) {
    std::ostringstream o;
    o << "#set page(width: " << w << "pt, height: " << h << "pt, margin: 0pt, fill: none)\n"
      << "#set text(font: (\"HarmonyOS Sans SC\", \"Noto Sans CJK SC\"), fill: rgb(\"#111827\"))\n"
      // Pure BLACK artwork frame (resource image replaced by solid black)
      << "#place(top + center, dy: 6pt)[\n"
      << "  #rect(width: " << (w - 44) << "pt, height: " << (h - 86)
      << "pt, radius: 16pt, fill: rgb(\"#000000\"), stroke: 3.5pt + rgb(\"#111827\"))[]\n"
      << "]\n"
      // White 3D standee base
      << "#place(bottom + center, dy: -6pt)[\n"
      << "  #rect(width: " << (w - 16) << "pt, height: 62pt, radius: 14pt, fill: rgb(\"#ffffff\"), stroke: 2.5pt + rgb(\"#1f2937\"))[\n"
      << "    #align(center + horizon)[\n"
      << "      #grid(columns: (auto, auto), gutter: 8pt, align: horizon,\n"
      << "        rect(inset: (x: 8pt, y: 3pt), radius: 5pt, fill: rgb(\"" << accentHex << "\"))[\n"
      << "          #text(size: 11pt, weight: \"bold\", fill: rgb(\"#ffffff\"))[" << tierTag << "]\n"
      << "        ],\n"
      << "        text(size: 14pt, weight: \"bold\", fill: rgb(\"#111827\"))[" << label << "]\n"
      << "      )\n"
      << "    ]\n"
      << "  ]\n"
      << "]\n";
    return renderTypst(hub, dag, o.str(), static_cast<std::uint32_t>(w), static_cast<std::uint32_t>(h));
}

// Dario Amodei flank card with 3 solid BLACK resource image placeholders
GpuImageHandle makeDarioCard(GraphicsHub& hub, GeoArtDag& dag, bool withBannedStamp) {
    std::ostringstream o;
    o << "#set page(width: 560pt, height: 430pt, margin: 18pt, fill: rgb(\"#ffffff\"))\n"
      << "#set text(font: (\"HarmonyOS Sans SC\", \"Noto Sans CJK SC\"), fill: rgb(\"#111827\"))\n"
      << "#text(size: 20pt, weight: \"bold\", fill: rgb(\"#dc2626\"))[⚠ Claude 她爹 · Dario Amodei]\n"
      << "#v(10pt)\n"
      << "#grid(columns: (1fr, 1fr), gutter: 12pt,\n"
      // Top-left & top-right pure BLACK image placeholders
      << "  rect(width: 100%, height: 120pt, radius: 10pt, fill: rgb(\"#000000\"), stroke: 2pt + rgb(\"#111827\"))[],\n"
      << "  rect(width: 100%, height: 120pt, radius: 10pt, fill: rgb(\"#000000\"), stroke: 2pt + rgb(\"#111827\"))[]\n"
      << ")\n"
      << "#v(10pt)\n"
      << "#grid(columns: (155pt, 1fr), gutter: 12pt,\n"
      // Bottom-left pure BLACK image placeholder
      << "  rect(width: 155pt, height: 145pt, radius: 10pt, fill: rgb(\"#000000\"), stroke: 2pt + rgb(\"#111827\"))[],\n"
      << "  rect(width: 100%, height: 145pt, radius: 10pt, stroke: 1.5pt + rgb(\"#334155\"), inset: 10pt)[\n"
      << "    #text(size: 11pt, weight: \"bold\", fill: rgb(\"#dc2626\"))[HIGH RISK 清单]\\ \n"
      << "    #v(4pt)\n"
      << "    #text(size: 12pt)[• 优秀的资本主义战士]\\ \n"
      << "    #text(size: 12pt)[• 久经考验的白人至上主义者]\\ \n"
      << "    #text(size: 12pt)[• 走到排华前列的排头兵]\\ \n"
      << "    #text(size: 12pt)[• 贯彻 MAGA 精神科技红脖子]\n"
      << "  ]\n"
      << ")\n"
      << "#v(10pt)\n"
      << "#text(size: 12pt, weight: \"bold\", fill: rgb(\"#dc2626\"))[DARIO FLANK]  "
      << "#text(size: 12pt, fill: rgb(\"#64748b\"))[她爹梗图侧翼 · 虚线直连 CLAUDE 小姐]\n";
    if (withBannedStamp) {
        o << "#place(bottom + right, dx: -18pt, dy: -46pt)[\n"
          << "  #rotate(-5deg, rect(inset: (x: 16pt, y: 7pt), radius: 8pt, fill: rgb(\"#ffffffeb\"), stroke: 3pt + rgb(\"#dc2626\"))[\n"
          << "    #text(size: 16pt, weight: \"bold\", fill: rgb(\"#dc2626\"))[BANNED · 别被逮到！]\n"
          << "  ])\n"
          << "]\n";
    }
    return renderTypst(hub, dag, o.str(), 560, 430);
}

GpuImageHandle makePillBadge(GraphicsHub& hub,
                             GeoArtDag& dag,
                             const std::string& textStr,
                             const std::string& fgHex,
                             const std::string& bgHex,
                             int w = 290,
                             int h = 44) {
    std::ostringstream o;
    o << "#set page(width: " << w << "pt, height: " << h << "pt, margin: 0pt, fill: none)\n"
      << "#set text(font: (\"HarmonyOS Sans SC\", \"Noto Sans CJK SC\"))\n"
      << "#rect(width: 100%, height: 100%, radius: 999pt, fill: rgb(\"" << bgHex << "\"), stroke: 2pt + rgb(\"" << fgHex << "\"))[\n"
      << "  #align(center + horizon)[#text(size: 14pt, weight: \"bold\", fill: rgb(\"" << fgHex << "\"))[" << textStr << "]]\n"
      << "]\n";
    return renderTypst(hub, dag, o.str(), static_cast<std::uint32_t>(w), static_cast<std::uint32_t>(h));
}

// 2.5D Isometric-style rounded metric block drawn purely with Skia SvgX + Typst label
GpuImageHandle makeMetricCube(GraphicsHub& hub,
                              GeoArtDag& dag,
                              const std::string& topNum,
                              const std::string& subText,
                              const std::string& topCol,
                              const std::string& sideCol,
                              const std::string& textCol) {
    // 140x130 2.5D rounded cube SVG
    std::ostringstream svg;
    svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"140\" height=\"130\" viewBox=\"0 0 140 130\">\n"
        << "<rect x=\"14\" y=\"36\" width=\"112\" height=\"82\" rx=\"18\" fill=\"" << sideCol << "\" stroke=\"#111827\" stroke-width=\"2.5\"/>\n"
        << "<rect x=\"14\" y=\"12\" width=\"112\" height=\"66\" rx=\"18\" fill=\"" << topCol << "\" stroke=\"#111827\" stroke-width=\"2.5\"/>\n"
        << "</svg>";
    const GpuImageHandle cubeBg = renderSvg(hub, dag, svg.str(), 140, 130);

    std::ostringstream typ;
    typ << "#set page(width: 140pt, height: 130pt, margin: 0pt, fill: none)\n"
        << "#set text(font: (\"HarmonyOS Sans SC\", \"Noto Sans CJK SC\"), fill: rgb(\"" << textCol << "\"))\n"
        << "#place(top + left, dx: 14pt, dy: 12pt)[\n"
        << "  #box(width: 112pt, height: 66pt)[#align(center + horizon)[\n"
        << "    #text(size: 18pt, weight: \"bold\")[" << topNum << "]\\ \n"
        << "    #text(size: 13pt, weight: \"medium\")[" << subText << "]\n"
        << "  ]]\n"
        << "]\n";
    const GpuImageHandle txt = renderTypst(hub, dag, typ.str(), 140, 130);
    return hub.cmdBlendImages(cubeBg, {BlendLayer{.image = txt, .destTopLeftX = 0.0f, .destTopLeftY = 0.0f, .opacity = 1.0f}}, 140, 130);
}

GpuImageHandle makePart02Card(GraphicsHub& hub, GeoArtDag& dag) {
    std::ostringstream o;
    o << "#set page(width: 480pt, height: 240pt, margin: 0pt, fill: none)\n"
      << "#set text(font: (\"HarmonyOS Sans SC\", \"Noto Sans CJK SC\"), fill: rgb(\"#111827\"))\n"
      << "#place(top + left, dx: 16pt, dy: 24pt)[\n"
      << "  #rect(width: 448pt, height: 204pt, radius: 18pt, fill: rgb(\"#ffffff\"), stroke: 3pt + rgb(\"#111827\"))[]\n"
      << "]\n"
      << "#place(top + left, dx: 26pt, dy: 8pt)[\n"
      << "  #rect(width: 428pt, height: 190pt, radius: 16pt, fill: rgb(\"#ffffff\"), stroke: 3pt + rgb(\"#111827\"), inset: 24pt)[\n"
      << "    #grid(columns: (1fr, auto), align: horizon,\n"
      << "      text(size: 15pt, fill: rgb(\"#64748b\"), weight: \"bold\")[AESTHETICS · 打破平均化],\n"
      << "      rect(inset: (x: 12pt, y: 4pt), radius: 999pt, stroke: 2pt + rgb(\"#10b981\"))[\n"
      << "        #text(size: 14pt, weight: \"bold\", fill: rgb(\"#059669\"))[02]\n"
      << "      ]\n"
      << "    )\n"
      << "    #v(14pt)\n"
      << "    #text(size: 40pt, weight: \"bold\")[你的审美]\n"
      << "    #v(26pt)\n"
      << "    #line(length: 100%, stroke: 4pt + rgb(\"#10b981\"))\n"
      << "  ]\n"
      << "]\n";
    return renderTypst(hub, dag, o.str(), 480, 240);
}

GpuImageHandle makeSubtitleBar(GraphicsHub& hub, GeoArtDag& dag, const std::string& text) {
    std::ostringstream o;
    o << "#set page(width: 1100pt, height: 74pt, margin: 0pt, fill: none)\n"
      << "#set text(font: (\"HarmonyOS Sans SC\", \"Noto Sans CJK SC\"))\n"
      << "#align(center + horizon)[\n"
      << "  #box(inset: (x: 22pt, y: 10pt), radius: 10pt, fill: rgb(\"#090b10e6\"))[\n"
      << "    #text(size: 27pt, weight: \"bold\", fill: rgb(\"#ffffff\"))[" << text << "]\n"
      << "  ]\n"
      << "]\n";
    return renderTypst(hub, dag, o.str(), 1100, 74);
}

struct SubtitleCue {
    double startSec;
    double endSec;
    std::string text;
};

struct CamState {
    float x;
    float y;
    float zoom;
    float pitch;
};

CamState evalCamera(double t) {
    // 0..2s: T0 centered; 2..14.5s: pan slightly left to reveal Dario;
    // 14.5..16s: whip to T1; 16..35s: settle on T1; 35..36.5s: move to T2;
    // 49..50.5s: move to T3; 60..61.8s: whip zoom-out to overview;
    // 66.5..68.8s: swoop down-right to PART 02 timeline
    const CamState kT0{1320.0f, 590.0f, 1.48f, -0.38f};
    const CamState kDario{1100.0f, 610.0f, 1.32f, -0.38f};
    const CamState kT1{1680.0f, 600.0f, 1.42f, -0.38f};
    const CamState kT2{2090.0f, 600.0f, 1.42f, -0.38f};
    const CamState kT3{2490.0f, 600.0f, 1.42f, -0.38f};
    const CamState kOverview{1750.0f, 780.0f, 0.88f, -0.40f};
    const CamState kPart02{2820.0f, 1810.0f, 1.38f, -0.42f};

    auto lerpCam = [](const CamState& a, const CamState& b, double u) -> CamState {
        const float f = static_cast<float>(easeInOutCubic(u));
        return {
            a.x + (b.x - a.x) * f,
            a.y + (b.y - a.y) * f,
            a.zoom + (b.zoom - a.zoom) * f,
            a.pitch + (b.pitch - a.pitch) * f,
        };
    };

    if (t < 2.2) return kT0;
    if (t < 3.6) return lerpCam(kT0, kDario, (t - 2.2) / 1.4);
    if (t < 14.5) return kDario;
    if (t < 16.0) return lerpCam(kDario, kT1, (t - 14.5) / 1.5);
    if (t < 35.0) return kT1;
    if (t < 36.5) return lerpCam(kT1, kT2, (t - 35.0) / 1.5);
    if (t < 49.0) return kT2;
    if (t < 50.5) return lerpCam(kT2, kT3, (t - 49.0) / 1.5);
    if (t < 60.2) return kT3;
    if (t < 61.8) return lerpCam(kT3, kOverview, (t - 60.2) / 1.6);
    if (t < 66.5) return kOverview;
    if (t < 68.5) return lerpCam(kOverview, kPart02, (t - 66.5) / 2.0);
    return kPart02;
}

} // namespace

int main(int argc, char** argv) {
    const std::string outPath = (argc > 1) ? argv[1] : "exports/ref_recreation_350_500.mp4";
    std::filesystem::create_directories(std::filesystem::path(outPath).parent_path());

    GraphicsHub hub{};
    GeoArtDag dag;

    // Pre-render all static world & standee assets (resource images replaced by pure black)
    const GpuImageHandle worldGround = renderTypst(hub, dag, makeWorldGroundTypst(), 3600, 2400);
    const GpuImageHandle vignette = renderSvg(
        hub,
        dag,
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"1920\" height=\"1080\" viewBox=\"0 0 1920 1080\">"
        "<defs><radialGradient id=\"v\" cx=\"50%\" cy=\"52%\" r=\"68%\">"
        "<stop offset=\"55%\" stop-color=\"#000000\" stop-opacity=\"0\"/>"
        "<stop offset=\"100%\" stop-color=\"#000000\" stop-opacity=\"0.16\"/>"
        "</radialGradient></defs><rect width=\"1920\" height=\"1080\" fill=\"url(#v)\"/></svg>",
        kWidth,
        kHeight);

    const GpuImageHandle standeeClaude = makeStandeeCard(hub, dag, "T0", "CLAUDE", "#10b981");
    const GpuImageHandle standeeGemini = makeStandeeCard(hub, dag, "T1", "GEMINI 4 NEON", "#111827");
    const GpuImageHandle standeeDs = makeStandeeCard(hub, dag, "T2", "DeepSeek", "#111827", 120, 175);
    const GpuImageHandle standeeQwen = makeStandeeCard(hub, dag, "T2", "Qwen 4", "#111827", 120, 175);
    const GpuImageHandle standeeGlm = makeStandeeCard(hub, dag, "T2", "GLM 5.4", "#111827", 120, 175);
    const GpuImageHandle standeeGpt = makeStandeeCard(hub, dag, "T3", "GPT 6.2 ASTRA", "#ef4444");

    const GpuImageHandle darioClean = makeDarioCard(hub, dag, false);
    const GpuImageHandle darioBanned = makeDarioCard(hub, dag, true);

    const GpuImageHandle badgeT0 = makePillBadge(hub, dag, "★ 断档第一 · 审美天花板", "#059669", "#ecfdf5");
    const GpuImageHandle badgeT0Warn = makePillBadge(hub, dag, "⚠ 防红脖子老爹封号！", "#dc2626", "#fef2f2");
    const GpuImageHandle badgeT1 = makePillBadge(hub, dag, "★ Ultra 5x 额度用不完", "#059669", "#ecfdf5");
    const GpuImageHandle badgeT2 = makePillBadge(hub, dag, "\\+ Kimi k3.1pro · 期待逆袭", "#111827", "#f8fafc");
    const GpuImageHandle arrowBtn = makePillBadge(hub, dag, ">", "#ffffff", "#10b981", 44, 44);
    const GpuImageHandle cubeOpus = makeMetricCube(hub, dag, "100%", "Opus", "#f1f5f9", "#cbd5e1", "#111827");
    const GpuImageHandle cubeGemini = makeMetricCube(hub, dag, "90%", "Gemini", "#10b981", "#047857", "#ffffff");
    const GpuImageHandle cubeCode = makeMetricCube(hub, dag, "98", "代码", "#1e293b", "#090d14", "#ffffff");
    const GpuImageHandle cubeAesth = makeMetricCube(hub, dag, "20", "审美", "#10b981", "#047857", "#ffffff");
    const GpuImageHandle part02Card = makePart02Card(hub, dag);

    const std::vector<SubtitleCue> subs = {
        {0.0, 2.0, "伟大无需多言"},
        {2.0, 4.0, "但是你和她谈恋爱的时候 不要被她爹"},
        {4.0, 6.2, "也就是优秀的资本主义战士"},
        {6.2, 8.2, "久经考验的白人至上主义者"},
        {8.2, 10.2, "走到排华前列的排头兵"},
        {10.2, 12.2, "贯彻美国 MAGA 精神的科技红脖子"},
        {12.2, 15.0, "不要被他逮到 · 如果你没办法和 Claude 小姐谈恋爱"},
        {15.5, 18.5, "那么你可以尝试一下 Gemini 4 Neon"},
        {18.5, 22.0, "猫猫的发散创意能力很强 · 交流起来也很舒服"},
        {22.0, 26.0, "但审美能力上比 Claude Opus 5.5 还是逊色一些的"},
        {26.0, 30.5, "不过差距没有想象的那么大 · 大概是 Opus 5.5 的百分之九十"},
        {30.5, 35.5, "主要是不会有封号问题 · Ultra 5x 额度根本用不完"},
        {36.0, 41.0, "接下来就是国模 · 国模和第一梯队还是有差距的"},
        {41.0, 46.0, "而且因为我家境贫寒 · 用国模用得也比较少"},
        {46.0, 50.0, "当然如果国模大人想打我的脸 · 让我跪下来道歉"},
        {50.5, 55.5, "最后就是 GPT 6.2 Astra · 它非常听话老实 代码能力强"},
        {55.5, 60.5, "但是它的审美非常差 · 额度也不多"},
        {61.0, 66.8, "虽然 Pro 套餐额度翻倍了 · 但是据说会减少且有降智风险"},
        {67.0, 70.0, "聊完了模型能力 · 我们再来看第二点：你的审美"},
    };

    std::vector<GpuImageHandle> subImgs;
    subImgs.reserve(subs.size());
    for (const auto& s : subs) {
        subImgs.push_back(makeSubtitleBar(hub, dag, s.text));
    }

    const GpuImageHandle emptyBg = renderSvg(
        hub,
        dag,
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"1920\" height=\"1080\"><rect width=\"1920\" height=\"1080\" fill=\"#f4f5f2\"/></svg>",
        kWidth,
        kHeight);

    const VideoEncoder enc = hub.createVideoEncoder(VideoEncodeConfig{
        .outputPath = outPath,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 20'000'000,
        .gopSize = kFps,
        .codec = VideoCodecKind::H264,
    });

    std::cout << "Rendering " << kTotalFrames << " frames (70s, 1080p30) -> " << outPath << "...\n";

    for (std::uint64_t f = 0; f < kTotalFrames; ++f) {
        const double t = static_cast<double>(f) / static_cast<double>(kFps);
        const CamState cam = evalCamera(t);

        std::vector<BlendLayer> layers;

        auto addWorldLayer = [&](GpuImageHandle img,
                                 float imgW,
                                 float imgH,
                                 float targetX,
                                 float targetY,
                                 float scX,
                                 float scY,
                                 float ax,
                                 float ay,
                                 float opacity,
                                 float pitch = 0.0f) {
            const float dispW = imgW * scX;
            const float dispH = imgH * scY;
            layers.push_back(BlendLayer{
                .image = img,
                .destTopLeftX = targetX - ax * dispW,
                .destTopLeftY = targetY - ay * dispH,
                .scaleX = scX,
                .scaleY = scY,
                .opacity = opacity,
                .localPivotRatioX = ax,
                .localPivotRatioY = ay,
                .pitchRad = pitch,
                .perspectiveDistance = 1150.0f,
            });
        };

        // Ghost trail during fast whip transitions (14.5..16.0s and 60.2..61.8s)
        const bool inWhip = (t >= 14.5 && t <= 16.0) || (t >= 60.2 && t <= 61.8);
        if (inWhip) {
            const CamState prevCam = evalCamera(std::max(0.0, t - 0.12));
            addWorldLayer(
                worldGround,
                kWorldW,
                kWorldH,
                static_cast<float>(kWidth) * 0.5f,
                static_cast<float>(kHeight) * 0.52f,
                prevCam.zoom,
                prevCam.zoom,
                prevCam.x / kWorldW,
                prevCam.y / kWorldH,
                0.25f,
                prevCam.pitch);
        }

        // Ground shared-world plane with 3D perspective camera
        addWorldLayer(
            worldGround,
            kWorldW,
            kWorldH,
            static_cast<float>(kWidth) * 0.5f,
            static_cast<float>(kHeight) * 0.52f,
            cam.zoom,
            cam.zoom,
            cam.x / kWorldW,
            cam.y / kWorldH,
            1.0f,
            cam.pitch);

        // Dario Flank Card (lies on the tilted paper plane at x=730, y=590)
        if (t >= 2.8) {
            const double dIn = springPop((t - 2.8) / 0.65);
            const GpuImageHandle& dImg = (t >= 11.2) ? darioBanned : darioClean;
            const Vec2 sp = projectWorldToScreen(730.0f, 590.0f, cam.x, cam.y, cam.zoom, cam.pitch);
            const float pScale = perspectiveScaleAt(590.0f, cam.y, cam.zoom, cam.pitch) * static_cast<float>(dIn);
            const float dispW = 560.0f * pScale;
            const float dispH = 430.0f * pScale;
            layers.push_back(BlendLayer{
                .image = dImg,
                .destTopLeftX = sp.x - 0.5f * dispW,
                .destTopLeftY = sp.y - 0.5f * dispH,
                .scaleX = pScale,
                .scaleY = pScale,
                .opacity = static_cast<float>(clamp01((t - 2.8) / 0.25)),
                .borderRadius = 20.0f,
                .borderWidth = 3.0f,
                .borderColor = {0.1f, 0.1f, 0.12f, 1.0f},
                .shadowColor = {0.0f, 0.0f, 0.0f, 0.14f},
                .shadowBlur = 14.0f,
                .localPivotRatioX = 0.5f,
                .localPivotRatioY = 0.5f,
                .pitchRad = cam.pitch,
                .perspectiveDistance = 1150.0f,
            });
        }

        // Helper to place an upright 2.5D object anchored to a ground coordinate (wx, wy)
        auto addUpright = [&](GpuImageHandle img,
                              float imgW,
                              float imgH,
                              float wx,
                              float wy,
                              double appearT,
                              float extraScale = 1.0f,
                              float pivotNormY = 0.92f) {
            if (t < appearT) return;
            const double pop = springPop((t - appearT) / 0.50);
            const double op = clamp01((t - appearT) / 0.20);
            const Vec2 sp = projectWorldToScreen(wx, wy, cam.x, cam.y, cam.zoom, cam.pitch);
            const float pScale = perspectiveScaleAt(wy, cam.y, cam.zoom, cam.pitch) * extraScale;
            addWorldLayer(
                img,
                imgW,
                imgH,
                sp.x,
                sp.y,
                pScale * static_cast<float>(0.85 + 0.15 * pop),
                pScale * static_cast<float>(pop),
                0.5f,
                pivotNormY,
                static_cast<float>(op),
                0.0f);
        };

        // Ground-plane badges (projected flat onto slots)
        auto addGroundBadge = [&](GpuImageHandle img,
                                  float imgW,
                                  float imgH,
                                  float wx,
                                  float wy,
                                  double appearT,
                                  float sc = 1.0f) {
            if (t < appearT) return;
            const double pop = springPop((t - appearT) / 0.45);
            const Vec2 sp = projectWorldToScreen(wx, wy, cam.x, cam.y, cam.zoom, cam.pitch);
            const float pScale = perspectiveScaleAt(wy, cam.y, cam.zoom, cam.pitch) * sc;
            addWorldLayer(
                img,
                imgW,
                imgH,
                sp.x,
                sp.y,
                pScale * static_cast<float>(pop),
                pScale * static_cast<float>(pop),
                0.5f,
                0.5f,
                static_cast<float>(clamp01((t - appearT) / 0.2)),
                cam.pitch);
        };

        // Slot T0 (center x=1290)
        addUpright(standeeClaude, 310.0f, 390.0f, 1290.0f, 510.0f, 0.0, 0.88f);
        addGroundBadge(badgeT0, 290.0f, 44.0f, 1290.0f, 675.0f, 0.3);
        addGroundBadge(badgeT0Warn, 290.0f, 44.0f, 1290.0f, 735.0f, 12.2);

        // Arrow T0 -> T1
        addGroundBadge(arrowBtn, 44.0f, 44.0f, 1495.0f, 600.0f, 16.0);

        // Slot T1 (center x=1700)
        addUpright(standeeGemini, 310.0f, 390.0f, 1700.0f, 510.0f, 15.6, 0.88f);
        addUpright(cubeOpus, 140.0f, 130.0f, 1630.0f, 575.0f, 27.5, 0.72f, 0.85f);
        addUpright(cubeGemini, 140.0f, 130.0f, 1770.0f, 575.0f, 28.2, 0.72f, 0.85f);
        addGroundBadge(badgeT1, 290.0f, 44.0f, 1700.0f, 710.0f, 32.0);

        // Arrow T1 -> T2
        addGroundBadge(arrowBtn, 44.0f, 44.0f, 1905.0f, 600.0f, 36.2);

        // Slot T2 (center x=2110)
        addUpright(standeeDs, 120.0f, 175.0f, 1995.0f, 515.0f, 36.2, 0.90f);
        addUpright(standeeQwen, 120.0f, 175.0f, 2110.0f, 515.0f, 36.4, 0.90f);
        addUpright(standeeGlm, 120.0f, 175.0f, 2225.0f, 515.0f, 36.6, 0.90f);
        addGroundBadge(badgeT2, 290.0f, 44.0f, 2110.0f, 690.0f, 38.0);

        // Arrow T2 -> T3
        addGroundBadge(arrowBtn, 44.0f, 44.0f, 2315.0f, 600.0f, 50.2);

        // Slot T3 (center x=2520)
        addUpright(standeeGpt, 310.0f, 390.0f, 2520.0f, 510.0f, 50.2, 0.88f);
        addUpright(cubeCode, 140.0f, 130.0f, 2450.0f, 575.0f, 55.5, 0.72f, 0.85f);
        addUpright(cubeAesth, 140.0f, 130.0f, 2590.0f, 575.0f, 57.0, 0.72f, 0.85f);

        // PART 02 tilted card (appears as camera swoops to timeline at 67.4s)
        if (t >= 67.4) {
            const double pop = springPop((t - 67.4) / 0.65);
            const Vec2 sp = projectWorldToScreen(2820.0f, 1980.0f, cam.x, cam.y, cam.zoom, cam.pitch);
            const float pScale = perspectiveScaleAt(1980.0f, cam.y, cam.zoom, cam.pitch);
            addWorldLayer(
                part02Card,
                480.0f,
                240.0f,
                sp.x,
                sp.y,
                pScale * static_cast<float>(pop),
                pScale * static_cast<float>(pop),
                0.5f,
                0.5f,
                static_cast<float>(clamp01((t - 67.4) / 0.2)),
                -0.18f);
        }

        // Vignette overlay
        layers.push_back(BlendLayer{
            .image = vignette,
            .destTopLeftX = 0.0f,
            .destTopLeftY = 0.0f,
            .opacity = 1.0f,
        });

        // Active subtitle bar
        for (std::size_t si = 0; si < subs.size(); ++si) {
            if (t >= subs[si].startSec && t < subs[si].endSec) {
                layers.push_back(BlendLayer{
                    .image = subImgs[si],
                    .destTopLeftX = 410.0f,
                    .destTopLeftY = 968.0f,
                    .opacity = 1.0f,
                });
                break;
            }
        }

        const GpuImageHandle comp = hub.cmdBlendImages(emptyBg, layers, kWidth, kHeight);
        if (f == 90 || f == 360 || f == 900 || f == 1200 || f == 1710 || f == 2060) {
            const int idx = (f == 90) ? 1 : (f == 360) ? 2 : (f == 900) ? 3 : (f == 1200) ? 4 : (f == 1710) ? 5 : 6;
            hub.exportPng(comp, "exports/ref_recreation_preview_0" + std::to_string(idx) + ".png");
        }
        hub.cmdEncodeVideoFrame(enc, comp, static_cast<std::int64_t>(f));
        hub.submitAndReclaim();
    }

    std::cout << "Recreation video exported successfully: " << outPath << "\n";
    return 0;
}
