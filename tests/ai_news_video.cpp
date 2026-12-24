import std;
import stucanvas;

namespace {

using namespace stucanvas::modeling;
using namespace stucanvas::graphics;
using namespace stucanvas::svgx;

constexpr std::uint32_t kWidth = 1920;
constexpr std::uint32_t kHeight = 1080;
constexpr std::uint32_t kFps = 30;
constexpr std::uint64_t kTotalFrames = 480; // 16 seconds, 4 chapters x 4s
constexpr double kPi = 3.14159265358979323846;

double clamp01(double v) { return std::clamp(v, 0.0, 1.0); }
double easeOutCubic(double t) {
    const double u = 1.0 - clamp01(t);
    return 1.0 - u * u * u;
}
double smooth01(double t) {
    const double x = clamp01(t);
    return x * x * (3.0 - 2.0 * x);
}

struct ChapterSpec {
    std::string tag;
    std::string badge;
    std::string title;
    std::string subtitle;
    std::vector<std::string> bullets;
    std::string accentHex;
    std::string accent2Hex;
    std::array<float, 4> borderCol;
};

GpuImageHandle renderTypstLayer(GraphicsHub& hub,
                                GeoArtDag& dag,
                                const std::string& typstSrc,
                                std::uint32_t w,
                                std::uint32_t h) {
    SvgXDocument doc = createSVGXFromTypst({
        .typstSourceOrPath = typstSrc,
        .targetCanvasRect = {.maxX = static_cast<double>(w), .maxY = static_cast<double>(h)},
    });
    doc.width = static_cast<double>(w);
    doc.height = static_cast<double>(h);
    const std::uint32_t node = dag.createSvgX(std::move(doc));
    const auto img = hub.cmdDraw(DrawRequest{
        .width = w,
        .height = h,
        .dag = &dag,
        .items = {{.nodeId = node}},
    });
    return img;
}

std::string makeCardTypstSource(const ChapterSpec& ch, double wPt, double hPt) {
    std::ostringstream oss;
    oss << "#set page(width: " << wPt << "pt, height: " << hPt
        << "pt, margin: 44pt, fill: rgb(\"#0b1224e6\"))\n"
        << "#set text(font: (\"HarmonyOS Sans SC\", \"Noto Sans CJK SC\"), fill: rgb(\"#f8fafc\"))\n"
        << "#box(inset: (x: 14pt, y: 6pt), radius: 999pt, fill: rgb(\"" << ch.accentHex
        << "26\"), stroke: 1.2pt + rgb(\"" << ch.accentHex << "\"))[\n"
        << "  #text(size: 15pt, weight: \"bold\", fill: rgb(\"" << ch.accentHex << "\"))[" << ch.badge << "]\n"
        << "]\n"
        << "#v(18pt)\n"
        << "#text(size: 38pt, weight: \"bold\", fill: rgb(\"#ffffff\"))[" << ch.title << "]\n"
        << "#v(10pt)\n"
        << "#text(size: 19pt, fill: rgb(\"" << ch.accent2Hex << "\"))[" << ch.subtitle << "]\n"
        << "#v(20pt)\n"
        << "#line(length: 100%, stroke: 1.5pt + rgb(\"#334155\"))\n"
        << "#v(20pt)\n";
    for (const auto& b : ch.bullets) {
        oss << "#grid(columns: (20pt, 1fr), gutter: 10pt,\n"
            << "  text(size: 20pt, weight: \"bold\", fill: rgb(\"" << ch.accentHex << "\"))[▸],\n"
            << "  text(size: 21pt, fill: rgb(\"#e2e8f0\"))[" << b << "]\n"
            << ")\n#v(16pt)\n";
    }
    return oss.str();
}

std::string makeHeaderTypstSource(double wPt, double hPt) {
    std::ostringstream oss;
    oss << "#set page(width: " << wPt << "pt, height: " << hPt
        << "pt, margin: (x: 56pt, y: 20pt), fill: none)\n"
        << "#set text(font: (\"HarmonyOS Sans SC\", \"Noto Sans CJK SC\"), fill: rgb(\"#f8fafc\"))\n"
        << "#grid(columns: (auto, 1fr, auto), align: horizon, gutter: 20pt,\n"
        << "  box(inset: (x: 18pt, y: 8pt), radius: 8pt, fill: rgb(\"#ef444428\"), stroke: 1.5pt + rgb(\"#f43f5e\"))[\n"
        << "    #text(size: 18pt, weight: \"bold\", fill: rgb(\"#fda4af\"))[●  AI 每日科技速递]\n"
        << "  ],\n"
        << "  text(size: 22pt, weight: \"bold\", fill: rgb(\"#94a3b8\"))[  GLOBAL FRONTIER BRIEFING  |  2026.12.04],\n"
        << "  box(inset: (x: 16pt, y: 8pt), radius: 8pt, fill: rgb(\"#0f172acc\"), stroke: 1pt + rgb(\"#38bdf866\"))[\n"
        << "    #text(size: 16pt, weight: \"bold\", fill: rgb(\"#38bdf8\"))[SKIA + SVGX 实时渲染]\n"
        << "  ]\n"
        << ")\n";
    return oss.str();
}

std::string makeTickerTypstSource(double wPt, double hPt) {
    std::ostringstream oss;
    oss << "#set page(width: " << wPt << "pt, height: " << hPt
        << "pt, margin: (x: 16pt, y: 12pt), fill: none)\n"
        << "#set text(font: (\"HarmonyOS Sans SC\", \"Noto Sans CJK SC\"), size: 19pt, weight: \"medium\", fill: rgb(\"#cbd5e1\"))\n"
        << "[速递] 八大科技巨头联合呼吁 2027 前迁移后量子加密   ◆   DeepMind 开源 CellGemma 生物基础模型   ◆   OpenAI 年化营收约 500 亿美元 · Dot 智能体刷新编码下界   ◆   NVIDIA GB300 × Cerebras CS-3 达成推理合作   ◆   欧盟 AI Act 最高 3500 万欧元罚则正式生效\n";
    return oss.str();
}

std::string makeRightPanelTypstSource(int chIdx, const ChapterSpec& ch, double wPt, double hPt) {
    std::ostringstream oss;
    oss << "#set page(width: " << wPt << "pt, height: " << hPt
        << "pt, margin: 0pt, fill: none)\n"
        << "#set text(font: (\"HarmonyOS Sans SC\", \"Noto Sans CJK SC\"), fill: rgb(\"#e2e8f0\"))\n"
        << "#place(top + left, dx: 32pt, dy: 30pt)[\n"
        << "  #text(size: 15pt, weight: \"bold\", fill: rgb(\"" << ch.accentHex << "\"))[";
    if (chIdx == 0) {
        oss << "PQC CRYPTOGRAPHIC SHIELD]\n]\n"
            << "#place(bottom + center, dy: -36pt)[\n"
            << "  #text(size: 16pt, weight: \"bold\", fill: rgb(\"" << ch.accent2Hex
            << "\"))[8 大科技巨头联合安全宣言 · 2027 迁移目标]\n]\n";
    } else if (chIdx == 1) {
        oss << "CELLULAR HELIX & HFE BENCHMARK]\n]\n"
            << "#place(top + center, dy: 462pt)[\n"
            << "  #text(size: 16pt, weight: \"bold\", fill: rgb(\"" << ch.accent2Hex
            << "\"))[Humanity's First Exam 全步一致率：85.8%]\n]\n";
    } else if (chIdx == 2) {
        oss << "REVENUE GAP & DOT CODING RADAR]\n]\n"
            << "#place(top + left, dx: 70pt, dy: 515pt)[\n"
            << "  #box(width: 260pt)[#align(center)[#text(size: 16pt, weight: \"bold\", fill: rgb(\"" << ch.accentHex
            << "\"))[实际 \\$50B  vs  目标 \\$62.5B]]]\n]\n"
            << "#place(top + left, dx: 390pt, dy: 515pt)[\n"
            << "  #box(width: 240pt)[#align(center)[#text(size: 16pt, weight: \"bold\", fill: rgb(\"" << ch.accent2Hex
            << "\"))[Dot: A(32,12,15) ≥ 633]]]\n]\n";
    } else {
        oss << "AGENTIC INFERENCE PIPELINE]\n]\n"
            << "#place(top + left, dx: 60pt, dy: 200pt)[\n"
            << "  #rect(width: 210pt, height: 170pt, radius: 20pt, fill: rgb(\"#0f172ae6\"), stroke: 3.5pt + rgb(\"" << ch.accentHex << "\"))[\n"
            << "    #align(center + horizon)[\n"
            << "      #text(size: 19pt, weight: \"bold\", fill: rgb(\"" << ch.accentHex << "\"))[NVIDIA GB300]\\ \n"
            << "      #v(4pt)\n"
            << "      #text(size: 14pt, fill: rgb(\"#94a3b8\"))[Prompt 阶段]\n"
            << "    ]\n"
            << "  ]\n"
            << "]\n"
            << "#place(top + left, dx: 410pt, dy: 200pt)[\n"
            << "  #rect(width: 210pt, height: 170pt, radius: 20pt, fill: rgb(\"#0f172ae6\"), stroke: 3.5pt + rgb(\"" << ch.accent2Hex << "\"))[\n"
            << "    #align(center + horizon)[\n"
            << "      #text(size: 19pt, weight: \"bold\", fill: rgb(\"" << ch.accent2Hex << "\"))[Cerebras CS-3]\\ \n"
            << "      #v(4pt)\n"
            << "      #text(size: 14pt, fill: rgb(\"#94a3b8\"))[Token 阶段]\n"
            << "    ]\n"
            << "  ]\n"
            << "]\n"
            << "#place(top + left, dx: 60pt, dy: 440pt)[\n"
            << "  #rect(width: 560pt, height: 84pt, radius: 16pt, fill: rgb(\"#f59e0b24\"), stroke: 2pt + rgb(\"" << ch.accentHex << "\"))[\n"
            << "    #align(center + horizon)[\n"
            << "      #text(size: 17pt, weight: \"bold\", fill: rgb(\"#fde68a\"))[EU AI Act 最高 3500 万欧罚则生效 · 白金汉宫 10 项原则]\n"
            << "    ]\n"
            << "  ]\n"
            << "]\n";
    }
    return oss.str();
}

std::string buildAnimatedSceneSvg(int chIdx, double tSec, double chProgress) {
    const double t = tSec;
    const double orb1X = 340.0 + 160.0 * std::sin(t * 0.65);
    const double orb1Y = 260.0 + 110.0 * std::cos(t * 0.52);
    const double orb2X = 1520.0 + 180.0 * std::cos(t * 0.48);
    const double orb2Y = 720.0 + 130.0 * std::sin(t * 0.71);

    const char* c1 = (chIdx == 0) ? "#38bdf8" : (chIdx == 1) ? "#10b981" : (chIdx == 2) ? "#a855f7" : "#f59e0b";
    const char* c2 = (chIdx == 0) ? "#818cf8" : (chIdx == 1) ? "#22d3ee" : (chIdx == 2) ? "#f43f5e" : "#38bdf8";

    std::ostringstream svg;
    svg << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"1920\" height=\"1080\" viewBox=\"0 0 1920 1080\">\n"
        << "<defs>\n"
        << "  <linearGradient id=\"bgGrad\" x1=\"0\" y1=\"0\" x2=\"1\" y2=\"1\">\n"
        << "    <stop offset=\"0%\" stop-color=\"#050814\"/>\n"
        << "    <stop offset=\"55%\" stop-color=\"#0b1328\"/>\n"
        << "    <stop offset=\"100%\" stop-color=\"#090d1c\"/>\n"
        << "  </linearGradient>\n"
        << "  <radialGradient id=\"orb1\" cx=\"50%\" cy=\"50%\" r=\"50%\">\n"
        << "    <stop offset=\"0%\" stop-color=\"" << c1 << "\" stop-opacity=\"0.38\"/>\n"
        << "    <stop offset=\"100%\" stop-color=\"" << c1 << "\" stop-opacity=\"0\"/>\n"
        << "  </radialGradient>\n"
        << "  <radialGradient id=\"orb2\" cx=\"50%\" cy=\"50%\" r=\"50%\">\n"
        << "    <stop offset=\"0%\" stop-color=\"" << c2 << "\" stop-opacity=\"0.32\"/>\n"
        << "    <stop offset=\"100%\" stop-color=\"" << c2 << "\" stop-opacity=\"0\"/>\n"
        << "  </radialGradient>\n"
        << "  <linearGradient id=\"sweep\" x1=\"0\" y1=\"0\" x2=\"1\" y2=\"0\">\n"
        << "    <stop offset=\"0%\" stop-color=\"#ffffff\" stop-opacity=\"0\"/>\n"
        << "    <stop offset=\"50%\" stop-color=\"" << c1 << "\" stop-opacity=\"0.12\"/>\n"
        << "    <stop offset=\"100%\" stop-color=\"#ffffff\" stop-opacity=\"0\"/>\n"
        << "  </linearGradient>\n"
        << "</defs>\n"
        << "<rect width=\"1920\" height=\"1080\" fill=\"url(#bgGrad)\"/>\n"
        << "<circle cx=\"" << orb1X << "\" cy=\"" << orb1Y << "\" r=\"520\" fill=\"url(#orb1)\"/>\n"
        << "<circle cx=\"" << orb2X << "\" cy=\"" << orb2Y << "\" r=\"560\" fill=\"url(#orb2)\"/>\n";

    // Subtle cyber grid
    for (int x = 0; x <= 1920; x += 80) {
        svg << "<line x1=\"" << x << "\" y1=\"0\" x2=\"" << x << "\" y2=\"1080\" stroke=\"#1e293b\" stroke-opacity=\"0.35\" stroke-width=\"1\"/>\n";
    }
    for (int y = 0; y <= 1080; y += 80) {
        svg << "<line x1=\"0\" y1=\"" << y << "\" x2=\"1920\" y2=\"" << y << "\" stroke=\"#1e293b\" stroke-opacity=\"0.35\" stroke-width=\"1\"/>\n";
    }

    // Light sweep beam
    const double sweepX = std::fmod(t * 280.0, 2600.0) - 500.0;
    svg << "<polygon points=\"" << sweepX << ",0 " << (sweepX + 260.0) << ",0 "
        << (sweepX - 140.0) << ",1080 " << (sweepX - 400.0) << ",1080\" fill=\"url(#sweep)\"/>\n";

    // Right-side kinetic infographic zone centered around (1480, 510)
    const double gx = 1480.0;
    const double gy = 510.0;
    const double enter = easeOutCubic(std::min(1.0, chProgress * 3.5));

    // Glass frame on the right
    svg << "<rect x=\"1140\" y=\"190\" width=\"680\" height=\"640\" rx=\"28\" fill=\"#0b1224\" fill-opacity=\"0.78\" "
        << "stroke=\"" << c1 << "\" stroke-opacity=\"0.45\" stroke-width=\"2\"/>\n";

    if (chIdx == 0) {
        // Post-quantum 8-node shield & rotating lattice rings
        for (int rIdx = 0; rIdx < 3; ++rIdx) {
            const double rad = (110.0 + rIdx * 65.0) * enter;
            const double dash = 18.0 + rIdx * 10.0;
            svg << "<circle cx=\"" << gx << "\" cy=\"" << gy << "\" r=\"" << rad
                << "\" fill=\"none\" stroke=\"" << (rIdx % 2 == 0 ? c1 : c2)
                << "\" stroke-opacity=\"0.55\" stroke-width=\"2.5\" stroke-dasharray=\"" << dash << " 12\"/>\n";
        }
        // 8 tech-giant nodes orbiting
        for (int i = 0; i < 8; ++i) {
            const double ang = t * 0.7 + i * (2.0 * kPi / 8.0);
            const double nx = gx + 240.0 * enter * std::cos(ang);
            const double ny = gy + 240.0 * enter * std::sin(ang);
            svg << "<line x1=\"" << gx << "\" y1=\"" << gy << "\" x2=\"" << nx << "\" y2=\"" << ny
                << "\" stroke=\"" << c1 << "\" stroke-opacity=\"0.35\" stroke-width=\"1.5\"/>\n"
                << "<circle cx=\"" << nx << "\" cy=\"" << ny << "\" r=\"14\" fill=\"#0f172a\" stroke=\"" << c1 << "\" stroke-width=\"3\"/>\n"
                << "<circle cx=\"" << nx << "\" cy=\"" << ny << "\" r=\"5\" fill=\"" << c2 << "\"/>\n";
        }
        // Center shield polygon
        svg << "<polygon points=\"" << gx << "," << (gy - 72 * enter) << " "
            << (gx + 58 * enter) << "," << (gy - 40 * enter) << " "
            << (gx + 46 * enter) << "," << (gy + 34 * enter) << " "
            << gx << "," << (gy + 76 * enter) << " "
            << (gx - 46 * enter) << "," << (gy + 34 * enter) << " "
            << (gx - 58 * enter) << "," << (gy - 40 * enter)
            << "\" fill=\"" << c1 << "\" fill-opacity=\"0.22\" stroke=\"" << c1 << "\" stroke-width=\"3.5\"/>\n";
    } else if (chIdx == 1) {
        // CellGemma DNA double helix + HFE 85.8% gauge
        for (int i = 0; i < 18; ++i) {
            const double u = static_cast<double>(i) / 17.0;
            const double y = 260.0 + u * 360.0;
            const double ph = u * 3.0 * kPi + t * 2.2;
            const double xA = gx + 125.0 * enter * std::sin(ph);
            const double xB = gx - 125.0 * enter * std::sin(ph);
            svg << "<line x1=\"" << xA << "\" y1=\"" << y << "\" x2=\"" << xB << "\" y2=\"" << y
                << "\" stroke=\"#334155\" stroke-width=\"2\"/>\n"
                << "<circle cx=\"" << xA << "\" cy=\"" << y << "\" r=\"9\" fill=\"" << c1 << "\"/>\n"
                << "<circle cx=\"" << xB << "\" cy=\"" << y << "\" r=\"9\" fill=\"" << c2 << "\"/>\n";
        }
        // HFE consistency bar (85.8%)
        const double barW = 480.0 * 0.858 * enter;
        svg << "<rect x=\"1240\" y=\"690\" width=\"480\" height=\"26\" rx=\"13\" fill=\"#1e293b\"/>\n"
            << "<rect x=\"1240\" y=\"690\" width=\"" << barW << "\" height=\"26\" rx=\"13\" fill=\"" << c1 << "\"/>\n";
    } else if (chIdx == 2) {
        // OpenAI Revenue bar comparison + Dot radar pulse
        const double b1 = 300.0 * enter;        // $50B actual
        const double b2 = 375.0 * enter;        // $62.5B target
        svg << "<rect x=\"1230\" y=\"" << (680.0 - b1) << "\" width=\"90\" height=\"" << b1 << "\" rx=\"10\" fill=\"" << c1 << "\" fill-opacity=\"0.85\"/>\n"
            << "<rect x=\"1360\" y=\"" << (680.0 - b2) << "\" width=\"90\" height=\"" << b2 << "\" rx=\"10\" fill=\"#334155\" stroke=\"" << c2 << "\" stroke-width=\"2.5\"/>\n"
            << "<line x1=\"1190\" y1=\"680\" x2=\"1490\" y2=\"680\" stroke=\"#475569\" stroke-width=\"2\"/>\n";
        // Dot Agent pulsing rings
        for (int p = 0; p < 3; ++p) {
            const double phase = std::fmod(t * 0.8 + p * 0.33, 1.0);
            const double r = 20.0 + phase * 110.0;
            const double op = (1.0 - phase) * 0.85;
            svg << "<circle cx=\"1650\" cy=\"420\" r=\"" << r << "\" fill=\"none\" stroke=\"" << c2
                << "\" stroke-opacity=\"" << op << "\" stroke-width=\"3\"/>\n";
        }
        svg << "<circle cx=\"1650\" cy=\"420\" r=\"16\" fill=\"" << c2 << "\"/>\n";
    } else {
        // Flowing data packets between Typst-rendered GB300 (1200..1410) and CS-3 (1550..1760) boxes
        svg << "<line x1=\"1410\" y1=\"475\" x2=\"1550\" y2=\"475\" stroke=\"#64748b\" stroke-width=\"4\" stroke-dasharray=\"10 8\"/>\n";
        for (int k = 0; k < 4; ++k) {
            const double frac = std::fmod(t * 1.4 + k * 0.25, 1.0);
            const double px = 1415.0 + frac * 130.0;
            svg << "<circle cx=\"" << px << "\" cy=\"475\" r=\"7\" fill=\"" << c1 << "\"/>\n";
        }
    }

    // Bottom full-width ticker container + right-panel audio visualizer bars
    svg << "<rect x=\"0\" y=\"968\" width=\"1920\" height=\"64\" fill=\"#0b1224\" fill-opacity=\"0.92\"/>\n"
        << "<line x1=\"0\" y1=\"968\" x2=\"1920\" y2=\"968\" stroke=\"#334155\" stroke-width=\"1.5\"/>\n"
        << "<line x1=\"0\" y1=\"1032\" x2=\"1920\" y2=\"1032\" stroke=\"#1e293b\" stroke-width=\"1.5\"/>\n";
    for (int b = 0; b < 20; ++b) {
        const double h = 8.0 + 28.0 * std::abs(std::sin(t * 4.5 + b * 0.55) * std::cos(t * 2.3 + b * 0.31));
        const double bx = 1600.0 + b * 9.0;
        const double by = 248.0 - h;
        svg << "<rect x=\"" << bx << "\" y=\"" << by << "\" width=\"5\" height=\"" << h << "\" rx=\"2.5\" fill=\"" << c1 << "\" fill-opacity=\"0.85\"/>\n";
    }

    // Top chapter progress bar
    for (int c = 0; c < 4; ++c) {
        const double bx = 56.0 + c * 456.0;
        const double fillFrac = (c < chIdx) ? 1.0 : ((c == chIdx) ? clamp01(chProgress) : 0.0);
        svg << "<rect x=\"" << bx << "\" y=\"128\" width=\"440\" height=\"6\" rx=\"3\" fill=\"#1e293b\"/>\n";
        if (fillFrac > 0.0) {
            svg << "<rect x=\"" << bx << "\" y=\"128\" width=\"" << (440.0 * fillFrac) << "\" height=\"6\" rx=\"3\" fill=\"" << c1 << "\"/>\n";
        }
    }

    svg << "</svg>";
    return svg.str();
}

} // namespace

int main(int argc, char** argv) {
    const std::string outPath = (argc > 1) ? argv[1] : "exports/ai_daily_news_2026_12_04.mp4";
    std::filesystem::create_directories(std::filesystem::path(outPath).parent_path());

    const std::vector<ChapterSpec> chapters = {
        {
            .tag = "01 // QUANTUM SECURITY",
            .badge = "01 · 突发安全预警",
            .title = "八大巨头呼吁加速后量子加密",
            .subtitle = "Amazon · Anthropic · Apple · Cloudflare · Google · Microsoft · OpenAI · Oracle",
            .bullets = {
                "前沿 AI 算力与格密码数学突破引发传统公钥体系风险警报",
                "NIST 与 Cloudflare 等联合将后量子密码全面迁移窗口提前至 2027 年",
                "Anthropic 同步发表格密码研究并强调当前互联网通信仍处于安全状态"
            },
            .accentHex = "#38bdf8",
            .accent2Hex = "#93c5fd",
            .borderCol = {0.22f, 0.74f, 0.97f, 0.75f},
        },
        {
            .tag = "02 // BIO & REASONING",
            .badge = "02 · 开源生物大模型",
            .title = "DeepMind 发布 CellGemma",
            .subtitle = "Gemma 4 E4B 架构 · 单卡工作站可运行 · 药物与基因编辑预测",
            .bullets = {
                "免费开源细胞基础模型，已初步识别耐药癌细胞潜在治疗靶点",
                "Gemini 4 辅助在 Lean 4 中完成虚二次域数论定理形式化证明",
                "新评测 Humanity's First Exam 显示顶级模型全步一致率约 85.8%"
            },
            .accentHex = "#10b981",
            .accent2Hex = "#67e8f9",
            .borderCol = {0.06f, 0.73f, 0.51f, 0.75f},
        },
        {
            .tag = "03 // LABS & AGENTS",
            .badge = "03 · 智能体与商业拐点",
            .title = "OpenAI 营收趋缓与 Dot 突破",
            .subtitle = "年化营收约 \\$50B（低于 Q4 预期 20%）· 冲刺 2027 IPO",
            .bullets = {
                "受 GPT-6.2 反响平淡与计费转型影响，公司重心转向短期商业变现",
                "后台常驻智能体 OpenAI Dot 自主刷新编码理论下界 A(32,12,15) ≥ 633",
                "Anthropic 凭借 IPO 表现以快速通道入选 Nasdaq-100 指数"
            },
            .accentHex = "#a855f7",
            .accent2Hex = "#fda4af",
            .borderCol = {0.66f, 0.33f, 0.97f, 0.75f},
        },
        {
            .tag = "04 // CHIPS & POLICY",
            .badge = "04 · 算力合纵与监管",
            .title = "NVIDIA × Cerebras & 欧盟法案",
            .subtitle = "GB300 (Prompt) + CS-3 (Token) 推理协同 · EU AI Act 正式落地",
            .bullets = {
                "NVIDIA 与 Cerebras 达成多年硬件合作，拆分 Agentic 推理流水线",
                "AWS re:Invent 推出开源编程模型 Amazon Ergo 与 Claude 本地 AI 工厂",
                "欧盟 AI Act 最高 3500 万欧元罚则生效，白金汉宫发布 10 项 AI 原则"
            },
            .accentHex = "#f59e0b",
            .accent2Hex = "#7dd3fc",
            .borderCol = {0.96f, 0.62f, 0.04f, 0.75f},
        },
    };

    GraphicsHub hub{};
    GeoArtDag dag;

    // Pre-render crisp Typst overlays (header, ticker, 4 news cards)
    const GpuImageHandle headerImg = renderTypstLayer(hub, dag, makeHeaderTypstSource(1920.0, 110.0), 1920, 110);
    const GpuImageHandle tickerImg = renderTypstLayer(hub, dag, makeTickerTypstSource(2400.0, 64.0), 2400, 64);

    std::vector<GpuImageHandle> cardImgs;
    std::vector<GpuImageHandle> rightImgs;
    cardImgs.reserve(chapters.size());
    rightImgs.reserve(chapters.size());
    for (std::size_t idx = 0; idx < chapters.size(); ++idx) {
        cardImgs.push_back(renderTypstLayer(hub, dag, makeCardTypstSource(chapters[idx], 980.0, 640.0), 980, 640));
        rightImgs.push_back(renderTypstLayer(
            hub, dag, makeRightPanelTypstSource(static_cast<int>(idx), chapters[idx], 680.0, 640.0), 680, 640));
    }

    const VideoEncoder enc = hub.createVideoEncoder(VideoEncodeConfig{
        .outputPath = outPath,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 20'000'000,
        .gopSize = kFps,
        .codec = VideoCodecKind::H264,
    });

    std::cout << "Rendering " << kTotalFrames << " frames (1080p30) -> " << outPath << "...\n";

    for (std::uint64_t f = 0; f < kTotalFrames; ++f) {
        const double tSec = static_cast<double>(f) / static_cast<double>(kFps);
        const int chIdx = std::min(3, static_cast<int>(tSec / 4.0));
        const double chTime = tSec - chIdx * 4.0;
        const double chProgress = chTime / 4.0;

        // Animated Skia SvgX background + infographic layer
        SvgXDocument bgDoc = parseSvgX(buildAnimatedSceneSvg(chIdx, tSec, chProgress));
        const std::uint32_t bgNode = dag.createSvgX(std::move(bgDoc));
        const GpuImageHandle bgImg = hub.cmdDraw(DrawRequest{
            .width = kWidth,
            .height = kHeight,
            .dag = &dag,
            .items = {{.nodeId = bgNode}},
        });

        // Smooth card entrance + exit transitions
        const double inT = easeOutCubic(chTime / 0.55);
        const double outT = (chTime > 3.45) ? smooth01((chTime - 3.45) / 0.55) : 0.0;
        const float cardOpacity = static_cast<float>(clamp01(inT * (1.0 - outT)));
        const float cardX = static_cast<float>(90.0 - (1.0 - inT) * 90.0 - outT * 70.0);
        const float cardY = static_cast<float>(190.0 + (1.0 - inT) * 24.0);
        const float cardScale = static_cast<float>(0.96 + 0.04 * inT);

        // Scrolling news ticker offset
        const double scrollX = 1920.0 - std::fmod(tSec * 155.0, 2400.0 + 1920.0);

        std::vector<BlendLayer> overlays;
        overlays.push_back(BlendLayer{
            .image = headerImg,
            .destTopLeftX = 0.0f,
            .destTopLeftY = 8.0f,
            .opacity = 1.0f,
        });
        overlays.push_back(BlendLayer{
            .image = cardImgs[static_cast<std::size_t>(chIdx)],
            .destTopLeftX = cardX,
            .destTopLeftY = cardY,
            .scaleX = cardScale,
            .scaleY = cardScale,
            .opacity = cardOpacity,
            .borderRadius = 26.0f,
            .borderWidth = 2.5f,
            .borderColor = chapters[static_cast<std::size_t>(chIdx)].borderCol,
            .shadowColor = {0.0f, 0.0f, 0.0f, 0.55f * cardOpacity},
            .shadowBlur = 24.0f,
        });
        overlays.push_back(BlendLayer{
            .image = rightImgs[static_cast<std::size_t>(chIdx)],
            .destTopLeftX = 1140.0f,
            .destTopLeftY = 190.0f,
            .opacity = cardOpacity,
        });
        overlays.push_back(BlendLayer{
            .image = tickerImg,
            .destTopLeftX = static_cast<float>(scrollX),
            .destTopLeftY = 968.0f,
            .opacity = 0.95f,
        });

        const GpuImageHandle comp = hub.cmdBlendImages(bgImg, overlays, kWidth, kHeight);
        if (f == 45 || f == 165 || f == 285 || f == 405) {
            const int snapIdx = static_cast<int>(f / 120U) + 1;
            hub.exportPng(comp, "exports/ai_news_preview_0" + std::to_string(snapIdx) + ".png");
        }
        hub.cmdEncodeVideoFrame(enc, comp, static_cast<std::int64_t>(f));
        hub.submitAndReclaim();
    }

    std::cout << "AI News video exported successfully: " << outPath << "\n";
    return 0;
}
