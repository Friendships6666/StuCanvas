#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

#include <imgui.h>

import stucanvas;

namespace fs = std::filesystem;

namespace {

constexpr std::uint32_t kWidth = 2560;
constexpr std::uint32_t kHeight = 1440;
constexpr std::uint32_t kFps = 30;
constexpr std::uint32_t kDurationSec = 48;
constexpr std::uint64_t kTotalFrames = static_cast<std::uint64_t>(kFps) * kDurationSec; // 1440 frames (2K)
constexpr double kPi = std::numbers::pi;

double clamp01(double x) {
    return std::clamp(x, 0.0, 1.0);
}

double smoothstep01(double x) {
    const double t = clamp01(x);
    return t * t * (3.0 - 2.0 * t);
}

double easeOutCubic(double x) {
    const double t = 1.0 - clamp01(x);
    return 1.0 - t * t * t;
}

double remapSmooth(double t, double t0, double t1) {
    if (t1 <= t0) return (t >= t1) ? 1.0 : 0.0;
    return smoothstep01((t - t0) / (t1 - t0));
}

double remapDrop(double t, double t0, double t1) {
    if (t1 <= t0) return (t >= t1) ? 1.0 : 0.0;
    return easeOutCubic((t - t0) / (t1 - t0));
}

double lerp(double a, double b, double t) {
    return a + (b - a) * t;
}

stucanvas::graphics::Mat4d makeTransform(double tx,
                                         double ty,
                                         double tz,
                                         double sx = 1.0,
                                         double sy = 1.0,
                                         double sz = 1.0,
                                         double rxRad = 0.0,
                                         double ryRad = 0.0,
                                         double rzRad = 0.0) {
    const double cx = std::cos(rxRad), sxr = std::sin(rxRad);
    const double cy = std::cos(ryRad), syr = std::sin(ryRad);
    const double cz = std::cos(rzRad), szr = std::sin(rzRad);

    const double r00 = cz * cy;
    const double r01 = cz * syr * sxr - szr * cx;
    const double r02 = cz * syr * cx + szr * sxr;

    const double r10 = szr * cy;
    const double r11 = szr * syr * sxr + cz * cx;
    const double r12 = szr * syr * cx - cz * sxr;

    const double r20 = -syr;
    const double r21 = cy * sxr;
    const double r22 = cy * cx;

    stucanvas::graphics::Mat4d m{};
    m.cols[0] = r00 * sx;  m.cols[1] = r10 * sx;  m.cols[2] = r20 * sx;  m.cols[3] = 0.0;
    m.cols[4] = r01 * sy;  m.cols[5] = r11 * sy;  m.cols[6] = r21 * sy;  m.cols[7] = 0.0;
    m.cols[8] = r02 * sz;  m.cols[9] = r12 * sz;  m.cols[10] = r22 * sz; m.cols[11] = 0.0;
    m.cols[12] = tx;       m.cols[13] = ty;       m.cols[14] = tz;       m.cols[15] = 1.0;
    return m;
}

// Transparent-background floating Typst chapter header badge (top-left)
stucanvas::svgx::SvgXDocument buildChapterBadge(int chapter) {
    const char* tag = "CH 01";
    const char* title = "M.2 NVMe SSD 天降精密装配";
    const char* sub = "PCB 基板 -> 主控 / DRAM / 3D NAND 堆叠晶圆 -> 导热垫与散热片";
    const char* accent = "#38bdf8";

    if (chapter == 1) {
        tag = "CH 02";
        title = "3D V-NAND 4x4 集群阵列逐层落位";
        sub = "P型衬底 -> 公共源极 -> 16路垂直沟道柱 -> 多层字线与电荷俘获环";
        accent = "#fbbf24";
    } else if (chapter == 2) {
        tag = "CH 03";
        title = "写入 (Program) 与读取 (Read) 原理";
        sub = "Fowler-Nordheim 量子隧穿注入电荷 · Vth 阈值电压判别 0/1";
        accent = "#22d3ee";
    } else if (chapter == 3) {
        tag = "CH 04";
        title = "块擦除 (Erase) 与整机合盖完成";
        sub = "反向高压脉冲清空浮栅电荷 -> SSD 散热模组与螺丝精密锁紧";
        accent = "#a78bfa";
    }

    std::ostringstream ss;
    ss << R"TYP(
#set page(width: 680pt, height: 132pt, margin: 0pt, fill: none)
#set text(font: ("HarmonyOS Sans SC", "Noto Sans CJK SC", "DejaVu Sans"), fill: rgb("#f1f5f9"))
#box(
  width: 680pt,
  height: 128pt,
  fill: rgb(8, 15, 30, 206),
  stroke: 1.8pt + rgb(")TYP" << accent << R"TYP("),
  radius: 16pt,
  inset: (x: 20pt, y: 16pt),
)[
  #stack(spacing: 10pt)[
    #stack(dir: ltr, spacing: 12pt)[
      #box(fill: rgb(")TYP" << accent << R"TYP("), radius: 6pt, inset: (x: 11pt, y: 5pt))[
        #text(size: 16pt, weight: "bold", fill: rgb("#06101f"))[)TYP" << tag << R"TYP(]
      ]
      #text(size: 23pt, weight: "bold")[)TYP" << title << R"TYP(]
    ]
    #text(size: 14.5pt, fill: rgb("#cbd5e1"))[)TYP" << sub << R"TYP(]
  ]
]
)TYP";
    return stucanvas::svgx::createSVGXFromTypst(ss.str());
}

// Transparent-background floating side annotation card (top-right)
stucanvas::svgx::SvgXDocument buildSideCallout(int phase) {
    struct CalloutSpec {
        const char* accent;
        const char* heading;
        const char* line1;
        const char* line2;
        const char* formula;
    };
    constexpr std::array<CalloutSpec, 6> kSpecs{{
        {
            "#38bdf8",
            "M.2 NVMe 精密层级装配",
            "主控 + DRAM + 4颗 3D NAND 依次落位",
            "剖开封装可见 4 层堆叠晶圆与 TSV 金柱",
            "\"PCB\" arrow \"Controller + 3D NAND\" arrow \"Heatsink\""
        },
        {
            "#fbbf24",
            "3D V-NAND 立体集群阵列",
            "16 根多晶硅垂直沟道柱穿过 5 层字线 (WL)",
            "每层交叉处包裹 Charge-Trap 电荷俘获环",
            "16 \" Channels\" times 5 \" Wordlines\" = 80 \" Cells\""
        },
        {
            "#22d3ee",
            "写入操作: Program -> 数据 \"0\"",
            "目标字线 WL2 施加 +20V 高压脉冲",
            "沟道电子径向量子隧穿进入电荷俘获环并锁死",
            "V_\"WL2\" = +20\"V\" arrow \"Radial F-N Tunneling\""
        },
        {
            "#34d399",
            "读取操作: 垂直沟道导通判别",
            "未存电荷 (\"1\"): 16 路垂直电流畅通达位线",
            "已存电荷 (\"0\"): WL2 势垒截断电流，位线无信号",
            "V_\"th\"(\"0\") > V_\"read\" > V_\"th\"(\"1\")"
        },
        {
            "#a78bfa",
            "块擦除: Block Erase -> 复位 \"1\"",
            "P型衬底施加 +20V 反向高压，字线接地",
            "俘获环内电子退回垂直沟道并泄放至衬底",
            "V_\"sub\" = +20\"V\", V_\"WL\" = 0\"V\" arrow \"Reset\""
        },
        {
            "#38bdf8",
            "非易失性存储与整机合盖",
            "断电后氧化物势垒牢牢锁住电荷数年不丢失",
            "导热垫、CNC 散热片与固定螺丝精确合盖",
            "\"3D V-NAND\" arrow \"PCIe 4.0 NVMe SSD\""
        }
    }};

    const auto& s = kSpecs[static_cast<std::size_t>(std::clamp(phase, 0, 5))];
    std::ostringstream ss;
    ss << R"TYP(
#set page(width: 470pt, height: 196pt, margin: 0pt, fill: none)
#set text(font: ("HarmonyOS Sans SC", "Noto Sans CJK SC", "DejaVu Sans"), fill: rgb("#f8fafc"))
#box(
  width: 470pt,
  height: 192pt,
  fill: rgb(8, 15, 30, 206),
  stroke: 1.5pt + rgb(")TYP" << s.accent << R"TYP("),
  radius: 14pt,
  inset: (x: 18pt, y: 14pt),
)[
  #stack(spacing: 8pt)[
    #stack(dir: ltr, spacing: 8pt)[
      #box(width: 6pt, height: 22pt, fill: rgb(")TYP" << s.accent << R"TYP("), radius: 3pt)[]
      #text(size: 19pt, weight: "bold", fill: rgb(")TYP" << s.accent << R"TYP("))[)TYP" << s.heading << R"TYP(]
    ]
    #text(size: 14pt, fill: rgb("#e2e8f0"))[)TYP" << s.line1 << R"TYP(]
    #text(size: 14pt, fill: rgb("#cbd5e1"))[)TYP" << s.line2 << R"TYP(]
    #box(fill: rgb(15, 28, 52, 220), radius: 8pt, inset: (x: 10pt, y: 6pt))[
      #text(size: 14pt, fill: rgb("#fef08a"))[$ )TYP" << s.formula << R"TYP( $]
    ]
  ]
]
)TYP";
    return stucanvas::svgx::createSVGXFromTypst(ss.str());
}

// Transparent-background floating bottom-left live state / layer legend card
stucanvas::svgx::SvgXDocument buildBottomLeftStatusCard(int phase) {
    struct StatusSpec {
        const char* label;
        const char* line1;
        const char* line2;
        const char* line3;
        const char* bitText;
        const char* color;
    };
    constexpr std::array<StatusSpec, 6> kStatus{{
        {"硬件装配 · M.2 2280", "1. 基板 + 金手指 + SMD 电容组", "2. 主控 + DRAM + 4颗堆叠 NAND", "3. 导热垫 + CNC 散热片 + 螺丝", "天降精密合装中", "#38bdf8"},
        {"立体集群 · 4x4 V-NAND", "1. P型衬底 + 公共源极铜板 (SL)", "2. 5层字线轨道 (WL0~WL4) + 隔离层", "3. 16路垂直沟道 + 顶部铜位线 (BL)", "逐层无穿模落位", "#fbbf24"},
        {"写入态 · PROGRAM", "WL2 = +20V 强电场激活", "电子由沟道径向隧穿入俘获环", "电荷环点亮为金色储能态", "写入逻辑: \"0\"", "#22d3ee"},
        {"读取态 · READ SENSE", "WL2 = Vread 读取扫描", "前半段未存电荷: 垂直电流畅通", "后半段已存电荷: 沟道势垒截止", "读取: \"1\" vs \"0\"", "#34d399"},
        {"擦除态 · ERASE", "Vsub = +20V / WL = 0V", "俘获环电子退回垂直沟道", "全阵列电荷归零复位", "复位逻辑: \"1\"", "#a78bfa"},
        {"整机合盖 · REASSEMBLY", "微观存储阵列收束入 NAND 封装", "导热垫与散热片重新压合", "M.2 固定螺丝旋紧锁定", "装配完成", "#38bdf8"},
    }};
    const auto& st = kStatus[static_cast<std::size_t>(std::clamp(phase, 0, 5))];
    std::ostringstream ss;
    ss << R"TYP(
#set page(width: 450pt, height: 174pt, margin: 0pt, fill: none)
#set text(font: ("HarmonyOS Sans SC", "Noto Sans CJK SC", "DejaVu Sans"), fill: rgb("#e2e8f0"))
#box(
  width: 450pt,
  height: 170pt,
  fill: rgb(8, 15, 30, 206),
  stroke: 1.5pt + rgb(")TYP" << st.color << R"TYP("),
  radius: 14pt,
  inset: (x: 18pt, y: 14pt),
)[
  #stack(spacing: 8pt)[
    #text(size: 16pt, weight: "bold", fill: rgb(")TYP" << st.color << R"TYP("))[)TYP" << st.label << R"TYP(]
    #line(length: 100%, stroke: 0.8pt + rgb(148, 163, 184, 80))
    #text(size: 13.5pt)[• )TYP" << st.line1 << R"TYP(]
    #text(size: 13.5pt)[• )TYP" << st.line2 << R"TYP(]
    #text(size: 13.5pt)[• )TYP" << st.line3 << R"TYP(]
    #text(size: 15pt, weight: "bold", fill: rgb("#fef08a"))[状态: )TYP" << st.bitText << R"TYP(]
  ]
]
)TYP";
    return stucanvas::svgx::createSVGXFromTypst(ss.str());
}

stucanvas::svgx::SvgXDocument buildBottomTimelineSvg() {
    return stucanvas::svgx::parseSvgX(
        "<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 2464 58'>\n"
        "  <rect x='0' y='0' width='2464' height='58' rx='14' fill='rgba(8,15,30,0.80)' stroke='rgba(148,163,184,0.38)' stroke-width='1.8'/>\n"
        "  <line x1='28' y1='42' x2='2436' y2='42' stroke='rgba(148,163,184,0.28)' stroke-width='6' stroke-linecap='round'/>\n"
        "  <line id='progressBar' x1='28' y1='42' x2='2436' y2='42' stroke='#38bdf8' stroke-width='6' stroke-linecap='round'/>\n"
        "  <g font-family='DejaVu Sans' font-size='16' font-weight='bold'>\n"
        "    <text x='28' y='26' fill='#38bdf8'>01 SSD 天降装配与拆解 (0-12s)</text>\n"
        "    <text x='636' y='26' fill='#fbbf24'>02 3D V-NAND 集群逐层落位 (12-24s)</text>\n"
        "    <text x='1244' y='26' fill='#22d3ee'>03 写入/读取量子隧穿 (24-36s)</text>\n"
        "    <text x='1852' y='26' fill='#a78bfa'>04 擦除与整机合盖 (36-48s)</text>\n"
        "  </g>\n"
        "</svg>\n");
}

} // namespace

int main(int argc, char** argv) {
    using namespace stucanvas::geometry;
    using namespace stucanvas::art;
    using namespace stucanvas::graphics;
    using namespace stucanvas::svgx;

    std::int64_t singleFrame = -1;
    std::int64_t rangeStart = -1;
    std::int64_t rangeEnd = -1;
    std::uint32_t rtSamples = 16;
    bool renderVideo = false;
    bool smokePreview = false;
    std::string singleOutPath = "export/ssd_cycles_test.png";
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--single-frame" && i + 1 < argc) {
            singleFrame = std::stoll(argv[++i]);
        } else if (arg == "--frame-range" && i + 2 < argc) {
            rangeStart = std::stoll(argv[++i]);
            rangeEnd = std::stoll(argv[++i]);
        } else if (arg == "--samples" && i + 1 < argc) {
            rtSamples = static_cast<std::uint32_t>(std::stoul(argv[++i]));
        } else if (arg == "--out" && i + 1 < argc) {
            singleOutPath = argv[++i];
        } else if (arg == "--render-video") {
            renderVideo = true;
        } else if (arg == "--smoke-preview") {
            smokePreview = true;
        }
    }

    const bool interactivePreview = (!renderVideo && singleFrame < 0 && rangeStart < 0);

    fs::create_directories("export");
    const std::string outputPath = "export/ssd_transistor_tutorial.mp4";

    GraphicsHub hub(GraphicsHubConfig{
        .enableValidation = false,
        .enableWindowPresentation = interactivePreview,
    });

    // -------------------------------------------------------------------------
    // 1. Build Unit 3D Primitives (Zero clipping via exact bounding math)
    // -------------------------------------------------------------------------
    GeometryGraph geom(96);
    const auto unitBox = geom.createBoxMesh3({.size = {1.0, 1.0, 1.0}, .centered = true});
    const auto unitCyl = geom.createCylinderMesh3({.height = 1.0, .radiusLow = 0.5, .radiusHigh = 0.5, .circularSegments = 36, .centered = true}); // centered cylinder along Z
    const auto electronMesh = geom.createSphereMesh3({.radius = 0.055, .circularSegments = 18});
    const auto groundPlane = geom.createPlane3PointNormal({.pointId = geom.createPoint3({0.0, -2.20, 0.0}), .normal = {0.0, 1.0, 0.0}});

    for (const auto id : {unitBox, unitCyl, electronMesh, groundPlane}) {
        geom.evaluate(id);
    }

    // -------------------------------------------------------------------------
    // 2. Pure PBR Materials ONLY (Zero procedural textures!)
    // -------------------------------------------------------------------------
    ArtStore art;
    applyThreePointStudioLighting(art);
    {
        EnvironmentNode env = art.environment();
        env.skyColor = {0.14f, 0.22f, 0.36f};
        env.horizonColor = {0.18f, 0.25f, 0.38f};
        env.groundColor = {0.04f, 0.06f, 0.10f};
        env.ambientColor = {0.18f, 0.24f, 0.34f};
        env.iblIntensity = 36000.0f;
        art.setEnvironment(env);

        LightNode keyTop{};
        keyTop.kind = LightKind::Directional;
        keyTop.direction = {-0.45, -0.85, -0.45};
        keyTop.color = {1.0f, 0.98f, 0.94f};
        keyTop.intensity = 90000.0f;
        keyTop.castShadows = true;
        static_cast<void>(art.addLight(keyTop));

        LightNode frontFill{};
        frontFill.kind = LightKind::Point;
        frontFill.position = {3.5, 3.8, 5.2};
        frontFill.color = {0.55f, 0.85f, 1.0f};
        frontFill.intensity = 180000.0f;
        frontFill.falloff = 24.0;
        static_cast<void>(art.addLight(frontFill));

        LightNode rimWarm{};
        rimWarm.kind = LightKind::Point;
        rimWarm.position = {-4.5, 3.0, -4.0};
        rimWarm.color = {1.0f, 0.78f, 0.42f};
        rimWarm.intensity = 150000.0f;
        rimWarm.falloff = 24.0;
        static_cast<void>(art.addLight(rimWarm));
    }

    auto makePbr = [&](std::array<float, 4> color, float metallic, float roughness,
                       float clearCoat = 0.0f, float anisotropy = 0.0f,
                       std::array<float, 3> emissive = {0.0f, 0.0f, 0.0f}, float emissiveInt = 0.0f) {
        MaterialNode m{};
        m.baseColor = color;
        m.metallic = metallic;
        m.roughness = roughness;
        m.clearCoat = clearCoat;
        m.clearCoatRoughness = 0.05f;
        m.anisotropy = anisotropy;
        m.emissive = emissive;
        m.emissiveIntensity = emissiveInt;
        return art.addMaterial(m);
    };

    // Studio grid floor (pure PBR planeStyle, no texture map)
    std::uint32_t groundMatId = 0;
    {
        MaterialNode m{};
        m.baseColor = {0.04f, 0.07f, 0.13f, 1.0f};
        m.roughness = 0.72f;
        m.metallic = 0.15f;
        m.planeStyle.halfExtent = 36.0;
        m.planeStyle.gridOverlay = true;
        m.planeStyle.tintColor = {0.10f, 0.24f, 0.42f, 0.75f};
        groundMatId = art.addMaterial(m);
    }

    const std::uint32_t pcbMatId       = makePbr({0.04f, 0.24f, 0.20f, 1.0f}, 0.12f, 0.48f, 0.35f);
    const std::uint32_t goldMatId      = makePbr({0.98f, 0.78f, 0.22f, 1.0f}, 0.98f, 0.14f, 0.40f);
    const std::uint32_t copperMatId    = makePbr({0.92f, 0.48f, 0.25f, 1.0f}, 0.96f, 0.18f, 0.20f, 0.50f);
    const std::uint32_t heatsinkMatId  = makePbr({0.26f, 0.31f, 0.40f, 1.0f}, 0.92f, 0.26f, 0.15f, 0.65f);
    const std::uint32_t ihsMatId       = makePbr({0.78f, 0.82f, 0.88f, 1.0f}, 0.96f, 0.18f, 0.30f, 0.40f);
    const std::uint32_t epoxyMatId     = makePbr({0.08f, 0.09f, 0.12f, 1.0f}, 0.05f, 0.52f);
    const std::uint32_t thermalMatId   = makePbr({0.20f, 0.62f, 0.86f, 1.0f}, 0.05f, 0.35f, 0.65f);
    const std::uint32_t siliconDieMat  = makePbr({0.14f, 0.28f, 0.56f, 1.0f}, 0.86f, 0.12f, 0.90f);
    const std::uint32_t ceramicCapMat  = makePbr({0.66f, 0.45f, 0.28f, 1.0f}, 0.10f, 0.42f, 0.20f);
    const std::uint32_t pSubMatId      = makePbr({0.16f, 0.22f, 0.34f, 1.0f}, 0.65f, 0.24f, 0.50f);
    const std::uint32_t pSubEraseMat   = makePbr({0.24f, 0.20f, 0.52f, 1.0f}, 0.55f, 0.24f, 0.50f, 0.0f, {0.55f, 0.30f, 1.0f}, 1.8f);
    const std::uint32_t spacerOxideMat = makePbr({0.28f, 0.72f, 0.90f, 1.0f}, 0.08f, 0.12f, 0.95f);
    const std::uint32_t channelMatId   = makePbr({0.18f, 0.52f, 0.76f, 1.0f}, 0.45f, 0.22f, 0.40f);
    const std::uint32_t channelOnMat   = makePbr({0.16f, 0.92f, 0.66f, 1.0f}, 0.25f, 0.14f, 0.60f, 0.0f, {0.14f, 0.95f, 0.65f}, 2.2f);
    const std::uint32_t wlIdleMatId    = makePbr({0.58f, 0.64f, 0.74f, 1.0f}, 0.92f, 0.22f, 0.20f, 0.50f);
    const std::uint32_t wlActiveMatId  = makePbr({0.95f, 0.56f, 0.18f, 1.0f}, 0.85f, 0.18f, 0.30f, 0.0f, {1.0f, 0.45f, 0.10f}, 2.4f);
    const std::uint32_t electronMatId  = makePbr({0.35f, 0.96f, 1.0f, 1.0f}, 0.10f, 0.08f, 0.0f, 0.0f, {0.20f, 0.88f, 1.0f}, 4.8f);

    // 17-step smooth Charge-Trap Collar PBR palette (idle bronze -> charged glowing gold)
    std::array<std::uint32_t, 17> trapCollarLevels{};
    for (int i = 0; i < 17; ++i) {
        const float u = static_cast<float>(i) / 16.0f;
        trapCollarLevels[static_cast<std::size_t>(i)] = makePbr(
            {0.82f + 0.16f * u, 0.58f + 0.22f * u, 0.18f, 1.0f},
            0.84f, 0.18f, 0.70f, 0.0f,
            {1.0f, 0.68f, 0.12f}, u * 3.0f);
    }

    // -------------------------------------------------------------------------
    // 3. Pre-compile Floating Transparent Typst & SVGX Overlays
    // -------------------------------------------------------------------------
    const std::array<SvgXDocument, 4> chapterBadges{
        buildChapterBadge(0),
        buildChapterBadge(1),
        buildChapterBadge(2),
        buildChapterBadge(3),
    };
    const std::array<SvgXDocument, 6> sideCallouts{
        buildSideCallout(0),
        buildSideCallout(1),
        buildSideCallout(2),
        buildSideCallout(3),
        buildSideCallout(4),
        buildSideCallout(5),
    };
    const std::array<SvgXDocument, 6> bottomStatusCards{
        buildBottomLeftStatusCard(0),
        buildBottomLeftStatusCard(1),
        buildBottomLeftStatusCard(2),
        buildBottomLeftStatusCard(3),
        buildBottomLeftStatusCard(4),
        buildBottomLeftStatusCard(5),
    };
    SvgXDocument timelineDoc = buildBottomTimelineSvg();
    SvgXNode* progressNode = findSvgXNodeById(timelineDoc.root, "progressBar");

    VideoEncoderHandle enc{};
    if (renderVideo) {
        enc = hub.createVideoEncoder(VideoEncodeConfig{
            .outputPath = outputPath,
            .width = kWidth,
            .height = kHeight,
            .fps = kFps,
            .bitrate = 32000000,
            .gopSize = kFps,
            .codec = VideoCodecKind::H264,
        });
    }

    PresentWindowHandle previewWin{};
    std::uint32_t winW = 1600;
    std::uint32_t winH = 900;
    if (interactivePreview) {
        previewWin = hub.createPresentWindow(PresentWindowConfig{
            .title = "StuCanvas SSD & 3D V-NAND Inspector (ImGui + Filament/Cycles)",
            .width = winW,
            .height = winH,
            .resizable = true,
            .presentMode = WindowPresentMode::VSync,
        });
    }

    int lastChapter = -1;
    int lastPhase = -1;
    GpuImageHandle badgeLayer{};
    GpuImageHandle calloutLayer{};
    GpuImageHandle statusLayer{};

    const std::uint64_t fStart = (singleFrame >= 0) ? static_cast<std::uint64_t>(singleFrame)
                                 : (rangeStart >= 0 ? static_cast<std::uint64_t>(rangeStart) : 0ULL);
    const std::uint64_t fEnd = (singleFrame >= 0) ? (fStart + 1ULL)
                               : (rangeEnd > rangeStart ? static_cast<std::uint64_t>(rangeEnd) : kTotalFrames);

    if (!interactivePreview) {
        std::cout << "Rendering " << (fEnd - fStart) << " frame(s) (2560x1440 2K @ 30fps, backend=Cycles, samples="
                  << rtSamples << ", Pure PBR)...\n";
    }

    // Interactive preview state
    int curFrame = 180;
    bool playing = false;
    float playSpeed = 1.0f;
    double playAccum = 0.0;
    bool useCyclesPreview = true;
    int previewSamples = static_cast<int>(rtSamples);
    bool showAnnotations = true;
    bool overrideCamera = false;
    float camOrbitOv = 0.85f;
    float camHeightOv = 2.0f;
    float camRadiusOv = 6.0f;
    bool exportReq = false;

    int cachedFrame = -1;
    bool cachedUseCycles = false;
    int cachedSamples = -1;
    bool cachedShowAnn = true;
    bool cachedCamOv = false;
    float cachedOrbit = 0.0f, cachedHeight = 0.0f, cachedRadius = 0.0f;
    GpuImageHandle cachedSceneImg{};

    auto prevTick = std::chrono::steady_clock::now();
    int smokeTicks = 0;

    for (std::uint64_t fLoop = fStart; interactivePreview ? hub.presentWindowAlive(previewWin) : (fLoop < fEnd); ++fLoop) {
        if (interactivePreview) {
            const auto events = hub.pollWindowEvents();
            for (const auto& ev : events) {
                if (ev.resized && ev.width > 0 && ev.height > 0) {
                    winW = ev.width;
                    winH = ev.height;
                }
            }
            if (!hub.presentWindowAlive(previewWin)) {
                break;
            }
            const auto now = std::chrono::steady_clock::now();
            const double dt = std::chrono::duration<double>(now - prevTick).count();
            prevTick = now;
            if (playing) {
                playAccum += dt * static_cast<double>(kFps) * static_cast<double>(playSpeed);
                const int adv = static_cast<int>(playAccum);
                if (adv > 0) {
                    playAccum -= static_cast<double>(adv);
                    curFrame = (curFrame + adv) % static_cast<int>(kTotalFrames);
                }
            }
        }
        const std::uint64_t f = interactivePreview ? static_cast<std::uint64_t>(std::clamp(curFrame, 0, static_cast<int>(kTotalFrames - 1))) : fLoop;
        const double t = static_cast<double>(f) / static_cast<double>(kFps);
        const int chapter = std::clamp(static_cast<int>(t / 12.0), 0, 3);
        int phase = 0;
        if (t < 12.0) phase = 0;
        else if (t < 24.0) phase = 1;
        else if (t < 30.0) phase = 2;
        else if (t < 36.0) phase = 3;
        else if (t < 42.0) phase = 4;
        else phase = 5;

        const bool needSceneRender = !interactivePreview || cachedSceneImg.slot == 0 ||
            cachedFrame != curFrame || cachedUseCycles != useCyclesPreview ||
            (useCyclesPreview && cachedSamples != previewSamples) ||
            cachedCamOv != overrideCamera ||
            (overrideCamera && (cachedOrbit != camOrbitOv || cachedHeight != camHeightOv || cachedRadius != camRadiusOv));

        GpuImageHandle finalFrame = cachedSceneImg;
        if (needSceneRender) {
            if (chapter != lastChapter) {
                badgeLayer = hub.renderSvgX(680, 132, chapterBadges[static_cast<std::size_t>(chapter)]);
                lastChapter = chapter;
            }
            if (phase != lastPhase) {
                calloutLayer = hub.renderSvgX(470, 196, sideCallouts[static_cast<std::size_t>(phase)]);
                statusLayer = hub.renderSvgX(450, 174, bottomStatusCards[static_cast<std::size_t>(phase)]);
                lastPhase = phase;
            }
            if (progressNode != nullptr) {
                setSvgXNodeTrimPath(*progressNode, 0.0, std::max(0.002, t / static_cast<double>(kDurationSec)), false);
            }
            const GpuImageHandle timelineLayer = (!interactivePreview || showAnnotations)
                ? hub.renderSvgX(2464, 58, timelineDoc)
                : GpuImageHandle{};
            ArtScene3DConfig sc{};
            sc.backend = (interactivePreview && !useCyclesPreview) ? Scene3DBackend::Filament : Scene3DBackend::Cycles;
            sc.rayTraceSamples = interactivePreview ? static_cast<std::uint32_t>(previewSamples) : rtSamples;
            sc.rayTraceMaxBounces = 6;
            sc.rayTraceDenoise = true;
            sc.msaaSamples = 4;
            sc.clearColor = {0.03f, 0.05f, 0.10f, 1.0f};
            sc.camera.fovDegrees = 38.0;

            if (sc.backend == Scene3DBackend::Cycles) {
                sc.items.push_back({
                    .geometryNodeId = unitBox,
                    .modelMatrix = makeTransform(0.0, -2.25, 0.0, 48.0, 0.10, 48.0),
                    .overrideMaterialId = groundMatId,
                });
            } else {
                sc.items.push_back({
                    .geometryNodeId = groundPlane,
                    .modelMatrix = Mat4d::identity(),
                    .overrideMaterialId = groundMatId,
                });
            }

        // ---------------------------------------------------------------------
        // Scene A: M.2 2280 NVMe SSD Sky-Drop Assembly & Cutaway (0..12.6s & 42..48s)
        // Strict non-clipping Y-coordinates:
        //   PCB: [-0.55, -0.45]
        //   ICs on PCB top (-0.45): CTRL[-0.45,-0.31], DRAM[-0.45,-0.35], NAND[-0.45,-0.34]
        //   Hero NAND Cutaway: base[-0.45,-0.41], 4 dies[-0.405..-0.275], lid[-0.265,-0.215]
        //   Thermal Pad: [-0.205, -0.155], Heatsink Base: [-0.150, -0.050], Fins: [-0.050, +0.130]
        // ---------------------------------------------------------------------
        const bool showSsd = (t < 12.6) || (t >= 42.0);
        if (showSsd) {
            double scSsd = 1.0;
            double liftPcb = 0.0, liftChips = 0.0, liftDies = 0.0, liftLid = 0.0, liftPad = 0.0, liftHs = 0.0, liftScrew = 0.0;
            double screwSpin = 0.0;

            if (t < 12.6) {
                // 0..6.5s: Sky-drop assembly from above -> 6.5..10.5s: exploded inspection -> 10.5..12.6s: zoom out
                if (t < 6.5) {
                    liftPcb   = (1.0 - remapDrop(t, 0.0, 1.2)) * 3.8;
                    liftChips = (1.0 - remapDrop(t, 1.0, 2.4)) * 4.5;
                    liftDies  = (1.0 - remapDrop(t, 1.8, 3.2)) * 5.0;
                    liftLid   = (1.0 - remapDrop(t, 2.8, 4.0)) * 5.2;
                    liftPad   = (1.0 - remapDrop(t, 3.6, 4.7)) * 5.2;
                    liftHs    = (1.0 - remapDrop(t, 4.3, 5.6)) * 5.5;
                    const double scrP = remapDrop(t, 5.2, 6.4);
                    liftScrew = (1.0 - scrP) * 4.8;
                    screwSpin = scrP * 12.0;
                } else {
                    const double exp = remapSmooth(t, 6.6, 9.2);
                    liftLid   = exp * 0.62;
                    liftDies  = exp * 0.16;
                    liftPad   = exp * 1.05;
                    liftHs    = exp * 1.65;
                    liftScrew = exp * 2.10;
                    screwSpin = 12.0 - exp * 10.0;
                    scSsd = lerp(1.0, 0.10, remapSmooth(t, 10.6, 12.6));
                }
            } else {
                // 42..48s: Zoom back in and slam/lock Heatsink + Thermal Pad + Screw cleanly onto SSD
                scSsd = lerp(0.10, 1.0, remapSmooth(t, 42.0, 43.4));
                const double close = 1.0 - remapDrop(t, 43.4, 46.8);
                liftLid   = close * 0.55;
                liftPad   = close * 1.05;
                liftHs    = close * 1.65;
                const double scrClose = 1.0 - remapDrop(t, 45.8, 47.6);
                liftScrew = scrClose * 2.20;
                screwSpin = (1.0 - scrClose) * 14.0;
            }

            // Main PCB (-0.50 center, h=0.10 -> [-0.55, -0.45])
            sc.items.push_back({
                .geometryNodeId = unitBox,
                .modelMatrix = makeTransform(0.0, (-0.50 + liftPcb) * scSsd, 0.0, 5.2 * scSsd, 0.10 * scSsd, 1.65 * scSsd),
                .overrideMaterialId = pcbMatId,
            });
            // M-Key Gold Fingers on left edge (x=-2.74, outside PCB [-2.60, +2.60])
            for (int pin = 0; pin < 12; ++pin) {
                if (pin == 3) continue; // M-key notch
                const double pz = -0.68 + static_cast<double>(pin) * 0.12;
                sc.items.push_back({
                    .geometryNodeId = unitBox,
                    .modelMatrix = makeTransform(-2.74 * scSsd, (-0.50 + liftPcb) * scSsd, pz * scSsd, 0.28 * scSsd, 0.108 * scSsd, 0.072 * scSsd),
                    .overrideMaterialId = goldMatId,
                });
            }
            // NVMe Controller: substrate + metal IHS (flush on PCB top -0.45)
            sc.items.push_back({
                .geometryNodeId = unitBox,
                .modelMatrix = makeTransform(-1.65 * scSsd, (-0.425 + liftChips) * scSsd, 0.0, 0.96 * scSsd, 0.05 * scSsd, 0.96 * scSsd),
                .overrideMaterialId = epoxyMatId,
            });
            sc.items.push_back({
                .geometryNodeId = unitBox,
                .modelMatrix = makeTransform(-1.65 * scSsd, (-0.355 + liftChips) * scSsd, 0.0, 0.84 * scSsd, 0.09 * scSsd, 0.84 * scSsd),
                .overrideMaterialId = ihsMatId,
            });
            // DRAM Cache IC
            sc.items.push_back({
                .geometryNodeId = unitBox,
                .modelMatrix = makeTransform(-0.68 * scSsd, (-0.40 + liftChips) * scSsd, 0.0, 0.64 * scSsd, 0.10 * scSsd, 0.88 * scSsd),
                .overrideMaterialId = epoxyMatId,
            });
            // PMIC + Inductor + 8 SMD Ceramic Caps
            sc.items.push_back({
                .geometryNodeId = unitBox,
                .modelMatrix = makeTransform(-1.65 * scSsd, (-0.415 + liftChips) * scSsd, -0.62 * scSsd, 0.34 * scSsd, 0.07 * scSsd, 0.24 * scSsd),
                .overrideMaterialId = heatsinkMatId,
            });
            for (int c = 0; c < 8; ++c) {
                const double cx = -2.25 + static_cast<double>(c) * 0.22;
                sc.items.push_back({
                    .geometryNodeId = unitBox,
                    .modelMatrix = makeTransform(cx * scSsd, (-0.425 + liftChips) * scSsd, 0.65 * scSsd, 0.12 * scSsd, 0.05 * scSsd, 0.08 * scSsd),
                    .overrideMaterialId = ceramicCapMat,
                });
            }
            // 2x Standard 3D NAND Packages
            for (const double nx : {0.15, 0.98}) {
                sc.items.push_back({
                    .geometryNodeId = unitBox,
                    .modelMatrix = makeTransform(nx * scSsd, (-0.395 + liftChips) * scSsd, 0.0, 0.72 * scSsd, 0.11 * scSsd, 1.24 * scSsd),
                    .overrideMaterialId = epoxyMatId,
                });
            }
            // Hero Cutaway NAND Package (x = 1.92): substrate + 4 stacked dies + TSV gold pillars + removable lid
            sc.items.push_back({
                .geometryNodeId = unitBox,
                .modelMatrix = makeTransform(1.92 * scSsd, (-0.43 + liftChips) * scSsd, 0.0, 0.96 * scSsd, 0.04 * scSsd, 1.28 * scSsd),
                .overrideMaterialId = pcbMatId,
            });
            for (int d = 0; d < 4; ++d) {
                const double dy = -0.396 + static_cast<double>(d) * 0.036 + liftDies * (1.0 + d * 0.28);
                sc.items.push_back({
                    .geometryNodeId = unitBox,
                    .modelMatrix = makeTransform(1.92 * scSsd, dy * scSsd, 0.0, (0.82 - d * 0.03) * scSsd, 0.026 * scSsd, (1.10 - d * 0.03) * scSsd),
                    .overrideMaterialId = siliconDieMat,
                });
            }
            for (int v = 0; v < 4; ++v) {
                const double vz = -0.42 + static_cast<double>(v) * 0.28;
                sc.items.push_back({
                    .geometryNodeId = unitCyl,
                    .modelMatrix = makeTransform(2.36 * scSsd, (-0.34 + liftDies * 1.4) * scSsd, vz * scSsd, 0.04 * scSsd, 0.04 * scSsd, 0.14 * scSsd, kPi * 0.5, 0.0, 0.0),
                    .overrideMaterialId = goldMatId,
                });
            }
            sc.items.push_back({
                .geometryNodeId = unitBox,
                .modelMatrix = makeTransform(1.92 * scSsd, (-0.24 + liftLid) * scSsd, 0.0, 0.96 * scSsd, 0.05 * scSsd, 1.28 * scSsd),
                .overrideMaterialId = epoxyMatId,
            });
            // Thermal Pad (sits above all chips, zero clipping)
            sc.items.push_back({
                .geometryNodeId = unitBox,
                .modelMatrix = makeTransform(0.05 * scSsd, (-0.18 + liftPad) * scSsd, 0.0, 4.45 * scSsd, 0.05 * scSsd, 1.44 * scSsd),
                .overrideMaterialId = thermalMatId,
            });
            // CNC Heatsink Base + 6 Cooling Fins (sits flush above Thermal Pad)
            sc.items.push_back({
                .geometryNodeId = unitBox,
                .modelMatrix = makeTransform(0.05 * scSsd, (-0.10 + liftHs) * scSsd, 0.0, 4.65 * scSsd, 0.10 * scSsd, 1.56 * scSsd),
                .overrideMaterialId = heatsinkMatId,
            });
            for (int fin = 0; fin < 6; ++fin) {
                const double fz = -0.625 + static_cast<double>(fin) * 0.25;
                sc.items.push_back({
                    .geometryNodeId = unitBox,
                    .modelMatrix = makeTransform(0.05 * scSsd, (0.04 + liftHs) * scSsd, fz * scSsd, 4.65 * scSsd, 0.18 * scSsd, 0.09 * scSsd),
                    .overrideMaterialId = heatsinkMatId,
                });
            }
            // M.2 Standoff Screw at x = 2.52 (outside heatsink x <= 2.375)
            sc.items.push_back({
                .geometryNodeId = unitCyl,
                .modelMatrix = makeTransform(2.52 * scSsd, (-0.40 + liftScrew) * scSsd, 0.0, 0.26 * scSsd, 0.26 * scSsd, 0.06 * scSsd, kPi * 0.5, screwSpin, 0.0),
                .overrideMaterialId = ihsMatId,
            });
            sc.items.push_back({
                .geometryNodeId = unitCyl,
                .modelMatrix = makeTransform(2.52 * scSsd, (-0.49 + liftScrew) * scSsd, 0.0, 0.10 * scSsd, 0.10 * scSsd, 0.12 * scSsd, kPi * 0.5, screwSpin, 0.0),
                .overrideMaterialId = ihsMatId,
            });
        }

        // ---------------------------------------------------------------------
        // Scene B: 3D V-NAND 4x4 Cluster Array Sky-Drop Assembly & Physics (11.5..42.4s)
        // Strict non-clipping Y-coordinates:
        //   P-Well Base:   [-1.90, -1.54]
        //   Source Line:   [-1.54, -1.40]
        //   16 Channels:   [-1.40, +1.06] (radius 0.10)
        //   5 Wordlines L: y_L = -0.92 + L * 0.42 (rails width_z=0.22, h=0.14; Charge-Trap collars r=0.19, h=0.16)
        //   16 BL Vias:    [+1.06, +1.30] (radius 0.08)
        //   4 Gold BLs:    [+1.30, +1.42]
        // ---------------------------------------------------------------------
        const bool showCluster = (t >= 11.4 && t < 42.6);
        if (showCluster) {
            const double arrScale = (t < 12.8)
                ? lerp(0.12, 1.0, remapSmooth(t, 11.4, 12.8))
                : (t > 41.4 ? lerp(1.0, 0.12, remapSmooth(t, 41.4, 42.6)) : 1.0);

            const double subDrop = (1.0 - remapDrop(t, 12.0, 13.4)) * 4.2;
            const double slDrop  = (1.0 - remapDrop(t, 13.0, 14.3)) * 4.5;
            const double chDrop  = (1.0 - remapDrop(t, 14.0, 16.0)) * 5.0;
            const double blDrop  = (1.0 - remapDrop(t, 21.2, 23.2)) * 4.8;

            // Dynamic physics states
            double trapCharge = 0.0;
            bool wl2Active = false;
            bool pSubErase = false;
            bool channelConducting = false;

            if (t >= 24.0 && t < 30.0) {
                // Program: WL2 = +20V, electrons tunnel into Charge-Trap collars
                wl2Active = true;
                trapCharge = remapSmooth(t, 25.0, 29.5);
                channelConducting = true;
            } else if (t >= 30.0 && t < 36.0) {
                // Read: 30-33s Erased ("1", empty collars, conducting); 33-36s Programmed ("0", charged collars, blocked)
                const bool stateZero = (t >= 33.0);
                trapCharge = stateZero ? 1.0 : 0.0;
                channelConducting = !stateZero;
            } else if (t >= 36.0 && t < 42.0) {
                // Erase: P-Well +20V, electrons leave Charge-Trap collars
                pSubErase = true;
                trapCharge = 1.0 - remapSmooth(t, 36.6, 41.0);
            }

            const std::size_t trapIdx = std::min<std::size_t>(16U, static_cast<std::size_t>(std::llround(clamp01(trapCharge) * 16.0)));
            const std::uint32_t curTrapMat = trapCollarLevels[trapIdx];

            // 1. P-Well Silicon Base
            sc.items.push_back({
                .geometryNodeId = unitBox,
                .modelMatrix = makeTransform(0.0, (-1.72 + subDrop) * arrScale, 0.0, 5.0 * arrScale, 0.36 * arrScale, 5.0 * arrScale),
                .overrideMaterialId = pSubErase ? pSubEraseMat : pSubMatId,
            });
            // 2. Common Source Line (SL) Copper Plate (flush on P-Well top -1.54)
            if (t >= 12.9) {
                sc.items.push_back({
                    .geometryNodeId = unitBox,
                    .modelMatrix = makeTransform(0.0, (-1.47 + slDrop) * arrScale, 0.0, 4.4 * arrScale, 0.14 * arrScale, 4.4 * arrScale),
                    .overrideMaterialId = copperMatId,
                });
            }

            // 3. 16 Vertical Polysilicon Channel Pillars (4x4 cluster)
            constexpr std::array<double, 4> kGrid{-1.35, -0.45, 0.45, 1.35};
            if (t >= 13.9) {
                for (int ix = 0; ix < 4; ++ix) {
                    for (int iz = 0; iz < 4; ++iz) {
                        const double stag = (ix * 4 + iz) * 0.06;
                        const double pDrop = (1.0 - remapDrop(t, 14.0 + stag, 15.6 + stag)) * 5.2;
                        sc.items.push_back({
                            .geometryNodeId = unitCyl,
                            .modelMatrix = makeTransform(kGrid[ix] * arrScale, (-0.17 + pDrop) * arrScale, kGrid[iz] * arrScale,
                                                         0.20 * arrScale, 0.20 * arrScale, 2.46 * arrScale, kPi * 0.5, 0.0, 0.0),
                            .overrideMaterialId = channelConducting ? channelOnMat : channelMatId,
                        });
                    }
                }
            }

            // 4. 5 Stacked Wordline Layers (WL0..WL4) with slim rails + concentric Charge-Trap collars (zero clipping!)
            for (int l = 0; l < 5; ++l) {
                const double tDrop0 = 16.0 + l * 0.95;
                if (t < tDrop0 - 0.1) continue;
                const double wDrop = (1.0 - remapDrop(t, tDrop0, tDrop0 + 1.1)) * 4.8;
                const double ly = -0.92 + static_cast<double>(l) * 0.42 + wDrop;
                const bool isHeroWl = (l == 2);
                const std::uint32_t curWlMat = (isHeroWl && wl2Active) ? wlActiveMatId : wlIdleMatId;
                const std::uint32_t collarMat = (isHeroWl || trapCharge > 0.05) ? curTrapMat : trapCollarLevels[0];

                // 4 slim Wordline rails along X (one per Z row), plus 1 cross-bus along Z at x = -1.95
                for (int iz = 0; iz < 4; ++iz) {
                    sc.items.push_back({
                        .geometryNodeId = unitBox,
                        .modelMatrix = makeTransform(0.0, ly * arrScale, kGrid[iz] * arrScale, 3.90 * arrScale, 0.12 * arrScale, 0.16 * arrScale),
                        .overrideMaterialId = curWlMat,
                    });
                    // Thin oxide spacer bar cleanly between WL layers
                    if (l < 4) {
                        sc.items.push_back({
                            .geometryNodeId = unitBox,
                            .modelMatrix = makeTransform(0.0, (ly + 0.21) * arrScale, kGrid[iz] * arrScale, 3.60 * arrScale, 0.05 * arrScale, 0.12 * arrScale),
                            .overrideMaterialId = spacerOxideMat,
                        });
                    }
                }
                sc.items.push_back({
                    .geometryNodeId = unitBox,
                    .modelMatrix = makeTransform(-1.95 * arrScale, ly * arrScale, 0.0, 0.18 * arrScale, 0.14 * arrScale, 3.20 * arrScale),
                    .overrideMaterialId = curWlMat,
                });

                // 16 Concentric Charge-Trap Collars around the 16 Channel Pillars
                for (int ix = 0; ix < 4; ++ix) {
                    for (int iz = 0; iz < 4; ++iz) {
                        sc.items.push_back({
                            .geometryNodeId = unitCyl,
                            .modelMatrix = makeTransform(kGrid[ix] * arrScale, ly * arrScale, kGrid[iz] * arrScale,
                                                         0.38 * arrScale, 0.38 * arrScale, 0.17 * arrScale, kPi * 0.5, 0.0, 0.0),
                            .overrideMaterialId = collarMat,
                        });
                    }
                }
            }

            // 5. Overhead Bitline Vias & 4 Gold Bitline Busbars (BL0..BL3)
            if (t >= 21.1) {
                for (int ix = 0; ix < 4; ++ix) {
                    sc.items.push_back({
                        .geometryNodeId = unitBox,
                        .modelMatrix = makeTransform(kGrid[ix] * arrScale, (1.36 + blDrop) * arrScale, 0.0, 0.22 * arrScale, 0.12 * arrScale, 3.40 * arrScale),
                        .overrideMaterialId = goldMatId,
                    });
                    for (int iz = 0; iz < 4; ++iz) {
                        sc.items.push_back({
                            .geometryNodeId = unitCyl,
                            .modelMatrix = makeTransform(kGrid[ix] * arrScale, (1.18 + blDrop) * arrScale, kGrid[iz] * arrScale,
                                                         0.14 * arrScale, 0.14 * arrScale, 0.24 * arrScale, kPi * 0.5, 0.0, 0.0),
                            .overrideMaterialId = copperMatId,
                        });
                    }
                }
            }

            // 6. Quantum Tunneling & Vertical Channel Electrons across the 4x4 Cluster (Ch3 & Ch4)
            if (t >= 24.0 && t < 41.2) {
                const double wl2Y = -0.92 + 2.0 * 0.42; // -0.08
                for (int ix = 0; ix < 4; ++ix) {
                    for (int iz = 0; iz < 4; ++iz) {
                        const int idx = ix * 4 + iz;
                        const double phOff = static_cast<double>(idx) / 16.0;
                        const double px = kGrid[ix];
                        const double pz = kGrid[iz];

                        if (t < 30.0) {
                            // Program: electrons rise from SL (-1.35) to WL2 (-0.08), then tunnel radially outward into Charge-Trap collar!
                            const double u = clamp01((t - 24.2 - phOff * 1.6) / 2.8);
                            const double rise = clamp01(u * 2.0);
                            const double rad  = clamp01((u - 0.5) * 2.0);
                            const double ey = lerp(-1.35, wl2Y, smoothstep01(rise));
                            const double rOff = lerp(0.0, 0.24, smoothstep01(rad));
                            const double ang = static_cast<double>(idx) * 1.1 + t * 4.0;
                            sc.items.push_back({
                                .geometryNodeId = electronMesh,
                                .modelMatrix = makeTransform((px + rOff * std::cos(ang)) * arrScale, ey * arrScale, (pz + rOff * std::sin(ang)) * arrScale,
                                                             arrScale, arrScale, arrScale),
                                .overrideMaterialId = electronMatId,
                            });
                        } else if (t < 33.0) {
                            // Read "1" (Erased): electrons stream upward from SL (-1.35) to BL (+1.28)
                            const double u = std::fmod((t - 30.0) * 0.9 + phOff, 1.0);
                            const double ey = lerp(-1.35, 1.28, u);
                            sc.items.push_back({
                                .geometryNodeId = electronMesh,
                                .modelMatrix = makeTransform(px * arrScale, ey * arrScale, (pz + 0.14) * arrScale,
                                                             0.95 * arrScale, 0.95 * arrScale, 0.95 * arrScale),
                                .overrideMaterialId = electronMatId,
                            });
                        } else if (t < 36.0) {
                            // Read "0" (Programmed): electrons orbit trapped inside WL2 collar + channel stream bounces below WL2!
                            const double ang = t * 5.0 + static_cast<double>(idx);
                            sc.items.push_back({
                                .geometryNodeId = electronMesh,
                                .modelMatrix = makeTransform((px + 0.23 * std::cos(ang)) * arrScale, wl2Y * arrScale, (pz + 0.23 * std::sin(ang)) * arrScale,
                                                             0.9 * arrScale, 0.9 * arrScale, 0.9 * arrScale),
                                .overrideMaterialId = electronMatId,
                            });
                            if (idx % 2 == 0) {
                                const double bounce = std::abs(std::sin((t - 33.0) * 3.6 + phOff * kPi));
                                const double eyBlock = lerp(-1.35, wl2Y - 0.22, bounce);
                                sc.items.push_back({
                                    .geometryNodeId = electronMesh,
                                    .modelMatrix = makeTransform(px * arrScale, eyBlock * arrScale, (pz + 0.14) * arrScale,
                                                                 0.9 * arrScale, 0.9 * arrScale, 0.9 * arrScale),
                                    .overrideMaterialId = electronMatId,
                                });
                            }
                        } else {
                            // Erase: electrons leave WL2 collars radially inward & drop down to P-Well (-1.54)
                            const double u = clamp01((t - 36.2 - phOff * 1.5) / 2.6);
                            if (u < 0.96) {
                                const double rOff = lerp(0.24, 0.0, smoothstep01(clamp01(u * 2.5)));
                                const double ey = lerp(wl2Y, -1.54, smoothstep01(clamp01((u - 0.3) / 0.7)));
                                sc.items.push_back({
                                    .geometryNodeId = electronMesh,
                                    .modelMatrix = makeTransform((px + rOff) * arrScale, ey * arrScale, (pz + 0.14) * arrScale,
                                                                 arrScale, arrScale, arrScale),
                                    .overrideMaterialId = electronMatId,
                                });
                            }
                        }
                    }
                }
            }
        }

        // ---------------------------------------------------------------------
        // 4. Choreographed Full-Screen 2K Camera
        // ---------------------------------------------------------------------
        double camRadius = 6.4;
        double camHeight = 2.6;
        double orbit = 0.55;
        Point3d target{0.0, -0.2, 0.0};

        if (t < 12.0) {
            const double p = t / 12.0;
            camRadius = lerp(6.8, 4.6, smoothstep01(p));
            camHeight = lerp(2.9, 1.8, smoothstep01(p));
            orbit = 0.52 + t * 0.15;
            target = {lerp(0.0, 1.75, remapSmooth(t, 6.5, 11.4)), -0.25, 0.0};
        } else if (t < 24.0) {
            const double u = (t - 12.0) / 12.0;
            camRadius = lerp(7.2, 6.4, u);
            camHeight = lerp(3.1, 2.2, u);
            orbit = 0.65 + (t - 12.0) * 0.16;
            target = {0.0, -0.15, 0.0};
        } else if (t < 36.0) {
            // Zoom closer to the front-right pillars to clearly see radial tunneling & vertical current
            camRadius = 5.6;
            camHeight = 1.15 + 0.35 * std::sin((t - 24.0) * 0.45);
            orbit = 0.92 + 0.25 * std::sin((t - 24.0) * 0.35);
            target = {0.25, -0.15, 0.25};
        } else {
            camRadius = lerp(6.0, 6.6, remapSmooth(t, 42.0, 47.0));
            camHeight = lerp(1.6, 2.7, remapSmooth(t, 42.0, 47.0));
            orbit = 0.95 + (t - 36.0) * 0.18;
            target = {0.0, -0.25, 0.0};
        }

        if (interactivePreview && overrideCamera) {
            orbit = static_cast<double>(camOrbitOv);
            camHeight = static_cast<double>(camHeightOv);
            camRadius = static_cast<double>(camRadiusOv);
        }

        sc.camera.eye = {
            target.x + camRadius * std::cos(orbit),
            camHeight,
            target.z + camRadius * std::sin(orbit),
        };
        sc.camera.target = Vec3d{target.x, target.y, target.z};

        const std::uint32_t renderW = interactivePreview ? winW : kWidth;
        const std::uint32_t renderH = interactivePreview ? winH : kHeight;
        const GpuImageHandle fullScene = hub.drawScene3D(renderW, renderH, geom, art, sc);

        if (interactivePreview) {
            if (showAnnotations) {
                const float sx = static_cast<float>(renderW) / static_cast<float>(kWidth);
                const float sy = static_cast<float>(renderH) / static_cast<float>(kHeight);
                BlendLayer badgeDesc{};
                badgeDesc.image = badgeLayer;
                badgeDesc.posX = 48.0f * sx;
                badgeDesc.posY = 36.0f * sy;
                badgeDesc.scaleX = sx;
                badgeDesc.scaleY = sy;

                BlendLayer calloutDesc{};
                calloutDesc.image = calloutLayer;
                calloutDesc.posX = static_cast<float>(renderW) - 470.0f * sx - 48.0f * sx;
                calloutDesc.posY = 36.0f * sy;
                calloutDesc.scaleX = sx;
                calloutDesc.scaleY = sy;

                BlendLayer statusDesc{};
                statusDesc.image = statusLayer;
                statusDesc.posX = 48.0f * sx;
                statusDesc.posY = static_cast<float>(renderH) - (58.0f + 28.0f + 174.0f + 16.0f) * sy;
                statusDesc.scaleX = sx;
                statusDesc.scaleY = sy;

                BlendLayer timelineDesc{};
                timelineDesc.image = timelineLayer;
                timelineDesc.posX = 48.0f * sx;
                timelineDesc.posY = static_cast<float>(renderH) - (58.0f + 28.0f) * sy;
                timelineDesc.scaleX = sx;
                timelineDesc.scaleY = sy;

                finalFrame = hub.blendImages(fullScene, {badgeDesc, calloutDesc, statusDesc, timelineDesc});
            } else {
                finalFrame = fullScene;
            }
            cachedSceneImg = finalFrame;
            cachedFrame = curFrame;
            cachedUseCycles = useCyclesPreview;
            cachedSamples = previewSamples;
            cachedShowAnn = showAnnotations;
            cachedCamOv = overrideCamera;
            cachedOrbit = camOrbitOv;
            cachedHeight = camHeightOv;
            cachedRadius = camRadiusOv;
        } else {
            BlendLayer badgeDesc{};
            badgeDesc.image = badgeLayer;
            badgeDesc.posX = 48.0f;
            badgeDesc.posY = 36.0f;

            BlendLayer calloutDesc{};
            calloutDesc.image = calloutLayer;
            calloutDesc.posX = static_cast<float>(kWidth - 470 - 48);
            calloutDesc.posY = 36.0f;

            BlendLayer statusDesc{};
            statusDesc.image = statusLayer;
            statusDesc.posX = 48.0f;
            statusDesc.posY = static_cast<float>(kHeight - 58 - 28 - 174 - 16);

            BlendLayer timelineDesc{};
            timelineDesc.image = timelineLayer;
            timelineDesc.posX = 48.0f;
            timelineDesc.posY = static_cast<float>(kHeight - 58 - 28);

            finalFrame = hub.blendImages(fullScene, {badgeDesc, calloutDesc, statusDesc, timelineDesc});
        }
        } // end if (needSceneRender)

        if (interactivePreview) {
            if (cachedShowAnn != showAnnotations) {
                cachedFrame = -1;
            }
            const GpuImageHandle imguiLayer = hub.drawImGui(previewWin, winW, winH, [&]() {
                ImGui::SetNextWindowPos(ImVec2(24.0f, 150.0f), ImGuiCond_FirstUseEver);
                ImGui::SetNextWindowSize(ImVec2(360.0f, 360.0f), ImGuiCond_FirstUseEver);
                ImGui::SetNextWindowBgAlpha(0.84f);
                if (ImGui::Begin("SSD / 3D V-NAND Frame Inspector")) {
                    ImGui::Text("Time: %.2fs / %.1fs (Ch %d)", t, static_cast<double>(kDurationSec), chapter + 1);
                    ImGui::SliderInt("Frame", &curFrame, 0, static_cast<int>(kTotalFrames - 1));

                    if (ImGui::Button("-10")) curFrame = std::max(0, curFrame - 10);
                    ImGui::SameLine();
                    if (ImGui::Button("-1")) curFrame = std::max(0, curFrame - 1);
                    ImGui::SameLine();
                    if (ImGui::Button(playing ? "Pause" : "Play")) playing = !playing;
                    ImGui::SameLine();
                    if (ImGui::Button("+1")) curFrame = std::min(static_cast<int>(kTotalFrames - 1), curFrame + 1);
                    ImGui::SameLine();
                    if (ImGui::Button("+10")) curFrame = std::min(static_cast<int>(kTotalFrames - 1), curFrame + 10);

                    ImGui::SliderFloat("Speed", &playSpeed, 0.25f, 3.0f, "%.2fx");
                    ImGui::Separator();
                    ImGui::Text("Quick Jump:");
                    if (ImGui::Button("CH1 Disassembly")) { curFrame = 240; playing = false; }
                    ImGui::SameLine();
                    if (ImGui::Button("CH2 3D Array")) { curFrame = 620; playing = false; }
                    if (ImGui::Button("CH3 Program")) { curFrame = 810; playing = false; }
                    ImGui::SameLine();
                    if (ImGui::Button("CH3 Read")) { curFrame = 945; playing = false; }
                    ImGui::SameLine();
                    if (ImGui::Button("CH4 Erase")) { curFrame = 1140; playing = false; }

                    ImGui::Separator();
                    ImGui::Checkbox("Use Cycles Path-Tracing", &useCyclesPreview);
                    if (useCyclesPreview) {
                        ImGui::SliderInt("Cycles Samples", &previewSamples, 4, 64);
                    }
                    ImGui::Checkbox("Show Typst Annotations", &showAnnotations);
                    ImGui::Checkbox("Override Camera", &overrideCamera);
                    if (overrideCamera) {
                        ImGui::SliderFloat("Orbit", &camOrbitOv, 0.0f, 6.28f);
                        ImGui::SliderFloat("Height", &camHeightOv, -0.5f, 5.0f);
                        ImGui::SliderFloat("Radius", &camRadiusOv, 2.5f, 10.0f);
                    }
                    if (ImGui::Button("Export Frame PNG")) {
                        exportReq = true;
                    }
                }
                ImGui::End();
            });

            BlendLayer uiOverlay{};
            uiOverlay.image = imguiLayer;
            const GpuImageHandle presented = hub.blendImages(finalFrame, {uiOverlay});
            if (exportReq) {
                const std::string p = "export/ssd_inspect_f" + std::to_string(f) + ".png";
                hub.exportPng(finalFrame, p);
                std::cout << "Exported " << p << "\n";
                exportReq = false;
            }
            if (smokePreview && smokeTicks == 2) {
                hub.exportPng(presented, "export/ssd_imgui_smoke.png");
            }
            hub.presentImage(previewWin, presented);
            static_cast<void>(hub.submitAndReclaim());
            if (smokePreview && ++smokeTicks >= 3) {
                break;
            }
            continue;
        }
        if (singleFrame >= 0 || rangeStart >= 0) {
            if (rangeStart >= 0) {
                std::cout << "  frame " << f << std::endl;
            }
            if (singleFrame >= 0 || f + 1 == fEnd) {
                hub.exportPng(finalFrame, singleOutPath);
            }
            static_cast<void>(hub.submitAndReclaim());
            if (singleFrame >= 0 || f + 1 == fEnd) {
                hub.waitIdle();
                std::cout << "Done! Exported Cycles frame #" << f << " to " << singleOutPath << "\n";
                return 0;
            }
            continue;
        }
        hub.encodeVideoFrame(enc, finalFrame, static_cast<std::int64_t>(f));
        static_cast<void>(hub.submitAndReclaim());

        if (f == 180) {
            hub.exportPng(finalFrame, "export/ssd_preview_ch1_disassembly.png");
        } else if (f == 540) {
            hub.exportPng(finalFrame, "export/ssd_preview_ch2_assembly.png");
        } else if (f == 810) {
            hub.exportPng(finalFrame, "export/ssd_preview_ch3_program.png");
        } else if (f == 945) {
            hub.exportPng(finalFrame, "export/ssd_preview_ch3_read.png");
        } else if (f == 1140) {
            hub.exportPng(finalFrame, "export/ssd_preview_ch4_matrix.png");
        }

        if ((f + 1) % 120 == 0 || f + 1 == kTotalFrames) {
            std::cout << "  progress: " << (f + 1) << " / " << kTotalFrames << " frames\n";
        }
    }

    if (interactivePreview) {
        hub.waitIdle();
        hub.destroyPresentWindow(previewWin);
        return 0;
    }

    hub.finishVideoEncoder(enc);
    const std::uint64_t encodedCount = hub.encodedVideoFrameCount(enc);
    hub.waitIdle();

    std::cout << "Done! Encoded " << encodedCount << " frames to " << outputPath
              << " (" << fs::file_size(outputPath) << " bytes)\n";
    return 0;
}
