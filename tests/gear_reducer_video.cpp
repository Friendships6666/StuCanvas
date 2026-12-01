#include <imgui.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

import stucanvas;

namespace {

using namespace stucanvas::art;
using namespace stucanvas::geometry;
using namespace stucanvas::graphics;
using namespace stucanvas::svgx;

constexpr double kPi = 3.14159265358979323846;
constexpr std::uint32_t kWidth = 2560;
constexpr std::uint32_t kHeight = 1440;
constexpr std::uint32_t kFps = 30;
constexpr std::uint32_t kDurationSec = 40;
constexpr std::uint64_t kTotalFrames = static_cast<std::uint64_t>(kFps) * kDurationSec;

// Two-stage parallel-shaft spur gear reducer parameters (module m = 0.08)
constexpr double kModule = 0.08;
constexpr int kZ1 = 16; // Input pinion: Rp = 0.64
constexpr int kZ2 = 32; // Intermediate gear: Rp = 1.28  (i1 = 2.00)
constexpr int kZ3 = 15; // Intermediate pinion: Rp = 0.60
constexpr int kZ4 = 35; // Output bull gear: Rp = 1.40   (i2 = 2.333, total = 4.667)

constexpr double kR1 = 0.5 * kModule * kZ1; // 0.64
constexpr double kR2 = 0.5 * kModule * kZ2; // 1.28
constexpr double kR3 = 0.5 * kModule * kZ3; // 0.60
constexpr double kR4 = 0.5 * kModule * kZ4; // 1.40

constexpr double kXInput = -(kR1 + kR2); // -1.92
constexpr double kXInter = 0.0;
constexpr double kXOutput = (kR3 + kR4); // +2.00

constexpr double kZStage1 = 0.36;
constexpr double kZStage2 = -0.36;
constexpr double kZBearingFront = 0.94;
constexpr double kZBearingBack = -0.94;

double clamp01(double x) { return std::clamp(x, 0.0, 1.0); }

double smoothstep(double x) {
    const double t = clamp01(x);
    return t * t * (3.0 - 2.0 * t);
}

double easeOutCubic(double x) {
    const double t = 1.0 - clamp01(x);
    return 1.0 - t * t * t;
}

double remapSmooth(double t, double t0, double t1) {
    return smoothstep((t - t0) / std::max(1e-6, t1 - t0));
}

double remapDrop(double t, double t0, double t1) {
    return easeOutCubic((t - t0) / std::max(1e-6, t1 - t0));
}

double lerp(double a, double b, double t) {
    return a + (b - a) * clamp01(t);
}

Mat4d matMul(const Mat4d& a, const Mat4d& b) {
    Mat4d out{};
    for (int col = 0; col < 4; ++col) {
        for (int row = 0; row < 4; ++row) {
            double s = 0.0;
            for (int k = 0; k < 4; ++k) {
                s += a.cols[static_cast<std::size_t>(k * 4 + row)] *
                     b.cols[static_cast<std::size_t>(col * 4 + k)];
            }
            out.cols[static_cast<std::size_t>(col * 4 + row)] = s;
        }
    }
    return out;
}

Mat4d makeTranslation(double tx, double ty, double tz) {
    Mat4d m = Mat4d::identity();
    m.cols[12] = tx;
    m.cols[13] = ty;
    m.cols[14] = tz;
    return m;
}

Mat4d makeScale(double sx, double sy, double sz) {
    Mat4d m = Mat4d::identity();
    m.cols[0] = sx;
    m.cols[5] = sy;
    m.cols[10] = sz;
    return m;
}

Mat4d makeRotationX(double rad) {
    Mat4d m = Mat4d::identity();
    const double c = std::cos(rad);
    const double s = std::sin(rad);
    m.cols[5] = c;
    m.cols[6] = s;
    m.cols[9] = -s;
    m.cols[10] = c;
    return m;
}

Mat4d makeRotationZ(double rad) {
    Mat4d m = Mat4d::identity();
    const double c = std::cos(rad);
    const double s = std::sin(rad);
    m.cols[0] = c;
    m.cols[1] = s;
    m.cols[4] = -s;
    m.cols[5] = c;
    return m;
}

Mat4d makeTransform(double tx, double ty, double tz, double sx, double sy, double sz) {
    return matMul(makeTranslation(tx, ty, tz), makeScale(sx, sy, sz));
}

Mat4d makeCylinderZ(double tx, double ty, double tz, double radius, double length) {
    // createCylinderMesh3({.height = 1.0, .radiusLow = 1.0, .radiusHigh = 1.0, .circularSegments = ...}) already has axis along Z
    return makeTransform(tx, ty, tz, radius, radius, length);
}

// Generate involute-approximated spur gear 2D profile in XY plane (tooth #0 centered on +X axis)
std::vector<Point2d> buildSpurGearPolygon(int teeth, double moduleVal) {
    const double rp = 0.5 * moduleVal * static_cast<double>(teeth);
    const double ra = rp + 0.92 * moduleVal;  // slight tip relief for crisp visual meshing
    const double rd = rp - 1.18 * moduleVal;
    const double pitchAngle = (2.0 * kPi) / static_cast<double>(teeth);

    // Half angular widths at root, pitch, and tip (backlash-safe)
    const double halfRoot = 0.30 * pitchAngle;
    const double halfPitch = 0.235 * pitchAngle;
    const double halfTip = 0.145 * pitchAngle;

    std::vector<Point2d> poly;
    poly.reserve(static_cast<std::size_t>(teeth) * 6);
    for (int i = 0; i < teeth; ++i) {
        const double center = static_cast<double>(i) * pitchAngle;
        const std::array<std::pair<double, double>, 6> pts{{
            {rd, center - halfRoot},
            {rp, center - halfPitch},
            {ra, center - halfTip},
            {ra, center + halfTip},
            {rp, center + halfPitch},
            {rd, center + halfRoot},
        }};
        for (const auto& [r, a] : pts) {
            poly.push_back(Point2d{r * std::cos(a), r * std::sin(a)});
        }
    }
    return poly;
}

SvgXDocument buildChapterBadge(int chapter) {
    struct Spec {
        const char* tag;
        const char* title;
        const char* sub;
        const char* accent;
    };
    static constexpr std::array<Spec, 4> kSpecs{{
        {"CH 01", "底座箱体与轴系轴承落位", "铸铁下箱体 -> 6 组深沟球轴承 -> 输入 / 中间 / 输出阶梯轴", "#38bdf8"},
        {"CH 02", "两级圆柱齿轮精密装配", "一级小齿轮 Z1=16 啮合 Z2=32 -> 二级 Z3=15 啮合 Z4=35", "#fbbf24"},
        {"CH 03", "上箱盖合盖与法兰螺栓锁紧", "剖分式上箱盖落位 -> 8 颗 M10 法兰六角螺栓同步旋紧", "#34d399"},
        {"CH 04", "开盖透视与满载啮合传动", "总减速比 i = (32/16) x (35/15) = 4.67 : 1", "#a78bfa"},
    }};
    const auto& s = kSpecs[static_cast<std::size_t>(std::clamp(chapter, 0, 3))];
    std::ostringstream ss;
    ss << R"TYP(
#set page(width: 700pt, height: 132pt, margin: 0pt, fill: none)
#set text(font: ("HarmonyOS Sans SC", "Noto Sans CJK SC", "DejaVu Sans"), fill: rgb("#f8fafc"))
#box(
  width: 700pt,
  height: 128pt,
  fill: rgb(8, 15, 30, 212),
  stroke: 1.8pt + rgb(")TYP" << s.accent << R"TYP("),
  radius: 14pt,
  inset: (x: 20pt, y: 14pt),
)[
  #set par(leading: 0.45em)
  #grid(
    columns: (auto, 1fr),
    gutter: 12pt,
    align: horizon,
    box(fill: rgb(")TYP" << s.accent << R"TYP("), radius: 6pt, inset: (x: 10pt, y: 5pt))[
      #text(size: 14pt, weight: "bold", fill: rgb("#0f172a"))[)TYP" << s.tag << R"TYP(]
    ],
    text(size: 20pt, weight: "bold")[)TYP" << s.title << R"TYP(]
  )
  #v(6pt)
  #text(size: 13pt, fill: rgb("#cbd5e1"))[)TYP" << s.sub << R"TYP(]
]
)TYP";
    return stucanvas::svgx::createSVGXFromTypst(ss.str());
}

SvgXDocument buildSideCallout(int chapter) {
    struct Spec {
        const char* accent;
        const char* title;
        const char* line1;
        const char* line2;
        const char* eq;
    };
    static constexpr std::array<Spec, 4> kSpecs{{
        {
            "#38bdf8",
            "三轴平行支撑结构",
            "中心距 A12 = 1.92 (模数 m=0.08), A23 = 2.00",
            "每根轴由前后 2 组深沟球轴承支撑于剖分面 Y=0",
            "A_12 = m(Z_1 + Z_2)/2 = 1.92"
        },
        {
            "#fbbf24",
            "渐开线直齿轮精密啮合",
            "一级高速级: Z1=16 驱动 Z2=32 (降速 2.0x)",
            "二级低速级: Z3=15 驱动 Z4=35 (降速 2.33x)",
            "i_\"total\" = Z_2/Z_1 times Z_4/Z_3 = 4.667"
        },
        {
            "#34d399",
            "剖分式铸铁箱体密封",
            "上下箱体通过 Y=0 剖分面高精度贴合",
            "8 颗 M10 六角法兰螺栓与顶部观察盖完成锁紧",
            "T_\"out\" = T_\"in\" times i_\"total\" times eta"
        },
        {
            "#a78bfa",
            "实时角速度与扭矩传递",
            "输入轴 omega_1 -> 中间轴 -omega_1/2 -> 输出轴 +omega_1/4.67",
            "轴承钢球保持架以 0.5 倍轴速同步公转",
            "omega_3 = +omega_1 / 4.667"
        }
    }};
    const auto& s = kSpecs[static_cast<std::size_t>(std::clamp(chapter, 0, 3))];
    std::ostringstream ss;
    ss << R"TYP(
#set page(width: 490pt, height: 196pt, margin: 0pt, fill: none)
#set text(font: ("HarmonyOS Sans SC", "Noto Sans CJK SC", "DejaVu Sans"), fill: rgb("#f8fafc"))
#box(
  width: 490pt,
  height: 192pt,
  fill: rgb(8, 15, 30, 206),
  stroke: 1.5pt + rgb(")TYP" << s.accent << R"TYP("),
  radius: 14pt,
  inset: (x: 18pt, y: 14pt),
)[
  #set par(leading: 0.45em)
  #grid(
    columns: (6pt, 1fr),
    gutter: 10pt,
    align: horizon,
    box(width: 6pt, height: 22pt, radius: 3pt, fill: rgb(")TYP" << s.accent << R"TYP(")),
    text(size: 17pt, weight: "bold", fill: rgb(")TYP" << s.accent << R"TYP("))[)TYP" << s.title << R"TYP(]
  )
  #v(7pt)
  #text(size: 13pt, fill: rgb("#e2e8f0"))[)TYP" << s.line1 << R"TYP(]
  #v(3pt)
  #text(size: 13pt, fill: rgb("#cbd5e1"))[)TYP" << s.line2 << R"TYP(]
  #v(7pt)
  #box(fill: rgb(30, 41, 59, 215), radius: 6pt, inset: (x: 10pt, y: 6pt))[
    #text(size: 14pt, fill: rgb("#fef08a"))[$ )TYP" << s.eq << R"TYP( $]
  ]
]
)TYP";
    return stucanvas::svgx::createSVGXFromTypst(ss.str());
}

SvgXDocument buildBottomTimelineSvg() {
    std::ostringstream ss;
    ss << R"(<svg xmlns="http://www.w3.org/2000/svg" width="2464" height="58" viewBox="0 0 2464 58">)"
       << R"(<rect x="1" y="1" width="2462" height="56" rx="12" fill="#080f1ed0" stroke="#334155" stroke-width="1.5"/>)"
       << R"(<text x="36" y="29" font-family="HarmonyOS Sans SC, Noto Sans CJK SC" font-size="18" font-weight="bold" fill="#38bdf8">01 下箱体与三轴轴承 (0-10s)</text>)"
       << R"(<text x="650" y="29" font-family="HarmonyOS Sans SC, Noto Sans CJK SC" font-size="18" font-weight="bold" fill="#fbbf24">02 两级齿轮精密装配 (10-20s)</text>)"
       << R"(<text x="1264" y="29" font-family="HarmonyOS Sans SC, Noto Sans CJK SC" font-size="18" font-weight="bold" fill="#34d399">03 上箱盖与螺栓锁紧 (20-28s)</text>)"
       << R"(<text x="1878" y="29" font-family="HarmonyOS Sans SC, Noto Sans CJK SC" font-size="18" font-weight="bold" fill="#a78bfa">04 开盖透视啮合传动 (28-40s)</text>)"
       << R"(<line x1="28" y1="45" x2="2436" y2="45" stroke="#1e293b" stroke-width="6" stroke-linecap="round"/>)"
       << R"(<path id="progressBar" d="M 28 45 L 2436 45" fill="none" stroke="#38bdf8" stroke-width="6" stroke-linecap="round"/>)"
       << R"(</svg>)";
    return parseSvgX(ss.str());
}

} // namespace

int main(int argc, char** argv) {
    bool interactivePreview = true;
    bool smokePreview = false;
    bool renderVideo = false;
    bool forceFilament = false;
    std::int64_t singleFrame = -1;
    std::uint32_t rtSamples = 16;
    std::string outputPath = "export/gear_reducer_assembly.mp4";
    std::string singleOutPath = "export/gear_reducer_single.png";

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--preview") {
            interactivePreview = true;
        } else if (arg == "--smoke-preview") {
            interactivePreview = true;
            smokePreview = true;
        } else if (arg == "--render-video") {
            interactivePreview = false;
            renderVideo = true;
        } else if (arg == "--filament") {
            forceFilament = true;
        } else if (arg == "--single-frame" && i + 1 < argc) {
            interactivePreview = false;
            singleFrame = std::stoll(argv[++i]);
        } else if (arg == "--samples" && i + 1 < argc) {
            rtSamples = static_cast<std::uint32_t>(std::stoul(argv[++i]));
        } else if (arg == "--out" && i + 1 < argc) {
            outputPath = argv[++i];
            singleOutPath = outputPath;
        }
    }

    std::filesystem::create_directories("export");

    GraphicsHub hub({
        .enableValidation = false,
        .enableShaderBinaryCache = true,
        .enableWindowPresentation = interactivePreview,
    });

    GeometryGraph geom;
    const auto unitBox = geom.createBoxMesh3({.size = Point3d{1.0, 1.0, 1.0}, .centered = true});
    const auto unitCyl = geom.createCylinderMesh3({.height = 1.0, .radiusLow = 1.0, .radiusHigh = 1.0, .circularSegments = 36, .centered = true});
    const auto hexNutCyl = geom.createCylinderMesh3({.height = 1.0, .radiusLow = 1.0, .radiusHigh = 1.0, .circularSegments = 6, .centered = true});
    const auto unitSphere = geom.createSphereMesh3({.radius = 1.0, .circularSegments = 20});

    // Precision spur gear meshes (extruded along Z, centered at Z=0)
    const auto gear1Mesh = geom.createExtrudePolygon2Mesh3({.polygon = buildSpurGearPolygon(kZ1, kModule), .height = 0.36, .centered = true});
    const auto gear2Mesh = geom.createExtrudePolygon2Mesh3({.polygon = buildSpurGearPolygon(kZ2, kModule), .height = 0.36, .centered = true});
    const auto gear3Mesh = geom.createExtrudePolygon2Mesh3({.polygon = buildSpurGearPolygon(kZ3, kModule), .height = 0.42, .centered = true});
    const auto gear4Mesh = geom.createExtrudePolygon2Mesh3({.polygon = buildSpurGearPolygon(kZ4, kModule), .height = 0.42, .centered = true});

    // Pure PBR materials
    ArtStore art;
    applyThreePointStudioLighting(art);
    {
        EnvironmentNode env = art.environment();
        env.skyColor = {0.14f, 0.22f, 0.36f};
        env.horizonColor = {0.18f, 0.25f, 0.38f};
        env.groundColor = {0.04f, 0.06f, 0.10f};
        env.ambientColor = {0.20f, 0.26f, 0.36f};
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
        frontFill.position = {3.5, 4.2, 5.5};
        frontFill.color = {0.55f, 0.85f, 1.0f};
        frontFill.intensity = 180000.0f;
        frontFill.falloff = 24.0;
        static_cast<void>(art.addLight(frontFill));

        LightNode rimWarm{};
        rimWarm.kind = LightKind::Point;
        rimWarm.position = {-4.5, 3.5, -4.5};
        rimWarm.color = {1.0f, 0.78f, 0.42f};
        rimWarm.intensity = 150000.0f;
        rimWarm.falloff = 24.0;
        static_cast<void>(art.addLight(rimWarm));
    }

    auto makePbr = [&](std::array<float, 4> color, float metallic, float roughness,
                       float clearCoat = 0.0f, float anisotropy = 0.0f) {
        MaterialNode m{};
        m.baseColor = color;
        m.metallic = metallic;
        m.roughness = roughness;
        m.clearCoat = clearCoat;
        m.clearCoatRoughness = 0.08f;
        m.anisotropy = anisotropy;
        return art.addMaterial(m);
    };

    const auto groundMatId       = makePbr({0.06f, 0.08f, 0.13f, 1.0f}, 0.05f, 0.85f);
    const auto castIronMatId     = makePbr({0.16f, 0.22f, 0.30f, 1.0f}, 0.35f, 0.62f);
    const auto upperCoverMatId   = makePbr({0.20f, 0.28f, 0.38f, 1.0f}, 0.40f, 0.55f);
    const auto shaftSteelMatId   = makePbr({0.82f, 0.85f, 0.90f, 1.0f}, 1.00f, 0.18f, 0.20f, 0.40f);
    const auto pinionBronzeMatId = makePbr({0.88f, 0.68f, 0.28f, 1.0f}, 0.96f, 0.24f, 0.15f, 0.30f);
    const auto gearSteelMatId    = makePbr({0.68f, 0.74f, 0.82f, 1.0f}, 0.96f, 0.26f, 0.15f, 0.40f);
    const auto bearingOuterMatId = makePbr({0.35f, 0.40f, 0.48f, 1.0f}, 0.92f, 0.28f);
    const auto chromeBallMatId   = makePbr({0.95f, 0.96f, 0.98f, 1.0f}, 1.00f, 0.08f, 0.40f);
    const auto boltMatId         = makePbr({0.22f, 0.24f, 0.28f, 1.0f}, 0.88f, 0.34f);
    const auto redCapMatId       = makePbr({0.82f, 0.22f, 0.18f, 1.0f}, 0.15f, 0.42f, 0.40f);

    const std::array<SvgXDocument, 4> chapterBadges{
        buildChapterBadge(0),
        buildChapterBadge(1),
        buildChapterBadge(2),
        buildChapterBadge(3),
    };
    const std::array<SvgXDocument, 4> sideCallouts{
        buildSideCallout(0),
        buildSideCallout(1),
        buildSideCallout(2),
        buildSideCallout(3),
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
            .title = "StuCanvas 2-Stage Gear Reducer Inspector (Cycles + ImGui)",
            .width = winW,
            .height = winH,
            .resizable = true,
            .presentMode = WindowPresentMode::VSync,
        });
    }

    int lastChapter = -1;
    GpuImageHandle badgeLayer{};
    GpuImageHandle calloutLayer{};

    int curFrame = 920; // Start in CH4 Cutaway Meshing Drive so gears are clearly visible
    bool playing = false;
    float playSpeed = 1.0f;
    double playAccum = 0.0;
    bool useCyclesPreview = true;
    int previewSamples = static_cast<int>(rtSamples);
    bool showAnnotations = true;
    bool overrideCamera = false;
    float camOrbitOv = 0.72f;
    float camHeightOv = 2.8f;
    float camRadiusOv = 8.4f;
    bool exportReq = false;

    int cachedFrame = -1;
    bool cachedUseCycles = true;
    int cachedSamples = -1;
    bool cachedShowAnn = true;
    bool cachedCamOv = false;
    float cachedOrbit = 0.0f, cachedHeight = 0.0f, cachedRadius = 0.0f;
    GpuImageHandle cachedSceneImg{};

    auto prevTick = std::chrono::steady_clock::now();
    int smokeTicks = 0;

    const std::uint64_t fStart = (singleFrame >= 0) ? static_cast<std::uint64_t>(singleFrame) : 0ULL;
    const std::uint64_t fEnd = (singleFrame >= 0) ? (fStart + 1ULL) : kTotalFrames;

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
            if (playing && dt > 0.0 && dt < 0.25) {
                playAccum += dt * static_cast<double>(kFps) * static_cast<double>(playSpeed);
                const int step = static_cast<int>(playAccum);
                if (step > 0) {
                    playAccum -= static_cast<double>(step);
                    curFrame = (curFrame + step) % static_cast<int>(kTotalFrames);
                }
            }
        }

        const std::uint64_t f = interactivePreview ? static_cast<std::uint64_t>(curFrame) : fLoop;
        const double t = static_cast<double>(f) / static_cast<double>(kFps);

        int chapter = 0;
        if (t < 10.0) chapter = 0;
        else if (t < 20.0) chapter = 1;
        else if (t < 28.0) chapter = 2;
        else chapter = 3;

        const bool needSceneRender = !interactivePreview || !cachedSceneImg ||
            cachedFrame != curFrame || cachedUseCycles != useCyclesPreview ||
            (useCyclesPreview && cachedSamples != previewSamples) ||
            cachedShowAnn != showAnnotations ||
            cachedCamOv != overrideCamera ||
            (overrideCamera && (cachedOrbit != camOrbitOv || cachedHeight != camHeightOv || cachedRadius != camRadiusOv));

        GpuImageHandle finalFrame = cachedSceneImg;
        if (needSceneRender) {
            if (chapter != lastChapter) {
                badgeLayer = hub.renderSvgX(700, 132, chapterBadges[static_cast<std::size_t>(chapter)]);
                calloutLayer = hub.renderSvgX(490, 196, sideCallouts[static_cast<std::size_t>(chapter)]);
                lastChapter = chapter;
            }
            if (progressNode != nullptr) {
                setSvgXNodeTrimPath(*progressNode, 0.0, std::max(0.002, t / static_cast<double>(kDurationSec)), false);
            }
            const GpuImageHandle timelineLayer = (!interactivePreview || showAnnotations)
                ? hub.renderSvgX(2464, 58, timelineDoc)
                : GpuImageHandle{};

            ArtScene3DConfig sc{};
            sc.backend = (forceFilament || (interactivePreview && !useCyclesPreview)) ? Scene3DBackend::Filament : Scene3DBackend::Cycles;
            sc.rayTraceSamples = interactivePreview ? static_cast<std::uint32_t>(previewSamples) : rtSamples;
            sc.rayTraceMaxBounces = 6;
            sc.rayTraceDenoise = true;
            sc.msaaSamples = 4;
            sc.clearColor = {0.03f, 0.05f, 0.10f, 1.0f};
            sc.camera.fovDegrees = 38.0;

            sc.items.push_back({
                .geometryNodeId = unitBox,
                .modelMatrix = makeTransform(0.0, -1.97, 0.0, 48.0, 0.10, 48.0),
                .overrideMaterialId = groundMatId,
            });

            // Assembly animation timelines
            const double liftBase    = (1.0 - remapDrop(t, 0.0, 1.8)) * 3.0;
            const double liftLower   = (1.0 - remapDrop(t, 1.2, 3.6)) * 3.8;
            const double liftBearing = (1.0 - remapDrop(t, 3.8, 6.4)) * 4.2;
            const double liftShafts  = (1.0 - remapDrop(t, 6.2, 9.6)) * 4.5;

            // Stage 1 & 2 axial + vertical gear installation (10..20s)
            const double slideG1 = (1.0 - remapDrop(t, 10.2, 12.4)) * 2.4;
            const double slideG2 = (1.0 - remapDrop(t, 12.2, 14.6)) * 2.6;
            const double slideG3 = (1.0 - remapDrop(t, 14.8, 17.2)) * 2.6;
            const double slideG4 = (1.0 - remapDrop(t, 17.2, 19.6)) * 2.8;

            // Upper housing & flange bolts (20..28s), then lift cover up in CH4 (28..40s) for cutaway inspection
            double liftCover = (1.0 - remapDrop(t, 20.0, 23.6)) * 4.2;
            double liftBolts = (1.0 - remapDrop(t, 23.8, 27.5)) * 2.6;
            double boltSpin  = remapDrop(t, 23.8, 27.5) * 14.0;
            if (t >= 28.0) {
                const double openP = remapSmooth(t, 28.0, 30.2);
                liftCover = openP * 2.25;
                liftBolts = openP * 2.60;
            }

            // Meshing drive kinematics (active in CH4: 28..40s)
            const double driveT = std::max(0.0, t - 28.2);
            const double theta1 = driveT * 3.4; // Input shaft angular position (rad)
            const double theta2 = -theta1 * (static_cast<double>(kZ1) / kZ2) + kPi / static_cast<double>(kZ2);
            const double theta3 = -theta2 * (static_cast<double>(kZ3) / kZ4) + kPi / static_cast<double>(kZ4);

            // 1. Baseplate + 4 mounting feet
            sc.items.push_back({
                .geometryNodeId = unitBox,
                .modelMatrix = makeTransform(0.15, -1.78 + liftBase, 0.0, 7.20, 0.28, 2.75),
                .overrideMaterialId = castIronMatId,
            });
            for (double bx : {-3.15, 3.45}) {
                for (double bz : {-1.15, 1.15}) {
                    sc.items.push_back({
                        .geometryNodeId = unitBox,
                        .modelMatrix = makeTransform(bx, -1.58 + liftBase, bz, 0.42, 0.14, 0.36),
                        .overrideMaterialId = castIronMatId,
                    });
                    sc.items.push_back({
                        .geometryNodeId = hexNutCyl,
                        .modelMatrix = makeTransform(bx, -1.45 + liftBase, bz, 0.11, 0.14, 0.11),
                        .overrideMaterialId = boltMatId,
                    });
                }
            }

            // 2. Lower Split Housing (sump floor + front/back bearing walls + side walls)
            sc.items.push_back({
                .geometryNodeId = unitBox,
                .modelMatrix = makeTransform(0.15, -1.54 + liftLower, 0.0, 6.40, 0.22, 2.24),
                .overrideMaterialId = castIronMatId,
            });
            // Left & right end walls
            sc.items.push_back({
                .geometryNodeId = unitBox,
                .modelMatrix = makeTransform(-2.95, -0.78 + liftLower, 0.0, 0.22, 1.54, 2.24),
                .overrideMaterialId = castIronMatId,
            });
            sc.items.push_back({
                .geometryNodeId = unitBox,
                .modelMatrix = makeTransform(3.25, -0.78 + liftLower, 0.0, 0.22, 1.54, 2.24),
                .overrideMaterialId = castIronMatId,
            });
            // Front & back walls below shaft centerline (leaving semicircular seats at Y=0)
            for (double wz : {-0.96, 0.96}) {
                sc.items.push_back({
                    .geometryNodeId = unitBox,
                    .modelMatrix = makeTransform(0.15, -0.88 + liftLower, wz, 6.20, 1.32, 0.26),
                    .overrideMaterialId = castIronMatId,
                });
                // Lower flange lip at Y = -0.10
                sc.items.push_back({
                    .geometryNodeId = unitBox,
                    .modelMatrix = makeTransform(0.15, -0.10 + liftLower, wz * 1.12, 6.56, 0.14, 0.26),
                    .overrideMaterialId = castIronMatId,
                });
            }

            // 3. 6 Deep-Groove Ball Bearings (outer race, inner race, 10 orbiting balls)
            const std::array<std::pair<double, double>, 3> shaftAxes{{
                {kXInput, theta1},
                {kXInter, theta2},
                {kXOutput, theta3},
            }};
            for (const auto& [sx, ang] : shaftAxes) {
                for (double bz : {kZBearingFront, kZBearingBack}) {
                    // Outer race
                    sc.items.push_back({
                        .geometryNodeId = unitCyl,
                        .modelMatrix = makeCylinderZ(sx, liftBearing, bz, 0.31, 0.14),
                        .overrideMaterialId = bearingOuterMatId,
                    });
                    // Inner race
                    sc.items.push_back({
                        .geometryNodeId = unitCyl,
                        .modelMatrix = makeCylinderZ(sx, liftBearing, bz, 0.19, 0.15),
                        .overrideMaterialId = shaftSteelMatId,
                    });
                    // 10 chrome balls orbiting at 0.5 * shaft angle
                    for (int b = 0; b < 10; ++b) {
                        const double ba = ang * 0.5 + static_cast<double>(b) * (2.0 * kPi / 10.0);
                        sc.items.push_back({
                            .geometryNodeId = unitSphere,
                            .modelMatrix = makeTransform(sx + 0.245 * std::cos(ba),
                                                         liftBearing + 0.245 * std::sin(ba),
                                                         bz, 0.052, 0.052, 0.052),
                            .overrideMaterialId = chromeBallMatId,
                        });
                    }
                }
            }

            // 4. Three Stepped Steel Shafts (Input, Intermediate, Output)
            // Input shaft (extends out +Z for motor coupling)
            sc.items.push_back({
                .geometryNodeId = unitCyl,
                .modelMatrix = matMul(makeTranslation(kXInput, liftShafts, 0.36),
                                      matMul(makeRotationZ(theta1), makeScale(0.14, 0.14, 2.95))),
                .overrideMaterialId = shaftSteelMatId,
            });
            // Input coupling flange
            sc.items.push_back({
                .geometryNodeId = unitCyl,
                .modelMatrix = matMul(makeTranslation(kXInput, liftShafts, 1.78),
                                      matMul(makeRotationZ(theta1), makeScale(0.28, 0.28, 0.18))),
                .overrideMaterialId = boltMatId,
            });
            // Intermediate shaft (supports Gear 2 & Pinion 3)
            sc.items.push_back({
                .geometryNodeId = unitCyl,
                .modelMatrix = matMul(makeTranslation(kXInter, liftShafts, 0.0),
                                      matMul(makeRotationZ(theta2), makeScale(0.16, 0.16, 2.24))),
                .overrideMaterialId = shaftSteelMatId,
            });
            // Output shaft (extends out -Z for heavy load drive)
            sc.items.push_back({
                .geometryNodeId = unitCyl,
                .modelMatrix = matMul(makeTranslation(kXOutput, liftShafts, -0.36),
                                      matMul(makeRotationZ(theta3), makeScale(0.19, 0.19, 3.05))),
                .overrideMaterialId = shaftSteelMatId,
            });
            // Output coupling hub
            sc.items.push_back({
                .geometryNodeId = unitCyl,
                .modelMatrix = matMul(makeTranslation(kXOutput, liftShafts, -1.82),
                                      matMul(makeRotationZ(theta3), makeScale(0.36, 0.36, 0.20))),
                .overrideMaterialId = boltMatId,
            });

            // 5. Four Involute Spur Gears (two meshing stages)
            // Pinion 1 (Z1=16) on Input Shaft at Z=+0.36
            sc.items.push_back({
                .geometryNodeId = gear1Mesh,
                .modelMatrix = matMul(makeTranslation(kXInput, 0.0, kZStage1 + slideG1), makeRotationZ(theta1)),
                .overrideMaterialId = pinionBronzeMatId,
            });
            // Gear 2 (Z2=32) on Intermediate Shaft at Z=+0.36
            sc.items.push_back({
                .geometryNodeId = gear2Mesh,
                .modelMatrix = matMul(makeTranslation(kXInter, 0.0, kZStage1 + slideG2), makeRotationZ(theta2)),
                .overrideMaterialId = gearSteelMatId,
            });
            // Pinion 3 (Z3=15) on Intermediate Shaft at Z=-0.36
            sc.items.push_back({
                .geometryNodeId = gear3Mesh,
                .modelMatrix = matMul(makeTranslation(kXInter, 0.0, kZStage2 - slideG3), makeRotationZ(theta2)),
                .overrideMaterialId = pinionBronzeMatId,
            });
            // Bull Gear 4 (Z4=35) on Output Shaft at Z=-0.36
            sc.items.push_back({
                .geometryNodeId = gear4Mesh,
                .modelMatrix = matMul(makeTranslation(kXOutput, 0.0, kZStage2 - slideG4), makeRotationZ(theta3)),
                .overrideMaterialId = gearSteelMatId,
            });

            // Gear hubs & spacer collars
            sc.items.push_back({
                .geometryNodeId = unitCyl,
                .modelMatrix = makeCylinderZ(kXInter, 0.0, 0.0, 0.28, 0.34),
                .overrideMaterialId = bearingOuterMatId,
            });
            sc.items.push_back({
                .geometryNodeId = unitCyl,
                .modelMatrix = makeCylinderZ(kXOutput, 0.0, kZStage2 - slideG4, 0.42, 0.46),
                .overrideMaterialId = bearingOuterMatId,
            });

            // 6. Upper Split Housing Cover + Inspection Hatch + 8 M10 Flange Bolts
            // Upper cover side walls & arched crown
            sc.items.push_back({
                .geometryNodeId = unitBox,
                .modelMatrix = makeTransform(0.15, 1.56 + liftCover, 0.0, 6.40, 0.22, 2.24),
                .overrideMaterialId = upperCoverMatId,
            });
            sc.items.push_back({
                .geometryNodeId = unitBox,
                .modelMatrix = makeTransform(-2.95, 0.80 + liftCover, 0.0, 0.22, 1.48, 2.24),
                .overrideMaterialId = upperCoverMatId,
            });
            sc.items.push_back({
                .geometryNodeId = unitBox,
                .modelMatrix = makeTransform(3.25, 0.80 + liftCover, 0.0, 0.22, 1.48, 2.24),
                .overrideMaterialId = upperCoverMatId,
            });
            for (double wz : {-0.96, 0.96}) {
                sc.items.push_back({
                    .geometryNodeId = unitBox,
                    .modelMatrix = makeTransform(0.15, 0.90 + liftCover, wz, 6.20, 1.30, 0.26),
                    .overrideMaterialId = upperCoverMatId,
                });
                sc.items.push_back({
                    .geometryNodeId = unitBox,
                    .modelMatrix = makeTransform(0.15, 0.07 + liftCover, wz * 1.12, 6.56, 0.14, 0.26),
                    .overrideMaterialId = upperCoverMatId,
                });
            }
            // Top inspection hatch + red oil-fill breather cap
            sc.items.push_back({
                .geometryNodeId = unitBox,
                .modelMatrix = makeTransform(0.15, 1.72 + liftCover, 0.0, 2.20, 0.14, 1.20),
                .overrideMaterialId = bearingOuterMatId,
            });
            sc.items.push_back({
                .geometryNodeId = unitCyl,
                .modelMatrix = matMul(makeTranslation(0.15, 1.88 + liftCover, 0.0),
                                      matMul(makeRotationX(kPi * 0.5), makeScale(0.20, 0.20, 0.22))),
                .overrideMaterialId = redCapMatId,
            });
            // 8 M10 flange hex bolts along front & back split flanges
            for (double fx : {-2.6, -0.8, 1.0, 2.9}) {
                for (double fz : {-1.08, 1.08}) {
                    sc.items.push_back({
                        .geometryNodeId = hexNutCyl,
                        .modelMatrix = matMul(makeTranslation(fx, 0.18 + liftBolts, fz),
                                              matMul(makeRotationX(kPi * 0.5),
                                                     makeScale(0.09, 0.09, 0.12))),
                        .overrideMaterialId = boltMatId,
                    });
                    (void)boltSpin;
                }
            }

            // Camera choreography
            double camRadius = 8.4;
            double camHeight = 2.8;
            double orbit = 0.72 + t * 0.09;
            Vec3d target{0.1, 0.0, 0.0};
            if (t < 10.0) {
                camRadius = lerp(9.2, 8.2, remapSmooth(t, 0.0, 9.5));
                camHeight = lerp(3.4, 2.6, remapSmooth(t, 0.0, 9.5));
            } else if (t < 20.0) {
                camRadius = lerp(8.2, 7.6, remapSmooth(t, 10.0, 18.0));
                camHeight = lerp(2.6, 2.2, remapSmooth(t, 10.0, 18.0));
            } else if (t < 28.0) {
                camRadius = lerp(7.6, 8.8, remapSmooth(t, 20.0, 27.0));
                camHeight = lerp(2.2, 3.1, remapSmooth(t, 20.0, 27.0));
            } else {
                camRadius = lerp(8.8, 7.8, remapSmooth(t, 28.0, 34.0));
                camHeight = lerp(3.1, 2.4, remapSmooth(t, 28.0, 34.0));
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
            sc.camera.target = target;

            const std::uint32_t renderW = interactivePreview ? winW : kWidth;
            const std::uint32_t renderH = interactivePreview ? winH : kHeight;
            const GpuImageHandle fullScene = hub.drawScene3D(renderW, renderH, geom, art, sc);

            if (!interactivePreview || showAnnotations) {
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
                calloutDesc.posX = static_cast<float>(renderW) - 490.0f * sx - 48.0f * sx;
                calloutDesc.posY = 36.0f * sy;
                calloutDesc.scaleX = sx;
                calloutDesc.scaleY = sy;

                BlendLayer timelineDesc{};
                timelineDesc.image = timelineLayer;
                timelineDesc.posX = 48.0f * sx;
                timelineDesc.posY = static_cast<float>(renderH) - (58.0f + 28.0f) * sy;
                timelineDesc.scaleX = sx;
                timelineDesc.scaleY = sy;

                finalFrame = hub.blendImages(fullScene, {badgeDesc, calloutDesc, timelineDesc});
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
        }

        if (interactivePreview) {
            const GpuImageHandle imguiLayer = hub.drawImGui(previewWin, winW, winH, [&]() {
                ImGui::SetNextWindowPos(ImVec2(24.0f, 150.0f), ImGuiCond_FirstUseEver);
                ImGui::SetNextWindowSize(ImVec2(370.0f, 360.0f), ImGuiCond_FirstUseEver);
                ImGui::SetNextWindowBgAlpha(0.84f);
                if (ImGui::Begin("2-Stage Gear Reducer Inspector")) {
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
                    if (ImGui::Button("CH1 Housing & Shafts")) { curFrame = 240; playing = false; }
                    ImGui::SameLine();
                    if (ImGui::Button("CH2 Gear Train")) { curFrame = 480; playing = false; }
                    if (ImGui::Button("CH3 Cover & Bolts")) { curFrame = 750; playing = false; }
                    ImGui::SameLine();
                    if (ImGui::Button("CH4 Meshing Drive")) { curFrame = 960; playing = false; }

                    ImGui::Separator();
                    ImGui::Checkbox("Use Cycles Path-Tracing", &useCyclesPreview);
                    if (useCyclesPreview) {
                        ImGui::SliderInt("Cycles Samples", &previewSamples, 4, 64);
                    }
                    ImGui::Checkbox("Show Typst Annotations", &showAnnotations);
                    ImGui::Checkbox("Override Camera", &overrideCamera);
                    if (overrideCamera) {
                        ImGui::SliderFloat("Orbit", &camOrbitOv, 0.0f, 6.28f);
                        ImGui::SliderFloat("Height", &camHeightOv, -0.5f, 6.0f);
                        ImGui::SliderFloat("Radius", &camRadiusOv, 3.5f, 14.0f);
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
                const std::string p = "export/gear_reducer_f" + std::to_string(f) + ".png";
                hub.exportPng(finalFrame, p);
                std::cout << "Exported " << p << "\n";
                exportReq = false;
            }
            if (smokePreview && smokeTicks == 2) {
                hub.exportPng(presented, "export/gear_reducer_smoke.png");
            }
            hub.presentImage(previewWin, presented);
            static_cast<void>(hub.submitAndReclaim());
            if (smokePreview && ++smokeTicks >= 3) {
                break;
            }
            continue;
        }

        if (singleFrame >= 0) {
            hub.exportPng(finalFrame, singleOutPath);
            static_cast<void>(hub.submitAndReclaim());
            hub.waitIdle();
            return 0;
        }

        if (renderVideo) {
            hub.encodeVideoFrame(enc, finalFrame, static_cast<std::int64_t>(f));
            if ((f + 1) % 30 == 0 || f + 1 == fEnd) {
                static_cast<void>(hub.submitAndReclaim());
            }
        }
    }

    if (renderVideo) {
        hub.finishVideoEncoder(enc);
        hub.waitIdle();
        std::cout << "Done! Rendered " << outputPath << "\n";
    }
    return 0;
}
