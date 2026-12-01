#define STB_IMAGE_STATIC
#define STB_IMAGE_IMPLEMENTATION
#include "../third_party/stb/stb_image.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

import stucanvas;

namespace fs = std::filesystem;

namespace {

constexpr std::uint32_t kWidth = 2560;
constexpr std::uint32_t kHeight = 1440;
constexpr std::uint32_t kFps = 30;
constexpr std::uint32_t kDurationSec = 60;
constexpr std::uint64_t kTotalFrames = static_cast<std::uint64_t>(kFps) * kDurationSec; // 1800

constexpr double kPi = std::numbers::pi;

// Real DN100 PN16 Raised-Face Weld-Neck Flange proportions (1.0 unit = 100 mm)
constexpr double kFlangeOuterR = 1.10;   // D = 220 mm
constexpr double kPcdR = 0.90;           // K = 180 mm
constexpr double kRaisedFaceR = 0.79;    // d1 = 158 mm
constexpr double kRaisedFaceH = 0.03;    // f = 3 mm
constexpr double kBoreR = 0.54;          // d0 = 108 mm
constexpr double kPipeOuterR = 0.575;    // 114.3 mm
constexpr double kDiscH = 0.22;          // C = 22 mm
constexpr double kNeckBaseR = 0.72;
constexpr double kNeckH = 0.30;
constexpr double kBoltHoleR = 0.095;     // M16 clearance hole (19 mm)
constexpr int kBoltCount = 8;

constexpr double kGasketInR = 0.55;
constexpr double kGasketOutR = 0.78;
constexpr double kGasketH = 0.045;

constexpr double kBoltHeadR = 0.145;
constexpr double kBoltHeadH = 0.11;
constexpr double kBoltShankR = 0.082;
constexpr double kBoltShankH = 0.76;

constexpr double kWasherOutR = 0.155;
constexpr double kWasherInR = 0.088;
constexpr double kWasherH = 0.030;

constexpr double kNutHexR = 0.145;
constexpr double kNutH = 0.130;

double smoothstep01(double x) {
    const double t = std::clamp(x, 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

double remapSmooth(double t, double t0, double t1) {
    if (t1 <= t0) return (t >= t1) ? 1.0 : 0.0;
    return smoothstep01((t - t0) / (t1 - t0));
}

// Converts CAD Z-up coordinates into Filament Y-up world space:
// 1. Optional axial spin around CAD Z-axis (bolt/nut/flange spin)
// 2. Flip Z by 180 deg around X if `flipUpsideDown` is true (upper flange faces -Y, lower flange faces +Y)
// 3. Rotate -90 deg around X so CAD +Z -> World +Y
// 4. Translate to world (tx, ty, tz)
stucanvas::graphics::Mat4d makeCadTransform(double tx,
                                            double ty,
                                            double tz,
                                            double axialSpinRad = 0.0,
                                            bool flipUpsideDown = false,
                                            double uniformScale = 1.0) {
    const double c = std::cos(axialSpinRad);
    const double s = std::sin(axialSpinRad);

    // After R_z(axialSpinRad):
    // col0 = (c, s, 0), col1 = (-s, c, 0), col2 = (0, 0, 1)
    // Apply R_x(-90 deg) when upright: (x, y, z) -> (x, z, -y)
    // Apply R_x(+90 deg) when flipped upside down: (x, y, z) -> (x, -z, y)
    const double zSign = flipUpsideDown ? -1.0 : 1.0;
    const double yToZ = flipUpsideDown ? 1.0 : -1.0;

    stucanvas::graphics::Mat4d m = stucanvas::graphics::Mat4d::identity();
    m.cols[0] = c * uniformScale;
    m.cols[1] = 0.0;
    m.cols[2] = (yToZ * s) * uniformScale;

    m.cols[4] = (-s) * uniformScale;
    m.cols[5] = 0.0;
    m.cols[6] = (yToZ * c) * uniformScale;

    m.cols[8] = 0.0;
    m.cols[9] = zSign * uniformScale;
    m.cols[10] = 0.0;

    m.cols[12] = tx;
    m.cols[13] = ty;
    m.cols[14] = tz;
    return m;
}

stucanvas::svgx::SvgXDocument compileChapterTypstCard(int chapter) {
    const char* header = R"TYP(
#set page(width: 1060pt, height: 1200pt, margin: 36pt, fill: rgb("#0b1220"))
#set text(font: ("HarmonyOS Sans SC", "Noto Sans CJK SC", "DejaVu Sans"), fill: rgb("#e2e8f0"), size: 22pt)
)TYP";

    std::string body;
    if (chapter == 0) {
        body = R"TYP(
#box(fill: rgb("#164e63"), inset: (x: 16pt, y: 8pt), radius: 8pt)[
  #text(size: 18pt, weight: "bold", fill: rgb("#38bdf8"))[CHAPTER 01 · 00:00 - 00:15]
]
#v(14pt)
#text(size: 38pt, weight: "bold", fill: rgb("#f8fafc"))[什么是法兰圆盘（Flange）？]
#v(6pt)
#text(size: 22pt, fill: rgb("#94a3b8"))[工业管道的可拆卸标准连接核心部件]
#v(18pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#1e3a5f") + 2pt, inset: 22pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#38bdf8"))[1. 法兰的核心定义]
  #v(8pt)
  *法兰（Flange）* 又称突缘盘，是安装在管道端部或设备接口上的*标准化环形金属圆盘*。它通过*成对压紧 + 垫片密封 + 螺栓锁固*，实现高压流体的可靠连接，同时支持随时拆卸检修与阀门更换。
]
#v(16pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#0284c7") + 2pt, inset: 22pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#38bdf8"))[2. 凸面带颈对焊法兰（WN-RF）五大结构]
  #v(10pt)
  - *法兰外盘（Disc）*：承载螺栓预紧力与弯矩（外径 $D = 220" mm"$）
  - *焊颈锥毂（Weld Neck）*：平滑过渡应力集中，直接与管壁对焊
  - *中心通孔（Bore）*：与管道内径一致（$d_0 = 108" mm"$），保证流阻最小
  - *凸面密封台（Raised Face, RF）*：微高出盘面 $3" mm"$，集中压紧垫片
  - *均布螺栓孔（Bolt Holes）*：$8$ 个 $phi 19" mm"$ 通孔均匀分布于分度圆
]
#v(16pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#0f172a"), stroke: rgb("#f59e0b") + 2pt, inset: 18pt)[
  #text(size: 20pt, weight: "bold", fill: rgb("#fbbf24"))[工程小贴士 · 剖切视图观察]
  #v(6pt)
  右侧 3D 视图将在 00:07 切换为 *半剖视（Cutaway）*，可清晰看到法兰内壁通孔、RF 密封台阶与焊颈壁厚过渡。
]
)TYP";
    } else if (chapter == 1) {
        body = R"TYP(
#box(fill: rgb("#164e63"), inset: (x: 16pt, y: 8pt), radius: 8pt)[
  #text(size: 18pt, weight: "bold", fill: rgb("#38bdf8"))[CHAPTER 02 · 00:15 - 00:30]
]
#v(14pt)
#text(size: 38pt, weight: "bold", fill: rgb("#f8fafc"))[几何参数与高压密封原理]
#v(6pt)
#text(size: 22pt, fill: rgb("#94a3b8"))[DN100 / PN16 标准尺寸与垫片压紧力学]
#v(18pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#1e3a5f") + 2pt, inset: 22pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#38bdf8"))[1. 标准化几何参数（EN 1092-1 / HG/T 20592）]
  #v(10pt)
  #grid(
    columns: (1fr, 1fr),
    gutter: 12pt,
    [*公称通径*：$text("DN") 100$], [*公称压力*：$text("PN") 16" bar"$],
    [*法兰外径*：$D = 220" mm"$], [*螺栓分度圆*：$K = 180" mm"$],
    [*密封面径*：$d_1 = 158" mm"$], [*螺栓规格*：$8 times text("M")16$],
  )
  #v(8pt)
  螺栓孔方位角（跨中线对称布置，避开正顶部）：
  $ theta_i = frac(2pi i, N) + frac(pi, N), quad N = 8, quad i = 0, dots, 7 $
]
#v(16pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#f59e0b") + 2pt, inset: 22pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#fbbf24"))[2. 垫片密封的预紧力平衡方程]
  #v(8pt)
  螺栓拧紧产生轴向夹紧力，将中间*弹性金属/石墨缠绕垫片*压入法兰密封面微观齿槽：
  $ F_"bolt,total" = N dot F_b >= P dot A_"eff" + 2pi b m P $
  只有当残余压紧应力大于介质内压 $P$ 乘以垫片系数 $m$ 时，法兰接头才不会发生渗漏。
]
)TYP";
    } else if (chapter == 2) {
        body = R"TYP(
#box(fill: rgb("#164e63"), inset: (x: 16pt, y: 8pt), radius: 8pt)[
  #text(size: 18pt, weight: "bold", fill: rgb("#38bdf8"))[CHAPTER 03 · 00:30 - 00:45]
]
#v(14pt)
#text(size: 38pt, weight: "bold", fill: rgb("#f8fafc"))[全套组件爆炸拆解清单]
#v(6pt)
#text(size: 22pt, fill: rgb("#94a3b8"))[29 个精密标准件的轴向配合关系]
#v(18pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#1e3a5f") + 2pt, inset: 22pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#38bdf8"))[1. 法兰连接 BOM 物料清单]
  #v(10pt)
  - *① 上/下连接管道 × 2*：碳钢 / 不锈钢工艺管线（外径 $114.3" mm"$）
  - *② 对焊凸面法兰盘 × 2*：拉丝精加工不锈钢，RF 面同轴对齐
  - *③ 密封垫片 × 1*：紫铜 / 石墨金属缠绕垫（夹于两 RF 台阶之间）
  - *④ M16 六角螺栓 × 8*：高强度合金钢，从上方贯通双法兰
  - *⑤ 平垫圈 × 8 + 六角螺母 × 8*：分散压应力、防止刮伤法兰背面
]
#v(16pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#10b981") + 2pt, inset: 22pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#34d399"))[2. 装配前三大同轴检查项]
  #v(8pt)
  1. *清洁密封面*：去除 RF 凸面油污、划痕，严禁使用旧垫片二次压紧
  2. *孔位对正*：上下法兰 8 个螺栓孔旋转角误差须 $< 0.5 degree$
  3. *同心度校验*：垫片外径贴合螺栓内切圆定位，禁止偏心挤压
]
)TYP";
    } else {
        body = R"TYP(
#box(fill: rgb("#164e63"), inset: (x: 16pt, y: 8pt), radius: 8pt)[
  #text(size: 18pt, weight: "bold", fill: rgb("#38bdf8"))[CHAPTER 04 · 00:45 - 01:00]
]
#v(14pt)
#text(size: 38pt, weight: "bold", fill: rgb("#f8fafc"))[标准安装与对角交叉拧紧]
#v(6pt)
#text(size: 22pt, fill: rgb("#94a3b8"))[四阶段标准化施工动画与力矩控制]
#v(16pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#1e3a5f") + 2pt, inset: 20pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#38bdf8"))[1. 标准化四步安装流程]
  #v(8pt)
  - *Step 1 (45-48s) 放置垫片与合拢*：垫片落入下法兰 RF 台，上法兰同轴压合
  - *Step 2 (48-51s) 穿入紧固件*：8 组 M16 螺栓由上向下穿入，底部套入垫圈与螺母
  - *Step 3 (51-57s) 星形交叉拧紧*：按对称顺序分步旋紧，防止单侧翘曲漏气
  - *Step 4 (57-60s) 全检复紧*：按顺时针复核所有螺母达到额定扭矩
]
#v(14pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#f59e0b") + 2pt, inset: 20pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#fbbf24"))[2. 8 螺栓星形对角拧紧顺序（Star Pattern）]
  #v(8pt)
  #align(center)[
    #text(size: 26pt, weight: "bold", fill: rgb("#fef3c7"))[
      $1 arrow 5 arrow 3 arrow 7 arrow 2 arrow 6 arrow 4 arrow 8$
    ]
  ]
  #v(8pt)
  分三遍递增力矩：$30% arrow 70% arrow 100%$，单颗螺栓目标扭矩公式：
  $ T = K_"nut" dot F_b dot d_"bolt" approx 185" N" dot "m" $
]
)TYP";
    }

    return stucanvas::svgx::createSVGXFromTypst(std::string(header) + body);
}

stucanvas::svgx::SvgXDocument buildStaticBackgroundSvg() {
    return stucanvas::svgx::parseSvgX(
        "<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 2560 1440'>\n"
        "  <rect width='2560' height='1440' fill='#070c17'/>\n"
        "  <rect x='64' y='72' width='1076' height='1220' rx='22' fill='#0b1220' stroke='#1e293b' stroke-width='3'/>\n"
        "  <rect x='1170' y='72' width='1326' height='1220' rx='22' fill='#0f172a' stroke='#334155' stroke-width='3'/>\n"
        "  <g font-family='DejaVu Sans' font-size='20' font-weight='bold'>\n"
        "    <rect x='64' y='20' width='290' height='38' rx='10' fill='#111c33' stroke='#1e293b' stroke-width='2'/>\n"
        "    <text x='209' y='46' text-anchor='middle' fill='#f8fafc'>01 定义与结构</text>\n"
        "    <line id='tabLine0' x1='74' y1='56' x2='344' y2='56' stroke='#38bdf8' stroke-width='5' stroke-linecap='round'/>\n"
        "    <rect x='370' y='20' width='290' height='38' rx='10' fill='#111c33' stroke='#1e293b' stroke-width='2'/>\n"
        "    <text x='515' y='46' text-anchor='middle' fill='#cbd5e1'>02 参数与密封</text>\n"
        "    <line id='tabLine1' x1='380' y1='56' x2='650' y2='56' stroke='#38bdf8' stroke-width='5' stroke-linecap='round'/>\n"
        "    <rect x='676' y='20' width='290' height='38' rx='10' fill='#111c33' stroke='#1e293b' stroke-width='2'/>\n"
        "    <text x='821' y='46' text-anchor='middle' fill='#cbd5e1'>03 爆炸拆解图</text>\n"
        "    <line id='tabLine2' x1='686' y1='56' x2='956' y2='56' stroke='#38bdf8' stroke-width='5' stroke-linecap='round'/>\n"
        "    <rect x='982' y='20' width='310' height='38' rx='10' fill='#111c33' stroke='#1e293b' stroke-width='2'/>\n"
        "    <text x='1137' y='46' text-anchor='middle' fill='#cbd5e1'>04 对角安装动画</text>\n"
        "    <line id='tabLine3' x1='992' y1='56' x2='1282' y2='56' stroke='#38bdf8' stroke-width='5' stroke-linecap='round'/>\n"
        "    <text x='2490' y='46' text-anchor='end' fill='#38bdf8'>DN100 PN16 · CAD 3D ENGINEERING TUTORIAL</text>\n"
        "  </g>\n"
        "  <line x1='79' y1='1357' x2='2481' y2='1357' stroke='#1e293b' stroke-width='18' stroke-linecap='round'/>\n"
        "  <line id='progressLine' x1='79' y1='1357' x2='2481' y2='1357' stroke='#38bdf8' stroke-width='18' stroke-linecap='round'/>\n"
        "  <text x='70' y='1398' font-family='DejaVu Sans' font-size='22' fill='#94a3b8'>StuCanvas 2K · Typst + SVGX (TrimPath) + Manifold CAD Boolean + Filament PBR + Vulkan H.264</text>\n"
        "  <text x='2490' y='1398' text-anchor='end' font-family='DejaVu Sans' font-size='22' fill='#e2e8f0'>01:00</text>\n"
        "</svg>\n");
}

// Helper to build a complete Raised-Face Weld-Neck Flange Disc centered at Z in [0, kDiscH+kNeckH]
// Base bottom is Z=0, disc top is Z=kDiscH, Raised Face top is Z=kDiscH+kRaisedFaceH (at Z_rf),
// Actually we orient the mating face at Z=0 (Raised Face protrudes to Z = -kRaisedFaceH so Z=0 is flange face,
// wait: simpler to build mating face at Z = +kDiscH + kRaisedFaceH and weld neck extending to Z = -kNeckH!).
// Let's keep Z=0 as the flange back face (where nut/bolt head seats),
// disc in [0, kDiscH], Raised Face in [kDiscH, kDiscH + kRaisedFaceH],
// and Weld Neck extending from Z=0 down to Z=-kNeckH!
// That way, when flipped upside down for the upper flange, Z=0 is still the nut/bolt seating face!
std::uint32_t buildFlangeMeshNode(stucanvas::geometry::GeometryGraph& geom, bool cutawayHalf) {
    using namespace stucanvas::geometry;

    // 1. Main flange disc [0, kDiscH]
    const std::uint32_t disc = geom.createCylinderMesh3({.height = kDiscH, .radiusLow = kFlangeOuterR, .radiusHigh = kFlangeOuterR, .circularSegments = 96, .centered = false});

    // 2. Raised Face boss [kDiscH - 0.005, kDiscH + kRaisedFaceH]
    const std::uint32_t rfRaw = geom.createCylinderMesh3({.height = kRaisedFaceH + 0.005, .radiusLow = kRaisedFaceR, .radiusHigh = kRaisedFaceR, .circularSegments = 96, .centered = false});
    const std::uint32_t rf = geom.createTransformMesh3({.meshNode = rfRaw, .translation = Point3d{0.0, 0.0, kDiscH - 0.005}});

    // 3. Weld Neck Taper Hub [-kNeckH, 0.01] (radius kPipeOuterR at -kNeckH, widening to kNeckBaseR at Z=0)
    const std::uint32_t neckRaw = geom.createCylinderMesh3({.height = kNeckH + 0.01, .radiusLow = kPipeOuterR, .radiusHigh = kNeckBaseR, .circularSegments = 96, .centered = false});
    const std::uint32_t neck = geom.createTransformMesh3({.meshNode = neckRaw, .translation = Point3d{0.0, 0.0, -kNeckH}});

    // Union disc + rf + neck
    const std::uint32_t body1 = geom.createMeshBoolean3({.a = disc, .b = rf, .operation = BooleanOperation::Union, .mode = MeshBooleanMode::FastManifold});
    std::uint32_t solid = geom.createMeshBoolean3({.a = body1, .b = neck, .operation = BooleanOperation::Union, .mode = MeshBooleanMode::FastManifold});

    // 4. Cut central bore [-kNeckH - 0.02, kDiscH + kRaisedFaceH + 0.02]
    const double totalH = kNeckH + kDiscH + kRaisedFaceH + 0.04;
    const std::uint32_t boreRaw = geom.createCylinderMesh3({.height = totalH, .radiusLow = kBoreR, .radiusHigh = kBoreR, .circularSegments = 96, .centered = false});
    const std::uint32_t bore = geom.createTransformMesh3({.meshNode = boreRaw, .translation = Point3d{0.0, 0.0, -kNeckH - 0.02}});
    solid = geom.createMeshBoolean3({.a = solid, .b = bore, .operation = BooleanOperation::Difference, .mode = MeshBooleanMode::FastManifold});

    // 5. Cut 8 equally spaced bolt holes straddling centerlines (angle = i*pi/4 + pi/8)
    const std::uint32_t holeProto = geom.createCylinderMesh3({.height = kDiscH + 0.08, .radiusLow = kBoltHoleR, .radiusHigh = kBoltHoleR, .circularSegments = 28, .centered = false});
    for (int i = 0; i < kBoltCount; ++i) {
        const double ang = static_cast<double>(i) * (2.0 * kPi / static_cast<double>(kBoltCount)) + (kPi / 8.0);
        const double hx = kPcdR * std::cos(ang);
        const double hy = kPcdR * std::sin(ang);
        const std::uint32_t hole = geom.createTransformMesh3({.meshNode = holeProto, .translation = Point3d{hx, hy, -0.04}});
        solid = geom.createMeshBoolean3({.a = solid, .b = hole, .operation = BooleanOperation::Difference, .mode = MeshBooleanMode::FastManifold});
    }

    // 6. Optional half-section cutaway for Chapter 1 engineering cross-section view
    if (cutawayHalf) {
        solid = geom.createTrimMesh3({.meshNode = solid, .normal = Point3d{0.0, 1.0, 0.0}, .originOffset = 0.0});
    }

    return solid;
}

std::uint32_t buildRingMeshNode(stucanvas::geometry::GeometryGraph& geom,
                                double outerR,
                                double innerR,
                                double height,
                                int segments = 64,
                                bool centered = true) {
    using namespace stucanvas::geometry;
    const std::uint32_t outer = geom.createCylinderMesh3({.height = height, .radiusLow = outerR, .radiusHigh = outerR, .circularSegments = segments, .centered = centered});
    const std::uint32_t inner = geom.createCylinderMesh3({.height = height + 0.02, .radiusLow = innerR, .radiusHigh = innerR, .circularSegments = segments, .centered = centered});
    return geom.createMeshBoolean3({.a = outer, .b = inner, .operation = BooleanOperation::Difference, .mode = MeshBooleanMode::FastManifold});
}

std::uint32_t buildHexBoltMeshNode(stucanvas::geometry::GeometryGraph& geom) {
    using namespace stucanvas::geometry;
    // Bolt head at Z in [0, kBoltHeadH], smooth upper shank [-0.22, 0.01], helical screw thread [-kBoltShankH, -0.20]
    const std::uint32_t head = geom.createCylinderMesh3({.height = kBoltHeadH, .radiusLow = kBoltHeadR, .radiusHigh = kBoltHeadR, .circularSegments = 6, .centered = false});
    const std::uint32_t smoothShankRaw = geom.createCylinderMesh3({.height = 0.23, .radiusLow = kBoltShankR, .radiusHigh = kBoltShankR, .circularSegments = 28, .centered = false});
    const std::uint32_t smoothShank = geom.createTransformMesh3({.meshNode = smoothShankRaw, .translation = Point3d{0.0, 0.0, -0.22}});

    const double threadLen = kBoltShankH - 0.20;
    const std::uint32_t threadRaw = geom.createScrewMesh3({.length = threadLen, .majorRadius = kBoltShankR, .minorRadius = kBoltShankR * 0.80, .pitch = 0.044, .circularSegments = 28, .centered = false});
    const std::uint32_t threadMoved = geom.createTransformMesh3({.meshNode = threadRaw, .translation = Point3d{0.0, 0.0, -kBoltShankH}});

    const std::uint32_t headAndShank = geom.createMeshBoolean3({.a = head, .b = smoothShank, .operation = BooleanOperation::Union, .mode = MeshBooleanMode::FastManifold});
    return geom.createMeshBoolean3({.a = headAndShank, .b = threadMoved, .operation = BooleanOperation::Union, .mode = MeshBooleanMode::FastManifold});
}

std::uint32_t buildHexNutMeshNode(stucanvas::geometry::GeometryGraph& geom) {
    using namespace stucanvas::geometry;
    const std::uint32_t hexOuter = geom.createCylinderMesh3({.height = kNutH, .radiusLow = kNutHexR, .radiusHigh = kNutHexR, .circularSegments = 6, .centered = false});
    const std::uint32_t threadBoreRaw = geom.createScrewMesh3({.length = kNutH + 0.02, .majorRadius = kBoltShankR * 1.02, .minorRadius = kBoltShankR * 0.82, .pitch = 0.044, .circularSegments = 28, .centered = true});
    const std::uint32_t threadBoreMoved = geom.createTransformMesh3({.meshNode = threadBoreRaw, .translation = Point3d{0.0, 0.0, kNutH * 0.5}});
    return geom.createMeshBoolean3({.a = hexOuter, .b = threadBoreMoved, .operation = BooleanOperation::Difference, .mode = MeshBooleanMode::FastManifold});
}

} // namespace

int main(int argc, char** argv) {
    using namespace stucanvas::graphics;
    using namespace stucanvas::geometry;
    using namespace stucanvas::art;
    using namespace stucanvas::svgx;

    bool useCycles = true;
    std::uint64_t totalFrames = kTotalFrames;
    std::uint32_t rtSamples = 32;
    std::string customOutPath;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--filament") {
            useCycles = false;
        } else if (arg == "--cycles") {
            useCycles = true;
        } else if (arg == "--frames" && i + 1 < argc) {
            totalFrames = std::stoull(argv[++i]);
        } else if (arg == "--samples" && i + 1 < argc) {
            rtSamples = static_cast<std::uint32_t>(std::stoul(argv[++i]));
        } else if (arg == "--out" && i + 1 < argc) {
            customOutPath = argv[++i];
        }
    }

    fs::create_directories("export");
    const std::string outputPath = !customOutPath.empty()
        ? customOutPath
        : (useCycles ? "export/flange_tutorial_cycles_2k_60s.mp4"
                     : "export/flange_tutorial_2k_60s.mp4");

    GraphicsHubConfig cfg{};
    cfg.enableValidation = false;
    cfg.enableShaderBinaryCache = true;
    GraphicsHub hub(cfg);

    if (!hub.hardwareVideoEncodeActive()) {
        std::cerr << "Hardware Vulkan video encode is not active.\n";
        return 1;
    }

    // 1. Setup Bright Studio PBR Lighting & Real CC0 PBR Textures in ArtStore
    ArtStore art;
    applyThreePointStudioLighting(art);
    {
        // High-key industrial studio IBL so high-metallic steel & copper reflect crisp bright highlights
        EnvironmentNode env = art.environment();
        env.skyColor = {0.68f, 0.78f, 0.94f};
        env.horizonColor = {0.76f, 0.82f, 0.90f};
        env.groundColor = {0.36f, 0.40f, 0.46f};
        env.ambientColor = {0.72f, 0.76f, 0.82f};
        env.iblIntensity = 90000.0f;
        art.setEnvironment(env);

        // Add wrap-around fill & bottom bounce lights so the lower flange face, bore, and nuts are brightly lit
        LightNode frontFill{};
        frontFill.kind = LightKind::Directional;
        frontFill.direction = {-0.6, -0.45, -0.65};
        frontFill.color = {0.95f, 0.97f, 1.0f};
        frontFill.intensity = 135000.0f;
        static_cast<void>(art.addLight(frontFill));

        LightNode oppositeFill{};
        oppositeFill.kind = LightKind::Directional;
        oppositeFill.direction = {0.75, -0.35, 0.55};
        oppositeFill.color = {0.88f, 0.94f, 1.0f};
        oppositeFill.intensity = 115000.0f;
        static_cast<void>(art.addLight(oppositeFill));

        LightNode bottomBounce{};
        bottomBounce.kind = LightKind::Directional;
        bottomBounce.direction = {0.25, 0.85, -0.35};
        bottomBounce.color = {0.85f, 0.90f, 0.98f};
        bottomBounce.intensity = 85000.0f;
        static_cast<void>(art.addLight(bottomBounce));
    }

    auto loadImageRgba = [](const std::string& path, std::uint32_t& outW, std::uint32_t& outH) {
        int w = 0, h = 0, ch = 0;
        stbi_uc* data = stbi_load(path.c_str(), &w, &h, &ch, 4);
        if (data == nullptr || w <= 0 || h <= 0) {
            throw std::runtime_error("Failed to load PBR texture: " + path);
        }
        outW = static_cast<std::uint32_t>(w);
        outH = static_cast<std::uint32_t>(h);
        std::vector<std::uint8_t> pixels(data, data + static_cast<std::size_t>(outW) * outH * 4U);
        stbi_image_free(data);
        return pixels;
    };

    auto loadPbrSet = [&](const std::string& prefix,
                          std::array<float, 4> baseTint,
                          float metallicScale,
                          float roughnessScale,
                          float normalScale,
                          float uvScale) {
        std::uint32_t cw = 0, ch = 0, nw = 0, nh = 0, rw = 0, rh = 0, mw = 0, mh = 0;
        auto colorPx = loadImageRgba(prefix + "_Color.jpg", cw, ch);
        auto normPx = loadImageRgba(prefix + "_NormalGL.jpg", nw, nh);
        auto roughPx = loadImageRgba(prefix + "_Roughness.jpg", rw, rh);
        auto metalPx = loadImageRgba(prefix + "_Metalness.jpg", mw, mh);

        // Pack G=Roughness, B=Metallic into metallicRoughnessMapId (linear)
        std::vector<std::uint8_t> mrPx(static_cast<std::size_t>(rw) * rh * 4U, 255);
        for (std::size_t i = 0; i < static_cast<std::size_t>(rw) * rh; ++i) {
            const std::size_t idx = i * 4U;
            mrPx[idx + 0] = 0;
            mrPx[idx + 1] = roughPx[idx + 0];
            mrPx[idx + 2] = (i < static_cast<std::size_t>(mw) * mh) ? metalPx[idx + 0] : 255;
            mrPx[idx + 3] = 255;
        }

        MaterialNode mat{};
        mat.baseColor = baseTint;
        mat.baseColorMapId = art.addTextureRgba8(cw, ch, std::move(colorPx), true,
                                                 TextureWrap::Repeat, TextureWrap::Repeat,
                                                 TextureFilter::Linear, TextureFilter::Linear);
        mat.normalMapId = art.addTextureRgba8(nw, nh, std::move(normPx), false,
                                              TextureWrap::Repeat, TextureWrap::Repeat,
                                              TextureFilter::Linear, TextureFilter::Linear);
        mat.metallicRoughnessMapId = art.addTextureRgba8(rw, rh, std::move(mrPx), false,
                                                         TextureWrap::Repeat, TextureWrap::Repeat,
                                                         TextureFilter::Linear, TextureFilter::Linear);
        mat.normalScale = normalScale;
        mat.metallic = metallicScale;
        mat.roughness = roughnessScale;
        mat.reflectance = 0.62f;
        mat.clearCoat = 0.10f;
        mat.mappingMode = TextureMappingMode::TriplanarSmart;
        mat.triplanarSharpness = 4.0f;
        mat.uvScaleX = uvScale;
        mat.uvScaleY = uvScale;
        return mat;
    };

    // Real CC0 Machined Steel (ambientCG Metal009: Color + NormalGL + Roughness + Metalness)
    MaterialNode flangeMatNode = loadPbrSet(
        "assets/pbr_metal/Metal009/Metal009_1K-JPG",
        {0.94f, 0.96f, 0.99f, 1.0f}, 0.92f, 0.88f, 0.35f, 0.45f);
    const std::uint32_t flangeMat = art.addMaterial(flangeMatNode);

    // Cutaway Flange Inner Highlight (cool machined steel tint)
    MaterialNode cutawayMatNode = flangeMatNode;
    cutawayMatNode.baseColor = {0.80f, 0.89f, 0.99f, 1.0f};
    const std::uint32_t cutawayMat = art.addMaterial(cutawayMatNode);

    // Real CC0 Industrial Coated Steel Pipe (ambientCG Metal027 NormalGL + Roughness + industrial slate-blue tint)
    MaterialNode pipeMatNode = loadPbrSet(
        "assets/pbr_metal/Metal027/Metal027_1K-JPG",
        {0.42f, 0.56f, 0.72f, 1.0f}, 0.72f, 0.90f, 0.42f, 0.55f);
    pipeMatNode.baseColorMapId = 0; // Keep Metal027's real NormalGL + Roughness/Metalness maps with readable slate-blue coating
    const std::uint32_t pipeMat = art.addMaterial(pipeMatNode);

    // Copper / Spiral-Wound Sealing Gasket (smooth satin copper)
    MaterialNode gasketMatNode{};
    gasketMatNode.baseColor = {0.93f, 0.58f, 0.30f, 1.0f};
    gasketMatNode.metallic = 0.88f;
    gasketMatNode.roughness = 0.28f;
    gasketMatNode.anisotropy = 0.35f;
    const std::uint32_t gasketMat = art.addMaterial(gasketMatNode);

    // High-Strength Zinc/Black-Oxide Bolt & Nut (idle)
    MaterialNode boltIdleMatNode{};
    boltIdleMatNode.baseColor = {0.90f, 0.74f, 0.30f, 1.0f}; // Gold chromate grade 8.8
    boltIdleMatNode.metallic = 0.90f;
    boltIdleMatNode.roughness = 0.22f;
    const std::uint32_t boltIdleMat = art.addMaterial(boltIdleMatNode);

    // Washer (bright silver steel)
    MaterialNode washerMatNode{};
    washerMatNode.baseColor = {0.86f, 0.88f, 0.92f, 1.0f};
    washerMatNode.metallic = 0.94f;
    washerMatNode.roughness = 0.20f;
    const std::uint32_t washerMat = art.addMaterial(washerMatNode);

    // Active Tightening Bolt/Nut Highlight (glowing amber-orange)
    MaterialNode boltActiveMatNode{};
    boltActiveMatNode.baseColor = {1.0f, 0.65f, 0.12f, 1.0f};
    boltActiveMatNode.emissive = {1.0f, 0.48f, 0.05f};
    boltActiveMatNode.emissiveIntensity = 2.4f;
    boltActiveMatNode.metallic = 0.6f;
    boltActiveMatNode.roughness = 0.25f;
    const std::uint32_t boltActiveMat = art.addMaterial(boltActiveMatNode);

    // Completed Torqued Bolt/Nut Highlight (emerald steel)
    MaterialNode boltDoneMatNode{};
    boltDoneMatNode.baseColor = {0.22f, 0.88f, 0.56f, 1.0f};
    boltDoneMatNode.emissive = {0.06f, 0.38f, 0.20f};
    boltDoneMatNode.emissiveIntensity = 0.8f;
    boltDoneMatNode.metallic = 0.82f;
    boltDoneMatNode.roughness = 0.24f;
    const std::uint32_t boltDoneMat = art.addMaterial(boltDoneMatNode);

    // Glowing Cyan PCD / Dimension Indicator Ring
    MaterialNode pcdRingMatNode{};
    pcdRingMatNode.baseColor = {0.15f, 0.80f, 0.98f, 1.0f};
    pcdRingMatNode.emissive = {0.12f, 0.72f, 0.98f};
    pcdRingMatNode.emissiveIntensity = 2.2f;
    pcdRingMatNode.metallic = 0.1f;
    pcdRingMatNode.roughness = 0.3f;
    const std::uint32_t pcdRingMat = art.addMaterial(pcdRingMatNode);

    // 2. Build CAD Geometry Assets via Manifold3D Booleans
    GeometryGraph geom;
    const std::uint32_t flangeFullId = buildFlangeMeshNode(geom, false);
    const std::uint32_t flangeCutawayId = buildFlangeMeshNode(geom, true);
    const std::uint32_t gasketId = buildRingMeshNode(geom, kGasketOutR, kGasketInR, kGasketH, 72, true);
    const std::uint32_t pipeId = buildRingMeshNode(geom, kPipeOuterR, kBoreR, 1.05, 64, false);
    const std::uint32_t boltId = buildHexBoltMeshNode(geom);
    const std::uint32_t washerId = buildRingMeshNode(geom, kWasherOutR, kWasherInR, kWasherH, 32, false);
    const std::uint32_t nutId = buildHexNutMeshNode(geom);
    const std::uint32_t pcdRingId = geom.createTorusMesh3({.majorRadius = kPcdR, .minorRadius = 0.016, .circularSegments = 48});
    const std::uint32_t rfRingId = geom.createTorusMesh3({.majorRadius = kRaisedFaceR, .minorRadius = 0.014, .circularSegments = 48});

    for (const std::uint32_t id : {flangeFullId, flangeCutawayId, gasketId, pipeId, boltId, washerId, nutId, pcdRingId, rfRingId}) {
        geom.evaluate(id);
    }

    // Star Cross-Tightening sequence for 8 bolts (0-based indices):
    // 1->5->3->7->2->6->4->8 in 1-based => {0, 4, 2, 6, 1, 5, 3, 7}
    const std::array<int, 8> kTightenOrder{0, 4, 2, 6, 1, 5, 3, 7};

    auto buildSceneItems = [&](double t, std::vector<GeometryRenderItem>& items, int chapter) {
        items.clear();

        if (chapter == 0) {
            // Chapter 1 (0..15s): Single Flange Disc inspection + Half-Section Cutaway (7.5s..14.0s)
            const bool showCutaway = (t >= 7.5 && t <= 14.0);
            const double spin = t * 0.32;
            const std::uint32_t activeFlange = showCutaway ? flangeCutawayId : flangeFullId;
            items.push_back(GeometryRenderItem{
                .geometryNodeId = activeFlange,
                .modelMatrix = makeCadTransform(0.0, -0.10, 0.0, spin, false, 1.15),
                .overrideMaterialId = showCutaway ? cutawayMat : flangeMat,
            });

            // Glowing PCD bolt-circle ring floating just above the flange face
            const double ringBob = 0.04 * std::sin(t * 3.0);
            items.push_back(GeometryRenderItem{
                .geometryNodeId = pcdRingId,
                .modelMatrix = makeCadTransform(0.0, -0.10 + (kDiscH + kRaisedFaceH + 0.08 + ringBob) * 1.15, 0.0, spin, false, 1.15),
                .overrideMaterialId = pcdRingMat,
            });
            // Glowing Raised-Face indicator ring
            items.push_back(GeometryRenderItem{
                .geometryNodeId = rfRingId,
                .modelMatrix = makeCadTransform(0.0, -0.10 + (kDiscH + kRaisedFaceH + 0.025) * 1.15, 0.0, spin, false, 1.15),
                .overrideMaterialId = boltActiveMat,
            });
            return;
        }

        if (chapter == 1) {
            // Chapter 2 (15..30s): Sealing Principle (Lower Flange + Gasket + Upper Flange + Pipes)
            // Gently breathes open & closed to showcase how the two Raised Faces compress the Gasket
            const double localT = t - 15.0;
            const double gap = 0.14 + 0.12 * std::cos(localT * 1.2);
            const double matingY = 0.0;
            const double lowerFlangeBaseY = matingY - (kGasketH * 0.5 + gap + kDiscH + kRaisedFaceH);
            const double upperFlangeBaseY = matingY + (kGasketH * 0.5 + gap + kDiscH + kRaisedFaceH);

            // Lower Pipe & Lower Flange
            items.push_back(GeometryRenderItem{
                .geometryNodeId = pipeId,
                .modelMatrix = makeCadTransform(0.0, lowerFlangeBaseY - kNeckH - 1.05, 0.0, 0.0, false),
                .overrideMaterialId = pipeMat,
            });
            items.push_back(GeometryRenderItem{
                .geometryNodeId = flangeFullId,
                .modelMatrix = makeCadTransform(0.0, lowerFlangeBaseY, 0.0, 0.0, false),
                .overrideMaterialId = flangeMat,
            });

            // Copper Gasket floating at center
            items.push_back(GeometryRenderItem{
                .geometryNodeId = gasketId,
                .modelMatrix = makeCadTransform(0.0, matingY, 0.0, localT * 0.25, false),
                .overrideMaterialId = gasketMat,
            });

            // Upper Flange & Upper Pipe
            items.push_back(GeometryRenderItem{
                .geometryNodeId = flangeFullId,
                .modelMatrix = makeCadTransform(0.0, upperFlangeBaseY, 0.0, 0.0, true),
                .overrideMaterialId = flangeMat,
            });
            items.push_back(GeometryRenderItem{
                .geometryNodeId = pipeId,
                .modelMatrix = makeCadTransform(0.0, upperFlangeBaseY + kNeckH + 1.05, 0.0, 0.0, true),
                .overrideMaterialId = pipeMat,
            });

            // Highlight rings around both Raised Faces
            items.push_back(GeometryRenderItem{
                .geometryNodeId = rfRingId,
                .modelMatrix = makeCadTransform(0.0, matingY - kGasketH * 0.5 - gap * 0.5, 0.0, 0.0, false),
                .overrideMaterialId = pcdRingMat,
            });
            items.push_back(GeometryRenderItem{
                .geometryNodeId = rfRingId,
                .modelMatrix = makeCadTransform(0.0, matingY + kGasketH * 0.5 + gap * 0.5, 0.0, 0.0, false),
                .overrideMaterialId = pcdRingMat,
            });
            return;
        }

        if (chapter == 2) {
            // Chapter 3 (30..45s): Full 29-Part Exploded Assembly View
            const double localT = t - 30.0;
            // Expand smoothly from 0..4s, hold 4..12s, slight breathe
            const double explode = remapSmooth(localT, 0.4, 4.0) * (1.0 - 0.15 * remapSmooth(localT, 12.5, 14.8));

            const double gasketY = 0.0;
            const double lowerFlangeBaseY = -(kGasketH * 0.5 + kDiscH + kRaisedFaceH) - 0.42 * explode;
            const double upperFlangeBaseY = (kGasketH * 0.5 + kDiscH + kRaisedFaceH) + 0.42 * explode;
            const double lowerPipeY = lowerFlangeBaseY - kNeckH - 1.05 - 0.55 * explode;
            const double upperPipeY = upperFlangeBaseY + kNeckH + 1.05 + 0.55 * explode;

            items.push_back(GeometryRenderItem{
                .geometryNodeId = pipeId,
                .modelMatrix = makeCadTransform(0.0, lowerPipeY, 0.0, 0.0, false),
                .overrideMaterialId = pipeMat,
            });
            items.push_back(GeometryRenderItem{
                .geometryNodeId = flangeFullId,
                .modelMatrix = makeCadTransform(0.0, lowerFlangeBaseY, 0.0, 0.0, false),
                .overrideMaterialId = flangeMat,
            });
            items.push_back(GeometryRenderItem{
                .geometryNodeId = gasketId,
                .modelMatrix = makeCadTransform(0.0, gasketY, 0.0, 0.0, false),
                .overrideMaterialId = gasketMat,
            });
            items.push_back(GeometryRenderItem{
                .geometryNodeId = flangeFullId,
                .modelMatrix = makeCadTransform(0.0, upperFlangeBaseY, 0.0, 0.0, true),
                .overrideMaterialId = flangeMat,
            });
            items.push_back(GeometryRenderItem{
                .geometryNodeId = pipeId,
                .modelMatrix = makeCadTransform(0.0, upperPipeY, 0.0, 0.0, true),
                .overrideMaterialId = pipeMat,
            });

            // 8 Bolts above, 8 Washers + 8 Nuts below
            const double boltY = upperFlangeBaseY + 0.95 * explode + 0.12;
            const double washerY = lowerFlangeBaseY - 0.45 * explode - kWasherH;
            const double nutY = lowerFlangeBaseY - 0.92 * explode - kNutH;

            for (int i = 0; i < kBoltCount; ++i) {
                const double ang = static_cast<double>(i) * (2.0 * kPi / static_cast<double>(kBoltCount)) + (kPi / 8.0);
                const double bx = kPcdR * std::cos(ang);
                const double bz = -kPcdR * std::sin(ang); // matches makeCadTransform(x, y, z) where CAD +y -> -Z

                items.push_back(GeometryRenderItem{
                    .geometryNodeId = boltId,
                    .modelMatrix = makeCadTransform(bx, boltY, bz, 0.0, false),
                    .overrideMaterialId = boltIdleMat,
                });
                items.push_back(GeometryRenderItem{
                    .geometryNodeId = washerId,
                    .modelMatrix = makeCadTransform(bx, washerY, bz, 0.0, false),
                    .overrideMaterialId = washerMat,
                });
                items.push_back(GeometryRenderItem{
                    .geometryNodeId = nutId,
                    .modelMatrix = makeCadTransform(bx, nutY, bz, 0.0, false),
                    .overrideMaterialId = boltIdleMat,
                });
            }
            return;
        }

        // Chapter 4 (45..60s): 4-Step Installation + Star Cross-Tightening Animation
        const double localT = t - 45.0;

        // Step 1 (0..3.0s): Gasket seats on Lower Flange, Upper Flange + Pipe close down
        const double closeFrac = remapSmooth(localT, 0.2, 2.8);
        const double gasketDrop = 0.35 * (1.0 - remapSmooth(localT, 0.0, 1.5));
        const double upperDrop = 0.85 * (1.0 - closeFrac);

        const double lowerFlangeBaseY = -(kGasketH * 0.5 + kDiscH + kRaisedFaceH);
        const double upperFlangeBaseY = (kGasketH * 0.5 + kDiscH + kRaisedFaceH) + upperDrop;

        items.push_back(GeometryRenderItem{
            .geometryNodeId = pipeId,
            .modelMatrix = makeCadTransform(0.0, lowerFlangeBaseY - kNeckH - 1.05, 0.0, 0.0, false),
            .overrideMaterialId = pipeMat,
        });
        items.push_back(GeometryRenderItem{
            .geometryNodeId = flangeFullId,
            .modelMatrix = makeCadTransform(0.0, lowerFlangeBaseY, 0.0, 0.0, false),
            .overrideMaterialId = flangeMat,
        });
        items.push_back(GeometryRenderItem{
            .geometryNodeId = gasketId,
            .modelMatrix = makeCadTransform(0.0, gasketDrop, 0.0, 0.0, false),
            .overrideMaterialId = gasketMat,
        });
        items.push_back(GeometryRenderItem{
            .geometryNodeId = flangeFullId,
            .modelMatrix = makeCadTransform(0.0, upperFlangeBaseY, 0.0, 0.0, true),
            .overrideMaterialId = flangeMat,
        });
        items.push_back(GeometryRenderItem{
            .geometryNodeId = pipeId,
            .modelMatrix = makeCadTransform(0.0, upperFlangeBaseY + kNeckH + 1.05, 0.0, 0.0, true),
            .overrideMaterialId = pipeMat,
        });

        // Step 2 (3.0..6.0s): Insert all 8 Bolts from top, Washers + Nuts from bottom
        const double insertFrac = remapSmooth(localT, 3.0, 5.8);
        const double boltSeatedY = upperFlangeBaseY; // Bolt head rests on Z=0 of flipped upper flange
        const double boltStartY = boltSeatedY + 0.95;
        const double boltCurY = boltStartY + (boltSeatedY - boltStartY) * insertFrac;

        const double washerSeatedY = lowerFlangeBaseY - kWasherH;
        const double washerStartY = washerSeatedY - 0.55;
        const double washerCurY = washerStartY + (washerSeatedY - washerStartY) * insertFrac;

        // Nut starts 0.14 below seated position even after Step 2, ready to spin tight in Step 3
        const double nutSeatedY = washerSeatedY - kNutH;
        const double nutReadyY = nutSeatedY - 0.14;
        const double nutStartY = nutSeatedY - 0.85;
        const double nutBaseY = nutStartY + (nutReadyY - nutStartY) * insertFrac;

        // Step 3 (6.0..12.5s): Star Cross-Tightening 1->5->3->7->2->6->4->8 (8 bolts * 0.80s = 6.4s)
        // Map boltIdx -> orderRank in kTightenOrder
        std::array<int, 8> orderRank{};
        for (int rank = 0; rank < 8; ++rank) {
            orderRank[static_cast<std::size_t>(kTightenOrder[static_cast<std::size_t>(rank)])] = rank;
        }

        for (int i = 0; i < kBoltCount; ++i) {
            const double ang = static_cast<double>(i) * (2.0 * kPi / static_cast<double>(kBoltCount)) + (kPi / 8.0);
            const double bx = kPcdR * std::cos(ang);
            const double bz = -kPcdR * std::sin(ang);

            const int rank = orderRank[static_cast<std::size_t>(i)];
            const double tightStart = 6.0 + static_cast<double>(rank) * 0.80;
            const double tightEnd = tightStart + 0.72;
            const double tightFrac = remapSmooth(localT, tightStart, tightEnd);
            const bool isTightening = (localT >= tightStart && localT < tightEnd);
            const bool isDone = (localT >= tightEnd);

            const double nutY = (localT < 6.0)
                ? nutBaseY
                : (nutReadyY + (nutSeatedY - nutReadyY) * tightFrac);
            const double nutSpin = tightFrac * (2.0 * kPi * 3.0); // 3 full turns
            const double boltSpin = tightFrac * (kPi / 3.0);

            std::uint32_t curBoltMat = boltIdleMat;
            if (isTightening) {
                curBoltMat = boltActiveMat;
            } else if (isDone) {
                curBoltMat = boltDoneMat;
            }

            items.push_back(GeometryRenderItem{
                .geometryNodeId = boltId,
                .modelMatrix = makeCadTransform(bx, boltCurY, bz, boltSpin, false),
                .overrideMaterialId = curBoltMat,
            });
            items.push_back(GeometryRenderItem{
                .geometryNodeId = washerId,
                .modelMatrix = makeCadTransform(bx, washerCurY, bz, 0.0, false),
                .overrideMaterialId = washerMat,
            });
            items.push_back(GeometryRenderItem{
                .geometryNodeId = nutId,
                .modelMatrix = makeCadTransform(bx, nutY, bz, nutSpin, false),
                .overrideMaterialId = curBoltMat,
            });
        }
    };

    // 3. Pre-compile 4 Typst chapter cards
    const std::array<SvgXDocument, 4> typstCards{
        compileChapterTypstCard(0),
        compileChapterTypstCard(1),
        compileChapterTypstCard(2),
        compileChapterTypstCard(3),
    };

    // 4. Create 2K H.264 video encoder
    const VideoEncoderHandle enc = hub.createVideoEncoder(VideoEncodeConfig{
        .outputPath = outputPath,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 20000000,
        .gopSize = kFps,
        .codec = VideoCodecKind::H264,
    });

    // Lock global normalization across the exploded stack so camera scale never jumps!
    {
        ArtScene3DConfig initCfg{};
        initCfg.msaaSamples = 4;
        initCfg.clearColor = {0.0f, 0.0f, 0.0f, 0.0f};
        buildSceneItems(36.0, initCfg.items, 2); // Peak exploded extent
        static_cast<void>(hub.renderGeometryScene3D(1300, 1180, geom, art, initCfg));
        static_cast<void>(hub.submitAndReclaim());
    }

    SvgXDocument bgDoc = buildStaticBackgroundSvg();
    SvgXNode* progressNode = findSvgXNodeById(bgDoc.root, "progressLine");
    const std::array<SvgXNode*, 4> tabNodes{
        findSvgXNodeById(bgDoc.root, "tabLine0"),
        findSvgXNodeById(bgDoc.root, "tabLine1"),
        findSvgXNodeById(bgDoc.root, "tabLine2"),
        findSvgXNodeById(bgDoc.root, "tabLine3"),
    };

    int lastChapter = -1;
    GpuImageHandle typstLayer{};
    std::cout << "Rendering " << totalFrames << " frames (2560x1440 @ 30fps, backend="
              << (useCycles ? "Cycles" : "Filament") << ") -> " << outputPath << "...\n";

    for (std::uint64_t f = 0; f < totalFrames; ++f) {
        const double t = static_cast<double>(f) / static_cast<double>(kFps);
        const int chapter = std::clamp(static_cast<int>(t / 15.0), 0, 3);

        if (chapter != lastChapter) {
            typstLayer = hub.renderSvgX(1060, 1200, typstCards[static_cast<std::size_t>(chapter)]);
            for (int i = 0; i < 4; ++i) {
                if (tabNodes[static_cast<std::size_t>(i)] != nullptr) {
                    setSvgXNodeTrimPath(
                        *tabNodes[static_cast<std::size_t>(i)],
                        0.0,
                        (i == chapter) ? 1.0 : 0.001,
                        false);
                }
            }
            lastChapter = chapter;
        }

        if (progressNode != nullptr) {
            setSvgXNodeTrimPath(*progressNode, 0.0, std::max(0.002, t / static_cast<double>(kDurationSec)), false);
        }
        const GpuImageHandle bgCanvas = hub.renderSvgX(kWidth, kHeight, bgDoc);

        ArtScene3DConfig scCfg{};
        scCfg.backend = useCycles ? Scene3DBackend::Cycles : Scene3DBackend::Filament;
        scCfg.rayTraceSamples = rtSamples;
        scCfg.rayTraceMaxBounces = 6;
        scCfg.rayTraceDenoise = true;
        scCfg.msaaSamples = 4;
        scCfg.clearColor = {0.07f, 0.11f, 0.19f, 1.0f};

        // Smooth choreographed camera per chapter
        double camRadius = 3.2;
        double camHeight = 1.6;
        double orbitAng = 0.55 + t * 0.24;
        if (chapter == 0) {
            camRadius = 3.15;
            camHeight = 1.75 + 0.35 * std::sin(t * 0.5);
            orbitAng = 0.4 + t * 0.30;
        } else if (chapter == 1) {
            camRadius = 3.75;
            camHeight = 1.05 + 0.45 * std::sin((t - 15.0) * 0.4);
            orbitAng = 0.8 + (t - 15.0) * 0.28;
        } else if (chapter == 2) {
            camRadius = 5.45;
            camHeight = 1.95 + 0.35 * std::sin((t - 30.0) * 0.35);
            orbitAng = 0.6 + (t - 30.0) * 0.35;
        } else {
            camRadius = 3.95;
            camHeight = 1.95 - 0.55 * std::sin((t - 45.0) * 0.28);
            orbitAng = 0.35 + (t - 45.0) * 0.40;
        }

        scCfg.camera.eye = {
            camRadius * std::cos(orbitAng),
            camHeight,
            camRadius * std::sin(orbitAng)};
        scCfg.camera.target = {0.0, 0.0, 0.0};
        scCfg.camera.fovDegrees = 38.0;
        buildSceneItems(t, scCfg.items, chapter);
        const GpuImageHandle scene3dLayer = hub.drawScene3D(1300, 1180, geom, art, scCfg);

        BlendLayer typLayerDesc{};
        typLayerDesc.image = typstLayer;
        typLayerDesc.posX = 72.0f;
        typLayerDesc.posY = 82.0f;

        BlendLayer threeDDesc{};
        threeDDesc.image = scene3dLayer;
        threeDDesc.posX = 1183.0f;
        threeDDesc.posY = 92.0f;
        threeDDesc.borderRadius = 22.0f;
        threeDDesc.borderWidth = 3.0f;
        threeDDesc.borderColor = {0.22f, 0.74f, 0.97f, 0.85f};

        const GpuImageHandle finalFrame = hub.blendImages(bgCanvas, {typLayerDesc, threeDDesc});
        hub.encodeVideoFrame(enc, finalFrame, static_cast<std::int64_t>(f));
        static_cast<void>(hub.submitAndReclaim());

        const std::string previewSuffix = useCycles ? "_cycles" : "";
        if (f == 0) {
            hub.exportPng(finalFrame, "export/flange_preview_f0" + previewSuffix + ".png");
        } else if (f == 150) {
            hub.exportPng(finalFrame, "export/flange_preview_ch1" + previewSuffix + ".png");
        } else if (f == 600) {
            hub.exportPng(finalFrame, "export/flange_preview_ch2" + previewSuffix + ".png");
        } else if (f == 1080) {
            hub.exportPng(finalFrame, "export/flange_preview_ch3" + previewSuffix + ".png");
        } else if (f == 1620) {
            hub.exportPng(finalFrame, "export/flange_preview_ch4" + previewSuffix + ".png");
        }

        if ((f + 1) % 30 == 0 || f + 1 == totalFrames) {
            std::cout << "  progress: " << (f + 1) << " / " << totalFrames << " frames\n";
        }
    }

    hub.finishVideoEncoder(enc);
    const std::uint64_t encodedCount = hub.encodedVideoFrameCount(enc);
    hub.waitIdle();

    std::cout << "Done! Encoded " << encodedCount << " frames to " << outputPath
              << " (" << fs::file_size(outputPath) << " bytes)\n";
    return 0;
}
