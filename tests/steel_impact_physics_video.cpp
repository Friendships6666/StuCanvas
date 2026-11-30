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

constexpr int kGridX = 10;
constexpr int kGridY = 10;
constexpr int kGridZ = 10;
constexpr double kCubeSize = 0.68;
constexpr double kCubeHalf = kCubeSize * 0.5;
constexpr double kSphereRadius = 2.10;

double smoothstep01(double x) {
    const double t = std::clamp(x, 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

// Smoothly interpolate BodyState3D (lerp position + slerp/nlerp quaternion -> column-major Mat4d)
// so even deep bullet-time slow motion has zero discrete stepping jitter.
stucanvas::graphics::Mat4d interpolateBodyMatrix(const stucanvas::physics::BodyState3D& a,
                                                 const stucanvas::physics::BodyState3D& b,
                                                 double alpha) {
    const double t = std::clamp(alpha, 0.0, 1.0);
    const double px = a.position[0] + (b.position[0] - a.position[0]) * t;
    const double py = a.position[1] + (b.position[1] - a.position[1]) * t;
    const double pz = a.position[2] + (b.position[2] - a.position[2]) * t;

    double qx0 = a.rotationQuat[0], qy0 = a.rotationQuat[1], qz0 = a.rotationQuat[2], qw0 = a.rotationQuat[3];
    double qx1 = b.rotationQuat[0], qy1 = b.rotationQuat[1], qz1 = b.rotationQuat[2], qw1 = b.rotationQuat[3];
    double dot = qx0 * qx1 + qy0 * qy1 + qz0 * qz1 + qw0 * qw1;
    if (dot < 0.0) {
        qx1 = -qx1; qy1 = -qy1; qz1 = -qz1; qw1 = -qw1;
        dot = -dot;
    }
    double qx, qy, qz, qw;
    if (dot > 0.9995) {
        qx = qx0 + (qx1 - qx0) * t;
        qy = qy0 + (qy1 - qy0) * t;
        qz = qz0 + (qz1 - qz0) * t;
        qw = qw0 + (qw1 - qw0) * t;
    } else {
        const double theta0 = std::acos(std::clamp(dot, -1.0, 1.0));
        const double theta = theta0 * t;
        const double sinTheta = std::sin(theta);
        const double sinTheta0 = std::sin(theta0);
        const double s0 = std::cos(theta) - dot * sinTheta / sinTheta0;
        const double s1 = sinTheta / sinTheta0;
        qx = s0 * qx0 + s1 * qx1;
        qy = s0 * qy0 + s1 * qy1;
        qz = s0 * qz0 + s1 * qz1;
        qw = s0 * qw0 + s1 * qw1;
    }
    const double invLen = 1.0 / std::max(1e-12, std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw));
    qx *= invLen; qy *= invLen; qz *= invLen; qw *= invLen;

    const double xx = qx * qx, yy = qy * qy, zz = qz * qz;
    const double xy = qx * qy, xz = qx * qz, yz = qy * qz;
    const double wx = qw * qx, wy = qw * qy, wz = qw * qz;

    stucanvas::graphics::Mat4d m = stucanvas::graphics::Mat4d::identity();
    m.cols[0] = 1.0 - 2.0 * (yy + zz);
    m.cols[1] = 2.0 * (xy + wz);
    m.cols[2] = 2.0 * (xz - wy);

    m.cols[4] = 2.0 * (xy - wz);
    m.cols[5] = 1.0 - 2.0 * (xx + zz);
    m.cols[6] = 2.0 * (yz + wx);

    m.cols[8] = 2.0 * (xz + wy);
    m.cols[9] = 2.0 * (yz - wx);
    m.cols[10] = 1.0 - 2.0 * (xx + yy);

    m.cols[12] = px;
    m.cols[13] = py;
    m.cols[14] = pz;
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
  #text(size: 18pt, weight: "bold", fill: rgb("#38bdf8"))[PHASE 01 · 00:00 - 00:15]
]
#v(14pt)
#text(size: 38pt, weight: "bold", fill: rgb("#f8fafc"))[10×10×10 钢铁立方体冲击]
#v(6pt)
#text(size: 22pt, fill: rgb("#94a3b8"))[Jolt Physics 3D · 1002 个刚体高精度多子步迭代]
#v(18pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#1e3a5f") + 2pt, inset: 22pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#38bdf8"))[1. 刚体物理初始条件]
  #v(10pt)
  - *靶标立方阵*：$10 times 10 times 10 = 1000$ 个精加工钢铁正方体（边长 $0.68" m"$，单重 $5.0" kg"$）
  - *重型冲击钢球*：实心高密度钢球（半径 $2.10" m"$，质量 $260.0" kg"$）
  - *侧向初速度*：$v_0 = 28.0" m/s"$，初始动量 $p_0 = 7280" kg" dot "m/s"$
  - *精细迭代步长*：$Delta t = 1/240" s"$，每步 $4$ 子步（等效 $960" Hz"$ 碰撞求解）
]
#v(16pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#0284c7") + 2pt, inset: 22pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#38bdf8"))[2. 消除抖动与瞬移的关键优化]
  #v(8pt)
  高频率子步迭代（$960" Hz"$）消除高速穿透回弹，结合渲染帧间的 *位置线性插值 + 四元数球面插值（Slerp）*，慢动作播放依然丝滑流畅。
]
)TYP";
    } else if (chapter == 1) {
        body = R"TYP(
#box(fill: rgb("#78350f"), inset: (x: 16pt, y: 8pt), radius: 8pt)[
  #text(size: 18pt, weight: "bold", fill: rgb("#fbbf24"))[PHASE 02 · 00:15 - 00:30 · 0.12× 慢动作]
]
#v(14pt)
#text(size: 38pt, weight: "bold", fill: rgb("#f8fafc"))[立体冲击波与千体链式飞散]
#v(6pt)
#text(size: 22pt, fill: rgb("#94a3b8"))[子弹时间观测 1000 个钢块三维碰撞传递]
#v(18pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#f59e0b") + 2pt, inset: 22pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#fbbf24"))[1. 冲击瞬时动力学方程]
  #v(10pt)
  重型钢球撞击 $10 times 10 times 10$ 立方阵后，冲击波沿三维接触网络向纵深传递：
  $ E_"k,0" = frac(1, 2) M v_0^2 = frac(1, 2) times 260 times 28^2 = 101.92" kJ" $
  $ arrow(J) = integral_(t_0)^(t_1) arrow(F)_"contact"(t) thin dif t = Delta (m arrow(v)) $
]
#v(16pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#1e3a5f") + 2pt, inset: 22pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#38bdf8"))[2. 前后排遮挡与纵深坍塌]
  #v(8pt)
  前排钢块受侧向撞击向内挤压，同时将脉冲传递给后排 $9$ 层钢块，形成真实的锥形飞溅与顶部垮塌。
]
)TYP";
    } else if (chapter == 2) {
        body = R"TYP(
#box(fill: rgb("#164e63"), inset: (x: 16pt, y: 8pt), radius: 8pt)[
  #text(size: 18pt, weight: "bold", fill: rgb("#38bdf8"))[PHASE 03 · 00:30 - 00:45]
]
#v(14pt)
#text(size: 38pt, weight: "bold", fill: rgb("#f8fafc"))[二次碰撞、弹跳与能量耗散]
#v(6pt)
#text(size: 22pt, fill: rgb("#94a3b8"))[恢复 1.0× 实时速率下的千体交互结算]
#v(18pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#1e3a5f") + 2pt, inset: 22pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#38bdf8"))[1. 非弹性碰撞能量衰减]
  #v(10pt)
  $1000$ 个钢块在落地及相互碰撞中，动能按恢复系数平方比逐步耗散：
  $ frac(E_"k,after", E_"k,before") approx e^2 = 0.28^2 approx 7.8% $
  高密度堆积体的多点摩擦与碰撞阻尼迅速吸收冲击能量。
]
#v(16pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#10b981") + 2pt, inset: 22pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#34d399"))[2. Jolt 多核广相与约束求解]
  #v(8pt)
  $1002$ 个刚体、数千个瞬时接触点在 Jolt 多核线程池中并行完成广相（Broad-Phase）与顺序脉冲求解。
]
)TYP";
    } else {
        body = R"TYP(
#box(fill: rgb("#064e3b"), inset: (x: 16pt, y: 8pt), radius: 8pt)[
  #text(size: 18pt, weight: "bold", fill: rgb("#34d399"))[PHASE 04 · 00:45 - 01:00]
]
#v(14pt)
#text(size: 38pt, weight: "bold", fill: rgb("#f8fafc"))[摩擦减速与稳态休眠收敛]
#v(6pt)
#text(size: 22pt, fill: rgb("#94a3b8"))[全景俯瞰千块钢铁残骸与钢球静止]
#v(18pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#10b981") + 2pt, inset: 22pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#34d399"))[1. 滑动摩擦减速阶段]
  #v(10pt)
  落地后的钢铁方阵受库仑干摩擦约束：
  $ f_"slide" = mu_k N = mu_k m g $
  当线速度与角速度低于休眠阈值时，刚体自动进入 `sleeping = true` 休眠状态，系统完全稳定。
]
#v(16pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#1e3a5f") + 2pt, inset: 22pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#38bdf8"))[2. 管线零耦合总结]
  #v(8pt)
  - 物理计算中心：`PhysicsWorld3D`（$240" Hz" times 4$ 子步）
  - 真实钢铁 PBR：`Metal009`（1K 法线/粗糙度/金属度，显存零拷贝缓存）
  - 硬件输出：`2560×1440 @ 30fps` Vulkan H.264 极速编码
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
        "    <text x='209' y='46' text-anchor='middle' fill='#f8fafc'>01 蓄势冲击</text>\n"
        "    <line id='tabLine0' x1='74' y1='56' x2='344' y2='56' stroke='#38bdf8' stroke-width='5' stroke-linecap='round'/>\n"
        "    <rect x='370' y='20' width='290' height='38' rx='10' fill='#111c33' stroke='#1e293b' stroke-width='2'/>\n"
        "    <text x='515' y='46' text-anchor='middle' fill='#cbd5e1'>02 慢动作飞散</text>\n"
        "    <line id='tabLine1' x1='380' y1='56' x2='650' y2='56' stroke='#f59e0b' stroke-width='5' stroke-linecap='round'/>\n"
        "    <rect x='676' y='20' width='290' height='38' rx='10' fill='#111c33' stroke='#1e293b' stroke-width='2'/>\n"
        "    <text x='821' y='46' text-anchor='middle' fill='#cbd5e1'>03 二次弹跳</text>\n"
        "    <line id='tabLine2' x1='686' y1='56' x2='956' y2='56' stroke='#38bdf8' stroke-width='5' stroke-linecap='round'/>\n"
        "    <rect x='982' y='20' width='310' height='38' rx='10' fill='#111c33' stroke='#1e293b' stroke-width='2'/>\n"
        "    <text x='1137' y='46' text-anchor='middle' fill='#cbd5e1'>04 稳态收敛</text>\n"
        "    <line id='tabLine3' x1='992' y1='56' x2='1282' y2='56' stroke='#34d399' stroke-width='5' stroke-linecap='round'/>\n"
        "    <text x='2490' y='46' text-anchor='end' fill='#38bdf8'>JOLT PHYSICS 3D · 10x10x10 STEEL IMPACT (960 Hz)</text>\n"
        "  </g>\n"
        "  <line x1='79' y1='1357' x2='2481' y2='1357' stroke='#1e293b' stroke-width='18' stroke-linecap='round'/>\n"
        "  <line id='progressLine' x1='79' y1='1357' x2='2481' y2='1357' stroke='#38bdf8' stroke-width='18' stroke-linecap='round'/>\n"
        "  <text x='70' y='1398' font-family='DejaVu Sans' font-size='22' fill='#94a3b8'>StuCanvas 2K · Jolt Physics 5.7 (10x10x10 = 1000 Steel Cubes + 240Hz x 4 Substeps + Slerp) + Vulkan H.264</text>\n"
        "  <text x='2490' y='1398' text-anchor='end' font-family='DejaVu Sans' font-size='22' fill='#e2e8f0'>01:00</text>\n"
        "</svg>\n");
}

} // namespace

int main() {
    using namespace stucanvas::graphics;
    using namespace stucanvas::geometry;
    using namespace stucanvas::art;
    using namespace stucanvas::svgx;
    using namespace stucanvas::physics;

    fs::create_directories("export");
    const std::string outputPath = "export/steel_impact_10x10x10_2k_60s.mp4";

    // =========================================================================
    // 1. High-Precision Orthogonal Physics Simulation (Jolt Physics 3D)
    //    240 Hz step rate * 4 collision substeps = 960 Hz effective collision
    //    resolution to eliminate tunneling, bounce jitter, and teleporting!
    // =========================================================================
    constexpr double kSimHz = 240.0;
    constexpr std::uint32_t kSimSteps = 3600; // 15.0 seconds @ 240 Hz

    PhysicsWorld3D world({
        .gravity = {0.0, -9.81, 0.0},
        .fixedTimeStep = 1.0 / kSimHz,
        .collisionSteps = 4,
    });

    // Body 0: Large steel/concrete floor (top surface at y = 0.0)
    static_cast<void>(world.addBody({
        .motionType = BodyMotionType::Static,
        .shape = {.kind = Shape3DKind::Box, .halfExtents = {45.0, 0.5, 45.0}},
        .position = {0.0, -0.5, 0.0},
        .friction = 0.55,
        .restitution = 0.22,
    }));

    // Bodies 1..1000: 10x10x10 Steel Cube Matrix
    for (int iy = 0; iy < kGridY; ++iy) {
        for (int ix = 0; ix < kGridX; ++ix) {
            for (int iz = 0; iz < kGridZ; ++iz) {
                const double cx = (static_cast<double>(ix) - 4.5) * (kCubeSize + 0.015);
                const double cy = kCubeHalf + static_cast<double>(iy) * (kCubeSize + 0.002);
                const double cz = (static_cast<double>(iz) - 4.5) * (kCubeSize + 0.015);
                static_cast<void>(world.addBody({
                    .motionType = BodyMotionType::Dynamic,
                    .shape = {.kind = Shape3DKind::Box, .halfExtents = {kCubeHalf, kCubeHalf, kCubeHalf}},
                    .position = {cx, cy, cz},
                    .mass = 5.0,
                    .friction = 0.40,
                    .restitution = 0.28,
                    .linearDamping = 0.03,
                    .angularDamping = 0.04,
                }));
            }
        }
    }

    // Body 1001: Giant heavy steel sphere launching from the side (-X -> +X)
    static_cast<void>(world.addBody({
        .motionType = BodyMotionType::Dynamic,
        .shape = {.kind = Shape3DKind::Sphere, .radius = kSphereRadius},
        .position = {-15.0, 3.6, 0.15},
        .linearVelocity = {28.0, 1.5, 0.0},
        .angularVelocity = {0.0, 0.0, -6.0},
        .mass = 260.0,
        .friction = 0.55,
        .restitution = 0.28,
        .linearDamping = 0.14,
        .angularDamping = 0.28,
    }));

    const auto trajectory = world.simulateTrajectory(kSimSteps);
    std::cout << "Simulated " << kSimSteps << " high-precision physics steps ("
              << world.bodyCount() << " rigid bodies) via Jolt Physics.\n";

    // =========================================================================
    // 2. GraphicsHub & Real CC0 PBR Steel Materials
    // =========================================================================
    GraphicsHubConfig cfg{};
    cfg.enableValidation = false;
    cfg.enableShaderBinaryCache = true;
    GraphicsHub hub(cfg);

    if (!hub.hardwareVideoEncodeActive()) {
        std::cerr << "Hardware Vulkan video encode is not active.\n";
        return 1;
    }

    ArtStore art;
    applyThreePointStudioLighting(art);
    {
        EnvironmentNode env = art.environment();
        env.skyColor = {0.65f, 0.76f, 0.92f};
        env.horizonColor = {0.74f, 0.80f, 0.88f};
        env.groundColor = {0.32f, 0.36f, 0.42f};
        env.ambientColor = {0.68f, 0.72f, 0.78f};
        env.iblIntensity = 88000.0f;
        art.setEnvironment(env);

        LightNode fillLight{};
        fillLight.kind = LightKind::Directional;
        fillLight.direction = {0.65, -0.55, 0.50};
        fillLight.color = {0.92f, 0.96f, 1.0f};
        fillLight.intensity = 120000.0f;
        static_cast<void>(art.addLight(fillLight));

        LightNode rimLight{};
        rimLight.kind = LightKind::Directional;
        rimLight.direction = {-0.70, -0.35, -0.60};
        rimLight.color = {1.0f, 0.95f, 0.88f};
        rimLight.intensity = 110000.0f;
        static_cast<void>(art.addLight(rimLight));
    }

    auto loadImageRgba = [](const std::string& path, std::uint32_t& outW, std::uint32_t& outH) {
        int w = 0, h = 0, ch = 0;
        stbi_uc* data = stbi_load(path.c_str(), &w, &h, &ch, 4);
        if (data == nullptr || w <= 0 || h <= 0) {
            throw std::runtime_error("Failed to load texture: " + path);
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
        mat.reflectance = 0.65f;
        mat.clearCoat = 0.12f;
        mat.mappingMode = TextureMappingMode::TriplanarSmart;
        mat.triplanarSharpness = 4.0f;
        mat.uvScaleX = uvScale;
        mat.uvScaleY = uvScale;
        return mat;
    };

    MaterialNode steelLightNode = loadPbrSet(
        "assets/pbr_metal/Metal009/Metal009_1K-JPG",
        {0.96f, 0.98f, 1.0f, 1.0f}, 0.92f, 0.85f, 0.35f, 0.55f);
    const std::uint32_t steelLightMat = art.addMaterial(steelLightNode);

    MaterialNode steelDarkNode = steelLightNode;
    steelDarkNode.baseColor = {0.60f, 0.69f, 0.80f, 1.0f};
    const std::uint32_t steelDarkMat = art.addMaterial(steelDarkNode);

    MaterialNode sphereMatNode = steelLightNode;
    sphereMatNode.baseColor = {1.0f, 0.84f, 0.58f, 1.0f};
    sphereMatNode.roughness = 0.60f;
    sphereMatNode.clearCoat = 0.35f;
    const std::uint32_t sphereMat = art.addMaterial(sphereMatNode);

    const std::uint32_t floorGridTex = art.addGridTexture(
        512, 512, {34, 44, 62, 255}, {72, 98, 134, 255}, 8, 8, 3);
    MaterialNode floorMatNode{};
    floorMatNode.baseColor = {1.0f, 1.0f, 1.0f, 1.0f};
    floorMatNode.baseColorMapId = floorGridTex;
    floorMatNode.metallic = 0.25f;
    floorMatNode.roughness = 0.65f;
    floorMatNode.mappingMode = TextureMappingMode::TriplanarSmart;
    floorMatNode.uvScaleX = 0.35f;
    floorMatNode.uvScaleY = 0.35f;
    const std::uint32_t floorMat = art.addMaterial(floorMatNode);

    // =========================================================================
    // 3. Build 3D Geometry Assets
    // =========================================================================
    GeometryGraph geom;
    const std::uint32_t floorMeshId = geom.createBoxMesh3(Point3d{90.0, 1.0, 90.0}, true);
    const std::uint32_t cubeMeshId = geom.createBoxMesh3(Point3d{kCubeSize, kCubeSize, kCubeSize}, true);
    const std::uint32_t sphereMeshId = geom.createSphereMesh3(kSphereRadius, 48);
    for (const std::uint32_t id : {floorMeshId, cubeMeshId, sphereMeshId}) {
        geom.evaluateNode(id);
    }

    // Continuous fractional step lookup with linear/slerp interpolation
    auto buildItemsForContinuousStep = [&](double simStepF, std::vector<GeometryRenderItem>& items) {
        const double clamped = std::clamp(simStepF, 0.0, static_cast<double>(trajectory.size() - 1U));
        const auto s0 = static_cast<std::size_t>(std::floor(clamped));
        const auto s1 = std::min(s0 + 1U, trajectory.size() - 1U);
        const double alpha = clamped - static_cast<double>(s0);

        const auto& st0 = trajectory[s0];
        const auto& st1 = trajectory[s1];

        items.clear();
        items.reserve(st0.size());

        // Floor (body 0)
        Mat4d floorM{};
        floorM.cols = st0[0].matrixCols;
        items.push_back(GeometryRenderItem{
            .geometryNodeId = floorMeshId,
            .modelMatrix = floorM,
            .overrideMaterialId = floorMat,
        });

        // 10x10x10 = 1000 Steel Cubes (bodies 1..1000)
        for (int iy = 0; iy < kGridY; ++iy) {
            for (int ix = 0; ix < kGridX; ++ix) {
                for (int iz = 0; iz < kGridZ; ++iz) {
                    const std::size_t bodyIdx = 1U + static_cast<std::size_t>((iy * kGridX + ix) * kGridZ + iz);
                    const bool alt = ((ix + iy + iz) % 2 == 0);
                    items.push_back(GeometryRenderItem{
                        .geometryNodeId = cubeMeshId,
                        .modelMatrix = interpolateBodyMatrix(st0[bodyIdx], st1[bodyIdx], alpha),
                        .overrideMaterialId = alt ? steelLightMat : steelDarkMat,
                    });
                }
            }
        }

        // Giant Steel Sphere (body 1001)
        items.push_back(GeometryRenderItem{
            .geometryNodeId = sphereMeshId,
            .modelMatrix = interpolateBodyMatrix(st0[1001], st1[1001], alpha),
            .overrideMaterialId = sphereMat,
        });
    };

    // Smooth time mapping (video t in [0, 60] -> continuous simulation step)
    // Ball reaches x ≈ -5.6 (cube wall face -3.5 minus radius 2.1) at simT ≈ 0.34s!
    auto videoTimeToContinuousStep = [&](double t) -> double {
        double simT = 0.0;
        if (t < 5.0) {
            simT = (t / 5.0) * 0.32;
        } else if (t < 30.0) {
            const double u = (t - 5.0) / 25.0;
            simT = 0.32 + u * 2.18; // slow-mo 0.32s -> 2.50s
        } else if (t < 45.0) {
            const double u = (t - 30.0) / 15.0;
            simT = 2.50 + u * 5.00; // 2.50s -> 7.50s
        } else {
            const double u = (t - 45.0) / 15.0;
            simT = 7.50 + u * 7.45; // 7.50s -> 14.95s
        }
        return simT * kSimHz;
    };

    NormalizationFrame3D lockedNorm{};
    {
        ArtScene3DConfig initCfg{};
        initCfg.msaaSamples = 4;
        initCfg.clearColor = {0.0f, 0.0f, 0.0f, 0.0f};
        initCfg.enableGlobalNormalization = true;
        buildItemsForContinuousStep(0.0, initCfg.items);
        static_cast<void>(hub.renderGeometryScene3D(1300, 1180, geom, art, initCfg, &lockedNorm));
        static_cast<void>(hub.submit());
    }

    const std::array<SvgXDocument, 4> typstCards{
        compileChapterTypstCard(0),
        compileChapterTypstCard(1),
        compileChapterTypstCard(2),
        compileChapterTypstCard(3),
    };

    const VideoEncoderHandle enc = hub.createVideoEncoder(VideoEncodeConfig{
        .outputPath = outputPath,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 22000000,
        .gopSize = kFps,
        .codec = VideoCodecKind::H264,
    });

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
    std::cout << "Rendering 1800 frames (2560x1440 @ 30fps, 60s) -> " << outputPath << "...\n";

    for (std::uint64_t f = 0; f < kTotalFrames; ++f) {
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
        scCfg.msaaSamples = 4;
        scCfg.clearColor = {0.07f, 0.11f, 0.18f, 1.0f};
        scCfg.enableGlobalNormalization = true;
        scCfg.useLockedNormalization = true;
        scCfg.lockedNormalization = lockedNorm;

        const double orbit = 0.62 + t * 0.095;
        const double camRadius = 18.5 + 4.5 * smoothstep01((t - 25.0) / 20.0);
        const double camHeight = 7.5 + 4.0 * smoothstep01((t - 40.0) / 18.0);
        scCfg.camera.eye = {
            camRadius * std::cos(orbit),
            camHeight,
            camRadius * std::sin(orbit)};
        scCfg.camera.target = {1.5 * smoothstep01((t - 10.0) / 25.0), 3.0, 0.0};
        scCfg.camera.fovDegrees = 42.0;

        buildItemsForContinuousStep(videoTimeToContinuousStep(t), scCfg.items);
        const GpuImageHandle scene3dLayer = hub.renderGeometryScene3D(1300, 1180, geom, art, scCfg);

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
        static_cast<void>(hub.submit());

        if (f == 120) {
            hub.exportPng(finalFrame, "export/steel_impact_ch1.png");
        } else if (f == 540) {
            hub.exportPng(finalFrame, "export/steel_impact_ch2.png");
        } else if (f == 1050) {
            hub.exportPng(finalFrame, "export/steel_impact_ch3.png");
        } else if (f == 1560) {
            hub.exportPng(finalFrame, "export/steel_impact_ch4.png");
        }

        if ((f + 1) % 300 == 0) {
            std::cout << "  progress: " << (f + 1) << " / " << kTotalFrames << " frames\n";
        }
    }

    hub.finishVideoEncoder(enc);
    const std::uint64_t encodedCount = hub.encodedVideoFrameCount(enc);
    hub.waitIdle();

    std::cout << "Done! Encoded " << encodedCount << " frames to " << outputPath
              << " (" << fs::file_size(outputPath) << " bytes)\n";
    return 0;
}
