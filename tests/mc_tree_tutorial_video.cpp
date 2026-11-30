#define STB_IMAGE_STATIC
#define STB_IMAGE_IMPLEMENTATION
#include "../third_party/stb/stb_image.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iomanip>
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

struct RawRgba {
    std::uint32_t w{0};
    std::uint32_t h{0};
    std::vector<std::uint8_t> pixels{};
};

RawRgba loadPngNative(const std::string& path,
                        std::array<float, 3> tint = {1.0f, 1.0f, 1.0f},
                        std::array<std::uint8_t, 3> alphaBack = {0, 0, 0},
                        bool opaqueBacking = false) {
    int w = 0, h = 0, ch = 0;
    stbi_uc* data = stbi_load(path.c_str(), &w, &h, &ch, 4);
    if (data == nullptr || w <= 0 || h <= 0) {
        throw std::runtime_error("Failed to load texture: " + path);
    }
    const std::uint32_t uw = static_cast<std::uint32_t>(w);
    const std::uint32_t uh = static_cast<std::uint32_t>(h);
    RawRgba out{uw, uh, std::vector<std::uint8_t>(uw * uh * 4U, 255)};

    for (std::uint32_t i = 0; i < uw * uh; ++i) {
        const std::size_t idx = static_cast<std::size_t>(i) * 4U;
        const float a = static_cast<float>(data[idx + 3]) / 255.0f;
        const float r = static_cast<float>(data[idx + 0]) * tint[0];
        const float g = static_cast<float>(data[idx + 1]) * tint[1];
        const float b = static_cast<float>(data[idx + 2]) * tint[2];
        if (opaqueBacking) {
            out.pixels[idx + 0] = static_cast<std::uint8_t>(std::clamp(r * a + alphaBack[0] * (1.0f - a), 0.0f, 255.0f));
            out.pixels[idx + 1] = static_cast<std::uint8_t>(std::clamp(g * a + alphaBack[1] * (1.0f - a), 0.0f, 255.0f));
            out.pixels[idx + 2] = static_cast<std::uint8_t>(std::clamp(b * a + alphaBack[2] * (1.0f - a), 0.0f, 255.0f));
            out.pixels[idx + 3] = 255;
        } else {
            out.pixels[idx + 0] = static_cast<std::uint8_t>(std::clamp(r, 0.0f, 255.0f));
            out.pixels[idx + 1] = static_cast<std::uint8_t>(std::clamp(g, 0.0f, 255.0f));
            out.pixels[idx + 2] = static_cast<std::uint8_t>(std::clamp(b, 0.0f, 255.0f));
            out.pixels[idx + 3] = data[idx + 3];
        }
    }
    stbi_image_free(data);
    return out;
}

RawRgba alphaComposite(const RawRgba& base, const RawRgba& overlay) {
    RawRgba out = base;
    for (std::size_t i = 0; i + 3 < out.pixels.size() && i + 3 < overlay.pixels.size(); i += 4) {
        const float a = static_cast<float>(overlay.pixels[i + 3]) / 255.0f;
        for (std::size_t c = 0; c < 3; ++c) {
            const float blended = out.pixels[i + c] * (1.0f - a) + overlay.pixels[i + c] * a;
            out.pixels[i + c] = static_cast<std::uint8_t>(std::clamp(blended, 0.0f, 255.0f));
        }
    }
    return out;
}

RawRgba packBlockAtlas3(const RawRgba& top, const RawRgba& side, const RawRgba& bottom) {
    const std::uint32_t tileW = top.w;
    const std::uint32_t tileH = top.h;
    RawRgba atlas{tileW * 3U, tileH, std::vector<std::uint8_t>(tileW * 3U * tileH * 4U, 255)};
    const std::array<const RawRgba*, 3> tiles{&top, &side, &bottom};
    for (std::uint32_t t = 0; t < 3U; ++t) {
        for (std::uint32_t y = 0; y < tileH; ++y) {
            for (std::uint32_t x = 0; x < tileW; ++x) {
                const std::size_t src = (static_cast<std::size_t>(y) * tileW + x) * 4U;
                const std::size_t dst = (static_cast<std::size_t>(y) * (tileW * 3U) + t * tileW + x) * 4U;
                for (std::size_t c = 0; c < 4U; ++c) {
                    atlas.pixels[dst + c] = tiles[t]->pixels[src + c];
                }
            }
        }
    }
    return atlas;
}

void buildMcCube24(std::vector<double>& positions,
                   std::vector<std::uint32_t>& indices,
                   std::vector<float>& uvs) {
    struct FaceDef {
        std::array<std::array<double, 3>, 4> p;
        int tile;
    };
    const std::array<FaceDef, 6> faces{{
        {{{{-0.5, 0.5, 0.5}, {0.5, 0.5, 0.5}, {0.5, 0.5, -0.5}, {-0.5, 0.5, -0.5}}}, 0},     // +Y top
        {{{{-0.5, -0.5, -0.5}, {0.5, -0.5, -0.5}, {0.5, -0.5, 0.5}, {-0.5, -0.5, 0.5}}}, 2}, // -Y bottom
        {{{{-0.5, -0.5, 0.5}, {0.5, -0.5, 0.5}, {0.5, 0.5, 0.5}, {-0.5, 0.5, 0.5}}}, 1},     // +Z front
        {{{{0.5, -0.5, -0.5}, {-0.5, -0.5, -0.5}, {-0.5, 0.5, -0.5}, {0.5, 0.5, -0.5}}}, 1}, // -Z back
        {{{{0.5, -0.5, 0.5}, {0.5, -0.5, -0.5}, {0.5, 0.5, -0.5}, {0.5, 0.5, 0.5}}}, 1},     // +X right
        {{{{-0.5, -0.5, -0.5}, {-0.5, -0.5, 0.5}, {-0.5, 0.5, 0.5}, {-0.5, 0.5, -0.5}}}, 1}, // -X left
    }};
    positions.clear();
    indices.clear();
    uvs.clear();
    for (std::uint32_t f = 0; f < 6U; ++f) {
        const auto& fd = faces[f];
        const float u0 = static_cast<float>(fd.tile) / 3.0f;
        const float u1 = static_cast<float>(fd.tile + 1) / 3.0f;
        // Filament UV origin (0,0) is bottom-left: v=1.0 is top of PNG, v=0.0 is bottom
        const std::array<std::array<float, 2>, 4> fuv{{{u0, 0.0f}, {u1, 0.0f}, {u1, 1.0f}, {u0, 1.0f}}};
        for (int v = 0; v < 4; ++v) {
            positions.push_back(fd.p[static_cast<std::size_t>(v)][0]);
            positions.push_back(fd.p[static_cast<std::size_t>(v)][1]);
            positions.push_back(fd.p[static_cast<std::size_t>(v)][2]);
            uvs.push_back(fuv[static_cast<std::size_t>(v)][0]);
            uvs.push_back(fuv[static_cast<std::size_t>(v)][1]);
        }
        const std::uint32_t base = f * 4U;
        indices.push_back(base + 0);
        indices.push_back(base + 1);
        indices.push_back(base + 2);
        indices.push_back(base + 0);
        indices.push_back(base + 2);
        indices.push_back(base + 3);
    }
}

RawRgba overlayCrack(const RawRgba& base, const RawRgba& crack) {
    RawRgba out = base;
    for (std::size_t i = 0; i + 3 < out.pixels.size() && i + 3 < crack.pixels.size(); i += 4) {
        const float a = static_cast<float>(crack.pixels[i + 3]) / 255.0f;
        for (std::size_t c = 0; c < 3; ++c) {
            const float blended = out.pixels[i + c] * (1.0f - a * 0.88f) + crack.pixels[i + c] * (a * 0.88f);
            out.pixels[i + c] = static_cast<std::uint8_t>(std::clamp(blended, 0.0f, 255.0f));
        }
    }
    return out;
}

stucanvas::graphics::Mat4d makeTransform(double tx, double ty, double tz,
                                         double rotY = 0.0,
                                         double rotZ = 0.0,
                                         double scale = 1.0) noexcept {
    const double cy = std::cos(rotY), sy = std::sin(rotY);
    const double cz = std::cos(rotZ), sz = std::sin(rotZ);
    // R = Ry * Rz * S
    stucanvas::graphics::Mat4d m = stucanvas::graphics::Mat4d::identity();
    m.cols[0] = (cy * cz) * scale;
    m.cols[1] = sz * scale;
    m.cols[2] = (-sy * cz) * scale;
    m.cols[4] = (-cy * sz) * scale;
    m.cols[5] = cz * scale;
    m.cols[6] = (sy * sz) * scale;
    m.cols[8] = sy * scale;
    m.cols[9] = 0.0;
    m.cols[10] = cy * scale;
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
#text(size: 38pt, weight: "bold", fill: rgb("#f8fafc"))[Minecraft 树木砍伐原理]
#v(6pt)
#text(size: 22pt, fill: rgb("#94a3b8"))[橡树结构与方块挖掘时间公式]
#v(18pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#1e3a5f") + 2pt, inset: 24pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#38bdf8"))[1. 橡树结构（Oak Tree）]
  #v(10pt)
  - 树干由 *4 至 6 格* 橡木原木（`oak_log`）垂直组成
  - 树冠由多层橡树树叶（`oak_leaves`）包裹
  - 橡木原木基础硬度：$H_"oak" = 2.0$
]
#v(18pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#0ea5e9") + 2pt, inset: 24pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#fbbf24"))[2. 官方挖掘时间公式]
  #v(12pt)
  $ t_"break" = frac(1.5 times H_"oak", M_"tool") quad (H_"oak" = 2.0) $
  #v(12pt)
  #table(
    columns: (1fr, 1fr, 1fr),
    stroke: rgb("#334155") + 1pt,
    inset: 10pt,
    [*工具类型*], [*工具倍率* $M$], [*单格耗时* $t$],
    [徒手], [$1.0$], [$3.00" s"$],
    [木斧], [$2.0$], [$1.50" s"$],
    [铁斧], [$6.0$], [$0.50" s"$],
    [钻石斧], [$8.0$], [$0.375" s"$],
  )
]
)TYP";
    } else if (chapter == 1) {
        body = R"TYP(
#box(fill: rgb("#164e63"), inset: (x: 16pt, y: 8pt), radius: 8pt)[
  #text(size: 18pt, weight: "bold", fill: rgb("#38bdf8"))[CHAPTER 02 · 00:15 - 00:30]
]
#v(14pt)
#text(size: 38pt, weight: "bold", fill: rgb("#f8fafc"))[高效砍伐顺序：先砍第 2 格]
#v(6pt)
#text(size: 22pt, fill: rgb("#94a3b8"))[无需搭方块即可够到高大橡树树冠]
#v(18pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#1e3a5f") + 2pt, inset: 24pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#38bdf8"))[1. 玩家触及高度公式]
  #v(10pt)
  站在地面时，玩家眼睛高度 $y_"eye" = 1.62" m"$，生存模式触及半径 $R_"reach" = 4.50" m"$：
  #v(10pt)
  $ y_"max" = y_"eye" + R_"reach" = 1.62 + 4.50 = 6.12" m" $
  #v(8pt)
  若踩在保留的第 1 格原木上（$+1.0" m"$），总触及高度可达 *$7.12" m"$*！
]
#v(18pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#22c55e") + 2pt, inset: 24pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#4ade80"))[2. 标准操作步骤]
  #v(10pt)
  + 跳过最底层第 1 格原木，*从第 2 格开始向上砍伐*
  + 依次砍掉第 2、3、4、5 格原木（右图实时演示裂纹与掉落）
  + 确认上方无残留原木后，*最后砍掉第 1 格*
]
)TYP";
    } else if (chapter == 2) {
        body = R"TYP(
#box(fill: rgb("#164e63"), inset: (x: 16pt, y: 8pt), radius: 8pt)[
  #text(size: 18pt, weight: "bold", fill: rgb("#38bdf8"))[CHAPTER 03 · 00:30 - 00:45]
]
#v(14pt)
#text(size: 38pt, weight: "bold", fill: rgb("#f8fafc"))[树叶自然衰减与掉落机制]
#v(6pt)
#text(size: 22pt, fill: rgb("#94a3b8"))[曼哈顿距离判定与期望掉落模型]
#v(18pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#1e3a5f") + 2pt, inset: 24pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#38bdf8"))[1. 树叶衰减条件（Distance > 6）]
  #v(10pt)
  当所有原木被清除后，树叶到最近原木的曼哈顿距离：
  #v(8pt)
  $ d_"manhattan" = |Delta x| + |Delta y| + |Delta z| > 6 $
  #v(8pt)
  满足条件即触发随机刻衰减，*切勿残留任何树干原木*，否则树叶不会消失。
]
#v(18pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#f59e0b") + 2pt, inset: 24pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#fbbf24"))[2. 期望掉落数量公式]
  #v(10pt)
  $ EE["Sapling"] = N_"leaves" times p_"sapling", quad p_"sapling" = frac(1, 20) = 5% $
  $ EE["Apple"] = N_"leaves" times p_"apple", quad p_"apple" = frac(1, 200) = 0.5% $
  一棵标准橡树（约 $50$ 格树叶）平均掉落 *$2.5$ 棵树苗*，实现永续林场！
]
)TYP";
    } else {
        body = R"TYP(
#box(fill: rgb("#164e63"), inset: (x: 16pt, y: 8pt), radius: 8pt)[
  #text(size: 18pt, weight: "bold", fill: rgb("#38bdf8"))[CHAPTER 04 · 00:45 - 01:00]
]
#v(14pt)
#text(size: 38pt, weight: "bold", fill: rgb("#f8fafc"))[原木合成转化与效率总结]
#v(6pt)
#text(size: 22pt, fill: rgb("#94a3b8"))[从 5 格原木到全套木制工具与工作台]
#v(18pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#1e3a5f") + 2pt, inset: 24pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#38bdf8"))[1. 合成转化倍率]
  #v(10pt)
  $ N_"planks" = 4 times N_"logs", quad N_"sticks" = 2 times N_"planks" $
  #v(10pt)
  一棵 5 格橡树可合成 *$20$ 块橡木木板*，足以制造工作台、木斧并余留大量建材。
]
#v(18pt)
#rect(width: 100%, radius: 14pt, fill: rgb("#111c33"), stroke: rgb("#38bdf8") + 2pt, inset: 24pt)[
  #text(size: 22pt, weight: "bold", fill: rgb("#38bdf8"))[2. 砍伐效率提升比]
  #v(10pt)
  $ eta_"diamond" = frac(t_"hand", t_"diamond") = frac(3.00" s", 0.375" s") = 8 times $
  #v(8pt)
  搭配效率 V（Efficiency V）附魔时可接近瞬破原木！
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
        "  <line x1='79' y1='1357' x2='2481' y2='1357' stroke='#1e293b' stroke-width='18' stroke-linecap='round'/>\n"
        "  <line id='progressLine' x1='79' y1='1357' x2='2481' y2='1357' stroke='#38bdf8' stroke-width='18' stroke-linecap='round'/>\n"
        "  <text x='70' y='1398' font-family='DejaVu Sans' font-size='22' fill='#94a3b8'>StuCanvas 2K · Typst + SVGX (TrimPath) + Filament 3D (Nearest + ExplicitUV) + Vulkan Video</text>\n"
        "  <text x='2490' y='1398' text-anchor='end' font-family='DejaVu Sans' font-size='22' fill='#e2e8f0'>01:00</text>\n"
        "</svg>\n");
}

} // namespace

int main() {
    using namespace stucanvas::graphics;
    using namespace stucanvas::geometry;
    using namespace stucanvas::art;
    using namespace stucanvas::svgx;

    fs::create_directories("export");
    const std::string outputPath = "export/mc_tree_tutorial_2k_60s.mp4";

    GraphicsHubConfig cfg{};
    cfg.enableValidation = false;
    cfg.enableShaderBinaryCache = true;
    GraphicsHub hub(cfg);

    if (!hub.hardwareVideoEncodeActive()) {
        std::cerr << "Hardware Vulkan video encode is not active.\n";
        return 1;
    }

    // 1. Load native 16x16 Minecraft 1.21.1 textures with TextureFilter::Nearest (zero CPU upscaling!)
    const RawRgba grassTop = loadPngNative("assets/mc_textures/grass_block_top.png", {0.48f, 0.78f, 0.32f});
    const RawRgba grassSideBase = loadPngNative("assets/mc_textures/grass_block_side.png");
    const RawRgba grassSideOverlay = loadPngNative("assets/mc_textures/grass_block_side_overlay.png", {0.48f, 0.78f, 0.32f});
    const RawRgba grassSide = alphaComposite(grassSideBase, grassSideOverlay);
    const RawRgba dirt = loadPngNative("assets/mc_textures/dirt.png");
    const RawRgba grassAtlas = packBlockAtlas3(grassTop, grassSide, dirt);

    const RawRgba oakLogTop = loadPngNative("assets/mc_textures/oak_log_top.png");
    const RawRgba oakLogSide = loadPngNative("assets/mc_textures/oak_log.png");
    const RawRgba oakLogAtlas = packBlockAtlas3(oakLogTop, oakLogSide, oakLogTop);

    const RawRgba oakLeaves = loadPngNative("assets/mc_textures/oak_leaves.png", {0.42f, 0.72f, 0.28f}, {22, 48, 16}, true);
    const RawRgba oakLeavesAtlas = packBlockAtlas3(oakLeaves, oakLeaves, oakLeaves);
    const RawRgba oakPlanks = loadPngNative("assets/mc_textures/oak_planks.png");
    const RawRgba oakPlanksAtlas = packBlockAtlas3(oakPlanks, oakPlanks, oakPlanks);

    ArtStore art;
    applyThreePointStudioLighting(art);

    auto addNearestMat = [&](const RawRgba& img, TextureMappingMode mode, float roughness = 0.80f, float metallic = 0.0f) {
        const std::uint32_t tid = art.addTextureRgba8(
            img.w, img.h, img.pixels, true,
            TextureWrap::ClampToEdge, TextureWrap::ClampToEdge,
            TextureFilter::Nearest, TextureFilter::Nearest);
        MaterialNode m{};
        m.baseColor = {1.0f, 1.0f, 1.0f, 1.0f};
        m.baseColorMapId = tid;
        m.roughness = roughness;
        m.metallic = metallic;
        m.mappingMode = mode;
        return art.addMaterial(m);
    };

    const std::uint32_t grassMat = addNearestMat(grassAtlas, TextureMappingMode::ExplicitUV, 0.85f);
    const std::uint32_t logMat = addNearestMat(oakLogAtlas, TextureMappingMode::ExplicitUV, 0.80f);
    const std::uint32_t leavesMat = addNearestMat(oakLeavesAtlas, TextureMappingMode::ExplicitUV, 0.88f);
    const std::uint32_t planksMat = addNearestMat(oakPlanksAtlas, TextureMappingMode::ExplicitUV, 0.72f);

    std::array<std::uint32_t, 10> crackLogMats{};
    for (int s = 0; s < 10; ++s) {
        const RawRgba crack = loadPngNative("assets/mc_textures/destroy_stage_" + std::to_string(s) + ".png");
        crackLogMats[static_cast<std::size_t>(s)] = addNearestMat(
            packBlockAtlas3(overlayCrack(oakLogTop, crack), overlayCrack(oakLogSide, crack), overlayCrack(oakLogTop, crack)),
            TextureMappingMode::ExplicitUV,
            0.85f);
    }

    MaterialNode axeHeadMatNode{};
    axeHeadMatNode.baseColor = {0.20f, 0.88f, 0.94f, 1.0f};
    axeHeadMatNode.metallic = 0.65f;
    axeHeadMatNode.roughness = 0.18f;
    const std::uint32_t axeHeadMat = art.addMaterial(axeHeadMatNode);

    MaterialNode axeHandleMatNode{};
    axeHandleMatNode.baseColor = {0.48f, 0.30f, 0.14f, 1.0f};
    axeHandleMatNode.roughness = 0.75f;
    const std::uint32_t axeHandleMat = art.addMaterial(axeHandleMatNode);

    // 2. Build 1x1x1 cube (both 24-vertex UV-mapped MC cube and regular box) & axe geometry
    GeometryGraph geom(16);
    std::vector<double> mcPos;
    std::vector<std::uint32_t> mcIdx;
    std::vector<float> mcUvs;
    buildMcCube24(mcPos, mcIdx, mcUvs);
    const std::uint32_t mcCubeId = geom.createMesh3(mcPos.data(), 24, mcIdx.data(), mcIdx.size() / 3U);
    const std::uint32_t cubeId = geom.createBoxMesh3({1.0, 1.0, 1.0}, true);
    const std::uint32_t axeHandleId = geom.createBoxMesh3({0.14, 1.05, 0.14}, true);
    const std::uint32_t axeBladeId = geom.createBoxMesh3({0.58, 0.42, 0.12}, true);
    geom.evaluateNode(mcCubeId);
    geom.evaluateNode(cubeId);
    geom.evaluateNode(axeHandleId);
    geom.evaluateNode(axeBladeId);

    // Leaf positions (relative to center (0,0), y = 4..6)
    std::vector<std::array<double, 3>> leafCoords;
    for (int lx = -2; lx <= 2; ++lx) {
        for (int lz = -2; lz <= 2; ++lz) {
            if (std::abs(lx) == 2 && std::abs(lz) == 2) continue;
            if (lx == 0 && lz == 0) continue;
            leafCoords.push_back({static_cast<double>(lx), 4.0, static_cast<double>(lz)});
            leafCoords.push_back({static_cast<double>(lx), 5.0, static_cast<double>(lz)});
        }
    }
    for (int lx = -1; lx <= 1; ++lx) {
        for (int lz = -1; lz <= 1; ++lz) {
            if (lx == 0 && lz == 0) continue;
            leafCoords.push_back({static_cast<double>(lx), 6.0, static_cast<double>(lz)});
        }
    }
    leafCoords.push_back({0.0, 6.0, 0.0});
    leafCoords.push_back({1.0, 7.0, 0.0});
    leafCoords.push_back({-1.0, 7.0, 0.0});
    leafCoords.push_back({0.0, 7.0, 1.0});
    leafCoords.push_back({0.0, 7.0, -1.0});
    leafCoords.push_back({0.0, 7.0, 0.0});

    // Helper to build scene items at time t
    auto buildSceneItems = [&](double t, std::vector<GeometryRenderItem>& items) {
        // 5x5 grass platform at y = 0 (true 6-face MC grass block via ExplicitUV!)
        for (int gx = -2; gx <= 2; ++gx) {
            for (int gz = -2; gz <= 2; ++gz) {
                items.push_back(GeometryRenderItem{
                    .geometryNodeId = mcCubeId,
                    .modelMatrix = makeTransform(static_cast<double>(gx), 0.0, static_cast<double>(gz)),
                    .overrideMaterialId = grassMat,
                    .customUvs = mcUvs,
                });
            }
        }

        // Chop schedule (in seconds):
        // y=2: 15.0..18.0
        // y=3: 18.5..21.5
        // y=4: 22.0..25.0
        // y=5: 25.5..28.0
        // y=1: 28.5..30.5 (last!)
        struct LogSpec { double y; double startT; double endT; };
        const std::array<LogSpec, 5> logs{{
            {1.0, 28.5, 30.5},
            {2.0, 15.0, 18.0},
            {3.0, 18.5, 21.5},
            {4.0, 22.0, 25.0},
            {5.0, 25.5, 28.0},
        }};

        int activeDropCount = 0;
        double axeTargetY = 2.0;
        bool axeSwinging = false;
        for (const auto& lg : logs) {
            if (t < lg.startT) {
                items.push_back(GeometryRenderItem{
                    .geometryNodeId = mcCubeId,
                    .modelMatrix = makeTransform(0.0, lg.y, 0.0),
                    .overrideMaterialId = logMat,
                    .customUvs = mcUvs,
                });
            } else if (t < lg.endT) {
                const double frac = (t - lg.startT) / (lg.endT - lg.startT);
                const int stage = std::clamp(static_cast<int>(frac * 10.0), 0, 9);
                items.push_back(GeometryRenderItem{
                    .geometryNodeId = mcCubeId,
                    .modelMatrix = makeTransform(0.0, lg.y, 0.0),
                    .overrideMaterialId = crackLogMats[static_cast<std::size_t>(stage)],
                    .customUvs = mcUvs,
                });
                axeTargetY = lg.y;
                axeSwinging = true;
            } else {
                // Chopped -> spinning dropped mini log on grass
                const double ang = t * 2.2 + static_cast<double>(activeDropCount) * 1.1;
                const double dx = 1.35 * std::cos(static_cast<double>(activeDropCount) * 1.25);
                const double dz = 1.35 * std::sin(static_cast<double>(activeDropCount) * 1.25);
                const double bob = 0.12 * std::sin(t * 3.5 + activeDropCount);
                items.push_back(GeometryRenderItem{
                    .geometryNodeId = mcCubeId,
                    .modelMatrix = makeTransform(dx, 0.85 + bob, dz, ang, 0.0, 0.34),
                    .overrideMaterialId = logMat,
                    .customUvs = mcUvs,
                });
                ++activeDropCount;
            }
        }

        // Leaves decay progressively from t=31.0 to t=43.0
        for (std::size_t i = 0; i < leafCoords.size(); ++i) {
            const double decayStart = 31.0 + (static_cast<double>(i) / static_cast<double>(leafCoords.size())) * 11.0;
            if (t < decayStart) {
                items.push_back(GeometryRenderItem{
                    .geometryNodeId = mcCubeId,
                    .modelMatrix = makeTransform(leafCoords[i][0], leafCoords[i][1], leafCoords[i][2]),
                    .overrideMaterialId = leavesMat,
                    .customUvs = mcUvs,
                });
            } else if (t < decayStart + 0.5) {
                const double shrink = 1.0 - (t - decayStart) * 2.0;
                items.push_back(GeometryRenderItem{
                    .geometryNodeId = mcCubeId,
                    .modelMatrix = makeTransform(leafCoords[i][0], leafCoords[i][1], leafCoords[i][2], 0.0, 0.0, std::max(0.05, shrink)),
                    .overrideMaterialId = leavesMat,
                    .customUvs = mcUvs,
                });
            }
        }

        // Chapter 4 (45s..60s): Show 4 crafted Oak Planks blocks rising cleanly
        if (t >= 45.0) {
            const double reveal = std::clamp((t - 45.0) / 1.5, 0.01, 1.0);
            for (int p = 0; p < 4; ++p) {
                const double px = -1.5 + static_cast<double>(p) * 1.0;
                const double py = 1.8 + 0.12 * std::sin(t * 2.5 + p);
                items.push_back(GeometryRenderItem{
                    .geometryNodeId = mcCubeId,
                    .modelMatrix = makeTransform(px, py, 0.0, t * 0.8, 0.0, 0.68 * reveal),
                    .overrideMaterialId = planksMat,
                    .customUvs = mcUvs,
                });
            }
        }

        // 3D Diamond Axe swinging during chapters 1-2
        if (t < 31.5) {
            const double swing = axeSwinging
                ? (0.45 + 0.65 * std::sin(t * 14.0))
                : (0.20 + 0.12 * std::sin(t * 2.5));
            const double ax = 1.15;
            const double ay = axeTargetY + 0.25;
            items.push_back(GeometryRenderItem{
                .geometryNodeId = axeHandleId,
                .modelMatrix = makeTransform(ax, ay, 0.35, 0.0, swing, 1.0),
                .overrideMaterialId = axeHandleMat,
            });
            items.push_back(GeometryRenderItem{
                .geometryNodeId = axeBladeId,
                .modelMatrix = makeTransform(ax - 0.28 * std::cos(swing), ay + 0.42 * std::cos(swing) - 0.2 * std::sin(swing), 0.35, 0.0, swing, 1.0),
                .overrideMaterialId = axeHeadMat,
            });
        }
    };

    // 3. Pre-compile 4 Typst chapter cards (super fast!)
    const std::array<SvgXDocument, 4> typstCards{
        compileChapterTypstCard(0),
        compileChapterTypstCard(1),
        compileChapterTypstCard(2),
        compileChapterTypstCard(3),
    };

    // 4. Create video encoder (GPU images are pooled & epoch-reclaimed automatically)
    const VideoEncoderHandle enc = hub.createVideoEncoder(VideoEncodeConfig{
        .outputPath = outputPath,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 18000000,
        .gopSize = kFps,
        .codec = VideoCodecKind::H264,
    });

    // Lock normalization on frame 0 (full intact tree + ground)
    NormalizationFrame3D lockedNorm{};
    {
        ArtScene3DConfig initCfg{};
        initCfg.msaaSamples = 4;
        initCfg.clearColor = {0.0f, 0.0f, 0.0f, 0.0f};
        initCfg.enableGlobalNormalization = true;
        buildSceneItems(0.0, initCfg.items);
        static_cast<void>(hub.renderGeometryScene3D(1300, 1180, geom, art, initCfg, &lockedNorm));
        static_cast<void>(hub.submit());
    }

    SvgXDocument bgDoc = buildStaticBackgroundSvg();
    SvgXNode* progressNode = findSvgXNodeById(bgDoc.root, "progressLine");

    int lastChapter = -1;
    GpuImageHandle typstLayer{};
    std::cout << "Rendering 1800 frames (2560x1440 @ 30fps, 60s) -> " << outputPath << "...\n";

    for (std::uint64_t f = 0; f < kTotalFrames; ++f) {
        const double t = static_cast<double>(f) / static_cast<double>(kFps);
        const int chapter = std::clamp(static_cast<int>(t / 15.0), 0, 3);

        if (chapter != lastChapter) {
            typstLayer = hub.renderSvgX(1060, 1200, typstCards[static_cast<std::size_t>(chapter)]);
            lastChapter = chapter;
        }

        if (progressNode != nullptr) {
            setSvgXNodeTrimPath(*progressNode, 0.0, std::max(0.002, t / static_cast<double>(kDurationSec)), false);
        }
        const GpuImageHandle bgCanvas = hub.renderSvgX(kWidth, kHeight, bgDoc);

        ArtScene3DConfig scCfg{};
        scCfg.msaaSamples = 4;
        scCfg.clearColor = {0.09f, 0.14f, 0.24f, 1.0f};
        scCfg.enableGlobalNormalization = true;
        scCfg.useLockedNormalization = true;
        scCfg.lockedNormalization = lockedNorm;

        const double orbitAng = 0.65 + t * 0.28;
        const double camRadius = 11.2;
        scCfg.camera.eye = {
            camRadius * std::cos(orbitAng),
            5.4 + 0.8 * std::sin(t * 0.4),
            camRadius * std::sin(orbitAng)};
        scCfg.camera.target = {0.0, 2.8, 0.0};
        scCfg.camera.fovDegrees = 38.0;
        buildSceneItems(t, scCfg.items);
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

        if (f == 150) {
            hub.exportPng(finalFrame, "export/mc_tree_preview_ch1.png");
        } else if (f == 540) {
            hub.exportPng(finalFrame, "export/mc_tree_preview_ch2.png");
        } else if (f == 1050) {
            hub.exportPng(finalFrame, "export/mc_tree_preview_ch3.png");
        } else if (f == 1500) {
            hub.exportPng(finalFrame, "export/mc_tree_preview_ch4.png");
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
