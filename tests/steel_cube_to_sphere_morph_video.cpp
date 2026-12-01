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
#include <string>
#include <vector>

import stucanvas;

namespace fs = std::filesystem;

namespace {

constexpr std::uint32_t kWidth = 2560;
constexpr std::uint32_t kHeight = 1440;
constexpr std::uint32_t kFps = 30;
constexpr std::uint32_t kDurationSec = 10;
constexpr std::uint64_t kTotalFrames = static_cast<std::uint64_t>(kFps) * kDurationSec; // 300 frames

stucanvas::graphics::Mat4d makeRotateY(double rad) {
    stucanvas::graphics::Mat4d m = stucanvas::graphics::Mat4d::identity();
    const double c = std::cos(rad);
    const double s = std::sin(rad);
    m.cols[0] = c;
    m.cols[2] = -s;
    m.cols[8] = s;
    m.cols[10] = c;
    return m;
}

stucanvas::graphics::Mat4d makeTranslate(double x, double y, double z) {
    stucanvas::graphics::Mat4d m = stucanvas::graphics::Mat4d::identity();
    m.cols[12] = x;
    m.cols[13] = y;
    m.cols[14] = z;
    return m;
}

stucanvas::graphics::Mat4d mulMat4(const stucanvas::graphics::Mat4d& a,
                                   const stucanvas::graphics::Mat4d& b) {
    stucanvas::graphics::Mat4d r{};
    for (int col = 0; col < 4; ++col) {
        for (int row = 0; row < 4; ++row) {
            double s = 0.0;
            for (int k = 0; k < 4; ++k) {
                s += a.cols[static_cast<std::size_t>(k * 4 + row)] *
                     b.cols[static_cast<std::size_t>(col * 4 + k)];
            }
            r.cols[static_cast<std::size_t>(col * 4 + row)] = s;
        }
    }
    return r;
}

std::uint32_t loadTexture(stucanvas::art::ArtStore& art, const std::string& path, bool isSrgb) {
    int w = 0, h = 0, ch = 0;
    stbi_uc* pixels = stbi_load(path.c_str(), &w, &h, &ch, 4);
    if (pixels == nullptr || w <= 0 || h <= 0) {
        return 0;
    }
    std::vector<std::uint8_t> bytes(
        pixels, pixels + static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 4U);
    stbi_image_free(pixels);
    return art.addTextureRgba8(
        static_cast<std::uint32_t>(w),
        static_cast<std::uint32_t>(h),
        std::move(bytes),
        isSrgb,
        stucanvas::art::TextureWrap::Repeat,
        stucanvas::art::TextureWrap::Repeat,
        stucanvas::art::TextureFilter::Linear,
        stucanvas::art::TextureFilter::Linear);
}

} // namespace

int main() {
    using namespace stucanvas::backend;
    using namespace stucanvas::geometry;
    using namespace stucanvas::art;
    using namespace stucanvas::svgx;
    using namespace stucanvas::graphics;

    fs::create_directories("export");
    const std::string outputPath = "export/steel_cube_to_sphere_morph_2k.mp4";

    GraphicsHubConfig cfg{};
    cfg.enableValidation = false;
    cfg.enableShaderBinaryCache = true;
    GraphicsHub hub(cfg);

    if (!hub.hardwareVideoEncodeActive()) {
        std::cerr << "Hardware Vulkan video encode is not active.\n";
        return 1;
    }

    // 1. Studio lighting & brushed steel PBR material
    ArtStore art;
    applyThreePointStudioLighting(art);
    {
        EnvironmentNode env = art.environment();
        env.skyColor = {0.42f, 0.56f, 0.78f};
        env.horizonColor = {0.26f, 0.34f, 0.46f};
        env.groundColor = {0.08f, 0.10f, 0.14f};
        env.iblIntensity = 52000.0f;
        art.setEnvironment(env);
    }

    const std::uint32_t metalColorTex =
        loadTexture(art, "assets/pbr_metal/Metal009/Metal009_1K-JPG_Color.jpg", true);
    const std::uint32_t metalRoughTex =
        loadTexture(art, "assets/pbr_metal/Metal009/Metal009_1K-JPG_Roughness.jpg", false);
    const std::uint32_t metalNormTex =
        loadTexture(art, "assets/pbr_metal/Metal009/Metal009_1K-JPG_NormalGL.jpg", false);

    MaterialNode steelMat{};
    steelMat.baseColor = {0.82f, 0.85f, 0.90f, 1.0f};
    steelMat.metallic = 0.96f;
    steelMat.roughness = 0.20f;
    steelMat.clearCoat = 0.25f;
    steelMat.clearCoatRoughness = 0.08f;
    steelMat.baseColorMapId = metalColorTex;
    steelMat.metallicRoughnessMapId = metalRoughTex;
    steelMat.normalMapId = metalNormTex;
    steelMat.uvScaleX = 0.75f;
    steelMat.uvScaleY = 0.75f;
    const std::uint32_t steelMatId = art.addMaterial(steelMat);

    MaterialNode floorMat{};
    floorMat.baseColor = {0.14f, 0.18f, 0.25f, 1.0f};
    floorMat.metallic = 0.15f;
    floorMat.roughness = 0.42f;
    const std::uint32_t floorMatId = art.addMaterial(floorMat);

    // 2. GeometryGraph with MorphMesh3 (Steel Cube -> Steel Sphere via CGAL SDF + Manifold LevelSet)
    GeometryGraph geom;
    const std::uint32_t cubeId = geom.createBoxMesh3({.size = {2.0, 2.0, 2.0}, .centered = true});
    const std::uint32_t sphereId = geom.createSphereMesh3({.radius = 1.22, .circularSegments = 48});
    const std::uint32_t morphId = geom.createMorphMesh3({.meshA = cubeId, .meshB = sphereId, .t = 0.0, .voxelEdgeLength = 0.048});
    const std::uint32_t floorId = geom.createBoxMesh3({.size = {12.0, 0.2, 12.0}, .centered = true});
    geom.evaluate(floorId);

    // 3. Typst title & math HUD overlay
    SvgXDocument typstDoc = createSVGXFromTypst(R"(
#set page(width: 980pt, height: 420pt, margin: 24pt, fill: none)
#set text(font: "Noto Sans CJK SC", fill: rgb("#f8fafc"), size: 22pt)
#block(
  fill: rgb("#0f172a").transparentize(25%),
  stroke: 1.5pt + rgb("#38bdf8").transparentize(30%),
  radius: 14pt,
  inset: 20pt,
)[
  #text(size: 30pt, weight: "bold", fill: rgb("#38bdf8"))[3D SDF 拓扑补间：钢铁正方体 → 钢铁球体]
  #v(8pt)
  #text(size: 18pt, fill: rgb("#cbd5e1"))[CGAL AABB 有向距离场插值 + Manifold 水密等值面提取]
  #v(10pt)
  #text(size: 20pt, fill: rgb("#fde68a"))[$phi(bold(x), t) = (1 - t) phi_"cube"(bold(x)) + t phi_"sphere"(bold(x)) = 0$]
]
)");
    const GpuImageHandle hudLayer = hub.renderSvgX(980, 420, typstDoc);

    // 4. Library Timeline + Clip for eased morph progress (hold 1.5s cube -> 6s morph -> hold 2.5s sphere)
    Timeline timeline(FrameRate{kFps, 1});
    timeline.addClip(Clip{
        .id = 1,
        .start = FrameTime{45},
        .duration = 180,
        .loopCount = 1,
        .reversed = false,
        .easing = Easing::EaseInOut,
    });
    const Clip* morphClip = timeline.findClip(1);

    const VideoEncoderHandle enc = hub.createVideoEncoder(VideoEncodeConfig{
        .outputPath = outputPath,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 22'000'000,
        .gopSize = kFps,
        .codec = VideoCodecKind::H264,
    });

    std::cout << "Rendering " << kTotalFrames << " frames (2560x1440 @ 30fps) -> " << outputPath << "...\n";

    double lastAlpha = -1.0;
    for (std::uint64_t f = 0; f < kTotalFrames; ++f) {
        const double tSec = static_cast<double>(f) / static_cast<double>(kFps);
        const FrameTime ft{static_cast<std::int64_t>(f)};
        const double alpha = (f < 45)
            ? 0.0
            : (f >= 225 ? 1.0 : std::clamp(morphClip->progressAt(ft), 0.0, 1.0));
        if (std::abs(alpha - lastAlpha) > 1e-6) {
            geom.modifyMorphProgress({.morphNodeId = morphId, .t = alpha});
            geom.evaluate(morphId);
            lastAlpha = alpha;
        }

        ArtScene3DConfig scCfg{};
        scCfg.backend = Scene3DBackend::Filament;
        scCfg.msaaSamples = 4;
        scCfg.clearColor = {0.06f, 0.09f, 0.15f, 1.0f};
        const double camAngle = 0.55 + tSec * 0.42;
        scCfg.camera.eye = {5.4 * std::cos(camAngle), 2.75, 5.4 * std::sin(camAngle)};
        scCfg.camera.target = {0.0, 1.0, 0.0};
        scCfg.camera.fovDegrees = 38.0;

        scCfg.items.push_back({
            .geometryNodeId = floorId,
            .modelMatrix = makeTranslate(0.0, -0.08, 0.0),
            .overrideMaterialId = floorMatId,
        });
        scCfg.items.push_back({
            .geometryNodeId = morphId,
            .modelMatrix = mulMat4(makeTranslate(0.0, 1.15, 0.0), makeRotateY(tSec * 0.65)),
            .overrideMaterialId = steelMatId,
        });

        const GpuImageHandle sceneImg = hub.drawScene3D(kWidth, kHeight, geom, art, scCfg);
        BlendLayer hudDesc{};
        hudDesc.image = hudLayer;
        hudDesc.posX = 48.0f;
        hudDesc.posY = 44.0f;
        const GpuImageHandle finalFrame = hub.blendImages(sceneImg, {hudDesc});
        hub.encodeVideoFrame(enc, finalFrame, static_cast<std::int64_t>(f));
        static_cast<void>(hub.submitAndReclaim());

        if (f == 0) {
            hub.exportPng(finalFrame, "export/steel_morph_t00.png");
        } else if (f == 120) {
            hub.exportPng(finalFrame, "export/steel_morph_t04.png");
        } else if (f == 180) {
            hub.exportPng(finalFrame, "export/steel_morph_t07.png");
        } else if (f == 280) {
            hub.exportPng(finalFrame, "export/steel_morph_t10.png");
        }

        if ((f + 1) % 60 == 0) {
            std::cout << "  progress: " << (f + 1) << " / " << kTotalFrames << " frames\n";
        }
    }

    hub.finishVideoEncoder(enc);
    const std::uint64_t encoded = hub.encodedVideoFrameCount(enc);
    hub.waitIdle();

    std::cout << "Done! Encoded " << encoded << " frames to " << outputPath
              << " (" << fs::file_size(outputPath) << " bytes)\n";
    return 0;
}
