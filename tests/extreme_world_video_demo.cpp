#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

import stucanvas;

namespace fs = std::filesystem;

namespace {

constexpr std::uint32_t kWidth = 1280;
constexpr std::uint32_t kHeight = 720;
constexpr std::uint32_t kFps = 30;
constexpr std::uint32_t kDurationSec = 4;
constexpr std::uint64_t kTotalFrames = static_cast<std::uint64_t>(kFps) * kDurationSec; // 120 frames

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

stucanvas::graphics::Mat4d makeScale(double s) {
    stucanvas::graphics::Mat4d m = stucanvas::graphics::Mat4d::identity();
    m.cols[0] = s;
    m.cols[5] = s;
    m.cols[10] = s;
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
            double sum = 0.0;
            for (int k = 0; k < 4; ++k) {
                sum += a.cols[static_cast<std::size_t>(k * 4 + row)] *
                       b.cols[static_cast<std::size_t>(col * 4 + k)];
            }
            r.cols[static_cast<std::size_t>(col * 4 + row)] = sum;
        }
    }
    return r;
}

std::uint32_t makeCheckerTexture(stucanvas::art::ArtStore& art, std::uint32_t size, std::uint32_t cells) {
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(size) * size * 4U, 255U);
    const std::uint32_t cellPx = std::max(1U, size / cells);
    for (std::uint32_t y = 0; y < size; ++y) {
        for (std::uint32_t x = 0; x < size; ++x) {
            const bool odd = (((x / cellPx) + (y / cellPx)) & 1U) != 0U;
            const std::size_t idx = (static_cast<std::size_t>(y) * size + x) * 4U;
            rgba[idx + 0] = odd ? 44U : 218U;
            rgba[idx + 1] = odd ? 62U : 226U;
            rgba[idx + 2] = odd ? 92U : 238U;
            rgba[idx + 3] = 255U;
        }
    }
    return art.addTextureRgba8(
        size, size, std::move(rgba), true,
        stucanvas::art::TextureWrap::Repeat,
        stucanvas::art::TextureWrap::Repeat,
        stucanvas::art::TextureFilter::Linear,
        stucanvas::art::TextureFilter::Linear);
}

std::uint32_t makeStripedMetalTexture(stucanvas::art::ArtStore& art, std::uint32_t size) {
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(size) * size * 4U, 255U);
    for (std::uint32_t y = 0; y < size; ++y) {
        for (std::uint32_t x = 0; x < size; ++x) {
            const double u = static_cast<double>(x) / static_cast<double>(size);
            const double v = static_cast<double>(y) / static_cast<double>(size);
            const double band = 0.5 + 0.5 * std::sin((u * 8.0 + v * 4.0) * 6.2831853);
            const std::size_t idx = (static_cast<std::size_t>(y) * size + x) * 4U;
            rgba[idx + 0] = static_cast<std::uint8_t>(std::clamp(40.0 + 180.0 * band, 0.0, 255.0));
            rgba[idx + 1] = static_cast<std::uint8_t>(std::clamp(130.0 + 95.0 * (1.0 - band), 0.0, 255.0));
            rgba[idx + 2] = static_cast<std::uint8_t>(std::clamp(210.0 + 40.0 * band, 0.0, 255.0));
            rgba[idx + 3] = 255U;
        }
    }
    return art.addTextureRgba8(
        size, size, std::move(rgba), true,
        stucanvas::art::TextureWrap::Repeat,
        stucanvas::art::TextureWrap::Repeat,
        stucanvas::art::TextureFilter::Linear,
        stucanvas::art::TextureFilter::Linear);
}

std::uint32_t makeRoughnessTexture(stucanvas::art::ArtStore& art, std::uint32_t size) {
    // Filament metallicRoughnessMap uses G = roughness, B = metallic
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(size) * size * 4U, 255U);
    for (std::uint32_t y = 0; y < size; ++y) {
        for (std::uint32_t x = 0; x < size; ++x) {
            const bool grid = ((x % 32U) < 4U) || ((y % 32U) < 4U);
            const std::size_t idx = (static_cast<std::size_t>(y) * size + x) * 4U;
            rgba[idx + 0] = 255U;
            rgba[idx + 1] = grid ? 180U : 65U; // roughness
            rgba[idx + 2] = grid ? 40U : 220U; // metallic
            rgba[idx + 3] = 255U;
        }
    }
    return art.addTextureRgba8(
        size, size, std::move(rgba), false,
        stucanvas::art::TextureWrap::Repeat,
        stucanvas::art::TextureWrap::Repeat,
        stucanvas::art::TextureFilter::Linear,
        stucanvas::art::TextureFilter::Linear);
}

struct WorldFrameSetup {
    stucanvas::graphics::GpuImageHandle image{};
};

WorldFrameSetup renderFrameAtScale(
    stucanvas::graphics::GraphicsHub& hub,
    double worldScale,
    const std::array<double, 3>& origin,
    double tSec) {
    using namespace stucanvas::geometry;
    using namespace stucanvas::art;
    using namespace stucanvas::graphics;

    GeometryGraph geom(32);
    const std::uint32_t floorId = geom.createBoxMesh3({.size = {9.0, 0.25, 9.0}, .centered = true});
    const std::uint32_t cubeId = geom.createBoxMesh3({.size = {1.8, 1.8, 1.8}, .centered = true});
    const std::uint32_t sphereId = geom.createSphereMesh3({.radius = 1.05, .circularSegments = 32});
    geom.evaluate(floorId);
    geom.evaluate(cubeId);
    geom.evaluate(sphereId);

    ArtStore art;
    const std::uint32_t checkerTex = makeCheckerTexture(art, 256, 8);
    const std::uint32_t stripeTex = makeStripedMetalTexture(art, 256);
    const std::uint32_t mrTex = makeRoughnessTexture(art, 256);

    MaterialNode floorMat{};
    floorMat.baseColor = {1.0f, 1.0f, 1.0f, 1.0f};
    floorMat.metallic = 0.08f;
    floorMat.roughness = 0.55f;
    floorMat.baseColorMapId = checkerTex;
    floorMat.uvScaleX = 4.0f;
    floorMat.uvScaleY = 4.0f;
    const std::uint32_t floorMatId = art.addMaterial(floorMat);

    MaterialNode cubeMat{};
    cubeMat.baseColor = {1.0f, 1.0f, 1.0f, 1.0f};
    cubeMat.metallic = 1.0f;
    cubeMat.roughness = 1.0f;
    cubeMat.baseColorMapId = stripeTex;
    cubeMat.metallicRoughnessMapId = mrTex;
    const std::uint32_t cubeMatId = art.addMaterial(cubeMat);

    MaterialNode sphereMat{};
    sphereMat.baseColor = {0.95f, 0.55f, 0.22f, 1.0f};
    sphereMat.metallic = 0.85f;
    sphereMat.roughness = 0.22f;
    const std::uint32_t sphereMatId = art.addMaterial(sphereMat);

    // World-space lighting: Directional sun + orbiting Point light + shadow-casting Spot light
    LightNode sun{};
    sun.kind = LightKind::Directional;
    sun.direction = {-0.45, -1.0, -0.35};
    sun.color = {1.0f, 0.96f, 0.90f};
    sun.intensity = 65000.0;
    sun.studioSpace = false;
    art.addLight(sun);

    const double lightAngle = tSec * 1.6;
    LightNode pointLight{};
    pointLight.kind = LightKind::Point;
    pointLight.position = {
        origin[0] + 3.2 * std::cos(lightAngle) * worldScale,
        origin[1] + 2.4 * worldScale,
        origin[2] + 3.2 * std::sin(lightAngle) * worldScale};
    pointLight.color = {0.25f, 0.75f, 1.0f};
    pointLight.intensity = 180000.0 * worldScale * worldScale;
    pointLight.falloff = 18.0 * worldScale;
    pointLight.studioSpace = false;
    art.addLight(pointLight);

    LightNode spotLight{};
    spotLight.kind = LightKind::Spot;
    spotLight.position = {
        origin[0] - 3.5 * worldScale,
        origin[1] + 4.8 * worldScale,
        origin[2] + 3.5 * worldScale};
    spotLight.direction = {0.5, -0.85, -0.5};
    spotLight.color = {1.0f, 0.82f, 0.58f};
    spotLight.intensity = 280000.0 * worldScale * worldScale;
    spotLight.falloff = 22.0 * worldScale;
    spotLight.spotInnerConeRad = 0.25f;
    spotLight.spotOuterConeRad = 0.65f;
    spotLight.castShadows = true;
    spotLight.studioSpace = false;
    art.addLight(spotLight);

    EnvironmentNode env{};
    env.skyColor = {0.14f, 0.22f, 0.38f};
    env.horizonColor = {0.18f, 0.22f, 0.28f};
    env.groundColor = {0.06f, 0.06f, 0.08f};
    env.iblIntensity = 22000.0f;
    art.setEnvironment(env);

    ArtScene3DConfig cfg{};
    cfg.backend = Scene3DBackend::Filament;
    cfg.msaaSamples = 4;
    cfg.clearColor = {0.05f, 0.07f, 0.12f, 1.0f};

    const double camAngle = 0.4 + tSec * 0.55;
    cfg.camera.eye = {
        origin[0] + 7.2 * std::cos(camAngle) * worldScale,
        origin[1] + 3.4 * worldScale,
        origin[2] + 7.2 * std::sin(camAngle) * worldScale};
    cfg.camera.target = {origin[0], origin[1] + 1.0 * worldScale, origin[2]};
    cfg.camera.up = {0.0, 1.0, 0.0};
    cfg.camera.fovDegrees = 40.0;
    cfg.camera.nearPlane = 0.1 * worldScale;
    cfg.camera.farPlane = 200.0 * worldScale;

    auto makeWorldXform = [&](double lx, double ly, double lz, double rotY) {
        return mulMat4(
            makeTranslate(origin[0] + lx * worldScale,
                          origin[1] + ly * worldScale,
                          origin[2] + lz * worldScale),
            mulMat4(makeScale(worldScale), makeRotateY(rotY)));
    };

    cfg.items.push_back({
        .geometryNodeId = floorId,
        .modelMatrix = makeWorldXform(0.0, -0.125, 0.0, 0.0),
        .overrideMaterialId = floorMatId,
    });
    cfg.items.push_back({
        .geometryNodeId = cubeId,
        .modelMatrix = makeWorldXform(-1.55, 0.95, 0.0, tSec * 0.9),
        .overrideMaterialId = cubeMatId,
    });
    cfg.items.push_back({
        .geometryNodeId = sphereId,
        .modelMatrix = makeWorldXform(1.55, 1.05 + 0.35 * std::sin(tSec * 2.5), 0.0, -tSec * 0.7),
        .overrideMaterialId = sphereMatId,
    });

    return WorldFrameSetup{hub.drawScene3D(kWidth, kHeight, geom, art, cfg)};
}

} // namespace

int main() {
    using namespace stucanvas::graphics;

    fs::create_directories("export");
    const std::string outputPath = "export/extreme_world_1e45_video.mp4";

    GraphicsHub hub{};
    const VideoEncoderHandle enc = hub.createVideoEncoder(VideoEncodeConfig{
        .outputPath = outputPath,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 10'000'000,
        .gopSize = kFps,
        .codec = VideoCodecKind::H264,
    });

    constexpr double kExtremeScale = 1.0e45;
    constexpr std::array<double, 3> kExtremeOrigin{1.25e45, -2.50e45, 0.75e45};
    constexpr std::array<double, 3> kUnitOrigin{0.0, 0.0, 0.0};

    std::cout << "Rendering " << kTotalFrames << " frames at scale 1e45 (" << kWidth << "x" << kHeight
              << " @ " << kFps << "fps) -> " << outputPath << "...\n";

    for (std::uint64_t f = 0; f < kTotalFrames; ++f) {
        const double tSec = static_cast<double>(f) / static_cast<double>(kFps);
        const auto frameExtreme = renderFrameAtScale(hub, kExtremeScale, kExtremeOrigin, tSec);
        hub.encodeVideoFrame(enc, frameExtreme.image, static_cast<std::int64_t>(f));
        static_cast<void>(hub.submitAndReclaim());

        if (f == 0) {
            hub.exportPng(frameExtreme.image, "export/extreme_world_t0.png");
        } else if (f == 60) {
            hub.exportPng(frameExtreme.image, "export/extreme_world_t2.png");
        } else if (f == 119) {
            hub.exportPng(frameExtreme.image, "export/extreme_world_t4.png");
        }
    }

    hub.finishVideoEncoder(enc);
    const std::uint64_t encoded = hub.encodedVideoFrameCount(enc);
    hub.waitIdle();
    assert(encoded == kTotalFrames);
    assert(hub.vramStats().validationErrors == 0);
    assert(fs::exists(outputPath) && fs::file_size(outputPath) > 10'000);

    double maxKeyframeMeanDiff = 0.0;
    for (const std::uint64_t f : {std::uint64_t{0}, std::uint64_t{60}, std::uint64_t{119}}) {
        const double tSec = static_cast<double>(f) / static_cast<double>(kFps);
        const auto frameExtreme = renderFrameAtScale(hub, kExtremeScale, kExtremeOrigin, tSec);
        const auto frameUnit = renderFrameAtScale(hub, 1.0, kUnitOrigin, tSec);
        const auto pxExtreme = hub.readbackRgba(frameExtreme.image);
        const auto pxUnit = hub.readbackRgba(frameUnit.image);
        assert(pxExtreme.size() == pxUnit.size());

        double diffSum = 0.0;
        for (std::size_t i = 0; i < pxExtreme.size(); ++i) {
            diffSum += std::abs(static_cast<double>(pxExtreme[i]) - static_cast<double>(pxUnit[i]));
        }
        const double meanDiff = diffSum / static_cast<double>(pxExtreme.size());
        maxKeyframeMeanDiff = std::max(maxKeyframeMeanDiff, meanDiff);
        std::cout << "  frame " << f << " pixel meanDiff(1e45 vs 1.0) = " << meanDiff << "\n";
        assert(meanDiff < 1.5);
    }
    hub.waitIdle();
    assert(hub.vramStats().validationErrors == 0);

    std::cout << "Done! Encoded " << encoded << " frames to " << outputPath
              << " (" << fs::file_size(outputPath) << " bytes), maxKeyframeMeanDiff="
              << maxKeyframeMeanDiff << "\n";
    return 0;
}
