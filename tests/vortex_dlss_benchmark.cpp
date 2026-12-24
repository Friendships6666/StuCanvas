#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

import stucanvas;

using namespace stucanvas::art;
using namespace stucanvas::modeling;
using namespace stucanvas::graphics;

namespace {

constexpr std::uint32_t kWidth = 1280U;
constexpr std::uint32_t kHeight = 720U;

struct RenderDims {
    std::uint32_t width{0U};
    std::uint32_t height{0U};
    double scale{1.0};
};

RenderDims dlssRenderDims(const SceneSettings3D& settings) {
    if (!settings.dlss.enabled || settings.dlss.mode == DlssMode::Off) {
        return RenderDims{.width = kWidth, .height = kHeight, .scale = 1.0};
    }
    double scale = 1.0;
    switch (settings.dlss.quality) {
        case DlssQuality::DLAA: scale = 1.0; break;
        case DlssQuality::Quality: scale = 1.0 / 1.5; break;
        case DlssQuality::Balanced: scale = 1.0 / 1.724138; break;
        case DlssQuality::Performance: scale = 0.5; break;
        case DlssQuality::UltraPerformance: scale = 1.0 / 3.0; break;
        case DlssQuality::CustomScale:
            scale = std::clamp(static_cast<double>(settings.dlss.temporal.customRenderScaleFactor), 0.25, 1.0);
            break;
    }
    auto scaled = [&](std::uint32_t d) -> std::uint32_t {
        if (scale >= 0.999) return d;
        const auto raw = static_cast<std::uint32_t>(std::lround(static_cast<double>(d) * scale));
        const std::uint32_t even = (raw + 1U) & ~1U;
        return std::clamp(even, std::min(64U, d), d);
    };
    return RenderDims{.width = scaled(kWidth), .height = scaled(kHeight), .scale = scale};
}

SceneSettings3D makeBaseScene(std::uint32_t spp, bool denoise) {
    SceneSettings3D s{};
    s.environment.kind = EnvironmentKind::PhysicalSky;
    s.environment.zenithColorLinearRgb = {0.42f, 0.62f, 0.92f};
    s.environment.environmentIntensityScale = 0.60f;
    s.environment.sunElevationDeg = 28.0f;
    s.environment.sunAzimuthDeg = -38.0f;
    s.environment.physicalSunRadianceScale = 1.3f;

    SceneLight3D key{};
    key.id = 1U;
    key.kind = LightKind::Directional;
    key.travelDirection = {-0.54, -0.66, -0.52};
    key.colorLinearRgb = {1.0f, 0.95f, 0.86f};
    key.intensityInSelectedUnit = 1.5;
    s.lights.push_back(key);

    s.integrator.kind = IntegratorKind::PathTracing;
    s.integrator.samplesPerPixel = spp;
    s.integrator.samplingRandomSeed = 1337U;
    s.integrator.bounces.maxTotalBounces = 4U;
    s.integrator.bounces.maxDiffuseBounces = 3U;
    s.integrator.bounces.maxGlossyBounces = 4U;
    s.integrator.bounces.maxTransmissionBounces = 2U;
    s.integrator.bounces.maxVolumeScatterBounces = 2U;

    s.denoiser.enabled = denoise;
    s.denoiser.backend = denoise ? DenoiserBackend::OptiX : DenoiserBackend::None;
    return s;
}

void applyDlssBase(SceneSettings3D& s, DlssMode mode, DlssQuality quality) {
    s.denoiser.enabled = false;
    s.denoiser.backend = DenoiserBackend::None;
    s.dlss.enabled = true;
    s.dlss.mode = mode;
    s.dlss.quality = quality;
    s.dlss.controls.modelPreset = DlssPreset::TransformerGen2;
    s.dlss.controls.autoExposureEnabled = false;
    s.dlss.controls.preExposureScale = 1.0f;
    s.dlss.controls.showDebugWatermarkEnabled = false;
    s.dlss.neuralRendering.neuralRenderingStrength = 1.0f;
    s.dlss.neuralRendering.lockGeometryEdgesEnabled = true;
    s.dlss.neuralRendering.feedMaterialBuffersEnabled = true;
    s.dlss.neuralRendering.temporalConsistencyEnabled = true;
    s.dlss.neuralRendering.precision = NeuralPrecision::FP16;
}

DrawRequest makeRequest(const ArtStore& art,
                        const std::vector<DrawItem>& items,
                        const SceneSettings3D& settings,
                        double cameraOffsetX) {
    DrawRequest req{};
    req.width = kWidth;
    req.height = kHeight;
    req.art = &art;
    req.items = items;
    req.camera.eyePositionMeters = {cameraOffsetX, 0.85, 3.85};
    req.camera.targetPositionMeters = {0.0, -0.25, 0.0};
    req.camera.upDirection = {0.0, 1.0, 0.0};
    req.camera.verticalFovDegrees = 40.0;
    req.camera.exposureOffsetEv = -1.6;
    req.sceneSettings = settings;
    return req;
}

void resetHistory(GraphicsHub& hub, const ArtStore& art, const std::vector<DrawItem>& items) {
    SceneSettings3D s{};
    s.denoiser.enabled = false;
    s.denoiser.backend = DenoiserBackend::None;
    s.integrator.samplesPerPixel = 1U;
    DrawRequest req{};
    req.width = 64U;
    req.height = 36U;
    req.art = &art;
    req.items = items;
    req.camera.eyePositionMeters = {0.0, 0.85, 3.85};
    req.camera.targetPositionMeters = {0.0, -0.25, 0.0};
    req.camera.upDirection = {0.0, 1.0, 0.0};
    req.camera.verticalFovDegrees = 40.0;
    req.sceneSettings = s;
    const GpuImageHandle img = hub.cmdDraw(req);
    const std::vector<std::uint8_t> pixels = hub.readbackRgba(img);
    (void)pixels;
}

struct ShotSpec {
    std::string name{};
    SceneSettings3D settings{};
    int warmupFrames{2};
    int timedFrames{6};
    double cameraOffsetX{0.0};
    bool saveFirstFrame{false};
    bool saveSteadyFrame{true};
};

void savePng(const std::string& outDir, const std::string& name, const std::vector<std::uint8_t>& rgba) {
    const std::string path = outDir + "/" + name + ".png";
    GraphicsHub::exportRgbaToPng(kWidth, kHeight, rgba.data(), path);
}

void renderShot(GraphicsHub& hub,
                const ArtStore& art,
                const std::vector<DrawItem>& items,
                const ShotSpec& spec,
                const std::string& outDir,
                std::ofstream& csv) {
    resetHistory(hub, art, items);
    const DrawRequest req = makeRequest(art, items, spec.settings, spec.cameraOffsetX);
    const int totalFrames = spec.warmupFrames + spec.timedFrames;
    std::vector<double> frameMs;
    std::vector<double> queueMs;
    frameMs.reserve(static_cast<std::size_t>(std::max(1, spec.timedFrames)));
    queueMs.reserve(static_cast<std::size_t>(std::max(1, spec.timedFrames)));
    std::vector<std::uint8_t> steadyRgba;
    for (int f = 0; f < totalFrames; ++f) {
        const auto t0 = std::chrono::steady_clock::now();
        const GpuImageHandle img = hub.cmdDraw(req);
        const auto t1 = std::chrono::steady_clock::now();
        const std::vector<std::uint8_t> rgba = hub.readbackRgba(img);
        const auto t2 = std::chrono::steady_clock::now();
        if (f == 0 && spec.saveFirstFrame) {
            savePng(outDir, spec.name + "_f1", rgba);
        }
        if (f >= spec.warmupFrames) {
            frameMs.push_back(std::chrono::duration<double, std::milli>(t2 - t0).count());
            queueMs.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
        }
        if (f == totalFrames - 1) {
            steadyRgba = rgba;
        }
    }
    if (spec.saveSteadyFrame && !steadyRgba.empty()) {
        savePng(outDir, spec.name, steadyRgba);
    }
    double avgMs = 0.0;
    double minMs = frameMs.empty() ? 0.0 : frameMs.front();
    double maxMs = 0.0;
    double avgQueueMs = 0.0;
    for (const double v : frameMs) {
        avgMs += v;
        minMs = std::min(minMs, v);
        maxMs = std::max(maxMs, v);
    }
    for (const double v : queueMs) {
        avgQueueMs += v;
    }
    if (!frameMs.empty()) {
        avgMs /= static_cast<double>(frameMs.size());
        avgQueueMs /= static_cast<double>(queueMs.size());
    }
    const RenderDims dims = dlssRenderDims(spec.settings);
    csv << spec.name << ',' << spec.cameraOffsetX << ','
        << spec.settings.integrator.samplesPerPixel << ','
        << dims.width << ',' << dims.height << ',' << dims.scale << ','
        << frameMs.size() << ',' << avgMs << ',' << minMs << ',' << maxMs << ',' << avgQueueMs << '\n';
    std::cout << spec.name << " spp=" << spec.settings.integrator.samplesPerPixel
              << " render=" << dims.width << 'x' << dims.height
              << " avg_ms=" << avgMs << " min_ms=" << minMs << " max_ms=" << maxMs << '\n';
}

} // namespace

int main(int argc, char** argv) {
    const std::string outDir = (argc > 1)
        ? std::string(argv[1])
        : std::string("/home/friendships666/StuCanvas-Reborn/exports/dlss_benchmark");
    std::filesystem::create_directories(outDir);

    ArtStore art;
    const auto floorMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.24f, 0.26f, 0.30f, 1.0f},
        .metallic = 0.20f,
        .roughness = 0.55f,
    }));
    const auto bronzeMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.55f, 0.34f, 0.18f, 1.0f},
        .metallic = 0.85f,
        .roughness = 0.32f,
    }));
    const auto goldMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {1.0f, 0.78f, 0.34f, 1.0f},
        .metallic = 1.0f,
        .roughness = 0.10f,
    }));
    const auto ceramicMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.90f, 0.92f, 0.95f, 1.0f},
        .roughness = 0.22f,
        .clearCoat = 1.0f,
        .clearCoatRoughness = 0.06f,
    }));
    const auto redMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.75f, 0.12f, 0.10f, 1.0f},
        .roughness = 0.35f,
    }));
    const auto emberMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.20f, 0.10f, 0.05f, 1.0f},
        .roughness = 0.50f,
        .emissive = {1.0f, 0.45f, 0.12f},
        .emissiveIntensity = 6.0f,
    }));

    const Mesh3d floorMesh = Mesh3d::box({12.0, 0.2, 12.0}, true)
        .translate({0.0, -1.35, 0.0})
        .withMaterial(floorMat);
    const Mesh3d goldOrb = Mesh3d::sphere(0.45, 64)
        .translate({-0.85, -0.80, -0.55})
        .withMaterial(goldMat);
    const Mesh3d ceramicOrb = Mesh3d::sphere(0.42, 64)
        .translate({0.55, -0.83, 0.30})
        .withMaterial(ceramicMat);
    const Mesh3d redOrb = Mesh3d::sphere(0.22, 48)
        .translate({1.35, -1.03, -0.25})
        .withMaterial(redMat);
    const Mesh3d emberOrb = Mesh3d::sphere(0.12, 32)
        .translate({0.0, -0.45, -0.95})
        .withMaterial(emberMat);
    const Mesh3d knobblyOrb = Mesh3d::sphere(0.30, 96)
        .displaceNoise(0.035, 16.0, 3, 7U)
        .translate({-0.10, -1.05, 0.75})
        .withMaterial(bronzeMat);

    std::vector<DrawItem> items;
    items.push_back(DrawItem{.geometry = floorMesh, .objectPassId = 103U});
    items.push_back(DrawItem{.geometry = goldOrb, .objectPassId = 101U});
    items.push_back(DrawItem{.geometry = ceramicOrb, .objectPassId = 102U});
    items.push_back(DrawItem{.geometry = redOrb, .objectPassId = 104U});
    items.push_back(DrawItem{.geometry = emberOrb, .objectPassId = 105U});
    items.push_back(DrawItem{.geometry = knobblyOrb, .objectPassId = 106U});

    GraphicsHub hub;
    std::ofstream csv(outDir + "/timings.csv");
    csv << "name,camera_offset_x,spp,internal_width,internal_height,scale,frames_timed,avg_ms,min_ms,max_ms,queue_avg_ms\n";

    // --- Native baselines (DLSS Off) ---
    {
        SceneSettings3D s = makeBaseScene(64U, true);
        renderShot(hub, art, items,
                   ShotSpec{.name = "00_ref_native_64_denoise", .settings = s, .warmupFrames = 1, .timedFrames = 2},
                   outDir, csv);
    }
    {
        SceneSettings3D s = makeBaseScene(8U, true);
        renderShot(hub, art, items,
                   ShotSpec{.name = "01_native_8_denoise", .settings = s, .warmupFrames = 1, .timedFrames = 2},
                   outDir, csv);
    }
    {
        SceneSettings3D s = makeBaseScene(8U, false);
        renderShot(hub, art, items,
                   ShotSpec{.name = "02_native_8_nodenoise", .settings = s, .warmupFrames = 1, .timedFrames = 2},
                   outDir, csv);
    }

    // --- Official NVIDIA DLSS 4.5 (NGX SDK 310.9.16, Linux x86_64 CUDA) ---
    // Motion vectors, depth, normals/roughness, albedo and jitter are generated
    // internally by Vortex; SceneDlss3D only picks mode / quality / preset.
    // Super Resolution
    {
        SceneSettings3D s = makeBaseScene(8U, false);
        applyDlssBase(s, DlssMode::SuperResolution, DlssQuality::DLAA);
        renderShot(hub, art, items,
                   ShotSpec{.name = "10_dlss45_sr_dlaa", .settings = s, .saveFirstFrame = true},
                   outDir, csv);
    }
    {
        SceneSettings3D s = makeBaseScene(8U, false);
        applyDlssBase(s, DlssMode::SuperResolution, DlssQuality::Quality);
        renderShot(hub, art, items,
                   ShotSpec{.name = "11_dlss45_sr_quality", .settings = s, .saveFirstFrame = true},
                   outDir, csv);
    }
    {
        SceneSettings3D s = makeBaseScene(8U, false);
        applyDlssBase(s, DlssMode::SuperResolution, DlssQuality::Performance);
        renderShot(hub, art, items,
                   ShotSpec{.name = "12_dlss45_sr_performance", .settings = s},
                   outDir, csv);
    }
    {
        SceneSettings3D s = makeBaseScene(8U, false);
        applyDlssBase(s, DlssMode::SuperResolution, DlssQuality::UltraPerformance);
        renderShot(hub, art, items,
                   ShotSpec{.name = "13_dlss45_sr_ultraperformance", .settings = s},
                   outDir, csv);
    }
    {
        SceneSettings3D s = makeBaseScene(8U, false);
        applyDlssBase(s, DlssMode::SuperResolution, DlssQuality::Quality);
        s.denoiser.enabled = true;
        s.denoiser.backend = DenoiserBackend::OptiX;
        renderShot(hub, art, items,
                   ShotSpec{.name = "14_dlss45_sr_quality_denoise", .settings = s},
                   outDir, csv);
    }
    {
        SceneSettings3D s = makeBaseScene(8U, false);
        applyDlssBase(s, DlssMode::SuperResolution, DlssQuality::Quality);
        s.dlss.controls.modelPreset = DlssPreset::J;
        renderShot(hub, art, items,
                   ShotSpec{.name = "15_dlss45_sr_quality_preset_j", .settings = s},
                   outDir, csv);
    }
    {
        SceneSettings3D s = makeBaseScene(8U, false);
        applyDlssBase(s, DlssMode::SuperResolution, DlssQuality::Performance);
        s.dlss.controls.modelPreset = DlssPreset::M;
        renderShot(hub, art, items,
                   ShotSpec{.name = "16_dlss45_sr_performance_preset_m", .settings = s},
                   outDir, csv);
    }
    // Ray Reconstruction (official DLSS RR, supersedes standalone OptiX denoise)
    {
        SceneSettings3D s = makeBaseScene(8U, false);
        applyDlssBase(s, DlssMode::RayReconstruction, DlssQuality::DLAA);
        renderShot(hub, art, items,
                   ShotSpec{.name = "20_dlss45_rr_dlaa", .settings = s},
                   outDir, csv);
    }
    {
        SceneSettings3D s = makeBaseScene(8U, false);
        applyDlssBase(s, DlssMode::RayReconstruction, DlssQuality::Quality);
        renderShot(hub, art, items,
                   ShotSpec{.name = "21_dlss45_rr_quality", .settings = s, .saveFirstFrame = true},
                   outDir, csv);
    }
    {
        SceneSettings3D s = makeBaseScene(8U, false);
        applyDlssBase(s, DlssMode::RayReconstruction, DlssQuality::Balanced);
        renderShot(hub, art, items,
                   ShotSpec{.name = "22_dlss45_rr_balanced", .settings = s},
                   outDir, csv);
    }
    {
        SceneSettings3D s = makeBaseScene(8U, false);
        applyDlssBase(s, DlssMode::RayReconstruction, DlssQuality::Performance);
        renderShot(hub, art, items,
                   ShotSpec{.name = "23_dlss45_rr_performance", .settings = s},
                   outDir, csv);
    }
    {
        SceneSettings3D s = makeBaseScene(8U, false);
        applyDlssBase(s, DlssMode::RayReconstruction, DlssQuality::UltraPerformance);
        renderShot(hub, art, items,
                   ShotSpec{.name = "24_dlss45_rr_ultraperformance", .settings = s},
                   outDir, csv);
    }
    {
        SceneSettings3D s = makeBaseScene(8U, false);
        applyDlssBase(s, DlssMode::RayReconstruction, DlssQuality::Quality);
        s.dlss.controls.modelPreset = DlssPreset::F;
        renderShot(hub, art, items,
                   ShotSpec{.name = "25_dlss45_rr_quality_preset_f", .settings = s},
                   outDir, csv);
    }
    {
        SceneSettings3D s = makeBaseScene(8U, false);
        applyDlssBase(s, DlssMode::RayReconstruction, DlssQuality::Quality);
        s.dlss.controls.modelPreset = DlssPreset::E;
        renderShot(hub, art, items,
                   ShotSpec{.name = "26_dlss45_rr_quality_preset_e", .settings = s},
                   outDir, csv);
    }
    {
        SceneSettings3D s = makeBaseScene(8U, false);
        applyDlssBase(s, DlssMode::RayReconstruction, DlssQuality::Quality);
        s.dlss.controls.modelPreset = DlssPreset::D;
        renderShot(hub, art, items,
                   ShotSpec{.name = "27_dlss45_rr_quality_preset_d", .settings = s},
                   outDir, csv);
    }
    {
        SceneSettings3D s = makeBaseScene(8U, false);
        applyDlssBase(s, DlssMode::NeuralRendering, DlssQuality::Quality);
        renderShot(hub, art, items,
                   ShotSpec{.name = "28_dlss45_neural_quality", .settings = s},
                   outDir, csv);
    }

    csv.close();
    std::cout << "DLSS benchmark outputs written to: " << outDir << '\n';
    return 0;
}
