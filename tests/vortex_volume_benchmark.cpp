#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

#if defined(__clang__)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wconversion"
#pragma clang diagnostic ignored "-Wshadow"
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
#elif defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif
#include <openvdb/openvdb.h>
#if defined(__clang__)
#pragma clang diagnostic pop
#elif defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

import stucanvas;

using namespace stucanvas::art;
using namespace stucanvas::geometry;
using namespace stucanvas::graphics;

namespace {

float hash31(int x, int y, int z) {
    unsigned int h = static_cast<unsigned int>(x) * 374761393U +
                     static_cast<unsigned int>(y) * 668265263U +
                     static_cast<unsigned int>(z) * 2147483647U;
    h = (h ^ (h >> 13U)) * 1274126177U;
    return static_cast<float>((h ^ (h >> 16U)) & 0x00FFFFFFU) / 16777216.0f;
}

float valueNoise3(float px, float py, float pz) {
    const int ix = static_cast<int>(std::floor(px));
    const int iy = static_cast<int>(std::floor(py));
    const int iz = static_cast<int>(std::floor(pz));
    const float fx = px - static_cast<float>(ix);
    const float fy = py - static_cast<float>(iy);
    const float fz = pz - static_cast<float>(iz);
    const float ux = fx * fx * (3.0f - 2.0f * fx);
    const float uy = fy * fy * (3.0f - 2.0f * fy);
    const float uz = fz * fz * (3.0f - 2.0f * fz);
    auto lerp = [](float a, float b, float t) { return a + (b - a) * t; };
    const float x00 = lerp(hash31(ix, iy, iz), hash31(ix + 1, iy, iz), ux);
    const float x10 = lerp(hash31(ix, iy + 1, iz), hash31(ix + 1, iy + 1, iz), ux);
    const float x01 = lerp(hash31(ix, iy, iz + 1), hash31(ix + 1, iy, iz + 1), ux);
    const float x11 = lerp(hash31(ix, iy + 1, iz + 1), hash31(ix + 1, iy + 1, iz + 1), ux);
    return lerp(lerp(x00, x10, uy), lerp(x01, x11, uy), uz);
}

float fbm3(float x, float y, float z) {
    float sum = 0.0f;
    float amp = 0.5f;
    for (int i = 0; i < 4; ++i) {
        sum += amp * valueNoise3(x, y, z);
        x = x * 2.05f + 13.1f;
        y = y * 2.05f + 7.7f;
        z = z * 2.05f + 5.3f;
        amp *= 0.5f;
    }
    return sum;
}

} // namespace

int main(int argc, char** argv) {
    const std::string outPng = (argc > 1)
        ? std::string(argv[1])
        : std::string("/home/friendships666/StuCanvas-Reborn/vortex_volume_bench.png");
    const std::string outVdb = (argc > 2)
        ? std::string(argv[2])
        : std::string("/tmp/volume_bench.vdb");
    const std::uint32_t width = (argc > 3) ? static_cast<std::uint32_t>(std::stoul(argv[3])) : 1280U;
    const std::uint32_t height = (argc > 4) ? static_cast<std::uint32_t>(std::stoul(argv[4])) : 720U;
    const std::uint32_t spp = (argc > 5) ? static_cast<std::uint32_t>(std::stoul(argv[5])) : 64U;
    const std::uint32_t maxBounces = (argc > 6) ? static_cast<std::uint32_t>(std::stoul(argv[6])) : 6U;
    const std::uint32_t volumeBounces = (argc > 7) ? static_cast<std::uint32_t>(std::stoul(argv[7])) : 2U;
    const bool skipVolume = (argc > 8) && (std::string(argv[8]) == "novol");
    const bool disableDenoise = ((argc > 8) && (std::string(argv[8]) == "nodenoise")) ||
                                ((argc > 9) && (std::string(argv[9]) == "nodenoise"));

    // 1. Build deterministic billowing 128^3 heterogeneous smoke/cloud plume
    constexpr std::uint32_t kDim = 128;
    constexpr double kBMin = -1.2;
    constexpr double kBMax = 1.2;
    std::vector<float> density(static_cast<std::size_t>(kDim) * kDim * kDim, 0.0f);

    openvdb::initialize();
    auto ovdb = openvdb::FloatGrid::create(0.0f);
    const double vox = (kBMax - kBMin) / static_cast<double>(kDim);
    auto xf = openvdb::math::Transform::createLinearTransform(vox);
    xf->postTranslate(openvdb::Vec3d(kBMin, kBMin, kBMin));
    ovdb->setTransform(xf);
    ovdb->setGridClass(openvdb::GRID_FOG_VOLUME);
    ovdb->setName("density");
    auto acc = ovdb->getAccessor();

    for (std::uint32_t z = 0; z < kDim; ++z) {
        const float pz = static_cast<float>(kBMin + vox * (static_cast<double>(z) + 0.5));
        for (std::uint32_t y = 0; y < kDim; ++y) {
            const float py = static_cast<float>(kBMin + vox * (static_cast<double>(y) + 0.5));
            for (std::uint32_t x = 0; x < kDim; ++x) {
                const float px = static_cast<float>(kBMin + vox * (static_cast<double>(x) + 0.5));
                const float r = std::sqrt(px * px + (py - 0.05f) * (py - 0.05f) + pz * pz);
                const float n = fbm3(px * 2.4f, py * 2.4f, pz * 2.4f);
                const float d = std::clamp((0.92f - r) * 1.45f + (n - 0.45f) * 1.25f, 0.0f, 1.0f);
                if (d > 1.0e-4f) {
                    density[(static_cast<std::size_t>(z) * kDim + y) * kDim + x] = d;
                    acc.setValue(openvdb::Coord(static_cast<int>(x), static_cast<int>(y), static_cast<int>(z)), d);
                }
            }
        }
    }
    {
        openvdb::io::File file(outVdb);
        openvdb::GridPtrVec grids{ovdb};
        file.write(grids);
        file.close();
    }

    ArtStore art;
    const auto floorMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.42f, 0.44f, 0.48f, 1.0f},
        .roughness = 0.72f,
    }));
    const auto orbMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.85f, 0.35f, 0.18f, 1.0f},
        .metallic = 0.15f,
        .roughness = 0.22f,
    }));
    const auto smokeMat = art.addVolumeMaterial(makeSmokeVolume({
        .densityPerMeter = 3.6f,
        .scatteringColorLinearRgb = {0.82f, 0.87f, 0.94f, 1.0f},
        .henyeyGreensteinG = 0.35f,
        .multiScatterBoostFactor = 0.0f,
    }));

    // Global SceneSettings: environment, lights and integrator (Graphics draw configuration).
    SceneSettings3D sceneSettings{};
    sceneSettings.environment = SceneEnvironment3D{
        .kind = EnvironmentKind::ConstantColor,
        .zenithColorLinearRgb = {0.03f, 0.04f, 0.06f},
        .environmentIntensityScale = 0.25f,
    };
    sceneSettings.lights = {
        SceneLight3D{
            .id = 1U,
            .kind = LightKind::Point,
            .positionMeters = {3.2, 4.2, 2.8},
            .colorLinearRgb = {1.0f, 0.95f, 0.88f},
            .intensityInSelectedUnit = 1800.0f / (4.0f * 3.14159265358979323846f),
            .radiusMeters = 0.35f,
        },
    };
    sceneSettings.integrator.bounces.maxVolumeScatterBounces = volumeBounces;

    const Mesh3d floorMesh = Mesh3d::box({12.0, 0.2, 12.0}, true)
        .translate({0.0, -1.35, 0.0})
        .withMaterial(floorMat);
    const Mesh3d orbMesh = Mesh3d::sphere(0.45, 64)
        .translate({-0.85, -0.80, -0.55})
        .withMaterial(orbMat);
    const Volume3d smokeVol = Volume3d::grid(
        kDim, kDim, kDim,
        {kBMin, kBMin, kBMin},
        {kBMax, kBMax, kBMax},
        VolumeFieldKind::Fog,
        std::move(density))
        .withMaterial(smokeMat);

    std::vector<DrawItem> sceneItems;
    sceneItems.push_back(DrawItem{.geometry = floorMesh});
    sceneItems.push_back(DrawItem{.geometry = orbMesh});
    if (!skipVolume) {
        sceneItems.push_back(DrawItem{.geometry = smokeVol});
    }

    GraphicsHub hub;
    // Warmup (initializes OptiX pipeline + Denoiser + NanoVDB cache)
    const GpuImageHandle warm = hub.cmdDraw(DrawRequest{
        .width = width,
        .height = height,
        .art = &art,
        .items = sceneItems,
        .camera = {.eyePositionMeters = {0.0, 0.85, 3.85}, .targetPositionMeters = {0.0, -0.25, 0.0}, .upDirection = {0.0, 1.0, 0.0}, .verticalFovDegrees = 40.0},
        .rayTraceSamplesPerPixelOverride = 1,
        .rayTraceMaxTotalBouncesOverride = maxBounces,
        .rayTraceDenoiseEnabledOverride = !disableDenoise,
        .sceneSettings = sceneSettings,
    });
    hub.submitAndReclaim();
    // Force completion so pipeline/JIT/resource initialization is excluded from timing.
    const auto warm_rgba = hub.readbackRgba(warm);
    (void)warm_rgba;

    // Timed render (1280x720 @ 64 spp, denoiser ON)
    const auto t0 = std::chrono::steady_clock::now();
    const GpuImageHandle img = hub.cmdDraw(DrawRequest{
        .width = width,
        .height = height,
        .art = &art,
        .items = sceneItems,
        .camera = {
            .eyePositionMeters = {0.0, 0.85, 3.85},
            .targetPositionMeters = {0.0, -0.25, 0.0},
            .upDirection = {0.0, 1.0, 0.0},
            .verticalFovDegrees = 40.0,
        },
        .rayTraceSamplesPerPixelOverride = spp,
        .rayTraceMaxTotalBouncesOverride = maxBounces,
        .rayTraceDenoiseEnabledOverride = !disableDenoise,
        .sceneSettings = sceneSettings,
    });
    const auto t_queued = std::chrono::steady_clock::now();
    const auto rgba = hub.readbackRgba(img);
    const auto t_rendered = std::chrono::steady_clock::now();
    GraphicsHub::exportRgbaToPng(width, height, rgba.data(), outPng);
    const auto t1 = std::chrono::steady_clock::now();
    const double queued_ms = std::chrono::duration<double, std::milli>(t_queued - t0).count();
    const double gpu_ms = std::chrono::duration<double, std::milli>(t_rendered - t_queued).count();
    const double export_ms = std::chrono::duration<double, std::milli>(t1 - t_rendered).count();
    const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    std::cout << "Vortex Volume Benchmark (" << width << 'x' << height << " @ " << spp
              << " spp, " << maxBounces << " max bounces, " << volumeBounces << " volume bounces): "
              << ms << " ms (render " << gpu_ms
              << " ms, queue " << queued_ms << " ms, export " << export_ms << " ms) -> "
              << outPng << '\n';
    return 0;
}
