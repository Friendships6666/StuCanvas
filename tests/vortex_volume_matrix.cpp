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
using namespace stucanvas::modeling;
using namespace stucanvas::graphics;

namespace {

float hash31(int x, int y, int z) {
    unsigned int h = static_cast<unsigned int>(x) * 374761393U +
                     static_cast<unsigned int>(y) * 668265263U +
                     static_cast<unsigned int>(z) * 2147483647U;
    h = (h ^ (h >> 13U)) * 1274126177U;
    return static_cast<float>((h ^ (h >> 16U)) & 0x00FFFFFFU) / 16777216.0f;
}

float valueNoise3(const float px, const float py, const float pz) {
    const int ix = static_cast<int>(std::floor(px));
    const int iy = static_cast<int>(std::floor(py));
    const int iz = static_cast<int>(std::floor(pz));
    const float fx = px - static_cast<float>(ix);
    const float fy = py - static_cast<float>(iy);
    const float fz = pz - static_cast<float>(iz);
    const float ux = fx * fx * (3.0f - 2.0f * fx);
    const float uy = fy * fy * (3.0f - 2.0f * fy);
    const float uz = fz * fz * (3.0f - 2.0f * fz);
    auto lerp = [](const float a, const float b, const float t) { return a + (b - a) * t; };
    const float x00 = lerp(hash31(ix, iy, iz), hash31(ix + 1, iy, iz), ux);
    const float x10 = lerp(hash31(ix, iy + 1, iz), hash31(ix + 1, iy + 1, iz), ux);
    const float x01 = lerp(hash31(ix, iy, iz + 1), hash31(ix + 1, iy, iz + 1), ux);
    const float x11 = lerp(hash31(ix, iy + 1, iz + 1), hash31(ix + 1, iy + 1, iz + 1), ux);
    return lerp(lerp(x00, x10, uy), lerp(x01, x11, uy), uz);
}

float fbm3(const float x_in, const float y_in, const float z_in) {
    float x = x_in;
    float y = y_in;
    float z = z_in;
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

std::vector<float> make_smoke_density(std::vector<float>& out_vdb_density) {
    constexpr std::uint32_t kDim = 128U;
    constexpr double kBMin = -1.2;
    constexpr double kBMax = 1.2;
    std::vector<float> density(static_cast<std::size_t>(kDim) * kDim * kDim, 0.0f);
    out_vdb_density = density;
    const double vox = (kBMax - kBMin) / static_cast<double>(kDim);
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
                    const std::size_t idx = (static_cast<std::size_t>(z) * kDim + y) * kDim + x;
                    density[idx] = d;
                    out_vdb_density[idx] = d;
                }
            }
        }
    }
    return density;
}

void write_vdb(const std::string& path, const std::vector<float>& density) {
    constexpr std::uint32_t kDim = 128U;
    constexpr double kBMin = -1.2;
    constexpr double kBMax = 1.2;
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
        for (std::uint32_t y = 0; y < kDim; ++y) {
            for (std::uint32_t x = 0; x < kDim; ++x) {
                const float d = density[(static_cast<std::size_t>(z) * kDim + y) * kDim + x];
                if (d > 0.0f) {
                    acc.setValue(openvdb::Coord(static_cast<int>(x), static_cast<int>(y), static_cast<int>(z)), d);
                }
            }
        }
    }
    openvdb::io::File file(path);
    openvdb::GridPtrVec grids{ovdb};
    file.write(grids);
    file.close();
}

VolumeMaterialNode make_volume_material(
    const VolumeKind kind,
    const std::array<float, 3>& scatter,
    const std::array<float, 3>& absorb,
    const float density,
    const float g,
    const float rayleigh_weight,
    const std::array<float, 3>& emission_color = {0.0f, 0.0f, 0.0f},
    const float emission_scale = 0.0f) {
    VolumeMaterialNode m{};
    m.kind = kind;
    m.scatteringColorLinearRgb = {scatter[0], scatter[1], scatter[2], 1.0f};
    m.absorptionColorLinearRgb = absorb;
    m.densityPerMeter = density;
    m.henyeyGreensteinG = g;
    m.rayleighPhaseMixWeight = rayleigh_weight;
    m.emissionColorLinearRgb = emission_color;
    m.emissionIntensityScale = emission_scale;
    m.multiScatterBoostFactor = 0.0f;
    return m;
}

} // namespace

int main(int argc, char** argv) {
    const std::string case_name = (argc > 1) ? std::string(argv[1]) : std::string("smoke");
    const std::string out_png = (argc > 2) ? std::string(argv[2]) : std::string("volume_matrix.png");
    const std::string out_vdb = (argc > 3) ? std::string(argv[3]) : std::string("volume_matrix.vdb");
    const std::uint32_t width = (argc > 4) ? static_cast<std::uint32_t>(std::stoul(argv[4])) : 960U;
    const std::uint32_t height = (argc > 5) ? static_cast<std::uint32_t>(std::stoul(argv[5])) : 540U;
    const std::uint32_t spp = (argc > 6) ? static_cast<std::uint32_t>(std::stoul(argv[6])) : 32U;
    const std::uint32_t max_bounces = (argc > 7) ? static_cast<std::uint32_t>(std::stoul(argv[7])) : 6U;
    const std::uint32_t volume_bounces = (argc > 8) ? static_cast<std::uint32_t>(std::stoul(argv[8])) : 2U;
    const bool disable_denoise = (argc > 9) && (std::string(argv[9]) == "nodenoise");
    const bool disable_ser = (argc > 10) && (std::string(argv[10]) == "noser");
    const bool enable_ser = !disable_ser;

    ArtStore art;
    const auto floor_mat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.42f, 0.44f, 0.48f, 1.0f},
        .roughness = 0.72f,
    }));
    const auto orb_mat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.85f, 0.35f, 0.18f, 1.0f},
        .metallic = 0.15f,
        .roughness = 0.22f,
    }));

    const Mesh3d floor_mesh = Mesh3d::box({12.0, 0.2, 12.0}, true)
        .translate({0.0, -1.35, 0.0})
        .withMaterial(floor_mat);
    const Mesh3d orb_mesh = Mesh3d::sphere(0.45, 64)
        .translate({-0.85, -0.80, -0.55})
        .withMaterial(orb_mat);

    std::vector<DrawItem> items;
    items.push_back(DrawItem{.geometry = floor_mesh});
    items.push_back(DrawItem{.geometry = orb_mesh});

    const Point3d full_min{-1.2, -1.2, -1.2};
    const Point3d full_max{1.2, 1.2, 1.2};
    auto add_box_volume = [&](const Point3d bmin, const Point3d bmax, const VolumeKind kind, VolumeMaterialNode mat) -> bool {
        mat.kind = kind;
        const auto mat_id = art.addVolumeMaterial(mat);
        if (mat_id == 0U) return false;
        std::vector<float> uniform(8U, 1.0f);
        const Volume3d vol = Volume3d::grid(2U, 2U, 2U, bmin, bmax, VolumeFieldKind::Fog, std::move(uniform))
                                 .withMaterial(mat_id);
        items.push_back(DrawItem{.geometry = vol});
        return true;
    };

    Volume3d smoke_volume{};
    std::uint32_t smoke_mat_id = 0U;
    if (case_name == "smoke" || case_name == "smoke_back" || case_name == "rayleigh_smoke" || case_name == "emission_smoke") {
        std::vector<float> vdb_density;
        std::vector<float> density = make_smoke_density(vdb_density);
        write_vdb(out_vdb, vdb_density);
        const bool emission_case = (case_name == "emission_smoke");
        const float g = (case_name == "smoke_back") ? -0.4f : 0.35f;
        const float rayleigh = (case_name == "rayleigh_smoke") ? 1.0f : 0.0f;
        smoke_mat_id = art.addVolumeMaterial(make_volume_material(
            VolumeKind::Heterogeneous,
            emission_case ? std::array<float, 3>{0.2f, 0.2f, 0.2f} : std::array<float, 3>{0.82f, 0.87f, 0.94f},
            emission_case ? std::array<float, 3>{0.05f, 0.05f, 0.05f} : std::array<float, 3>{0.18f, 0.19f, 0.21f},
            emission_case ? 1.0f : 3.6f, g, rayleigh,
            emission_case ? std::array<float, 3>{1.0f, 0.45f, 0.12f} : std::array<float, 3>{0.0f, 0.0f, 0.0f},
            emission_case ? 2.0f : 0.0f));
        smoke_volume = Volume3d::grid(128U, 128U, 128U, full_min, full_max, VolumeFieldKind::Fog, std::move(density))
                           .withMaterial(smoke_mat_id);
        items.push_back(DrawItem{.geometry = smoke_volume});
    } else if (case_name == "homogeneous_fog") {
        if (!add_box_volume(full_min, full_max, VolumeKind::Homogeneous,
                            make_volume_material(VolumeKind::Homogeneous, {0.80f, 0.85f, 0.90f}, {0.10f, 0.12f, 0.15f}, 0.8f, 0.4f, 0.0f))) {
            return 1;
        }
    } else if (case_name == "pure_absorption") {
        if (!add_box_volume(full_min, full_max, VolumeKind::Homogeneous,
                            make_volume_material(VolumeKind::Homogeneous, {0.0f, 0.0f, 0.0f}, {0.45f, 0.25f, 0.65f}, 1.0f, 0.0f, 0.0f))) {
            return 1;
        }
    } else if (case_name == "emission") {
        const Point3d emin{-0.6, -0.6, -0.6};
        const Point3d emax{0.6, 0.6, 0.6};
        if (!add_box_volume(emin, emax, VolumeKind::Homogeneous,
                            make_volume_material(VolumeKind::Homogeneous, {0.10f, 0.10f, 0.10f}, {0.05f, 0.05f, 0.05f}, 1.0f, 0.0f, 0.0f,
                                                 {1.0f, 0.45f, 0.12f}, 2.0f))) {
            return 1;
        }
    } else if (case_name == "rayleigh") {
        if (!add_box_volume(full_min, full_max, VolumeKind::Homogeneous,
                            make_volume_material(VolumeKind::Homogeneous, {0.90f, 0.90f, 1.00f}, {0.05f, 0.05f, 0.05f}, 0.7f, 0.0f, 1.0f))) {
            return 1;
        }
    } else if (case_name == "overlap") {
        if (!add_box_volume({-1.2, -1.2, -1.2}, {0.2, 1.2, 1.2}, VolumeKind::Homogeneous,
                            make_volume_material(VolumeKind::Homogeneous, {0.80f, 0.20f, 0.20f}, {0.05f, 0.05f, 0.05f}, 0.5f, 0.0f, 0.0f))) {
            return 1;
        }
        // Inset in y/z so no faces are coplanar with volume A (avoids Cycles'
        // volume-stack intersection dropping a coincident second face).
        if (!add_box_volume({-0.6, -1.05, -1.05}, {1.2, 1.05, 1.05}, VolumeKind::Homogeneous,
                            make_volume_material(VolumeKind::Homogeneous, {0.20f, 0.30f, 0.90f}, {0.05f, 0.05f, 0.05f}, 0.6f, 0.0f, 0.0f))) {
            return 1;
        }
    } else {
        std::cerr << "Unknown volume matrix case: " << case_name << '\n';
        return 2;
    }

    SceneSettings3D scene_settings{};
    scene_settings.environment = SceneEnvironment3D{
        .kind = EnvironmentKind::ConstantColor,
        .zenithColorLinearRgb = {0.03f, 0.04f, 0.06f},
        .environmentIntensityScale = 0.25f,
    };
    scene_settings.lights = {
        SceneLight3D{
            .id = 1U,
            .kind = LightKind::Point,
            .positionMeters = {3.2, 4.2, 2.8},
            .colorLinearRgb = {1.0f, 0.95f, 0.88f},
            .intensityInSelectedUnit = 1800.0f / (4.0f * 3.14159265358979323846f),
            .radiusMeters = 0.35f,
        },
    };
    scene_settings.integrator.bounces.maxVolumeScatterBounces = volume_bounces;
    scene_settings.integrator.acceleration.shaderExecutionReorderingEnabled = enable_ser;

    GraphicsHub hub;
    const GpuImageHandle warm = hub.cmdDraw(DrawRequest{
        .width = width,
        .height = height,
        .art = &art,
        .items = items,
        .camera = {.eyePositionMeters = {0.0, 0.85, 3.85}, .targetPositionMeters = {0.0, -0.25, 0.0}, .upDirection = {0.0, 1.0, 0.0}, .verticalFovDegrees = 40.0},
        .rayTraceSamplesPerPixelOverride = 1U,
        .rayTraceMaxTotalBouncesOverride = max_bounces,
        .rayTraceDenoiseEnabledOverride = !disable_denoise,
        .sceneSettings = scene_settings,
    });
    hub.submitAndReclaim();
    const auto warm_rgba = hub.readbackRgba(warm);
    (void)warm_rgba;

    const auto t0 = std::chrono::steady_clock::now();
    const GpuImageHandle img = hub.cmdDraw(DrawRequest{
        .width = width,
        .height = height,
        .art = &art,
        .items = items,
        .camera = {.eyePositionMeters = {0.0, 0.85, 3.85}, .targetPositionMeters = {0.0, -0.25, 0.0}, .upDirection = {0.0, 1.0, 0.0}, .verticalFovDegrees = 40.0},
        .rayTraceSamplesPerPixelOverride = spp,
        .rayTraceMaxTotalBouncesOverride = max_bounces,
        .rayTraceDenoiseEnabledOverride = !disable_denoise,
        .sceneSettings = scene_settings,
    });
    const auto t_queued = std::chrono::steady_clock::now();
    const auto rgba = hub.readbackRgba(img);
    const auto t_rendered = std::chrono::steady_clock::now();
    GraphicsHub::exportRgbaToPng(width, height, rgba.data(), out_png);
    const double ms = std::chrono::duration<double, std::milli>(t_rendered - t_queued).count();
    const double total_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::cout << "VORTEX_VOLUME_MATRIX case=" << case_name << ' ' << width << 'x' << height << " @ " << spp
              << " spp render=" << ms << " ms total=" << total_ms << " ms -> " << out_png << '\n';
    return 0;
}
