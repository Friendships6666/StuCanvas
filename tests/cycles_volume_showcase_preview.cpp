#include <imgui.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <string_view>
#include <vector>

import stucanvas;

namespace {

inline float hash3(int x, int y, int z) noexcept {
    std::uint32_t n = static_cast<std::uint32_t>(x * 374761393 + y * 668265263 + z * 2147483647);
    n = (n ^ (n >> 13)) * 1274126177U;
    return static_cast<float>((n ^ (n >> 16)) & 0x00FFFFFFU) / 16777215.0f;
}

inline float smoothstepf(float t) noexcept {
    return t * t * (3.0f - 2.0f * t);
}

inline float valueNoise3(float x, float y, float z) noexcept {
    const int ix = static_cast<int>(std::floor(x));
    const int iy = static_cast<int>(std::floor(y));
    const int iz = static_cast<int>(std::floor(z));
    const float fx = smoothstepf(x - static_cast<float>(ix));
    const float fy = smoothstepf(y - static_cast<float>(iy));
    const float fz = smoothstepf(z - static_cast<float>(iz));

    const float c000 = hash3(ix, iy, iz);
    const float c100 = hash3(ix + 1, iy, iz);
    const float c010 = hash3(ix, iy + 1, iz);
    const float c110 = hash3(ix + 1, iy + 1, iz);
    const float c001 = hash3(ix, iy, iz + 1);
    const float c101 = hash3(ix + 1, iy, iz + 1);
    const float c011 = hash3(ix, iy + 1, iz + 1);
    const float c111 = hash3(ix + 1, iy + 1, iz + 1);

    const float x00 = c000 + (c100 - c000) * fx;
    const float x10 = c010 + (c110 - c010) * fx;
    const float x01 = c001 + (c101 - c001) * fx;
    const float x11 = c011 + (c111 - c011) * fx;
    const float y0 = x00 + (x10 - x00) * fy;
    const float y1 = x01 + (x11 - x01) * fy;
    return y0 + (y1 - y0) * fz;
}

inline float fbm3(float x, float y, float z, int octaves = 4) noexcept {
    float sum = 0.0f;
    float amp = 0.5f;
    float freq = 1.0f;
    for (int i = 0; i < octaves; ++i) {
        sum += amp * valueNoise3(x * freq, y * freq, z * freq);
        freq *= 2.03f;
        amp *= 0.5f;
    }
    return sum;
}

struct GeneratedVolume {
    std::uint32_t w{0}, h{0}, d{0};
    std::array<double, 3> bMin{-1.0, -1.0, -1.0};
    std::array<double, 3> bMax{1.0, 1.0, 1.0};
    std::vector<float> density;
    std::vector<float> temperature;
    std::vector<float> flame;
};

// Preset 0: Cumulus Cloud with anvil billow + FBM erosion (Silver Lining / Multiple Scattering)
GeneratedVolume buildCumulusCloud(float phase) {
    GeneratedVolume v{};
    v.w = 144;
    v.h = 104;
    v.d = 144;
    v.bMin = {-1.35, -0.65, -1.35};
    v.bMax = {1.35, 0.95, 1.35};
    const std::size_t n = static_cast<std::size_t>(v.w) * v.h * v.d;
    v.density.assign(n, 0.0f);
    v.temperature.assign(n, 0.0f);
    v.flame.assign(n, 0.0f);

    struct Lobe { float x, y, z, rx, ry, rz; };
    const std::array<Lobe, 6> lobes{{
        {0.0f,  0.02f,  0.0f,  0.65f, 0.42f, 0.58f},
        {-0.42f,-0.08f, 0.18f, 0.48f, 0.32f, 0.45f},
        {0.44f, -0.05f,-0.15f, 0.50f, 0.34f, 0.44f},
        {0.10f,  0.34f, 0.08f, 0.42f, 0.38f, 0.40f},
        {-0.18f, 0.25f,-0.18f, 0.36f, 0.30f, 0.35f},
        {0.05f, -0.22f, 0.02f, 0.85f, 0.20f, 0.72f},
    }};

    for (std::uint32_t z = 0; z < v.d; ++z) {
        const float wz = static_cast<float>(v.bMin[2] + (z + 0.5) / v.d * (v.bMax[2] - v.bMin[2]));
        for (std::uint32_t y = 0; y < v.h; ++y) {
            const float wy = static_cast<float>(v.bMin[1] + (y + 0.5) / v.h * (v.bMax[1] - v.bMin[1]));
            for (std::uint32_t x = 0; x < v.w; ++x) {
                const float wx = static_cast<float>(v.bMin[0] + (x + 0.5) / v.w * (v.bMax[0] - v.bMin[0]));
                float base = 0.0f;
                for (const auto& lb : lobes) {
                    const float dx = (wx - lb.x) / lb.rx;
                    const float dy = (wy - lb.y) / lb.ry;
                    const float dz = (wz - lb.z) / lb.rz;
                    const float r2 = dx * dx + dy * dy + dz * dz;
                    if (r2 < 1.0f) {
                        const float s = 1.0f - r2;
                        base = std::max(base, s * s);
                    }
                }
                if (base <= 0.01f) continue;

                // Flat cumulus base + billowy FBM erosion
                const float flatBase = std::clamp((wy + 0.35f) * 3.5f, 0.0f, 1.0f);
                const float n1 = fbm3(wx * 2.6f + phase * 0.25f, wy * 2.8f, wz * 2.6f, 4);
                const float n2 = fbm3(wx * 6.5f - phase * 0.4f, wy * 6.5f, wz * 6.5f, 3);
                const float d = std::max(0.0f, base * flatBase - 0.30f * (1.0f - n1) - 0.12f * (1.0f - n2));
                const std::size_t idx = (static_cast<std::size_t>(z) * v.h + y) * v.w + x;
                v.density[idx] = std::clamp(std::pow(d, 0.72f) * 2.4f, 0.0f, 1.8f);
            }
        }
    }
    return v;
}

// Preset 1: Cosmic Emission Nebula (Spiral filaments + ionized emission + hot star knots)
GeneratedVolume buildCosmicNebula(float phase) {
    GeneratedVolume v{};
    v.w = 144;
    v.h = 112;
    v.d = 144;
    v.bMin = {-1.25, -0.95, -1.25};
    v.bMax = {1.25, 0.95, 1.25};
    const std::size_t n = static_cast<std::size_t>(v.w) * v.h * v.d;
    v.density.assign(n, 0.0f);
    v.temperature.assign(n, 0.0f);
    v.flame.assign(n, 0.0f);

    for (std::uint32_t z = 0; z < v.d; ++z) {
        const float wz = static_cast<float>(v.bMin[2] + (z + 0.5) / v.d * (v.bMax[2] - v.bMin[2]));
        for (std::uint32_t y = 0; y < v.h; ++y) {
            const float wy = static_cast<float>(v.bMin[1] + (y + 0.5) / v.h * (v.bMax[1] - v.bMin[1]));
            for (std::uint32_t x = 0; x < v.w; ++x) {
                const float wx = static_cast<float>(v.bMin[0] + (x + 0.5) / v.w * (v.bMax[0] - v.bMin[0]));
                const float rXZ = std::sqrt(wx * wx + wz * wz);
                const float r3 = std::sqrt(wx * wx + wy * wy * 1.45f + wz * wz);
                if (r3 > 1.18f) continue;

                const float angle = std::atan2(wz, wx) + rXZ * 3.1f + phase * 0.3f;
                const float sx = std::cos(angle) * rXZ;
                const float sz = std::sin(angle) * rXZ;
                const float warp = fbm3(sx * 2.4f, wy * 2.6f, sz * 2.4f, 4);
                const float fine = fbm3(wx * 5.8f + warp * 1.8f, wy * 5.8f, wz * 5.8f, 3);

                const float arm = 0.5f + 0.5f * std::cos(2.0f * angle + (warp - 0.5f) * 3.2f);
                const float env = std::max(0.0f, 1.0f - r3 / 1.15f);
                const float dust = env * env * (0.35f + 0.65f * arm) * std::max(0.0f, fine - 0.18f);

                // Ionized shock-front emission along spiral ridges + bright core
                const float core = std::exp(-r3 * r3 * 6.5f);
                const float ridge = std::pow(std::clamp(arm * fine * 1.65f, 0.0f, 1.0f), 2.4f) * env;
                const float em = std::clamp(core * 1.15f + ridge * 0.95f, 0.0f, 1.5f);

                const std::size_t idx = (static_cast<std::size_t>(z) * v.h + y) * v.w + x;
                v.density[idx] = std::clamp(dust * 2.6f, 0.0f, 1.5f);
                v.flame[idx] = em;
                v.temperature[idx] = std::clamp(core * 1.2f + ridge * 0.55f, 0.0f, 1.5f);
            }
        }
    }
    return v;
}

// Preset 2: Translucent Jade / Ice Gyroid Crystal (Subsurface Scattering + Glowing Veins)
GeneratedVolume buildGyroidCrystal(float phase) {
    GeneratedVolume v{};
    v.w = 136;
    v.h = 136;
    v.d = 136;
    v.bMin = {-1.0, -1.0, -1.0};
    v.bMax = {1.0, 1.0, 1.0};
    const std::size_t n = static_cast<std::size_t>(v.w) * v.h * v.d;
    v.density.assign(n, 0.0f);
    v.temperature.assign(n, 0.0f);
    v.flame.assign(n, 0.0f);

    const float c = std::cos(phase * 0.25f);
    const float s = std::sin(phase * 0.25f);

    for (std::uint32_t z = 0; z < v.d; ++z) {
        const float wz = static_cast<float>(v.bMin[2] + (z + 0.5) / v.d * (v.bMax[2] - v.bMin[2]));
        for (std::uint32_t y = 0; y < v.h; ++y) {
            const float wy = static_cast<float>(v.bMin[1] + (y + 0.5) / v.h * (v.bMax[1] - v.bMin[1]));
            for (std::uint32_t x = 0; x < v.w; ++x) {
                const float wx = static_cast<float>(v.bMin[0] + (x + 0.5) / v.w * (v.bMax[0] - v.bMin[0]));
                const float rx = wx * c - wz * s;
                const float rz = wx * s + wz * c;

                // Superellipsoid crystal shell carved with a 3D Gyroid lattice
                const float rSphere = std::sqrt(rx * rx + wy * wy + rz * rz);
                if (rSphere > 0.94f) continue;

                const float k = 5.4f;
                const float gyroid = std::sin(rx * k) * std::cos(wy * k) +
                                     std::sin(wy * k) * std::cos(rz * k) +
                                     std::sin(rz * k) * std::cos(rx * k);
                const float shellDist = 0.88f - rSphere;
                const float wall = 0.52f - std::abs(gyroid);
                const float sdf = std::min(shellDist, wall * 0.35f);

                if (sdf <= -0.04f) continue;
                const float alpha = std::clamp((sdf + 0.04f) / 0.08f, 0.0f, 1.0f);
                const float vein = std::exp(-std::pow((std::abs(gyroid) - 0.04f) * 14.0f, 2.0f)) *
                                   std::clamp(shellDist * 4.0f, 0.0f, 1.0f);

                const std::size_t idx = (static_cast<std::size_t>(z) * v.h + y) * v.w + x;
                v.density[idx] = alpha * 1.15f;
                v.flame[idx] = vein * 0.95f;
                v.temperature[idx] = vein * 0.65f;
            }
        }
    }
    return v;
}

} // namespace

int main(int argc, char** argv) {
    using namespace stucanvas::art;
    using namespace stucanvas::geometry;
    using namespace stucanvas::graphics;
    using namespace stucanvas::physics;

    bool smokePreview = false;
    int initialPreset = 0;
    for (int i = 1; i < argc; ++i) {
        if (std::string_view(argv[i]) == "--smoke") {
            smokePreview = true;
        } else if (std::string_view(argv[i]) == "--preset" && i + 1 < argc) {
            initialPreset = std::clamp(std::atoi(argv[++i]), 0, 3);
        }
    }

    GraphicsHubConfig cfg{};
    cfg.enableValidation = false;
    cfg.enableShaderBinaryCache = true;
    cfg.enableWindowPresentation = true;
    GraphicsHub hub(cfg);

    PresentWindowConfig winCfg{};
    winCfg.title = "StuCanvas Cycles Advanced Volumetric Showcase";
    winCfg.width = 1280;
    winCfg.height = 720;
    winCfg.resizable = true;
    winCfg.presentMode = WindowPresentMode::VSync;
    const PresentWindowHandle win = hub.createPresentWindow(winCfg);

    // Preset 3: NVIDIA Flow 2 dual-jet swirling plasma plume
    FluidWorld3D plasmaFluid(FluidWorld3DConfig{
        .cellSizeMeters = 0.015,
        .maxBlocks = 8192,
        .preferGpu = true,
        .buoyancyPerTemp = 4.2,
        .buoyancyPerSmoke = 0.5,
        .coolingRate = 1.6,
        .vorticityStrength = 9.0,
        .ignitionTemp = 0.20,
        .burnPerTemp = 4.8,
        .fuelPerBurn = 1.7,
        .tempPerBurn = 2.6,
        .smokePerBurn = 1.8,
        .combustionEnabled = true,
    });
    const std::uint32_t jetA = plasmaFluid.addSphereEmitter(FluidSphereEmitterDesc{
        .position = {0.16, -0.45, 0.0},
        .radius = 0.10,
        .velocity = {-0.8, 3.2, 1.4},
        .temperature = 1.6,
        .fuel = 1.3,
        .smoke = 0.25,
    });
    const std::uint32_t jetB = plasmaFluid.addSphereEmitter(FluidSphereEmitterDesc{
        .position = {-0.16, -0.45, 0.0},
        .radius = 0.10,
        .velocity = {0.8, 3.2, -1.4},
        .temperature = 1.6,
        .fuel = 1.3,
        .smoke = 0.25,
    });

    auto stepPlasma = [&](int stepIdx) {
        const double t = static_cast<double>(stepIdx) * 0.20;
        const double r = 0.16;
        plasmaFluid.updateSphereEmitter(jetA, FluidSphereEmitterDesc{
            .position = {r * std::cos(t), -0.45, r * std::sin(t)},
            .radius = 0.095,
            .velocity = {-1.5 * std::sin(t), 3.3, 1.5 * std::cos(t)},
            .temperature = 1.65,
            .fuel = 1.3,
            .smoke = 0.25,
        });
        plasmaFluid.updateSphereEmitter(jetB, FluidSphereEmitterDesc{
            .position = {-r * std::cos(t), -0.45, -r * std::sin(t)},
            .radius = 0.095,
            .velocity = {1.5 * std::sin(t), 3.3, -1.5 * std::cos(t)},
            .temperature = 1.65,
            .fuel = 1.3,
            .smoke = 0.25,
        });
        plasmaFluid.step(1.0 / 60.0);
    };
    for (int i = 0; i < 64; ++i) {
        stepPlasma(i);
    }

    GeometryGraph geom;
    const std::uint32_t floorId = geom.createBoxMesh3({.size = Point3d{14.0, 0.2, 14.0}, .centered = true});
    const std::uint32_t volId = geom.createVolumeGrid3({
        .width = 4, .height = 4, .depth = 4,
        .fieldKind = VolumeFieldKind::Fog,
        .density = std::vector<float>(64, 0.0f),
    });
    geom.evaluate();

    struct PresetDefaults {
        const char* label;
        float density;
        float anisotropy;
        float emission;
        float blackbody;
        float tempScale;
        float stepSize;
        std::array<float, 4> scatter;
        std::array<float, 3> absorb;
        std::array<float, 3> emColor;
        std::array<float, 4> clearColor;
        float sunIntensity;
        float skyIntensity;
    };
    const std::array<PresetDefaults, 4> presets{{
        {
            "0: Cumulus Cloud (Silver Lining)",
            9.5f, 0.74f, 0.0f, 0.0f, 1000.0f, 0.012f,
            {0.99f, 0.99f, 1.00f, 1.0f}, {0.002f, 0.003f, 0.005f}, {1.0f, 0.8f, 0.5f},
            {0.08f, 0.15f, 0.28f, 1.0f}, 240000.0f, 45000.0f,
        },
        {
            "1: Cosmic Emission Nebula",
            4.5f, 0.35f, 1.8f, 0.0f, 2200.0f, 0.012f,
            {0.25f, 0.60f, 1.00f, 1.0f}, {0.48f, 0.12f, 0.55f}, {1.0f, 0.28f, 0.65f},
            {0.006f, 0.008f, 0.016f, 1.0f}, 8000.0f, 6000.0f,
        },
        {
            "2: Jade/Ice Gyroid Crystal (SSS)",
            6.5f, 0.55f, 5.2f, 0.0f, 1200.0f, 0.010f,
            {0.18f, 0.88f, 0.72f, 1.0f}, {0.06f, 0.24f, 0.22f}, {0.25f, 0.95f, 1.0f},
            {0.015f, 0.020f, 0.030f, 1.0f}, 45000.0f, 26000.0f,
        },
        {
            "3: Flow 2 Bi-Color Plasma Swirl",
            3.4f, 0.45f, 4.8f, 14.0f, 2600.0f, 0.008f,
            {0.22f, 0.28f, 0.42f, 1.0f}, {0.55f, 0.62f, 0.75f}, {0.20f, 0.65f, 1.0f},
            {0.012f, 0.014f, 0.022f, 1.0f}, 10000.0f, 8000.0f,
        },
    }};

    const std::uint32_t floorMatId = geom.createArt(ArtPayload{makeCyclesPrincipled({
        .baseColor = {0.06f, 0.07f, 0.09f, 1.0f},
        .metallic = 0.25f,
        .roughness = 0.28f,
    })});
    geom.modifyArt(floorId, floorMatId);

    int presetIdx = initialPreset;
    int activePreset = -1;
    bool playing = false;
    int simStep = 64;
    float animPhase = 0.0f;
    int rtSamples = 64;
    float densityScale = presets[static_cast<std::size_t>(presetIdx)].density;
    float anisotropy = presets[static_cast<std::size_t>(presetIdx)].anisotropy;
    float emissionStrength = presets[static_cast<std::size_t>(presetIdx)].emission;
    float blackbodyIntensity = presets[static_cast<std::size_t>(presetIdx)].blackbody;
    float temperatureScaleKelvin = presets[static_cast<std::size_t>(presetIdx)].tempScale;
    float camOrbit = 0.65f;
    float camHeight = 0.55f;
    float camDist = 2.85f;

    auto applyPresetDefaults = [&](int idx) {
        const auto& p = presets[static_cast<std::size_t>(idx)];
        densityScale = p.density;
        anisotropy = p.anisotropy;
        emissionStrength = p.emission;
        blackbodyIntensity = p.blackbody;
        temperatureScaleKelvin = p.tempScale;
        geom.art().clearLights();
        static_cast<void>(geom.createLight(LightNode{
            .kind = LightKind::Directional,
            .direction = {0.65, -0.28, 0.70},
            .color = {1.0f, 0.90f, 0.72f},
            .intensity = p.sunIntensity,
        }));
        static_cast<void>(geom.createLight(LightNode{
            .kind = LightKind::Point,
            .position = {2.5, 3.2, 2.5},
            .color = {0.55f, 0.72f, 1.0f},
            .intensity = p.skyIntensity,
        }));
    };
    applyPresetDefaults(presetIdx);

    int cachedPreset = -1;
    int cachedStep = -1;
    float cachedPhase = -999.0f;
    int cachedSamples = -1;
    float cachedDensity = -1.0f;
    float cachedAniso = -999.0f;
    float cachedEmission = -1.0f;
    float cachedBlackbody = -1.0f;
    float cachedOrbit = -999.0f;
    float cachedHeight = -999.0f;
    float cachedDist = -999.0f;
    std::array<std::uint32_t, 3> gridDims{0, 0, 0};
    GpuImageHandle cachedScene{};

    std::uint32_t winW = winCfg.width;
    std::uint32_t winH = winCfg.height;
    int smokeTicks = 0;

    while (hub.presentWindowAlive(win)) {
        const auto events = hub.pollWindowEvents();
        for (const auto& ev : events) {
            if (ev.window.windowId == win.windowId) {
                if (ev.resized && ev.width > 0 && ev.height > 0) {
                    winW = ev.width;
                    winH = ev.height;
                }
                if (ev.closed) {
                    break;
                }
            }
        }
        if (!hub.presentWindowAlive(win)) break;

        if (presetIdx != activePreset) {
            applyPresetDefaults(presetIdx);
            activePreset = presetIdx;
        }

        if (playing) {
            if (presetIdx == 3) {
                stepPlasma(simStep++);
            } else {
                animPhase += 0.12f;
            }
        }

        const bool dirty =
            !cachedScene ||
            presetIdx != cachedPreset ||
            simStep != cachedStep ||
            std::abs(animPhase - cachedPhase) > 1e-3f ||
            rtSamples != cachedSamples ||
            std::abs(densityScale - cachedDensity) > 1e-3f ||
            std::abs(anisotropy - cachedAniso) > 1e-3f ||
            std::abs(emissionStrength - cachedEmission) > 1e-3f ||
            std::abs(blackbodyIntensity - cachedBlackbody) > 1e-3f ||
            std::abs(camOrbit - cachedOrbit) > 1e-4f ||
            std::abs(camHeight - cachedHeight) > 1e-4f ||
            std::abs(camDist - cachedDist) > 1e-4f;

        if (dirty) {
            const bool volChanged =
                presetIdx != cachedPreset ||
                (presetIdx == 3 && simStep != cachedStep) ||
                (presetIdx != 3 && std::abs(animPhase - cachedPhase) > 1e-3f);

            if (volChanged) {
                if (presetIdx == 3) {
                    const FluidVoxelGrid vox = plasmaFluid.readbackVoxelGrid(180);
                    gridDims = {vox.width, vox.height, vox.depth};
                    geom.modifyVolumeGrid3({
                        .volumeNodeId = volId,
                        .width = std::max(4U, vox.width),
                        .height = std::max(4U, vox.height),
                        .depth = std::max(4U, vox.depth),
                        .boundsMin = {vox.boundsMin[0], vox.boundsMin[1], vox.boundsMin[2]},
                        .boundsMax = {vox.boundsMax[0], vox.boundsMax[1], vox.boundsMax[2]},
                        .fieldKind = VolumeFieldKind::Fog,
                        .density = vox.smoke.empty() ? std::vector<float>(64, 0.0f) : vox.smoke,
                        .temperature = vox.temperature,
                        .flame = vox.burn,
                    });
                } else {
                    GeneratedVolume gv = (presetIdx == 0)
                        ? buildCumulusCloud(animPhase)
                        : (presetIdx == 1)
                            ? buildCosmicNebula(animPhase)
                            : buildGyroidCrystal(animPhase);
                    gridDims = {gv.w, gv.h, gv.d};
                    geom.modifyVolumeGrid3({
                        .volumeNodeId = volId,
                        .width = gv.w,
                        .height = gv.h,
                        .depth = gv.d,
                        .boundsMin = {gv.bMin[0], gv.bMin[1], gv.bMin[2]},
                        .boundsMax = {gv.bMax[0], gv.bMax[1], gv.bMax[2]},
                        .fieldKind = VolumeFieldKind::Fog,
                        .density = std::move(gv.density),
                        .temperature = std::move(gv.temperature),
                        .flame = std::move(gv.flame),
                    });
                }
                geom.evaluate();
            }

            const std::size_t pidx = static_cast<std::size_t>(presetIdx);
            const auto& p = presets[pidx];
            geom.modifyArt(volId, ArtPayload{VolumeMaterialNode{
                .scatteringColor = p.scatter,
                .absorptionColor = p.absorb,
                .densityScale = densityScale,
                .anisotropy = anisotropy,
                .emissionStrength = emissionStrength,
                .emissionColor = p.emColor,
                .blackbodyIntensity = blackbodyIntensity,
                .blackbodyTint = {1.0f, 0.88f, 0.68f},
                .temperatureScaleKelvin = temperatureScaleKelvin,
                .stepSize = p.stepSize,
            }});

            DrawRequest req{};
            req.width = winW;
            req.height = winH;
            req.dag = &geom;
            req.rayTraceSamples = static_cast<std::uint32_t>(rtSamples);
            req.rayTraceMaxBounces = 6;
            req.rayTraceDenoise = true;
            req.clearColor = p.clearColor;
            req.camera.eye = {
                camDist * std::cos(camOrbit),
                camHeight,
                camDist * std::sin(camOrbit),
            };
            req.camera.target = {0.0, 0.25, 0.0};
            req.camera.fovDegrees = 42.0;
            req.items = {
                {
                    .nodeId = floorId,
                    .modelMatrixColMajor = {
                        1.0, 0.0, 0.0, 0.0,
                        0.0, 1.0, 0.0, 0.0,
                        0.0, 0.0, 1.0, 0.0,
                        0.0, -0.85, 0.0, 1.0,
                    },
                },
                {
                    .nodeId = volId,
                    .modelMatrixColMajor = {
                        1.0, 0.0, 0.0, 0.0,
                        0.0, 1.0, 0.0, 0.0,
                        0.0, 0.0, 1.0, 0.0,
                        0.0, 0.25, 0.0, 1.0,
                    },
                },
            };

            cachedScene = hub.cmdDraw(req);
            cachedPreset = presetIdx;
            cachedStep = simStep;
            cachedPhase = animPhase;
            cachedSamples = rtSamples;
            cachedDensity = densityScale;
            cachedAniso = anisotropy;
            cachedEmission = emissionStrength;
            cachedBlackbody = blackbodyIntensity;
            cachedOrbit = camOrbit;
            cachedHeight = camHeight;
            cachedDist = camDist;
        }

        const GpuImageHandle uiOverlay = hub.cmdDraw(DrawRequest{.width = winW, .height = winH, .imguiWindow = win, .imguiCallback = [&]() {
            ImGui::SetNextWindowPos(ImVec2(20.0f, 20.0f), ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowSize(ImVec2(430.0f, 330.0f), ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowBgAlpha(0.84f);
            if (ImGui::Begin("Cycles Advanced Volumetric Showcase")) {
                ImGui::Text("Grid: %ux%ux%u (Cubic OpenVDB + Cycles)", gridDims[0], gridDims[1], gridDims[2]);
                for (int i = 0; i < 4; ++i) {
                    if (ImGui::RadioButton(presets[static_cast<std::size_t>(i)].label, presetIdx == i)) {
                        presetIdx = i;
                    }
                }
                if (ImGui::Button(playing ? "Pause" : "Play")) playing = !playing;
                ImGui::SliderInt("Cycles Samples", &rtSamples, 8, 256);
                ImGui::SliderFloat("Density Scale", &densityScale, 0.5f, 12.0f);
                ImGui::SliderFloat("Anisotropy", &anisotropy, -0.8f, 0.85f);
                ImGui::SliderFloat("Emission", &emissionStrength, 0.0f, 16.0f);
                ImGui::SliderFloat("Blackbody", &blackbodyIntensity, 0.0f, 24.0f);
                ImGui::SliderFloat("Orbit", &camOrbit, -3.14f, 3.14f);
                ImGui::SliderFloat("Height", &camHeight, -0.2f, 2.2f);
                ImGui::SliderFloat("Distance", &camDist, 1.5f, 5.5f);
            }
            ImGui::End();
        }});

        const GpuImageHandle presented = hub.cmdBlendImages(cachedScene, {{.image = uiOverlay}});
        if (smokePreview && smokeTicks == 1) {
            std::filesystem::create_directories("export");
            const std::string outPath = "export/cycles_volume_showcase_" + std::to_string(presetIdx) + ".png";
            hub.exportPng(presented, outPath);
            std::cout << "Exported " << outPath << " (grid=" << gridDims[0] << "x" << gridDims[1] << "x" << gridDims[2] << ")\n";
        }
        hub.cmdPresentImage(win, presented);
        hub.submitAndReclaim();
        if (smokePreview && ++smokeTicks >= 2) {
            break;
        }
    }

    hub.submitAndReclaim();
    return 0;
}
