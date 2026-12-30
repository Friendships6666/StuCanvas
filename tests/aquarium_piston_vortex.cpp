#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <format>
#include <iostream>
#include <string>
#include <vector>

import stucanvas;

namespace {

using namespace stucanvas::modeling;
using namespace stucanvas::art;
using namespace stucanvas::graphics;
using namespace stucanvas::shadow;
using namespace stucanvas::shadow::literals;
using namespace stucanvas::storm;

constexpr std::uint32_t kWidth = 1280U;
constexpr std::uint32_t kHeight = 720U;
constexpr std::uint32_t kFps = 30U;
constexpr std::uint32_t kTotalFrames = 240U; // 8.0 seconds @ 30 fps
constexpr double kPi = 3.14159265358979323846;

// Build a watertight, mirror-smooth 3D water surface Mesh3d from an interpolated OpenFOAM VOF alpha field
// using OpenVDB 13 Volume3d::grid(...).toMesh(...)
Mesh3d buildSmoothWaterMesh(const std::vector<float>& alphaA,
                            const std::vector<float>& alphaB,
                            float blendT,
                            std::uint32_t nx,
                            std::uint32_t ny,
                            std::uint32_t nz,
                            const std::array<double, 3>& dMin,
                            const std::array<double, 3>& dMax,
                            std::uint32_t waterMatId) {
    const std::uint32_t pnx = nx + 2U;
    const std::uint32_t pny = ny + 2U;
    const std::uint32_t pnz = nz + 2U;
    const std::size_t pTotal = static_cast<std::size_t>(pnx) * pny * pnz;
    std::vector<float> cur(pTotal, 0.0F);
    auto pidx = [&](std::uint32_t i, std::uint32_t j, std::uint32_t k) -> std::size_t {
        return (static_cast<std::size_t>(k) * pny + j) * pnx + i;
    };

    for (std::uint32_t k = 0U; k < nz; ++k) {
        for (std::uint32_t j = 0U; j < ny; ++j) {
            for (std::uint32_t i = 0U; i < nx; ++i) {
                const std::size_t sIdx = (static_cast<std::size_t>(k) * ny + j) * nx + i;
                const float a = alphaA[sIdx] * (1.0F - blendT) + alphaB[sIdx] * blendT;
                cur[pidx(i + 1U, j + 1U, k + 1U)] = a;
            }
        }
    }

    // 1 pass of gentle 3D separable smoothing: smooths voxel facets while preserving detached splash droplets!
    std::vector<float> tmp(pTotal, 0.0F);
    for (int pass = 0; pass < 1; ++pass) {
        // X pass
        std::fill(tmp.begin(), tmp.end(), 0.0F);
        for (std::uint32_t k = 1U; k + 1U < pnz; ++k) {
            for (std::uint32_t j = 1U; j + 1U < pny; ++j) {
                for (std::uint32_t i = 1U; i + 1U < pnx; ++i) {
                    const float c = cur[pidx(i, j, k)];
                    const float l = (i == 1U) ? c : cur[pidx(i - 1U, j, k)];
                    const float r = (i + 2U == pnx) ? c : cur[pidx(i + 1U, j, k)];
                    tmp[pidx(i, j, k)] = 0.25F * l + 0.50F * c + 0.25F * r;
                }
            }
        }
        // Y pass
        std::fill(cur.begin(), cur.end(), 0.0F);
        for (std::uint32_t k = 1U; k + 1U < pnz; ++k) {
            for (std::uint32_t j = 1U; j + 1U < pny; ++j) {
                for (std::uint32_t i = 1U; i + 1U < pnx; ++i) {
                    const float c = tmp[pidx(i, j, k)];
                    const float d = (j == 1U) ? c : tmp[pidx(i, j - 1U, k)];
                    const float u = tmp[pidx(i, j + 1U, k)];
                    cur[pidx(i, j, k)] = 0.25F * d + 0.50F * c + 0.25F * u;
                }
            }
        }
        // Z pass
        std::fill(tmp.begin(), tmp.end(), 0.0F);
        for (std::uint32_t k = 1U; k + 1U < pnz; ++k) {
            for (std::uint32_t j = 1U; j + 1U < pny; ++j) {
                for (std::uint32_t i = 1U; i + 1U < pnx; ++i) {
                    const float c = cur[pidx(i, j, k)];
                    const float b = (k == 1U) ? c : cur[pidx(i, j, k - 1U)];
                    const float f = (k + 2U == pnz) ? c : cur[pidx(i, j, k + 1U)];
                    tmp[pidx(i, j, k)] = 0.25F * b + 0.50F * c + 0.25F * f;
                }
            }
        }
        cur.swap(tmp);
    }

    const double dx = (dMax[0] - dMin[0]) / static_cast<double>(nx);
    const double dy = (dMax[1] - dMin[1]) / static_cast<double>(ny);
    const double dz = (dMax[2] - dMin[2]) / static_cast<double>(nz);
    const Point3d padMin{dMin[0] - dx, dMin[1] - dy, dMin[2] - dz};
    const Point3d padMax{dMax[0] + dx, dMax[1] + dy, dMax[2] + dz};

    // Slightly inset water mesh by 2mm from glass walls to guarantee zero glass-water coplanar z-fighting
    const double sx = (dMax[0] - dMin[0] - 0.004) / (dMax[0] - dMin[0]);
    const double sz = (dMax[2] - dMin[2] - 0.004) / (dMax[2] - dMin[2]);

    const Volume3d vol = Volume3d::grid(pnx, pny, pnz, padMin, padMax, VolumeFieldKind::Fog, std::move(cur));
    return vol.toMesh(0.36, 0.0).scale({.x = sx, .y = 1.0, .z = sz}).withMaterial(waterMatId);
}

GpuImageHandle renderShadowHud(GraphicsHub& hub, const Element& root) {
    auto doc = root.toSvgXDocument({.widthPx = static_cast<double>(kWidth),
                                    .heightPx = static_cast<double>(kHeight)});
    doc.width = static_cast<double>(kWidth);
    doc.height = static_cast<double>(kHeight);
    return hub.cmdDraw(DrawRequest{
        .width = kWidth,
        .height = kHeight,
        .items = {{.geometry = SvgX2d(std::move(doc))}},
        .clearColor = {0.0F, 0.0F, 0.0F, 0.0F},
    });
}

Element buildAquariumHud(double simTimeSec,
                         double pistonStrokeMm,
                         double pistonVelMps,
                         double peakFluidSpeedMps,
                         double progress) {
    const auto makeCard = [](const std::string& label, const std::string& val, const Color& col) {
        return Box(
            Column(
                Text(label).fontSize(10_px).fontWeight(FontWeight::Bold).color("#94A3B8"),
                Text(val).fontSize(20_px).fontWeight(FontWeight::Bold).color(col)
            ).gap(2_px)
        )
        .padding(8_px, 14_px)
        .radius(10_px)
        .background("#08101FD0")
        .border(1_px, "#334155");
    };

    const double barPx = std::clamp(progress, 0.0, 1.0) * 1232.0;

    return Box(
        Column(
            Row(
                Column(
                    Row(
                        Box(Text("VORTEX OPTIX 路径追踪").fontSize(11_px).fontWeight(FontWeight::Bold).color("#07111F"))
                            .padding(3_px, 10_px).radius(999_px).background("#38BDF8"),
                        Box(Text("OpenFOAM interFoam 3D VOF + OpenVDB").fontSize(11_px).color("#CBD5E1"))
                            .padding(3_px, 10_px).radius(999_px).background("#0D182ECC").border(1_px, "#334155")
                    ).gap(8_px).align(Align::Center),
                    Text("活塞驱动玻璃鱼缸水流体动力学仿真").fontSize(24_px).fontWeight(FontWeight::Bold).color("#F8FAFC"),
                    Text("底部往复活塞激励真实多相 Navier-Stokes 自由液面 · OpenPBR 折射水体 (IOR=1.333) 与玻璃缸体 (IOR=1.52)")
                        .fontSize(12_px).color("#94A3B8")
                ).gap(4_px),
                Spacer(),
                Box(
                    Column(
                        Text("VOF ADVECTION").fontSize(9_px).fontWeight(FontWeight::Bold).color("#64748B"),
                        InlineMath(R"((partial alpha)/(partial t) + nabla dot (alpha bold(u)) = 0)").fontSize(18_px).color("#F8FAFC")
                    ).gap(4_px).align(Align::End)
                )
                .padding(10_px, 16_px)
                .radius(12_px)
                .background("#08101FD0")
                .border(1_px, "#38BDF8")
            ).align(Align::Start),

            Row(
                makeCard("仿真时间 t", std::format("{:.2f} s", simTimeSec), Color("#38BDF8")),
                makeCard("活塞行程 y(t)", std::format("{:+.1f} mm", pistonStrokeMm), Color("#FBBF24")),
                makeCard("活塞速度 v(t)", std::format("{:+.2f} m/s", pistonVelMps), Color("#F472B6")),
                makeCard("峰值水流速 |U|", std::format("{:.2f} m/s", peakFluidSpeedMps), Color("#4ADE80"))
            ).gap(10_px),

            Spacer(),

            Box(
                Box().width(Length::px(std::max(6.0, barPx))).height(4_px).radius(2_px).background("#38BDF8")
            )
            .width(1232_px).height(4_px).radius(2_px).background("#1E293B")
        ).gap(10_px).padding(20_px, 24_px).fill()
    ).fill();
}

} // namespace

int main() {
    std::filesystem::create_directories("output");
    const std::string outVideo = "output/aquarium_piston_vortex.mp4";
    const std::string cacheDir = defaultPhysicsCacheDir() + "/_aquarium_piston_vortex";
    const PhysicsCachePolicy cachePolicy{
        .enabled = true,
        .cacheDirectory = cacheDir,
        .maxCacheBytes = 512ULL * 1024ULL * 1024ULL,
        .maxAgeDays = 30U,
    };

    // =========================================================================
    // 1. REAL OPENFOAM interFoam 3D MULTIPHASE VOF SIMULATION WITH BOTTOM PISTON
    // =========================================================================
    constexpr double kTankHalfX = 0.55;
    constexpr double kTankHeight = 0.72;
    constexpr double kTankHalfZ = 0.28;
    constexpr double kPistonFreqHz = 1.50;
    constexpr double kPistonVelAmp = 2.65; // m/s energetic vertical stroke for real splashes & detaching plumes
    constexpr double kPistonStrokeAmpM = 0.085; // 85mm half-stroke (170mm peak-to-peak)

    std::cout << "[1/2] Simulating High-Res 3D Aquarium Water in OpenFOAM interFoam (f="
              << kPistonFreqHz << " Hz, v_amp=" << kPistonVelAmp << " m/s)...\n";
    const LiquidTrajectory3D traj = LiquidScene3D{}
        .withDomainBounds({-kTankHalfX, 0.0, -kTankHalfZ}, {kTankHalfX, kTankHeight, kTankHalfZ})
        .withParticleSpacing(0.024) // ~46 x 30 x 23 (~31,740) real 3D OpenFOAM VOF cells!
        .withTimeStep(0.004)
        .withMaterialPreset(LiquidMaterialPreset::Water)
        .addLiquidBox({-kTankHalfX, 0.0, -kTankHalfZ}, {kTankHalfX, 0.34, kTankHalfZ}, 293.15)
        .withVelocityBoundary({
            .face = LiquidBoundaryFace::MinY,
            .velocityMps = {0.0, kPistonVelAmp, 0.0},
            .frequencyHz = kPistonFreqHz,
            .spanMinU = 0.34,
            .spanMaxU = 0.66,
            .alphaWater = 1.0,
        })
        .withCache(cachePolicy)
        .simulate(600U, 4U); // 2.4 seconds of physical fluid time, ~150 snapshots (62.5 Hz)

    if (traj.empty() || traj.frames.front().alphaWaterGrid.empty()) {
        std::cerr << "[ERROR] OpenFOAM interFoam produced empty trajectory.\n";
        return 1;
    }
    std::cout << "  -> Simulated " << traj.frameCount() << " OpenFOAM VOF frames ("
              << traj.frames.front().gridNx << "x" << traj.frames.front().gridNy << "x"
              << traj.frames.front().gridNz << " cells, peak speed="
              << traj.finalFrame().peakSpeedMps() << " m/s, cached=" << traj.fromDiskCache << ")\n";

    // =========================================================================
    // 2. VORTEX OPENPBR MATERIALS & STATIC STUDIO + AQUARIUM + PISTON GEOMETRY
    // =========================================================================
    ArtStore art;

    // Crystal-clear refractive aquarium water (IOR 1.333, luminous aqua transmission)
    const auto waterMat = art.addOpenPbrMaterial({
        .baseColor = {0.86F, 0.97F, 1.0F, 1.0F},
        .baseWeight = 0.01F,
        .specularWeight = 1.0F,
        .roughness = 0.008F,
        .ior = 1.333F,
        .coatWeight = 0.25F,
        .coatRoughness = 0.008F,
        .transmissionWeight = 0.985F,
        .transmissionColor = {0.78F, 0.96F, 1.0F},
        .transmissionDepth = 2.40F,
    });

    // Ultra-clear architectural glass for aquarium panes & cutaway piston cylinder (IOR 1.50)
    const auto glassMat = art.addOpenPbrMaterial({
        .baseColor = {0.96F, 0.99F, 0.99F, 1.0F},
        .baseWeight = 0.01F,
        .specularWeight = 1.0F,
        .roughness = 0.006F,
        .ior = 1.50F,
        .transmissionWeight = 0.975F,
        .transmissionColor = {0.96F, 0.99F, 0.99F},
        .transmissionDepth = 6.0F,
    });

    // Dark anodized aluminum aquarium frame
    const auto frameMat = art.addOpenPbrMaterial({
        .baseColor = {0.09F, 0.11F, 0.14F, 1.0F},
        .metallic = 0.88F,
        .roughness = 0.26F,
    });

    // Machined brass piston crown
    const auto brassMat = art.addOpenPbrMaterial({
        .baseColor = {0.88F, 0.66F, 0.26F, 1.0F},
        .metallic = 0.96F,
        .roughness = 0.18F,
    });

    // Polished chrome piston rod & crank pin
    const auto chromeMat = art.addOpenPbrMaterial({
        .baseColor = {0.92F, 0.94F, 0.96F, 1.0F},
        .metallic = 0.98F,
        .roughness = 0.08F,
    });

    // Black rubber piston O-ring seals
    const auto rubberMat = art.addOpenPbrMaterial({
        .baseColor = {0.04F, 0.04F, 0.05F, 1.0F},
        .roughness = 0.68F,
    });

    // Cast-iron mechanical base & flywheel
    const auto ironMat = art.addOpenPbrMaterial({
        .baseColor = {0.14F, 0.16F, 0.19F, 1.0F},
        .metallic = 0.78F,
        .roughness = 0.36F,
    });

    // Warm river pebbles & dark slate aquarium rocks (visible through refracting water!)
    const auto warmStoneMat = art.addOpenPbrMaterial({
        .baseColor = {0.58F, 0.44F, 0.30F, 1.0F},
        .roughness = 0.55F,
    });
    const auto coralStoneMat = art.addOpenPbrMaterial({
        .baseColor = {0.74F, 0.36F, 0.28F, 1.0F},
        .roughness = 0.62F,
    });
    const auto slateRockMat = art.addOpenPbrMaterial({
        .baseColor = {0.20F, 0.24F, 0.28F, 1.0F},
        .roughness = 0.48F,
    });

    // Clean architectural studio tabletop & soft luminous backdrop cyclorama
    const auto studioFloorMat = art.addOpenPbrMaterial({
        .baseColor = {0.16F, 0.19F, 0.24F, 1.0F},
        .specularWeight = 0.50F,
        .roughness = 0.26F,
    });
    const auto studioWallMat = art.addOpenPbrMaterial({
        .baseColor = {0.26F, 0.34F, 0.44F, 1.0F},
        .roughness = 0.78F,
    });
    const auto backlightPanelMat = art.addOpenPbrMaterial({
        .baseColor = {0.82F, 0.93F, 1.0F, 1.0F},
        .emissionLuminance = 2.6F,
        .emissionColor = {0.74F, 0.90F, 1.0F},
    });

    // Studio area lights (overhead aquarium LED + warm key + cool rim)
    const auto topLedMat = art.addOpenPbrMaterial({
        .baseColor = {0.96F, 0.99F, 1.0F, 1.0F},
        .emissionLuminance = 24.0F,
        .emissionColor = {0.92F, 0.98F, 1.0F},
    });
    const auto warmKeyMat = art.addOpenPbrMaterial({
        .baseColor = {1.0F, 0.94F, 0.84F, 1.0F},
        .emissionLuminance = 15.0F,
        .emissionColor = {1.0F, 0.92F, 0.82F},
    });
    const auto coolRimMat = art.addOpenPbrMaterial({
        .baseColor = {0.76F, 0.90F, 1.0F, 1.0F},
        .emissionLuminance = 12.0F,
        .emissionColor = {0.70F, 0.88F, 1.0F},
    });

    // Build static scene items once (studio, glass aquarium walls, frame, rocks, piston cylinder housing)
    std::vector<DrawItem> staticItems;
    auto pushStatic = [&](Mesh3d m) { staticItems.push_back({.geometry = std::move(m)}); };

    // Studio floor, backdrop, and subtle luminous sky-blue backlight panel behind the aquarium
    pushStatic(Mesh3d::box({.x = 12.0, .y = 0.06, .z = 12.0}, true).translate({.x = 0.0, .y = -0.82, .z = 0.0}).withMaterial(studioFloorMat));
    pushStatic(Mesh3d::box({.x = 12.0, .y = 6.0, .z = 0.08}, true).translate({.x = 0.0, .y = 1.8, .z = -2.2}).withMaterial(studioWallMat));
    pushStatic(Mesh3d::box({.x = 2.6, .y = 1.6, .z = 0.04}, true).translate({.x = 0.0, .y = 0.35, .z = -1.75}).withMaterial(backlightPanelMat));

    // Overhead aquarium LED light bar + key & rim studio softboxes
    pushStatic(Mesh3d::box({.x = 1.08, .y = 0.025, .z = 0.24}, true).translate({.x = 0.0, .y = 1.18, .z = 0.0}).withMaterial(topLedMat));
    pushStatic(Mesh3d::box({.x = 0.04, .y = 1.20, .z = 1.20}, true).translate({.x = 2.4, .y = 0.95, .z = 1.2}).rotate({.y = -28.0}).withMaterial(warmKeyMat));
    pushStatic(Mesh3d::box({.x = 0.04, .y = 1.10, .z = 1.10}, true).translate({.x = -2.4, .y = 0.85, .z = 0.6}).rotate({.y = 25.0}).withMaterial(coolRimMat));

    // Glass aquarium walls (4 panes, 12mm thick, outside the fluid bounds)
    constexpr double kGlassT = 0.012;
    const double gx = kTankHalfX + kGlassT * 0.5;
    const double gz = kTankHalfZ + kGlassT * 0.5;
    const double gh = kTankHeight + 0.04;
    // Front & back glass
    pushStatic(Mesh3d::box({.x = 2.0 * kTankHalfX + 2.0 * kGlassT, .y = gh, .z = kGlassT}, true)
                   .translate({.x = 0.0, .y = gh * 0.5 - 0.01, .z = gz}).withMaterial(glassMat));
    pushStatic(Mesh3d::box({.x = 2.0 * kTankHalfX + 2.0 * kGlassT, .y = gh, .z = kGlassT}, true)
                   .translate({.x = 0.0, .y = gh * 0.5 - 0.01, .z = -gz}).withMaterial(glassMat));
    // Left & right glass
    pushStatic(Mesh3d::box({.x = kGlassT, .y = gh, .z = 2.0 * kTankHalfZ}, true)
                   .translate({.x = -gx, .y = gh * 0.5 - 0.01, .z = 0.0}).withMaterial(glassMat));
    pushStatic(Mesh3d::box({.x = kGlassT, .y = gh, .z = 2.0 * kTankHalfZ}, true)
                   .translate({.x = gx, .y = gh * 0.5 - 0.01, .z = 0.0}).withMaterial(glassMat));

    // Tank floor left & right slate decks (leaving central piston port open for x in [-0.22, +0.22])
    pushStatic(Mesh3d::box({.x = 0.34, .y = 0.03, .z = 2.0 * kTankHalfZ + 0.02}, true)
                   .translate({.x = -0.39, .y = -0.015, .z = 0.0}).withMaterial(frameMat));
    pushStatic(Mesh3d::box({.x = 0.34, .y = 0.03, .z = 2.0 * kTankHalfZ + 0.02}, true)
                   .translate({.x = 0.39, .y = -0.015, .z = 0.0}).withMaterial(frameMat));

    // Corner anodized aluminum posts + top & bottom rim rails
    constexpr double kPost = 0.022;
    for (double sx : {-1.0, 1.0}) {
        for (double sz : {-1.0, 1.0}) {
            pushStatic(Mesh3d::box({.x = kPost, .y = gh + 0.02, .z = kPost}, true)
                           .translate({.x = sx * (kTankHalfX + kGlassT), .y = gh * 0.5 - 0.01, .z = sz * (kTankHalfZ + kGlassT)})
                           .withMaterial(frameMat));
        }
    }
    for (double ry : {-0.022, gh - 0.008}) {
        for (double sz : {-1.0, 1.0}) {
            pushStatic(Mesh3d::box({.x = 2.0 * kTankHalfX + 2.0 * kGlassT + kPost, .y = kPost, .z = kPost}, true)
                           .translate({.x = 0.0, .y = ry, .z = sz * (kTankHalfZ + kGlassT)}).withMaterial(frameMat));
        }
        for (double sx : {-1.0, 1.0}) {
            pushStatic(Mesh3d::box({.x = kPost, .y = kPost, .z = 2.0 * kTankHalfZ + 2.0 * kGlassT + kPost}, true)
                           .translate({.x = sx * (kTankHalfX + kGlassT), .y = ry, .z = 0.0}).withMaterial(frameMat));
        }
    }

    // Two heavy support legs holding the aquarium elevated above the piston drive
    for (double sx : {-0.46, 0.46}) {
        for (double sz : {-0.22, 0.22}) {
            pushStatic(Mesh3d::cylinder(0.026, 0.78, 24, true)
                           .rotate({.x = 90.0})
                           .translate({.x = sx, .y = -0.41, .z = sz})
                           .withMaterial(ironMat));
        }
        pushStatic(Mesh3d::box({.x = 0.14, .y = 0.03, .z = 0.54}, true)
                       .translate({.x = sx, .y = -0.78, .z = 0.0}).withMaterial(ironMat));
    }

    // Submerged aquarium rocks & pebbles on the left/right ledges (showcase real refraction!)
    struct RockSpec { double x, y, z, rx, ry, rz; std::uint32_t mat; };
    const std::vector<RockSpec> rocks = {
        {-0.42, 0.055, -0.10, 0.095, 0.065, 0.085, slateRockMat},
        {-0.33, 0.038,  0.11, 0.070, 0.045, 0.065, warmStoneMat},
        {-0.46, 0.030,  0.14, 0.055, 0.035, 0.050, coralStoneMat},
        {-0.29, 0.025, -0.15, 0.045, 0.030, 0.045, warmStoneMat},
        { 0.41, 0.060,  0.08, 0.090, 0.070, 0.080, slateRockMat},
        { 0.34, 0.036, -0.12, 0.065, 0.042, 0.060, coralStoneMat},
        { 0.46, 0.030, -0.14, 0.052, 0.034, 0.048, warmStoneMat},
        { 0.30, 0.024,  0.16, 0.048, 0.028, 0.044, warmStoneMat},
    };
    for (const auto& r : rocks) {
        pushStatic(Mesh3d::sphere(1.0, 20)
                       .scale({.x = r.rx, .y = r.ry, .z = r.rz})
                       .translate({.x = r.x, .y = r.y, .z = r.z})
                       .withMaterial(r.mat));
    }

    // Cutaway glass hydraulic cylinder sleeve underneath the center of the tank (y in [-0.46, -0.02])
    // Back + side walls of rectangular piston chamber so the brass piston is 100% visible!
    constexpr double kCylHalfX = 0.22;
    constexpr double kCylHalfZ = 0.22;
    constexpr double kCylH = 0.44;
    pushStatic(Mesh3d::box({.x = 2.0 * kCylHalfX, .y = kCylH, .z = 0.010}, true)
                   .translate({.x = 0.0, .y = -0.02 - kCylH * 0.5, .z = kCylHalfZ}).withMaterial(glassMat));
    pushStatic(Mesh3d::box({.x = 2.0 * kCylHalfX, .y = kCylH, .z = 0.010}, true)
                   .translate({.x = 0.0, .y = -0.02 - kCylH * 0.5, .z = -kCylHalfZ}).withMaterial(glassMat));
    pushStatic(Mesh3d::box({.x = 0.010, .y = kCylH, .z = 2.0 * kCylHalfZ}, true)
                   .translate({.x = -kCylHalfX, .y = -0.02 - kCylH * 0.5, .z = 0.0}).withMaterial(glassMat));
    pushStatic(Mesh3d::box({.x = 0.010, .y = kCylH, .z = 2.0 * kCylHalfZ}, true)
                   .translate({.x = kCylHalfX, .y = -0.02 - kCylH * 0.5, .z = 0.0}).withMaterial(glassMat));
    // Lower flange collar & drive pedestal
    pushStatic(Mesh3d::box({.x = 0.50, .y = 0.028, .z = 0.50}, true)
                   .translate({.x = 0.0, .y = -0.47, .z = 0.0}).withMaterial(ironMat));
    pushStatic(Mesh3d::box({.x = 0.44, .y = 0.04, .z = 0.44}, true)
                   .translate({.x = 0.0, .y = -0.77, .z = 0.0}).withMaterial(ironMat));

    // =========================================================================
    // 3. RENDER 1280x720 @ 30fps MP4 VIA VORTEX OPTIX PATH TRACING + SHADOW HUD
    // =========================================================================
    std::cout << "[2/2] Rendering " << kTotalFrames << " frames via Vortex OptiX Path Tracer -> " << outVideo << "\n";
    GraphicsHub hub({.enableValidation = false, .msaaSamples = 4});
    const VideoEncoder encoder = hub.createVideoEncoder(VideoEncodeConfig{
        .outputPath = outVideo,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 14'000'000,
        .gopSize = kFps,
        .codec = VideoCodecKind::H264,
        .enableAudio = false,
    });

    const std::size_t nFoamFrames = traj.frameCount();
    const double totalSimTime = traj.finalFrame().timeSeconds;

    for (std::uint32_t frame = 0U; frame < kTotalFrames; ++frame) {
        const double u = static_cast<double>(frame) / static_cast<double>(kTotalFrames - 1U);
        const double fPos = u * static_cast<double>(nFoamFrames > 1U ? (nFoamFrames - 1U) : 0U);
        const std::size_t i0 = std::min<std::size_t>(static_cast<std::size_t>(fPos), nFoamFrames - 1U);
        const std::size_t i1 = std::min<std::size_t>(i0 + 1U, nFoamFrames - 1U);
        const float blendT = static_cast<float>(fPos - static_cast<double>(i0));

        const auto& fr0 = traj.frames[i0];
        const auto& fr1 = traj.frames[i1];
        const double simT = fr0.timeSeconds * (1.0 - blendT) + fr1.timeSeconds * blendT;
        const double phase = 2.0 * kPi * kPistonFreqHz * simT;
        // OpenFOAM piston velocity: v(t) = +v_amp * sin(2*pi*f*t) -> displacement y(t) = y0 - A * cos(2*pi*f*t)
        const double pistonVel = kPistonVelAmp * std::sin(phase);
        const double pistonDispM = -kPistonStrokeAmpM * std::cos(phase);
        const double pistonCenterY = -0.14 + pistonDispM; // strokes between -0.215m and -0.065m

        // Build smooth refractive 3D water mesh from OpenFOAM VOF grid via OpenVDB
        Mesh3d waterMesh = buildSmoothWaterMesh(
            fr0.alphaWaterGrid, fr1.alphaWaterGrid, blendT,
            fr0.gridNx, fr0.gridNy, fr0.gridNz,
            fr0.domainMinMeters, fr0.domainMaxMeters, waterMat);

        std::vector<DrawItem> frameItems = staticItems;
        frameItems.push_back({.geometry = std::move(waterMesh)});

        // Reciprocating brass piston head + twin rubber O-ring seals + chrome rod + eccentric crank drive
        const double pW = 2.0 * kCylHalfX - 0.024;
        const double pD = 2.0 * kCylHalfZ - 0.024;
        frameItems.push_back({.geometry = Mesh3d::box({.x = pW, .y = 0.095, .z = pD}, true)
                                  .translate({.x = 0.0, .y = pistonCenterY, .z = 0.0}).withMaterial(brassMat)});
        // Twin black O-ring seal bands around the brass piston head
        for (double dy : {-0.025, 0.025}) {
            frameItems.push_back({.geometry = Mesh3d::box({.x = pW + 0.006, .y = 0.012, .z = pD + 0.006}, true)
                                      .translate({.x = 0.0, .y = pistonCenterY + dy, .z = 0.0}).withMaterial(rubberMat)});
        }
        // Chrome pushrod from piston bottom down to crank pin
        const double crankCenterY = -0.64;
        const double crankX = kPistonStrokeAmpM * std::sin(phase);
        const double crankY = crankCenterY - kPistonStrokeAmpM * std::cos(phase);
        frameItems.push_back({.geometry = Mesh3d::beam({.x = 0.0, .y = pistonCenterY - 0.045, .z = 0.0},
                                                       {.x = 0.0, .y = -0.46, .z = 0.0},
                                                       0.026, 24).withMaterial(chromeMat)});
        // Connecting rod from crosshead (-0.46) to rotating eccentric crank pin
        frameItems.push_back({.geometry = Mesh3d::beam({.x = 0.0, .y = pistonCenterY - 0.32, .z = 0.0},
                                                       {.x = crankX, .y = crankY, .z = 0.0},
                                                       0.020, 20).withMaterial(chromeMat)});
        // Rotating flywheel & brass crank pin
        frameItems.push_back({.geometry = Mesh3d::cylinder(0.125, 0.045, 36, true)
                                  .translate({.x = 0.0, .y = crankCenterY, .z = -0.055}).withMaterial(ironMat)});
        frameItems.push_back({.geometry = Mesh3d::cylinder(0.022, 0.08, 20, true)
                                  .translate({.x = crankX, .y = crankY, .z = -0.015}).withMaterial(brassMat)});

        // Gentle orbital hero camera showcasing both the refractive water & reciprocating piston underneath
        const double az = -0.26 + 0.52 * std::sin(u * kPi);
        const double el = 0.14 + 0.05 * std::cos(u * 2.0 * kPi);
        const double dist = 2.48;
        DrawRequest req{
            .width = kWidth,
            .height = kHeight,
            .art = &art,
            .items = std::move(frameItems),
            .camera = {
                .eyePositionMeters = {dist * std::sin(az) * std::cos(el),
                                      -0.02 + dist * std::sin(el),
                                      dist * std::cos(az) * std::cos(el)},
                .targetPositionMeters = {0.0, -0.04, 0.0},
                .upDirection = {0.0, 1.0, 0.0},
                .verticalFovDegrees = 36.0,
            },
            .rayTraceSamplesPerPixelOverride = 24U,
            .rayTraceMaxTotalBouncesOverride = 16U,
            .rayTraceDenoiseEnabledOverride = true,
        };
        req.sceneSettings.environment.environmentIntensityScale = 0.55F;
        req.sceneSettings.integrator.bounces.maxTotalBounces = 16U;
        req.sceneSettings.integrator.bounces.maxTransmissionBounces = 14U;
        req.sceneSettings.integrator.bounces.maxGlossyBounces = 10U;
        req.sceneSettings.integrator.bounces.maxTransparentBounces = 14U;
        req.sceneSettings.integrator.sampling.russianRouletteStartBounce = 8U;

        const GpuImageHandle vortexImg = hub.cmdDraw(req);
        const double peakSpd = fr0.peakSpeedMps() * (1.0 - blendT) + fr1.peakSpeedMps() * blendT;
        const GpuImageHandle hudImg = renderShadowHud(
            hub, buildAquariumHud(simT, pistonDispM * 1000.0, pistonVel, peakSpd, simT / std::max(1e-6, totalSimTime)));
        const GpuImageHandle finalFrame = hub.cmdBlendImages(
            vortexImg,
            {BlendLayer{.image = hudImg, .destTopLeftX = 0.0F, .destTopLeftY = 0.0F, .opacity = 1.0F}},
            kWidth,
            kHeight);

        if (frame == 20U) hub.exportPng(finalFrame, "output/aquarium_vortex_f020.png");
        if (frame == 100U) hub.exportPng(finalFrame, "output/aquarium_vortex_f100.png");
        if (frame == 180U) hub.exportPng(finalFrame, "output/aquarium_vortex_f180.png");

        hub.cmdEncodeVideoFrame(encoder, finalFrame, static_cast<std::int64_t>(frame));
        hub.submitAndReclaim();

        if ((frame + 1U) % 30U == 0U) {
            std::cout << "  Rendered " << (frame + 1U) << " / " << kTotalFrames << " Vortex frames...\n";
        }
    }

    std::cout << "[DONE] Vortex Aquarium Piston Fluid video exported to: " << outVideo << "\n";
    return 0;
}
