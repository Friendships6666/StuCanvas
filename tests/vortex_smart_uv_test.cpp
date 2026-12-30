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

using namespace stucanvas::art;
using namespace stucanvas::modeling;
using namespace stucanvas::graphics;

namespace {

void require(bool cond, const std::string& msg) {
    if (!cond) throw std::runtime_error("Smart UV Verification FAILED: " + msg);
}

struct UvQualityStats {
    std::size_t vertexCount{0};
    std::size_t triangleCount{0};
    double volume{0.0};
    double surfaceArea{0.0};
    double totalUvArea{0.0};
    double nonDegenerateRatio{0.0};
    double medianStretchRatio{1.0};
};

UvQualityStats validateSmartUv(const Mesh3d& mesh, const char* label) {
    const auto& pos = mesh.positions();
    const auto& idx = mesh.indices();
    const auto& uvs = mesh.uvs();
    const std::size_t vCount = mesh.vertexCount();
    const std::size_t tCount = mesh.triangleCount();
    require(vCount > 0 && tCount > 0, std::string(label) + ": empty mesh");
    require(uvs.size() == vCount * 2U, std::string(label) + ": UV count mismatch");

    UvQualityStats st{};
    st.vertexCount = vCount;
    st.triangleCount = tCount;
    st.volume = mesh.volume();
    st.surfaceArea = mesh.surfaceArea();
    require(std::isfinite(st.volume) && st.volume > 0.05, std::string(label) + ": invalid closed volume");
    require(std::isfinite(st.surfaceArea) && st.surfaceArea > 0.1, std::string(label) + ": invalid surface area");

    for (std::size_t i = 0; i < vCount; ++i) {
        const double u = static_cast<double>(uvs[i * 2U + 0U]);
        const double v = static_cast<double>(uvs[i * 2U + 1U]);
        require(std::isfinite(u) && std::isfinite(v), std::string(label) + ": non-finite UV");
        require(u >= -1e-4 && u <= 1.0 + 1e-4 && v >= -1e-4 && v <= 1.0 + 1e-4,
                std::string(label) + ": UV out of [0,1]^2 bounds");
    }

    std::size_t nonDegenerate = 0;
    std::vector<double> areaRatios;
    areaRatios.reserve(tCount);
    for (std::size_t t = 0; t < tCount; ++t) {
        const std::uint32_t i0 = idx[t * 3U + 0U];
        const std::uint32_t i1 = idx[t * 3U + 1U];
        const std::uint32_t i2 = idx[t * 3U + 2U];

        const double u0 = uvs[i0 * 2U], v0 = uvs[i0 * 2U + 1U];
        const double u1 = uvs[i1 * 2U], v1 = uvs[i1 * 2U + 1U];
        const double u2 = uvs[i2 * 2U], v2 = uvs[i2 * 2U + 1U];
        const double uvArea = 0.5 * std::abs((u1 - u0) * (v2 - v0) - (u2 - u0) * (v1 - v0));
        require(std::isfinite(uvArea), std::string(label) + ": non-finite UV triangle area");
        st.totalUvArea += uvArea;
        if (uvArea > 1e-10) {
            ++nonDegenerate;
            // Compute 3D triangle area to verify uniform texel density
            const double x0 = pos[i0 * 3U], y0 = pos[i0 * 3U + 1U], z0 = pos[i0 * 3U + 2U];
            const double e1x = pos[i1 * 3U] - x0, e1y = pos[i1 * 3U + 1U] - y0, e1z = pos[i1 * 3U + 2U] - z0;
            const double e2x = pos[i2 * 3U] - x0, e2y = pos[i2 * 3U + 1U] - y0, e2z = pos[i2 * 3U + 2U] - z0;
            const double cx = e1y * e2z - e1z * e2y;
            const double cy = e1z * e2x - e1x * e2z;
            const double cz = e1x * e2y - e1y * e2x;
            const double area3d = 0.5 * std::sqrt(cx * cx + cy * cy + cz * cz);
            if (area3d > 1e-10) {
                areaRatios.push_back(uvArea / area3d);
            }
        }
    }
    st.nonDegenerateRatio = static_cast<double>(nonDegenerate) / static_cast<double>(tCount);
    require(st.totalUvArea > 0.08 && st.totalUvArea < 1.05, std::string(label) + ": UV area out of range");
    require(st.nonDegenerateRatio > 0.99, std::string(label) + ": too many degenerate UV triangles");

    if (!areaRatios.empty()) {
        std::sort(areaRatios.begin(), areaRatios.end());
        const double p25 = areaRatios[areaRatios.size() / 4U];
        const double p75 = areaRatios[(areaRatios.size() * 3U) / 4U];
        st.medianStretchRatio = (p25 > 1e-12) ? (p75 / p25) : 1.0;
        require(st.medianStretchRatio < 3.5, std::string(label) + ": excessive texel density distortion");
    }

    std::cout << "  [UV PASS] " << label
              << " | verts=" << st.vertexCount
              << " tris=" << st.triangleCount
              << " vol=" << st.volume
              << " uvArea=" << st.totalUvArea
              << " validTris=" << (st.nonDegenerateRatio * 100.0) << "%"
              << " IQR_density=" << st.medianStretchRatio << "x\n";
    return st;
}

std::array<float, 3> hsvToRgb(float h, float s, float v) {
    const float c = v * s;
    const float hp = std::fmod(h * 6.0f, 6.0f);
    const float x = c * (1.0f - std::abs(std::fmod(hp, 2.0f) - 1.0f));
    float r = 0, g = 0, b = 0;
    if (hp < 1.0f) { r = c; g = x; }
    else if (hp < 2.0f) { r = x; g = c; }
    else if (hp < 3.0f) { g = c; b = x; }
    else if (hp < 4.0f) { g = x; b = c; }
    else if (hp < 5.0f) { r = x; b = c; }
    else { r = c; b = x; }
    const float m = v - c;
    return {r + m, g + m, b + m};
}

// High-contrast Blender-style UV Color Grid texture (2048x2048 RGBA8)
std::uint32_t createUvCheckerTexture(ArtStore& art, std::uint32_t size = 2048U) {
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(size) * size * 4U, 255U);
    constexpr int kMacroTiles = 16;
    constexpr int kSubTiles = 4;

    for (std::uint32_t y = 0; y < size; ++y) {
        const float v = (static_cast<float>(y) + 0.5f) / static_cast<float>(size);
        const float vm = v * static_cast<float>(kMacroTiles);
        const int ty = std::min(kMacroTiles - 1, static_cast<int>(vm));
        const float ly = vm - static_cast<float>(ty);
        const int sy = std::min(kSubTiles - 1, static_cast<int>(ly * static_cast<float>(kSubTiles)));
        const float sly = ly * static_cast<float>(kSubTiles) - static_cast<float>(sy);

        for (std::uint32_t x = 0; x < size; ++x) {
            const float u = (static_cast<float>(x) + 0.5f) / static_cast<float>(size);
            const float um = u * static_cast<float>(kMacroTiles);
            const int tx = std::min(kMacroTiles - 1, static_cast<int>(um));
            const float lx = um - static_cast<float>(tx);
            const int sx = std::min(kSubTiles - 1, static_cast<int>(lx * static_cast<float>(kSubTiles)));
            const float slx = lx * static_cast<float>(kSubTiles) - static_cast<float>(sx);

            const float hue = std::fmod((static_cast<float>(tx) * 0.6180339f +
                                         static_cast<float>(ty) * 0.3819660f), 1.0f);
            const bool isDarkSub = ((sx + sy) % 2) == 1;
            const bool isMacroAlt = ((tx + ty) % 2) == 1;
            const float sat = isDarkSub ? 0.56f : 0.20f;
            const float val = isDarkSub ? (isMacroAlt ? 0.62f : 0.76f)
                                        : (isMacroAlt ? 0.92f : 0.98f);
            auto rgb = hsvToRgb(hue, sat, val);

            const bool macroBorder = (lx < 0.032f || lx > 0.968f || ly < 0.032f || ly > 0.968f);
            const bool subBorder = (slx < 0.035f || slx > 0.965f || sly < 0.035f || sly > 0.965f);
            const bool crossH = (std::abs(ly - 0.5f) < 0.022f && std::abs(lx - 0.5f) < 0.15f);
            const bool crossV = (std::abs(lx - 0.5f) < 0.022f && std::abs(ly - 0.5f) < 0.15f);
            const float dxDot = lx - 0.80f;
            const float dyDot = ly - 0.80f;
            const bool orientDot = (dxDot * dxDot + dyDot * dyDot) < (0.052f * 0.052f);

            if (macroBorder) {
                rgb = {0.06f, 0.07f, 0.09f};
            } else if (crossH || crossV) {
                rgb = {0.98f, 0.98f, 0.98f};
            } else if (orientDot) {
                rgb = {0.09f, 0.09f, 0.11f};
            } else if (subBorder) {
                rgb[0] *= 0.82f;
                rgb[1] *= 0.82f;
                rgb[2] *= 0.82f;
            }

            const std::size_t idx = (static_cast<std::size_t>(y) * size + x) * 4U;
            rgba[idx + 0U] = static_cast<std::uint8_t>(std::clamp(rgb[0] * 255.0f, 0.0f, 255.0f));
            rgba[idx + 1U] = static_cast<std::uint8_t>(std::clamp(rgb[1] * 255.0f, 0.0f, 255.0f));
            rgba[idx + 2U] = static_cast<std::uint8_t>(std::clamp(rgb[2] * 255.0f, 0.0f, 255.0f));
            rgba[idx + 3U] = 255U;
        }
    }

    return art.addTextureRgba8({
        .width = size,
        .height = size,
        .rgba = std::move(rgba),
        .srgb = true,
        .wrapU = TextureWrap::Repeat,
        .wrapV = TextureWrap::Repeat,
        .minFilter = TextureFilter::Linear,
        .magFilter = TextureFilter::Linear,
    });
}

Mesh3d placeOnFloor(Mesh3d mesh, double targetX, double targetZ) {
    const auto b = mesh.bounds();
    const auto c = b.center();
    return std::move(mesh).translate({targetX - c.x, -b.minimum.y, targetZ - c.z});
}

} // namespace

int main(int argc, char** argv) {
    const std::string outputPath = (argc > 1)
        ? std::string(argv[1])
        : std::string("/home/friendships666/StuCanvas-Reborn/output/vortex_smart_uv_showcase.png");
    const std::string closeupPath = "/home/friendships666/StuCanvas-Reborn/output/vortex_smart_uv_closeup.png";
    const std::uint32_t width = (argc > 2) ? static_cast<std::uint32_t>(std::stoul(argv[2])) : 1920U;
    const std::uint32_t height = (argc > 3) ? static_cast<std::uint32_t>(std::stoul(argv[3])) : 1080U;
    const std::uint32_t samples = (argc > 4) ? static_cast<std::uint32_t>(std::stoul(argv[4])) : 128U;

    std::filesystem::create_directories(std::filesystem::path(outputPath).parent_path());
    std::cout << "=== StuCanvas Smart UV Real Test + Vortex Path-Traced Render ===\n";

    // -------------------------------------------------------------------------
    // 1. Upright Sculpted Organic Torus (Genus-1 -> sculpt -> remesh -> relax -> autoUv)
    // -------------------------------------------------------------------------
    Mesh3d sculptedTorus = Mesh3d::torus(0.48, 0.20, 44)
        .rotate({14.0, 26.0, 0.0})
        .sculptDab({0.42, 0.22, 0.14},
                   {.kind = SculptBrushKind::Clay, .radius = 0.28, .strength = 0.10, .falloff = SculptFalloff::Smooth})
        .sculptDab({-0.40, 0.26, 0.12},
                   {.kind = SculptBrushKind::Inflate, .radius = 0.26, .strength = 0.08, .falloff = SculptFalloff::Smooth})
        .remeshRegion([](const MeshFaceSample& f) { return f.center.y > -0.15; }, 0.072, 2, true)
        .relaxRegion([](const MeshVertexSample& v) { return v.position.y > -0.15; }, 3, true)
        .orientOutward()
        .autoUv(66.0, 0.02);
    validateSmartUv(sculptedTorus, "1. Sculpted Upright Torus (autoUv)");
    sculptedTorus = placeOnFloor(std::move(sculptedTorus), -2.20, 0.05);

    // -------------------------------------------------------------------------
    // 2. Boolean CSG Mechanical Part (Manifold CSG -> autoUv)
    // -------------------------------------------------------------------------
    const Mesh3d holeX = Mesh3d::cylinder(0.25, 1.35, 36).rotate({0.0, 0.0, 90.0});
    const Mesh3d holeZ = Mesh3d::cylinder(0.25, 1.35, 36).rotate({90.0, 0.0, 0.0});
    const Mesh3d topPocket = Mesh3d::sphere(0.32, 24).translate({0.0, 0.56, 0.0});
    Mesh3d csgPart = Mesh3d::box({0.94, 0.94, 0.94})
        .subtract(holeX, MeshBooleanMode::FastManifold)
        .subtract(holeZ, MeshBooleanMode::FastManifold)
        .subtract(topPocket, MeshBooleanMode::FastManifold)
        .rotate({0.0, 32.0, 0.0})
        .orientOutward()
        .autoUv(55.0, 0.025);
    validateSmartUv(csgPart, "2. Boolean CSG Part (autoUv)");
    csgPart = placeOnFloor(std::move(csgPart), -0.70, 0.10);

    // -------------------------------------------------------------------------
    // 3. CGAL Poisson Point-Cloud Reconstructed Organic Form (fromPoisson -> simplify -> autoUv)
    // -------------------------------------------------------------------------
    std::vector<Point3d> harmonicPts;
    constexpr int kN = 1800;
    harmonicPts.reserve(kN);
    constexpr double kGolden = 2.39996322972865332;
    for (int i = 0; i < kN; ++i) {
        const double z = 1.0 - 2.0 * (static_cast<double>(i) + 0.5) / static_cast<double>(kN);
        const double rxy = std::sqrt(std::max(0.0, 1.0 - z * z));
        const double phi = kGolden * static_cast<double>(i);
        const double x = rxy * std::cos(phi);
        const double y = rxy * std::sin(phi);
        const double theta = std::acos(std::clamp(z, -1.0, 1.0));
        const double rad = 0.48 + 0.085 * std::sin(3.0 * theta) * std::cos(3.0 * phi)
                         + 0.045 * std::cos(2.0 * theta);
        harmonicPts.push_back({rad * x, rad * y, rad * z});
    }
    const PointCloud3d organicCloud = PointCloud3d::fromPoints(harmonicPts).estimateNormals(18);
    Mesh3d poissonMesh = Mesh3d::fromPoisson(organicCloud, 20.0, 0.08, 0.08)
        .simplify(0.03)
        .smooth(4)
        .orientOutward()
        .autoUv(66.0, 0.02);
    validateSmartUv(poissonMesh, "3. Poisson Reconstructed Blob (autoUv)");
    poissonMesh = placeOnFloor(std::move(poissonMesh), 0.78, 0.10);

    // -------------------------------------------------------------------------
    // 4. Upright Twisted & Tapered Column (CGAL ARAP UV parameterization)
    // -------------------------------------------------------------------------
    const Line3d yAxis{{0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}};
    Mesh3d twistedColumn = Mesh3d::cylinder(0.36, 1.15, 36)
        .rotate({90.0, 0.0, 0.0})
        .remesh(0.072, 2)
        .twist(yAxis, 125.0)
        .taper(yAxis, 0.25)
        .orientOutward()
        .parameterizeUv(UvParameterizationMethod::Arap, 60.0, 0.02);
    validateSmartUv(twistedColumn, "4. Upright Twisted Column (CGAL ARAP UV)");
    twistedColumn = placeOnFloor(std::move(twistedColumn), 2.15, 0.05);

    // Studio floor plinth
    const Mesh3d floorMesh = Mesh3d::box({24.0, 0.20, 20.0}).translate({0.0, -0.10, 0.0});

    // -------------------------------------------------------------------------
    // 5. Materials & Bright Studio 3-Point Lighting in Vortex
    // -------------------------------------------------------------------------
    ArtStore art;
    const std::uint32_t uvTexId = createUvCheckerTexture(art, 2048U);

    const std::uint32_t uvMatId = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {1.0f, 1.0f, 1.0f, 1.0f},
        .metallic = 0.0f,
        .roughness = 0.30f,
        .ior = 1.48f,
        .baseColorMapId = uvTexId,
    }));

    const std::uint32_t floorMatId = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.20f, 0.22f, 0.26f, 1.0f},
        .metallic = 0.04f,
        .roughness = 0.38f,
        .ior = 1.45f,
    }));

    SceneSettings3D sceneSettings{};
    sceneSettings.environment = SceneEnvironment3D{
        .kind = EnvironmentKind::ConstantColor,
        .zenithColorLinearRgb = {0.16f, 0.19f, 0.24f},
        .horizonColorLinearRgb = {0.12f, 0.14f, 0.18f},
        .groundColorLinearRgb = {0.06f, 0.07f, 0.09f},
        .environmentIntensityScale = 0.85f,
    };
    sceneSettings.lights = {
        SceneLight3D{
            .id = 1U,
            .kind = LightKind::Area,
            .positionMeters = {-3.5, 4.5, 4.2},
            .travelDirection = {0.55, -0.68, -0.48},
            .colorLinearRgb = {1.0f, 0.96f, 0.90f},
            .intensityInSelectedUnit = 62.0,
            .areaSizeXyMeters = {3.6f, 2.6f},
            .castShadows = true,
            .visibleToCamera = false,
        },
        SceneLight3D{
            .id = 2U,
            .kind = LightKind::Area,
            .positionMeters = {4.5, 3.0, 3.4},
            .travelDirection = {-0.72, -0.45, -0.52},
            .colorLinearRgb = {0.82f, 0.90f, 1.0f},
            .intensityInSelectedUnit = 34.0,
            .areaSizeXyMeters = {4.0f, 2.6f},
            .castShadows = true,
            .visibleToCamera = false,
        },
        SceneLight3D{
            .id = 3U,
            .kind = LightKind::Area,
            .positionMeters = {0.0, 3.4, -4.2},
            .travelDirection = {0.0, -0.55, 0.84},
            .colorLinearRgb = {0.95f, 0.98f, 1.0f},
            .intensityInSelectedUnit = 36.0,
            .areaSizeXyMeters = {6.5f, 2.0f},
            .castShadows = false,
            .visibleToCamera = false,
        },
    };

    const std::vector<DrawItem> sceneItems = {
        {.geometry = floorMesh, .overrideMaterialId = floorMatId},
        {.geometry = sculptedTorus, .overrideMaterialId = uvMatId},
        {.geometry = csgPart, .overrideMaterialId = uvMatId},
        {.geometry = poissonMesh, .overrideMaterialId = uvMatId},
        {.geometry = twistedColumn, .overrideMaterialId = uvMatId},
    };

    GraphicsHub hub;

    // Wide showcase shot (all 4 hero models)
    const GpuImageHandle wideImg = hub.cmdDraw(DrawRequest{
        .width = width,
        .height = height,
        .art = &art,
        .items = sceneItems,
        .camera = {
            .eyePositionMeters = {0.0, 1.65, 5.05},
            .targetPositionMeters = {0.0, 0.56, 0.05},
            .upDirection = {0.0, 1.0, 0.0},
            .verticalFovDegrees = 35.0,
            .exposureOffsetEv = 0.65f,
        },
        .rayTraceSamplesPerPixelOverride = samples,
        .rayTraceMaxTotalBouncesOverride = 8,
        .rayTraceDenoiseEnabledOverride = true,
        .sceneSettings = sceneSettings,
    });
    hub.exportPng(wideImg, outputPath);
    std::cout << "Rendered Vortex Smart UV Showcase (" << width << "x" << height
              << ", " << samples << " spp) to: " << outputPath << "\n";

    // Close-up hero shot on Sculpted Torus + Boolean CSG Part
    const GpuImageHandle closeImg = hub.cmdDraw(DrawRequest{
        .width = width,
        .height = height,
        .art = &art,
        .items = sceneItems,
        .camera = {
            .eyePositionMeters = {-1.10, 1.25, 2.45},
            .targetPositionMeters = {-1.40, 0.52, 0.08},
            .upDirection = {0.0, 1.0, 0.0},
            .verticalFovDegrees = 34.0,
            .exposureOffsetEv = 0.65f,
        },
        .rayTraceSamplesPerPixelOverride = samples,
        .rayTraceMaxTotalBouncesOverride = 8,
        .rayTraceDenoiseEnabledOverride = true,
        .sceneSettings = sceneSettings,
    });
    hub.exportPng(closeImg, closeupPath);
    std::cout << "Rendered Vortex Smart UV Close-up (" << width << "x" << height
              << ", " << samples << " spp) to: " << closeupPath << "\n";
    return 0;
}
