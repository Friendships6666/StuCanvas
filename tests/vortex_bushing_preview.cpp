#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

import stucanvas;

using namespace stucanvas::art;
using namespace stucanvas::modeling;
using namespace stucanvas::graphics;

namespace {

// Build a watertight 3D internal ISO 60-degree helical V-thread sleeve along +Z in [zStart, zEnd].
Mesh3d makeInternalHelicalThreads(double innerR,
                                  double outerR,
                                  double zStart,
                                  double zEnd,
                                  double pitch,
                                  int axialSlices = 220,
                                  int radialSegs = 96) {
    constexpr double kPi = 3.14159265358979323846;
    const double len = zEnd - zStart;
    std::vector<Point3d> positions;
    std::vector<std::uint32_t> indices;
    positions.reserve(static_cast<std::size_t>((axialSlices + 1) * radialSegs));

    for (int iz = 0; iz <= axialSlices; ++iz) {
        const double z = zStart + len * (static_cast<double>(iz) / static_cast<double>(axialSlices));
        const double distFromStart = z - zStart;
        const double distFromEnd = zEnd - z;
        const double fade = std::min(1.0, std::min(distFromStart, distFromEnd) / (0.35 * pitch));

        for (int it = 0; it < radialSegs; ++it) {
            const double theta = (2.0 * kPi * static_cast<double>(it)) / static_cast<double>(radialSegs);
            const double phase = std::fmod((z - zStart) / pitch - theta / (2.0 * kPi) + 100.0, 1.0);
            double tri = 1.0 - std::abs(2.0 * phase - 1.0);
            tri = std::clamp(tri * 1.15 - 0.05, 0.0, 1.0);
            const double r = outerR - fade * (outerR - innerR) * tri;
            positions.push_back(Point3d{r * std::cos(theta), r * std::sin(theta), z});
        }
    }

    const std::uint32_t stride = static_cast<std::uint32_t>(radialSegs);
    for (int iz = 0; iz < axialSlices; ++iz) {
        const std::uint32_t r0 = static_cast<std::uint32_t>(iz) * stride;
        const std::uint32_t r1 = r0 + stride;
        for (int it = 0; it < radialSegs; ++it) {
            const std::uint32_t n = static_cast<std::uint32_t>((it + 1) % radialSegs);
            const std::uint32_t a = r0 + static_cast<std::uint32_t>(it);
            const std::uint32_t b = r0 + n;
            const std::uint32_t c = r1 + n;
            const std::uint32_t d = r1 + static_cast<std::uint32_t>(it);
            indices.push_back(a); indices.push_back(c); indices.push_back(b);
            indices.push_back(a); indices.push_back(d); indices.push_back(c);
        }
    }

    return Mesh3d::fromRaw(positions, indices);
}

// Build a single pure B-Rep serration tooth ring using Brep3d::extrudePolygon + Brep3d::arrayRadial
Brep3d makeSerrationRingBrep(int toothCount,
                              double baseR,
                              double tipR,
                              double toothLength,
                              double zPos) {
    constexpr double kPi = 3.14159265358979323846;
    const double halfAng = kPi / static_cast<double>(toothCount);
    const std::vector<Point2d> toothPoly{
        {baseR * std::cos(-halfAng), baseR * std::sin(-halfAng)},
        {tipR, 0.0},
        {baseR * std::cos(halfAng), baseR * std::sin(halfAng)},
    };
    return Brep3d::extrudePolygon(toothPoly, toothLength, true)
        .translate({0.0, 0.0, zPos})
        .arrayRadial(static_cast<std::uint32_t>(toothCount), Line3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}, 360.0);
}

// Build pure analytical B-Rep 60-degree ISO helical internal threads via Brep3d::helicalSweep
Brep3d makeInternalThreadHelixBrep(double innerR,
                                   double outerR,
                                   double zStart,
                                   double zEnd,
                                   double pitch) {
    const std::vector<Point2d> profileRz{
        {outerR + 0.004, 0.0},
        {innerR, pitch * 0.42},
        {innerR, pitch * 0.58},
        {outerR + 0.004, pitch},
    };
    return Brep3d::helicalSweep(
        Line3d{{0.0, 0.0, zStart}, {0.0, 0.0, 1.0}},
        profileRz, pitch, zEnd - zStart);
}

// Build a concentric ring of sharp radial serrated teeth centered at (0, 0, zPos).
Mesh3d makeSerrationRing(int toothCount,
                         double baseR,
                         double tipR,
                         double toothLength,
                         double zPos) {
    constexpr double kPi = 3.14159265358979323846;
    const double z0 = zPos - 0.5 * toothLength;
    const double z1 = zPos + 0.5 * toothLength;
    std::vector<Point3d> positions;
    std::vector<std::uint32_t> indices;
    positions.reserve(static_cast<std::size_t>(toothCount) * 6U);

    for (int i = 0; i < toothCount; ++i) {
        const double a0 = (2.0 * kPi * static_cast<double>(i)) / static_cast<double>(toothCount);
        const double a1 = (2.0 * kPi * (static_cast<double>(i) + 1.0)) / static_cast<double>(toothCount);
        const double am = 0.5 * (a0 + a1);
        const std::uint32_t base = static_cast<std::uint32_t>(positions.size());
        // Front face (z0): left base, right base, tip
        positions.push_back({baseR * std::cos(a0), baseR * std::sin(a0), z0});
        positions.push_back({baseR * std::cos(a1), baseR * std::sin(a1), z0});
        positions.push_back({tipR  * std::cos(am), tipR  * std::sin(am), z0});
        // Back face (z1): left base, right base, tip
        positions.push_back({baseR * std::cos(a0), baseR * std::sin(a0), z1});
        positions.push_back({baseR * std::cos(a1), baseR * std::sin(a1), z1});
        positions.push_back({tipR  * std::cos(am), tipR  * std::sin(am), z1});

        indices.push_back(base + 0); indices.push_back(base + 2); indices.push_back(base + 1);
        indices.push_back(base + 3); indices.push_back(base + 4); indices.push_back(base + 5);
        indices.push_back(base + 0); indices.push_back(base + 1); indices.push_back(base + 4);
        indices.push_back(base + 0); indices.push_back(base + 4); indices.push_back(base + 3);
        indices.push_back(base + 1); indices.push_back(base + 2); indices.push_back(base + 5);
        indices.push_back(base + 1); indices.push_back(base + 5); indices.push_back(base + 4);
        indices.push_back(base + 2); indices.push_back(base + 0); indices.push_back(base + 3);
        indices.push_back(base + 2); indices.push_back(base + 3); indices.push_back(base + 5);
    }

    return Mesh3d::fromRaw(positions, indices);
}

// Build a single machined PEM tubular bushing along +Z in [0, totalLen] using OCCT B-Rep + Lambda Selectors.
Brep3d makeBushingBrep(bool flangedHead) {
    constexpr double kRBody = 0.285;
    constexpr double kRBore = 0.145;
    constexpr double kLen = 1.06;

    Brep3d body = Brep3d::cylinder(kRBody, kLen, false);

    if (flangedHead) {
        Brep3d head = Brep3d::cylinder(0.345, 0.15, false);
        body = std::move(body).unite(head);
    } else {
        Brep3d pilot = Brep3d::cylinder(0.215, 0.12, false).translate({0.0, 0.0, -0.11});
        body = std::move(body).unite(pilot);
    }

    const double zMin = flangedHead ? -0.05 : -0.16;
    body = std::move(body).subtract(Brep3d::cylinder(kRBore, kLen + 0.26, false).translate({0.0, 0.0, zMin}));

    // Countersink chamfer cone at front mouth
    if (flangedHead) {
        body = std::move(body).subtract(Brep3d::cone(0.185, 0.140, 0.055, false).translate({0.0, 0.0, -0.005}));
    } else {
        body = std::move(body).subtract(Brep3d::cone(0.178, 0.140, 0.045, false).translate({0.0, 0.0, -0.115}));
    }

    // Cut 2 crisp annular machined V-grooves
    const double g1 = flangedHead ? 0.92 : 0.13;
    const double g2 = flangedHead ? 0.97 : 0.18;
    for (const double gz : {g1, g2}) {
        Brep3d grooveRing = Brep3d::cylinder(kRBody + 0.02, 0.014, false).translate({0.0, 0.0, gz})
            .subtract(Brep3d::cylinder(kRBody - 0.008, 0.024, false).translate({0.0, 0.0, gz - 0.005}));
        body = std::move(body).subtract(grooveRing);
    }

    // Selective Lambda Chamfer on outer rims (using BrepEdgeSelector!)
    return std::move(body).chamfer(0.014, [&](const BrepEdgeSample& e) {
        const double r = std::hypot(e.midpoint.x, e.midpoint.y);
        if (flangedHead) {
            return r > 0.30 && (e.midpoint.z < 0.02 || std::abs(e.midpoint.z - 0.15) < 0.02);
        }
        return (r > 0.19 && e.midpoint.z < -0.09) || (r > 0.26 && std::abs(e.midpoint.z - kLen) < 0.02);
    });
}

Mesh3d makeBushingBodyBrep(bool flangedHead) {
    return makeBushingBrep(flangedHead).tessellate(0.0008, 0.03);
}

} // namespace

int main(int argc, char** argv) {
    const std::string arg1 = (argc > 1) ? std::string(argv[1]) : std::string{};
    const bool stepOnly = (arg1 == "--export-step-only");
    const std::string outputPath = (!stepOnly && !arg1.empty())
        ? arg1
        : std::string("/home/friendships666/StuCanvas-Reborn/vortex_bushing_2k.png");

    // Export pure analytical B-Rep STEP files (zero mesh conversion!)
    const std::array<Brep3d, 2> flangedParts{
        makeBushingBrep(true),
        makeInternalThreadHelixBrep(0.130, 0.148, 0.06, 0.94, 0.055),
    };
    const std::array<Brep3d, 5> clinchingParts{
        makeBushingBrep(false),
        Brep3d::cylinder(0.276, 0.032, false).translate({0.0, 0.0, 0.002}),
        makeSerrationRingBrep(64, 0.228, 0.252, 0.032, -0.015),
        makeSerrationRingBrep(36, 0.268, 0.308, 0.055, 1.040),
        makeInternalThreadHelixBrep(0.130, 0.148, -0.06, 0.94, 0.055),
    };
    const Brep3d flangedStepBrep = Brep3d::compound(flangedParts);
    const Brep3d clinchingStepBrep = Brep3d::compound(clinchingParts);
    const std::string flangedStepPath = "/home/friendships666/StuCanvas-Reborn/vortex_bushing_flanged.step";
    const std::string clinchingStepPath = "/home/friendships666/StuCanvas-Reborn/vortex_bushing_clinching.step";
    flangedStepBrep.exportStep(flangedStepPath);
    clinchingStepBrep.exportStep(clinchingStepPath);
    std::cout << "Exported STEP files:\n  " << flangedStepPath << "\n  " << clinchingStepPath << '\n';
    if (stepOnly) {
        return 0;
    }

    ArtStore art;

    // 1. Machined Stainless Steel (PEM Bushing finish)
    const auto steelMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.62f, 0.64f, 0.67f, 1.0f},
        .metallic = 1.0f,
        .roughness = 0.22f,
        .clearCoat = 0.06f,
        .clearCoatRoughness = 0.16f,
    }));

    // 2. Darker Recessed Steel for Internal Threads
    const auto darkSteelMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.26f, 0.28f, 0.31f, 1.0f},
        .metallic = 1.0f,
        .roughness = 0.30f,
    }));

    // 3. Clean Bright Studio Floor
    const auto studioFloorMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.95f, 0.96f, 0.97f, 1.0f},
        .metallic = 0.0f,
        .roughness = 0.50f,
    }));

    // Global SceneSettings: bright product photography environment & 3-point softboxes
    SceneSettings3D sceneSettings{};
    sceneSettings.environment = SceneEnvironment3D{
        .kind = EnvironmentKind::Procedural,
        .zenithColorLinearRgb = {0.95f, 0.96f, 0.98f},
        .environmentIntensityScale = 1.35f,
    };
    sceneSettings.lights = {
        SceneLight3D{
            .id = 1U,
            .kind = LightKind::Area,
            .positionMeters = {-2.8, 3.8, 3.4},
            .travelDirection = {0.46, -0.68, -0.57},
            .colorLinearRgb = {1.0f, 0.99f, 0.98f},
            .intensityInSelectedUnit = 38.0,
            .areaSizeXyMeters = {3.4f, 3.4f},
        },
        SceneLight3D{
            .id = 2U,
            .kind = LightKind::Area,
            .positionMeters = {3.6, 2.8, 2.4},
            .travelDirection = {-0.70, -0.55, -0.45},
            .colorLinearRgb = {0.94f, 0.97f, 1.0f},
            .intensityInSelectedUnit = 30.0,
            .areaSizeXyMeters = {3.2f, 3.2f},
        },
        SceneLight3D{
            .id = 3U,
            .kind = LightKind::Area,
            .positionMeters = {0.0, 4.5, -1.6},
            .travelDirection = {0.0, -0.92, 0.38},
            .colorLinearRgb = {1.0f, 1.0f, 1.0f},
            .intensityInSelectedUnit = 24.0,
            .areaSizeXyMeters = {3.8f, 2.6f},
        },
    };

    const Mesh3d floorMesh = Mesh3d::box({26.0, 0.2, 26.0}, true)
        .translate({0.0, -0.95, 0.0})
        .withMaterial(studioFloorMat);

    // --- Bushing 1 (Upper-Left: Flanged Head facing left-front, barrel extending right-back) ---
    const Point3d b1Rot{8.0, 106.0, 0.0};
    const Point3d b1Pos{-0.62, 0.46, -0.18};

    const Mesh3d bushing1Body = makeBushingBodyBrep(true)
        .rotate(b1Rot)
        .translate(b1Pos)
        .withMaterial(steelMat);

    const Mesh3d bushing1Threads = makeInternalHelicalThreads(0.132, 0.150, 0.04, 0.98, 0.055, 200, 96)
        .rotate(b1Rot)
        .translate(b1Pos)
        .withMaterial(darkSteelMat);

    // --- Bushing 2 (Lower-Right: Clinching Pilot + Knurl + Threads facing front-left, Rear Crown going back-top-right) ---
    const Point3d b2Rot{-26.0, 134.0, 0.0};
    const Point3d b2Pos{0.12, -0.40, 0.42};

    const Mesh3d bushing2Body = makeBushingBodyBrep(false)
        .rotate(b2Rot)
        .translate(b2Pos)
        .withMaterial(steelMat);

    const Mesh3d bushing2Threads = makeInternalHelicalThreads(0.130, 0.150, -0.09, 0.96, 0.055, 220, 96)
        .rotate(b2Rot)
        .translate(b2Pos)
        .withMaterial(darkSteelMat);

    // Fine concentric clinching knurl ring around pilot shoulder (z = -0.015)
    const Mesh3d bushing2FrontKnurl = makeSerrationRing(64, 0.228, 0.252, 0.032, -0.015)
        .rotate(b2Rot)
        .translate(b2Pos)
        .withMaterial(steelMat);

    // Undercut ring collar behind pilot
    const Mesh3d bushing2Collar = Mesh3d::cylinder(0.276, 0.032, 128, true)
        .translate({0.0, 0.0, 0.016})
        .rotate(b2Rot)
        .translate(b2Pos)
        .withMaterial(steelMat);

    // Coarse concentric serrated clinching crown teeth at the far end (z = 1.04)
    const Mesh3d bushing2RearCrown = makeSerrationRing(36, 0.268, 0.308, 0.055, 1.040)
        .rotate(b2Rot)
        .translate(b2Pos)
        .withMaterial(steelMat);

    // Render 2K (2560x1440) with Vortex
    GraphicsHub hub;
    const GpuImageHandle img = hub.cmdDraw(DrawRequest{
        .width = 2560,
        .height = 1440,
        .art = &art,
        .items = {
            {.geometry = floorMesh},
            {.geometry = bushing1Body},
            {.geometry = bushing1Threads},
            {.geometry = bushing2Body},
            {.geometry = bushing2Threads},
            {.geometry = bushing2FrontKnurl},
            {.geometry = bushing2Collar},
            {.geometry = bushing2RearCrown},
        },
        .camera = {
            .eyePositionMeters = {0.0, 0.45, 2.70},
            .targetPositionMeters = {0.05, 0.02, 0.0},
            .upDirection = {0.0, 1.0, 0.0},
            .verticalFovDegrees = 36.0,
            .exposureOffsetEv = 0.55,
        },
        .rayTraceSamplesPerPixelOverride = 128,
        .rayTraceMaxTotalBouncesOverride = 8,
        .rayTraceDenoiseEnabledOverride = true,
        .sceneSettings = sceneSettings,
    });

    hub.exportPng(img, outputPath);
    std::cout << "Rendered 2K Vortex PEM bushing image to: " << outputPath << '\n';
    return 0;
}
