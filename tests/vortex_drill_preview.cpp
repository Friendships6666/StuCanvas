#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

import stucanvas;

using namespace stucanvas::art;
using namespace stucanvas::geometry;
using namespace stucanvas::graphics;

namespace {

// Build a scientifically accurate 2-flute ISO twist drill bit along +X:
// - Smooth cylindrical shank: x in [0, shankLen]
// - Double-helix fluted body (30 deg helix angle): x in [shankLen, shankLen + fluteLen]
// - 118-deg standard point angle conical tip: x in [shankLen + fluteLen, totalLen]
Mesh3d makeRealisticTwistDrillBit(double radius,
                                  double shankLen,
                                  double fluteLen,
                                  double helixAngleDeg = 30.0,
                                  int axialSlices = 240,
                                  int radialSegs = 72) {
    constexpr double kPi = 3.14159265358979323846;
    const double pointAngleHalfRad = 59.0 * (kPi / 180.0); // 118 deg included point angle
    const double tipLen = radius / std::tan(pointAngleHalfRad);
    const double totalLen = shankLen + fluteLen + tipLen;
    const double twistPerMeter = std::tan(helixAngleDeg * (kPi / 180.0)) / radius;

    std::vector<Point3d> positions;
    std::vector<std::uint32_t> indices;
    positions.reserve(static_cast<std::size_t>((axialSlices + 1) * radialSegs + 2));

    for (int ix = 0; ix <= axialSlices; ++ix) {
        const double u = static_cast<double>(ix) / static_cast<double>(axialSlices);
        const double x = u * totalLen;

        // Smooth blend into flutes after shank, and conical taper in tip region
        double fluteDepth = 0.0;
        if (x > shankLen) {
            const double tIn = std::min(1.0, (x - shankLen) / 0.06);
            fluteDepth = tIn * tIn * (3.0 - 2.0 * tIn);
        }

        double envRadius = radius;
        if (x > shankLen + fluteLen) {
            const double tTip = std::clamp((x - (shankLen + fluteLen)) / tipLen, 0.0, 1.0);
            envRadius = radius * std::max(0.015, 1.0 - tTip);
        }

        const double twistAngle = (x > shankLen) ? twistPerMeter * (x - shankLen) : 0.0;

        for (int it = 0; it < radialSegs; ++it) {
            const double theta = (2.0 * kPi * static_cast<double>(it)) / static_cast<double>(radialSegs);
            const double phi = theta - twistAngle;
            // 2 symmetric flutes (cos(2*phi)): flat-topped cylindrical lands + deep concave chip flutes
            const double landFactor = 0.5 + 0.5 * std::tanh(3.2 * std::cos(2.0 * phi));
            const double rMinRatio = 1.0 - 0.58 * fluteDepth;
            const double r = envRadius * (rMinRatio + (1.0 - rMinRatio) * landFactor);
            positions.push_back(Point3d{x, r * std::cos(theta), r * std::sin(theta)});
        }
    }

    const std::uint32_t ringStride = static_cast<std::uint32_t>(radialSegs);
    for (int ix = 0; ix < axialSlices; ++ix) {
        const std::uint32_t r0 = static_cast<std::uint32_t>(ix) * ringStride;
        const std::uint32_t r1 = r0 + ringStride;
        for (int it = 0; it < radialSegs; ++it) {
            const std::uint32_t n = static_cast<std::uint32_t>((it + 1) % radialSegs);
            const std::uint32_t a = r0 + static_cast<std::uint32_t>(it);
            const std::uint32_t b = r0 + n;
            const std::uint32_t c = r1 + n;
            const std::uint32_t d = r1 + static_cast<std::uint32_t>(it);
            indices.push_back(a); indices.push_back(b); indices.push_back(c);
            indices.push_back(a); indices.push_back(c); indices.push_back(d);
        }
    }

    // Cap start & tip
    const std::uint32_t startCenter = static_cast<std::uint32_t>(positions.size());
    positions.push_back(Point3d{0.0, 0.0, 0.0});
    const std::uint32_t tipCenter = static_cast<std::uint32_t>(positions.size());
    positions.push_back(Point3d{totalLen, 0.0, 0.0});

    const std::uint32_t lastRing = static_cast<std::uint32_t>(axialSlices) * ringStride;
    for (int it = 0; it < radialSegs; ++it) {
        const std::uint32_t n = static_cast<std::uint32_t>((it + 1) % radialSegs);
        indices.push_back(startCenter);
        indices.push_back(n);
        indices.push_back(static_cast<std::uint32_t>(it));

        indices.push_back(tipCenter);
        indices.push_back(lastRing + static_cast<std::uint32_t>(it));
        indices.push_back(lastRing + n);
    }

    return Mesh3d::fromRaw(positions, indices);
}

} // namespace

int main(int argc, char** argv) {
    const std::string outputPath = (argc > 1)
        ? std::string(argv[1])
        : std::string("/home/friendships666/StuCanvas-Reborn/vortex_drill_2k.png");

    ArtStore art;

    // 1. Studio Workbench Floor
    const auto floorTex = art.addCheckerTexture({
        .width = 512,
        .height = 512,
        .colorA = {28, 31, 38, 255},
        .colorB = {34, 38, 46, 255},
        .cellsX = 16,
        .cellsY = 16,
    });
    auto floorNode = makeOpenPbrMaterial({
        .baseColor = {1.0f, 1.0f, 1.0f, 1.0f},
        .metallic = 0.04f,
        .roughness = 0.30f,
        .clearCoat = 0.20f,
        .clearCoatRoughness = 0.15f,
        .baseColorMapId = floorTex,
    });
    floorNode.uvScaleX = 8.0f;
    floorNode.uvScaleY = 8.0f;
    const auto floorMat = art.addOpenPbrMaterial(std::move(floorNode));

    // 2. Industrial Yellow-Amber Polymer Body
    const auto yellowBodyMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.95f, 0.66f, 0.05f, 1.0f},
        .metallic = 0.0f,
        .roughness = 0.30f,
        .clearCoat = 0.28f,
        .clearCoatRoughness = 0.12f,
    }));

    // 3. Dark Rubberized Overmold Grip & Bumper
    const auto rubberMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.07f, 0.075f, 0.085f, 1.0f},
        .metallic = 0.0f,
        .roughness = 0.78f,
    }));

    // 4. Matte Charcoal ABS Housing
    const auto absMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.11f, 0.12f, 0.14f, 1.0f},
        .metallic = 0.0f,
        .roughness = 0.48f,
    }));

    // 5. Crimson Red Trigger & Latches
    const auto redMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.82f, 0.09f, 0.09f, 1.0f},
        .metallic = 0.0f,
        .roughness = 0.34f,
    }));

    // 6. Gunmetal Steel Chuck
    const auto gunmetalMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.30f, 0.32f, 0.36f, 1.0f},
        .metallic = 1.0f,
        .roughness = 0.22f,
    }));

    // 7. Polished Chrome Steel
    const auto chromeMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.84f, 0.86f, 0.90f, 1.0f},
        .metallic = 1.0f,
        .roughness = 0.10f,
    }));

    // 8. Titanium-Nitride Coated HSS Drill Bit
    const auto bitMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.90f, 0.74f, 0.30f, 1.0f},
        .metallic = 1.0f,
        .roughness = 0.14f,
    }));

    // 9. Work LED Light
    const auto ledMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {1.0f, 0.98f, 0.92f, 1.0f},
        .roughness = 0.1f,
        .emissive = {1.0f, 0.96f, 0.86f},
        .emissiveIntensity = 8.0f,
    }));

    // Global SceneSettings: studio lighting & environment (Graphics draw configuration)
    SceneSettings3D sceneSettings{};
    sceneSettings.environment = SceneEnvironment3D{
        .kind = EnvironmentKind::Procedural,
        .zenithColorLinearRgb = {0.16f, 0.19f, 0.25f},
        .environmentIntensityScale = 0.85f,
    };
    sceneSettings.lights = {
        SceneLight3D{
            .id = 1U,
            .kind = LightKind::Area,
            .positionMeters = {3.2, 3.6, 3.4},
            .travelDirection = {-0.55, -0.60, -0.58},
            .colorLinearRgb = {1.0f, 0.96f, 0.90f},
            .intensityInSelectedUnit = 46.0,
            .areaSizeXyMeters = {2.8f, 2.8f},
        },
        SceneLight3D{
            .id = 2U,
            .kind = LightKind::Area,
            .positionMeters = {-3.5, 2.8, -2.5},
            .travelDirection = {0.68, -0.48, 0.55},
            .colorLinearRgb = {0.62f, 0.82f, 1.0f},
            .intensityInSelectedUnit = 34.0,
            .areaSizeXyMeters = {3.0f, 3.0f},
        },
        SceneLight3D{
            .id = 3U,
            .kind = LightKind::Area,
            .positionMeters = {0.4, 4.5, 0.2},
            .travelDirection = {-0.05, -0.99, -0.05},
            .colorLinearRgb = {1.0f, 0.99f, 0.98f},
            .intensityInSelectedUnit = 28.0,
            .areaSizeXyMeters = {2.4f, 2.4f},
        },
    };

    // --- FBIP Cordless Drill Modeling (High-Resolution) ---
    const Mesh3d floorMesh = Mesh3d::box({22.0, 0.2, 22.0}, true)
        .translate({0.0, -0.10, 0.0})
        .withMaterial(floorMat);

    // 1. Battery Pack Base (fine B-Rep tessellation)
    const Mesh3d batteryMain = Brep3d::boxBounds({-0.52, 0.00, -0.30}, {0.32, 0.34, 0.30})
        .fillet(0.035)
        .tessellate(0.001, 0.05)
        .withMaterial(absMat);
    const Mesh3d batteryTrim = Brep3d::boxBounds({-0.535, 0.04, -0.315}, {0.335, 0.13, 0.315})
        .fillet(0.018)
        .tessellate(0.001, 0.05)
        .withMaterial(yellowBodyMat);
    const Mesh3d latchLeft = Brep3d::boxBounds({-0.14, 0.22, 0.29}, {0.06, 0.31, 0.33})
        .fillet(0.01)
        .tessellate(0.001, 0.05)
        .withMaterial(redMat);
    const Mesh3d latchRight = Brep3d::boxBounds({-0.14, 0.22, -0.33}, {0.06, 0.31, -0.29})
        .fillet(0.01)
        .tessellate(0.001, 0.05)
        .withMaterial(redMat);

    // 2. Ergonomic Angled Handle & Overmold (96 segs)
    const Mesh3d gripCore = Mesh3d::capsule(0.155, 0.78, 96)
        .rotate({90.0, 0.0, 0.0})
        .scale({1.18, 1.0, 0.85})
        .rotate({0.0, 0.0, -14.0})
        .translate({-0.12, 0.74, 0.0})
        .withMaterial(rubberMat);

    const Mesh3d gripAccent = Mesh3d::capsule(0.145, 0.56, 96)
        .rotate({90.0, 0.0, 0.0})
        .scale({1.22, 1.0, 0.78})
        .rotate({0.0, 0.0, -14.0})
        .translate({-0.15, 0.74, 0.0})
        .withMaterial(yellowBodyMat);

    // Trigger & Reverse Switch
    const Mesh3d trigger = Brep3d::boxBounds({0.00, 0.90, -0.05}, {0.20, 1.06, 0.05})
        .fillet(0.018)
        .tessellate(0.001, 0.05)
        .withMaterial(redMat);
    const Mesh3d dirSwitch = Brep3d::boxBounds({-0.06, 1.08, -0.17}, {0.05, 1.13, 0.17})
        .fillet(0.01)
        .tessellate(0.001, 0.05)
        .withMaterial(redMat);

    // Work LED Light & Bezel
    const Mesh3d ledBezel = Mesh3d::box({0.08, 0.07, 0.10}, true)
        .translate({0.25, 0.96, 0.0})
        .withMaterial(absMat);
    const Mesh3d ledLens = Mesh3d::box({0.02, 0.045, 0.075}, true)
        .translate({0.295, 0.96, 0.0})
        .withMaterial(ledMat);

    // 3. Upper Motor Housing (fine B-Rep tessellation: angularTol = 0.04 rad -> ~150+ facets around)
    const Mesh3d motorBody = Brep3d::cylinder(0.255, 0.96, false)
        .fillet(0.03)
        .tessellate(0.001, 0.04)
        .rotate({0.0, 90.0, 0.0})
        .translate({-0.56, 1.26, 0.0})
        .withMaterial(yellowBodyMat);

    const Mesh3d rearCap = Mesh3d::cone(0.24, 0.21, 0.14, 128, true)
        .rotate({0.0, 90.0, 0.0})
        .translate({-0.55, 1.26, 0.0})
        .withMaterial(rubberMat);

    // Motor cooling vent fins (both sides)
    const Mesh3d ventsLeft = Mesh3d::box({0.032, 0.14, 0.025}, true)
        .arrayLinear(5, {0.065, 0.0, 0.0})
        .translate({-0.38, 1.26, 0.248})
        .withMaterial(absMat);
    const Mesh3d ventsRight = Mesh3d::box({0.032, 0.14, 0.025}, true)
        .arrayLinear(5, {0.065, 0.0, 0.0})
        .translate({-0.38, 1.26, -0.248})
        .withMaterial(absMat);

    // 4. Torque Collar, Knurled Chuck & 3-Jaw Clamp (128 segs)
    const Mesh3d torqueCollar = Mesh3d::cylinder(0.24, 0.18, 128, true)
        .rotate({0.0, 90.0, 0.0})
        .translate({0.49, 1.26, 0.0})
        .withMaterial(absMat);

    const Mesh3d chuckBody = Mesh3d::cone(0.215, 0.185, 0.32, 128, true)
        .rotate({0.0, 90.0, 0.0})
        .translate({0.74, 1.26, 0.0})
        .withMaterial(gunmetalMat);

    const Mesh3d chuckKnurl = Mesh3d::box({0.20, 0.014, 0.014}, true)
        .translate({0.0, 0.203, 0.0})
        .arrayRadial(24, Line3d{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, 360.0)
        .translate({0.73, 1.26, 0.0})
        .withMaterial(absMat);

    const Mesh3d chuckNose = Mesh3d::cone(0.165, 0.0, 0.14, 128, true)
        .rotate({0.0, 90.0, 0.0})
        .translate({0.95, 1.26, 0.0})
        .withMaterial(chromeMat);

    // 3 Chuck Jaws gripping the drill shank
    const Mesh3d chuckJaws = Mesh3d::wedge({0.10, 0.042, 0.042}, 0.04)
        .translate({0.0, 0.056, 0.0})
        .arrayRadial(3, Line3d{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, 360.0)
        .translate({0.98, 1.26, 0.0})
        .withMaterial(chromeMat);

    // 5. Scientifically Accurate 2-Flute 118-deg HSS Twist Drill Bit
    const Mesh3d drillBit = makeRealisticTwistDrillBit(0.042, 0.22, 0.88, 30.0, 260, 72)
        .translate({0.96, 1.26, 0.0})
        .withMaterial(bitMat);

    // Render 2K (2560x1440) with Vortex
    GraphicsHub hub;
    const GpuImageHandle img = hub.cmdDraw(DrawRequest{
        .width = 2560,
        .height = 1440,
        .art = &art,
        .items = {
            {.geometry = floorMesh},
            {.geometry = batteryMain},
            {.geometry = batteryTrim},
            {.geometry = latchLeft},
            {.geometry = latchRight},
            {.geometry = gripCore},
            {.geometry = gripAccent},
            {.geometry = trigger},
            {.geometry = dirSwitch},
            {.geometry = ledBezel},
            {.geometry = ledLens},
            {.geometry = motorBody},
            {.geometry = rearCap},
            {.geometry = ventsLeft},
            {.geometry = ventsRight},
            {.geometry = torqueCollar},
            {.geometry = chuckBody},
            {.geometry = chuckKnurl},
            {.geometry = chuckNose},
            {.geometry = chuckJaws},
            {.geometry = drillBit},
        },
        .camera = {
            .eyePositionMeters = {2.38, 1.68, 3.05},
            .targetPositionMeters = {0.55, 0.80, 0.0},
            .upDirection = {0.0, 1.0, 0.0},
            .verticalFovDegrees = 36.0,
            .exposureOffsetEv = 0.15,
        },
        .rayTraceSamplesPerPixelOverride = 128,
        .rayTraceMaxTotalBouncesOverride = 8,
        .rayTraceDenoiseEnabledOverride = true,
        .sceneSettings = sceneSettings,
    });

    hub.exportPng(img, outputPath);
    std::cout << "Rendered 2K Vortex drill image to: " << outputPath << '\n';
    return 0;
}
