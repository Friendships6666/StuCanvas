#include <cmath>
#include <iostream>
#include <string>
#include <vector>

import stucanvas;

using namespace stucanvas::art;
using namespace stucanvas::geometry;
using namespace stucanvas::graphics;

namespace {

// Build a structural beam along segment [a, b] with rectangular cross-section (width x depth)
Mesh3d makeRectBeam(Point3d a, Point3d b, double width, double depth) {
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double dz = b.z - a.z;
    const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (len <= 1e-6) return {};
    const Point3d mid{0.5 * (a.x + b.x), 0.5 * (a.y + b.y), 0.5 * (a.z + b.z)};
    const double yawDeg = std::atan2(dx, dz) * (180.0 / 3.14159265358979323846);
    const double horiz = std::hypot(dx, dz);
    const double pitchDeg = -std::atan2(dy, horiz) * (180.0 / 3.14159265358979323846);
    return Mesh3d::box({width, depth, len}, true)
        .rotate({pitchDeg, yawDeg, 0.0})
        .translate(mid);
}

// Build high-subdivision curved yellow Horsehead (驴头) using B-Rep extrusion, lightening holes & chamfered rims
Mesh3d makeHorseheadMesh() {
    std::vector<Point2d> poly;
    const int arcSteps = 64;
    for (int i = 0; i <= arcSteps; ++i) {
        const double t = -0.52 + 1.04 * (static_cast<double>(i) / static_cast<double>(arcSteps));
        const double r = 0.64;
        poly.push_back({r * std::cos(t) - 0.10, 1.38 * std::sin(t)});
    }
    poly.push_back({0.02, 0.68});
    poly.push_back({-0.12, 0.22});
    poly.push_back({-0.10, -0.24});
    poly.push_back({0.06, -0.64});

    Brep3d plate = Brep3d::extrudePolygon(poly, 0.44, true);
    std::vector<Brep3d> cutters;
    for (const auto& h : std::vector<Point2d>{{0.23, 0.44}, {0.27, 0.0}, {0.23, -0.44}}) {
        cutters.push_back(Brep3d::cylinder(0.078, 0.62, true).translate({h.x, h.y, 0.0}));
    }
    cutters.push_back(Brep3d::boxBounds({-0.30, -0.78, -0.175}, {0.445, 0.78, 0.175}));
    plate = std::move(plate).subtract(cutters);
    plate = std::move(plate).chamfer(0.012, [](const BrepEdgeSample& e) {
        return std::abs(std::abs(e.midpoint.z) - 0.22) < 0.02;
    });
    return plate.tessellate(0.0008, 0.025);
}

} // namespace

int main(int argc, char** argv) {
    const std::string outputPath = (argc > 1)
        ? std::string(argv[1])
        : std::string("/home/friendships666/StuCanvas-Reborn/vortex_pumpjack_2k.png");

    ArtStore art;

    // 1. Industrial Dark Green Painted Steel
    const auto greenSteelMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.045f, 0.155f, 0.095f, 1.0f},
        .metallic = 0.28f,
        .roughness = 0.34f,
        .clearCoat = 0.22f,
        .clearCoatRoughness = 0.20f,
    }));

    // 2. Safety Yellow Painted Steel
    const auto safetyYellowMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.92f, 0.72f, 0.08f, 1.0f},
        .metallic = 0.10f,
        .roughness = 0.30f,
        .clearCoat = 0.25f,
        .clearCoatRoughness = 0.18f,
    }));

    // 3. Heavy Cast Iron / Charcoal Steel
    const auto castIronMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.13f, 0.14f, 0.16f, 1.0f},
        .metallic = 0.82f,
        .roughness = 0.38f,
    }));

    // 4. Polished Chrome / Stainless
    const auto chromeMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.84f, 0.86f, 0.90f, 1.0f},
        .metallic = 1.0f,
        .roughness = 0.12f,
    }));

    // 5. Industrial Red Accent
    const auto redAccentMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.80f, 0.12f, 0.09f, 1.0f},
        .metallic = 0.15f,
        .roughness = 0.34f,
    }));

    // 5b. White/Silver Nameplate & Gauge Dial
    const auto whitePlateMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.90f, 0.91f, 0.93f, 1.0f},
        .metallic = 0.10f,
        .roughness = 0.28f,
    }));

    // 6. Concrete Foundation
    const auto concreteMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.54f, 0.53f, 0.50f, 1.0f},
        .metallic = 0.0f,
        .roughness = 0.88f,
    }));

    // 7. Compacted Oilfield Gravel / Ground
    const auto groundTex = art.addNoiseTexture({
        .width = 512,
        .height = 512,
        .colorA = {132, 122, 108, 255},
        .colorB = {96, 88, 76, 255},
        .scale = 18.0f,
        .octaves = 4,
    });
    auto groundNode = makeOpenPbrMaterial({
        .baseColor = {1.0f, 1.0f, 1.0f, 1.0f},
        .roughness = 0.92f,
        .baseColorMapId = groundTex,
    });
    groundNode.uvScaleX = 14.0f;
    groundNode.uvScaleY = 14.0f;
    const auto groundMat = art.addOpenPbrMaterial(std::move(groundNode));

    // Global SceneSettings: outdoor physical sky + warm sunlight
    SceneSettings3D sceneSettings{};
    sceneSettings.environment = SceneEnvironment3D{
        .kind = EnvironmentKind::PhysicalSky,
        .environmentIntensityScale = 0.85f,
        .sunElevationDeg = 32.0f,
        .sunAzimuthDeg = 44.0f,
        .physicalSunRadianceScale = 1.15f,
    };
    sceneSettings.lights = {
        SceneLight3D{
            .id = 1U,
            .kind = LightKind::Directional,
            .travelDirection = {-0.54, -0.66, -0.52},
            .colorLinearRgb = {1.0f, 0.95f, 0.86f},
            .intensityInSelectedUnit = 3.4,
        },
    };

    std::vector<DrawItem> items;
    auto add = [&](const Mesh3d& m) { items.push_back(DrawItem{.geometry = m}); };
    auto addBrep = [&](const Brep3d& b) { items.push_back(DrawItem{.geometry = b}); };

    // --- 1. Ground, Concrete Foundations & Anchor Bolts ---
    add(Mesh3d::box({44.0, 0.2, 44.0}, true).translate({0.0, -0.10, 0.0}).withMaterial(groundMat));
    addBrep(Brep3d::boxBounds({-1.05, 0.0, -1.00}, {1.00, 0.44, 1.00}).fillet(0.035).withMaterial(concreteMat));
    addBrep(Brep3d::boxBounds({-4.15, 0.0, -1.00}, {-1.55, 0.44, 1.00}).fillet(0.035).withMaterial(concreteMat));
    addBrep(Brep3d::boxBounds({2.25, 0.0, -0.75}, {3.75, 0.24, 0.75}).fillet(0.025).withMaterial(concreteMat));

    // Skid H-beam rails + crossbeams + anchor plates
    add(Mesh3d::box({4.95, 0.22, 0.18}, true).translate({-1.65, 0.55,  0.65}).withMaterial(greenSteelMat));
    add(Mesh3d::box({4.95, 0.22, 0.18}, true).translate({-1.65, 0.55, -0.65}).withMaterial(greenSteelMat));
    for (const double cx : {0.65, -0.85, -2.15, -3.95}) {
        add(Mesh3d::box({0.24, 0.20, 1.50}, true).translate({cx, 0.55, 0.0}).withMaterial(greenSteelMat));
    }
    // Anchor bolts on foundation corners
    for (const double bx : {0.82, -0.88, -1.72, -3.98}) {
        for (const double bz : {0.82, -0.82}) {
            add(Mesh3d::cylinder(0.032, 0.10, 16, true).rotate({90.0, 0.0, 0.0}).translate({bx, 0.48, bz}).withMaterial(chromeMat));
        }
    }

    // --- 2. Samson Post A-Frame Tower, Gusset Base Shoes, Cross-Bracing & Saddle Pillow-Block ---
    add(makeRectBeam({ 0.55, 0.65,  0.65}, { 0.08, 4.55,  0.34}, 0.17, 0.17).withMaterial(greenSteelMat));
    add(makeRectBeam({ 0.55, 0.65, -0.65}, { 0.08, 4.55, -0.34}, 0.17, 0.17).withMaterial(greenSteelMat));
    add(makeRectBeam({-1.35, 0.65,  0.65}, {-0.12, 4.55,  0.34}, 0.17, 0.17).withMaterial(greenSteelMat));
    add(makeRectBeam({-1.35, 0.65, -0.65}, {-0.12, 4.55, -0.34}, 0.17, 0.17).withMaterial(greenSteelMat));

    // Base gusset shoes & bolts where the 4 A-frame legs meet the H-beam skid
    for (const double lx : {0.55, -1.35}) {
        for (const double lz : {0.65, -0.65}) {
            add(Mesh3d::box({0.36, 0.10, 0.32}, true).translate({lx, 0.68, lz}).withMaterial(greenSteelMat));
            add(Mesh3d::cylinder(0.02, 0.06, 16, true).rotate({90.0, 0.0, 0.0}).translate({lx + 0.12, 0.74, lz + 0.10}).withMaterial(chromeMat));
            add(Mesh3d::cylinder(0.02, 0.06, 16, true).rotate({90.0, 0.0, 0.0}).translate({lx - 0.12, 0.74, lz - 0.10}).withMaterial(chromeMat));
        }
    }

    // Horizontal girts + diagonal X-bracing
    double prevY = 0.65, prevZ = 0.65, prevXf = 0.55;
    for (int i = 1; i <= 3; ++i) {
        const double t = static_cast<double>(i) * 0.25;
        const double y = 0.65 + t * 3.90;
        const double z = 0.65 - t * 0.31;
        const double xf = 0.55 - t * 0.47;
        const double xr = -1.35 + t * 1.23;
        add(makeRectBeam({xf, y,  z}, {xr, y,  z}, 0.10, 0.10).withMaterial(greenSteelMat));
        add(makeRectBeam({xf, y, -z}, {xr, y, -z}, 0.10, 0.10).withMaterial(greenSteelMat));
        add(makeRectBeam({xf, y,  z}, {xf, y, -z}, 0.10, 0.10).withMaterial(greenSteelMat));
        add(makeRectBeam({xr, y,  z}, {xr, y, -z}, 0.10, 0.10).withMaterial(greenSteelMat));
        // Diagonal side braces
        add(makeRectBeam({prevXf, prevY,  prevZ}, {xr, y,  z}, 0.06, 0.06).withMaterial(greenSteelMat));
        add(makeRectBeam({prevXf, prevY, -prevZ}, {xr, y, -z}, 0.06, 0.06).withMaterial(greenSteelMat));
        prevY = y; prevZ = z; prevXf = xf;
    }

    // Saddle bearing pillow-blocks, bolted cap & high-res trunnion shaft
    add(Mesh3d::box({0.76, 0.18, 0.92}, true).translate({0.0, 4.55, 0.0}).withMaterial(greenSteelMat));
    for (const double sz : {0.34, -0.34}) {
        add(Mesh3d::box({0.36, 0.26, 0.22}, true).translate({0.0, 4.72, sz}).withMaterial(castIronMat));
        add(Mesh3d::cylinder(0.022, 0.08, 16, true).rotate({90.0, 0.0, 0.0}).translate({ 0.12, 4.86, sz}).withMaterial(chromeMat));
        add(Mesh3d::cylinder(0.022, 0.08, 16, true).rotate({90.0, 0.0, 0.0}).translate({-0.12, 4.86, sz}).withMaterial(chromeMat));
    }
    add(Mesh3d::cylinder(0.115, 1.12, 64, true).translate({0.0, 4.72, 0.0}).withMaterial(castIronMat));

    // --- 3. Vertical Ladder, High-Res Safety Cage Hoops & Service Platform ---
    add(makeRectBeam({0.58, 0.65,  0.76}, {0.18, 4.65,  0.48}, 0.045, 0.045).withMaterial(greenSteelMat));
    add(makeRectBeam({0.58, 0.65,  0.38}, {0.18, 4.65,  0.10}, 0.045, 0.045).withMaterial(greenSteelMat));
    for (int r = 0; r < 14; ++r) {
        const double t = static_cast<double>(r) / 13.0;
        const double x = 0.58 - t * 0.40;
        const double y = 0.82 + t * 3.75;
        const double z0 = 0.76 - t * 0.28;
        add(makeRectBeam({x, y, z0}, {x, y, z0 - 0.38}, 0.025, 0.025).withMaterial(greenSteelMat));
    }
    for (int h = 0; h < 6; ++h) {
        const double t = 0.38 + static_cast<double>(h) * 0.115;
        const double x = 0.58 - t * 0.40 + 0.26;
        const double y = 0.65 + t * 4.00;
        const double z = 0.57 - t * 0.28;
        add(Mesh3d::torus(0.32, 0.018, 64).rotate({90.0, 0.0, 0.0}).translate({x, y, z}).withMaterial(greenSteelMat));
    }
    // Vertical cage bars connecting hoops
    for (const double ang : {-0.7, 0.0, 0.7}) {
        const double dx = 0.32 * std::cos(ang);
        const double dz = 0.32 * std::sin(ang);
        add(makeRectBeam({0.58 - 0.38 * 0.40 + 0.26 + dx, 2.17, 0.57 - 0.38 * 0.28 + dz},
                         {0.58 - 0.955 * 0.40 + 0.26 + dx, 4.47, 0.57 - 0.955 * 0.28 + dz},
                         0.016, 0.016).withMaterial(greenSteelMat));
    }
    // Platform, toe-board & perimeter handrails
    add(Mesh3d::box({0.88, 0.06, 0.88}, true).translate({0.35, 4.25, 0.55}).withMaterial(greenSteelMat));
    add(Mesh3d::box({0.88, 0.10, 0.03}, true).translate({0.35, 4.32, 0.97}).withMaterial(greenSteelMat));
    add(makeRectBeam({0.78, 4.25, 0.96}, {0.78, 5.15, 0.96}, 0.03, 0.03).withMaterial(greenSteelMat));
    add(makeRectBeam({-0.06, 4.25, 0.96}, {-0.06, 5.15, 0.96}, 0.03, 0.03).withMaterial(greenSteelMat));
    add(makeRectBeam({-0.06, 5.15, 0.96}, {0.78, 5.15, 0.96}, 0.03, 0.03).withMaterial(greenSteelMat));
    add(makeRectBeam({-0.06, 4.72, 0.96}, {0.78, 4.72, 0.96}, 0.025, 0.025).withMaterial(greenSteelMat));

    // --- 4. Tilted Walking Beam, Stiffener Ribs, Nameplate & Curved Yellow Horsehead ---
    const double beamAngleDeg = -11.0;
    const Mesh3d beamWeb = Mesh3d::box({5.30, 0.44, 0.14}, true).translate({0.25, 0.22, 0.0});
    const Mesh3d beamTop = Mesh3d::box({5.35, 0.07, 0.36}, true).translate({0.25, 0.46, 0.0});
    const Mesh3d beamBot = Mesh3d::box({5.35, 0.07, 0.36}, true).translate({0.25, -0.02, 0.0});
    const Mesh3d beamStiffeners = Mesh3d::box({0.04, 0.42, 0.32}, true)
        .arrayLinear(7, {0.78, 0.0, 0.0})
        .translate({-2.05, 0.22, 0.0});
    const Mesh3d beamBadge = Mesh3d::box({0.85, 0.24, 0.18}, true).translate({1.78, 0.22, 0.0});
    add(beamWeb.rotate({0.0, 0.0, beamAngleDeg}).translate({0.0, 4.72, 0.0}).withMaterial(greenSteelMat));
    add(beamTop.rotate({0.0, 0.0, beamAngleDeg}).translate({0.0, 4.72, 0.0}).withMaterial(greenSteelMat));
    add(beamBot.rotate({0.0, 0.0, beamAngleDeg}).translate({0.0, 4.72, 0.0}).withMaterial(greenSteelMat));
    add(beamStiffeners.rotate({0.0, 0.0, beamAngleDeg}).translate({0.0, 4.72, 0.0}).withMaterial(greenSteelMat));
    add(beamBadge.rotate({0.0, 0.0, beamAngleDeg}).translate({0.0, 4.72, 0.0}).withMaterial(whitePlateMat));

    // Horsehead + top latch clamp
    add(makeHorseheadMesh()
        .translate({2.78, 0.12, 0.0})
        .rotate({0.0, 0.0, beamAngleDeg})
        .translate({0.0, 4.72, 0.0})
        .withMaterial(safetyYellowMat));
    add(Mesh3d::box({0.22, 0.14, 0.48}, true)
        .translate({2.78, 1.38, 0.0})
        .rotate({0.0, 0.0, beamAngleDeg})
        .translate({0.0, 4.72, 0.0})
        .withMaterial(castIronMat));

    // --- 5. Bridle Cables, Carrier Bar, Polished Rod & Detailed Wellhead Tree ---
    const double wellX = 3.24;
    add(Mesh3d::cylinder(0.015, 2.55, 24, true).rotate({90.0, 0.0, 0.0}).translate({wellX, 3.42,  0.10}).withMaterial(chromeMat));
    add(Mesh3d::cylinder(0.015, 2.55, 24, true).rotate({90.0, 0.0, 0.0}).translate({wellX, 3.42, -0.10}).withMaterial(chromeMat));
    add(Mesh3d::box({0.16, 0.12, 0.36}, true).translate({wellX, 2.15, 0.0}).withMaterial(redAccentMat));
    add(Mesh3d::cylinder(0.04, 0.08, 24, true).rotate({90.0, 0.0, 0.0}).translate({wellX, 2.04, 0.0}).withMaterial(chromeMat));
    add(Mesh3d::cylinder(0.032, 1.18, 48, true).rotate({90.0, 0.0, 0.0}).translate({wellX, 1.56, 0.0}).withMaterial(chromeMat));

    // Wellhead Christmas Tree with bolted flanges, pressure gauge dial & flowline support stanchion
    add(Mesh3d::cylinder(0.11, 1.12, 64, true).rotate({90.0, 0.0, 0.0}).translate({wellX, 0.72, 0.0}).withMaterial(greenSteelMat));
    for (const double fy : {0.52, 0.92}) {
        add(Mesh3d::cylinder(0.22, 0.075, 64, true).rotate({90.0, 0.0, 0.0}).translate({wellX, fy, 0.0}).withMaterial(castIronMat));
        add(Mesh3d::cylinder(0.022, 0.11, 16, true)
            .rotate({90.0, 0.0, 0.0})
            .translate({wellX + 0.17, fy, 0.0})
            .arrayRadial(8, Line3d{{wellX, 0.0, 0.0}, {0.0, 1.0, 0.0}}, 360.0)
            .withMaterial(chromeMat));
    }
    add(Mesh3d::cylinder(0.065, 1.15, 48, true).rotate({0.0, 90.0, 0.0}).translate({wellX + 0.55, 0.76, 0.0}).withMaterial(greenSteelMat));
    add(Mesh3d::cylinder(0.035, 0.76, 24, true).rotate({90.0, 0.0, 0.0}).translate({wellX + 0.95, 0.38, 0.0}).withMaterial(castIronMat));
    add(Mesh3d::torus(0.15, 0.024, 48).translate({wellX + 0.48, 0.95, 0.0}).withMaterial(redAccentMat));
    add(Mesh3d::cylinder(0.02, 0.12, 24, true).rotate({90.0, 0.0, 0.0}).translate({wellX + 0.48, 0.85, 0.0}).withMaterial(chromeMat));
    // Pressure gauge & white dial on top of wellhead
    add(Mesh3d::cylinder(0.08, 0.06, 48, true).translate({wellX, 1.24, 0.0}).withMaterial(chromeMat));
    add(Mesh3d::cylinder(0.065, 0.02, 48, true).translate({wellX, 1.24, 0.032}).withMaterial(whitePlateMat));

    // --- 6. Rear Equalizer, Pitman Arms, Gearbox, High-Res Cranks & Counterweights ---
    const double tailX = -2.36 * std::cos(beamAngleDeg * 3.14159265 / 180.0);
    const double tailY = 4.72 - 2.36 * std::sin(beamAngleDeg * 3.14159265 / 180.0);
    add(Mesh3d::box({0.28, 0.22, 1.42}, true).translate({tailX, tailY, 0.0}).withMaterial(greenSteelMat));
    add(Mesh3d::cylinder(0.14, 0.45, 48, true).translate({tailX, tailY, 0.0}).withMaterial(castIronMat));

    // Gearbox housing with inspection cover, oil breather & output shaft
    add(Brep3d::boxBounds({-3.25, 0.65, -0.48}, {-2.05, 1.52, 0.48}).fillet(0.04).tessellate(0.001, 0.04).withMaterial(greenSteelMat));
    add(Mesh3d::box({0.56, 0.42, 0.04}, true).translate({-2.65, 1.08, 0.49}).withMaterial(castIronMat));
    add(Mesh3d::cylinder(0.05, 0.10, 24, true).rotate({90.0, 0.0, 0.0}).translate({-2.40, 1.57, 0.0}).withMaterial(chromeMat));
    add(Mesh3d::cylinder(0.125, 1.56, 64, true).translate({-2.65, 1.50, 0.0}).withMaterial(castIronMat));

    // Twin crank arms + high-res filleted cylindrical counterweights with hub & 6 radial bolts
    const Point3d crankPinL{-2.65 + 0.72 * std::cos(0.92), 1.50 + 0.72 * std::sin(0.92),  0.68};
    const Point3d crankPinR{-2.65 + 0.72 * std::cos(0.92), 1.50 + 0.72 * std::sin(0.92), -0.68};
    add(makeRectBeam({-2.65, 1.50,  0.66}, {-2.65 + 1.18 * std::cos(0.92), 1.50 + 1.18 * std::sin(0.92),  0.66}, 0.30, 0.15).withMaterial(greenSteelMat));
    add(makeRectBeam({-2.65, 1.50, -0.66}, {-2.65 + 1.18 * std::cos(0.92), 1.50 + 1.18 * std::sin(0.92), -0.66}, 0.30, 0.15).withMaterial(greenSteelMat));

    const double cwX = -2.65 + 1.06 * std::cos(0.92);
    const double cwY =  1.50 + 1.06 * std::sin(0.92);
    const Mesh3d cwDrum = Brep3d::cylinder(0.44, 0.26, true)
        .fillet(0.035)
        .tessellate(0.001, 0.03);
    add(cwDrum.translate({cwX, cwY,  0.76}).withMaterial(castIronMat));
    add(cwDrum.translate({cwX, cwY, -0.76}).withMaterial(castIronMat));
    add(Mesh3d::cylinder(0.12, 0.32, 48, true).translate({cwX, cwY,  0.77}).withMaterial(chromeMat));
    add(Mesh3d::cylinder(0.12, 0.32, 48, true).translate({cwX, cwY, -0.77}).withMaterial(chromeMat));
    add(Mesh3d::cylinder(0.025, 0.34, 16, true)
        .translate({cwX + 0.26, cwY, 0.77})
        .arrayRadial(6, Line3d{{cwX, cwY, 0.0}, {0.0, 0.0, 1.0}}, 360.0)
        .withMaterial(chromeMat));

    // Twin Pitman connecting rods + clevis caps
    add(makeRectBeam({tailX, tailY,  0.66}, crankPinL, 0.095, 0.095).withMaterial(greenSteelMat));
    add(makeRectBeam({tailX, tailY, -0.66}, crankPinR, 0.095, 0.095).withMaterial(greenSteelMat));
    add(Mesh3d::cylinder(0.11, 0.16, 32, true).translate(crankPinL).withMaterial(castIronMat));
    add(Mesh3d::cylinder(0.11, 0.16, 32, true).translate(crankPinR).withMaterial(castIronMat));

    // Electric drive motor with cooling fins + terminal box + belt guard
    add(Mesh3d::cylinder(0.24, 0.68, 64, true).rotate({0.0, 90.0, 0.0}).translate({-3.68, 0.92, 0.0}).withMaterial(greenSteelMat));
    add(Mesh3d::box({0.20, 0.14, 0.18}, true).translate({-3.68, 1.20, 0.0}).withMaterial(castIronMat));
    add(Mesh3d::cylinder(0.27, 0.025, 64, true)
        .rotate({0.0, 90.0, 0.0})
        .arrayLinear(8, {0.065, 0.0, 0.0})
        .translate({-3.92, 0.92, 0.0})
        .withMaterial(greenSteelMat));
    add(Brep3d::boxBounds({-0.58, -0.28, -0.09}, {0.58, 0.28, 0.09}).fillet(0.05).tessellate(0.001, 0.04)
        .rotate({0.0, 0.0, 22.0}).translate({-3.15, 1.22, 0.56}).withMaterial(greenSteelMat));

    // --- 7. Yellow Safety Perimeter Fence with Fine Wire Mesh Grid + Warning Sign ---
    for (int p = 0; p < 7; ++p) {
        const double x = -4.35 + static_cast<double>(p) * 1.02;
        add(Mesh3d::box({0.06, 1.15, 0.06}, true).translate({x, 0.58, -1.55}).withMaterial(safetyYellowMat));
        add(Mesh3d::box({0.06, 1.15, 0.06}, true).translate({x, 0.58,  1.55}).withMaterial(safetyYellowMat));
    }
    for (const double fy : {0.14, 0.48, 0.82, 1.14}) {
        add(Mesh3d::box({6.18, 0.035, 0.035}, true).translate({-1.29, fy, -1.55}).withMaterial(safetyYellowMat));
        add(Mesh3d::box({6.18, 0.035, 0.035}, true).translate({-1.29, fy,  1.55}).withMaterial(safetyYellowMat));
    }
    // Vertical mesh pickets along both fence rails
    add(Mesh3d::box({0.016, 0.98, 0.016}, true).arrayLinear(48, {0.128, 0.0, 0.0}).translate({-4.30, 0.64,  1.55}).withMaterial(safetyYellowMat));
    add(Mesh3d::box({0.016, 0.98, 0.016}, true).arrayLinear(48, {0.128, 0.0, 0.0}).translate({-4.30, 0.64, -1.55}).withMaterial(safetyYellowMat));
    // Warning sign post near front-right corner
    add(Mesh3d::box({0.05, 0.72, 0.05}, true).translate({1.95, 0.36, 1.55}).withMaterial(castIronMat));
    add(Mesh3d::box({0.34, 0.26, 0.02}, true).translate({1.95, 0.62, 1.59}).withMaterial(safetyYellowMat));

    // Render 2K (2560x1440) with Vortex
    GraphicsHub hub;
    const GpuImageHandle img = hub.cmdDraw(DrawRequest{
        .width = 2560,
        .height = 1440,
        .art = &art,
        .items = std::move(items),
        .camera = {
            .eyePositionMeters = {5.8, 3.2, 7.6},
            .targetPositionMeters = {-0.25, 2.35, 0.0},
            .upDirection = {0.0, 1.0, 0.0},
            .verticalFovDegrees = 40.0,
            .exposureOffsetEv = -0.15,
        },
        .rayTraceSamplesPerPixelOverride = 160,
        .rayTraceMaxTotalBouncesOverride = 8,
        .rayTraceDenoiseEnabledOverride = true,
        .sceneSettings = sceneSettings,
    });

    hub.exportPng(img, outputPath);
    std::cout << "Rendered detailed 2K Vortex pumpjack image to: " << outputPath << '\n';
    return 0;
}
