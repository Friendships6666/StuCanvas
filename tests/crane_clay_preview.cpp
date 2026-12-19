#include <imgui.h>

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <string_view>
#include <vector>

import stucanvas;

namespace {

using namespace stucanvas::graphics;
using namespace stucanvas::algebra;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

Mat4dColMajor toGfx(const Mat4F64ColMajor& m) noexcept {
    return Mat4dColMajor{.cols = m.colMajorData};
}

Mat4dColMajor strutPose(Vec3F64 a, Vec3F64 b, double radius) noexcept {
    const double dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
    const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (len <= 1e-9) return toGfx(mat4F64ColMajorTranslation(a));
    const double dirX = dx / len, dirY = dy / len, dirZ = dz / len;
    const double refX = (std::abs(dirY) < 0.99) ? 0.0 : 1.0;
    const double refY = (std::abs(dirY) < 0.99) ? 1.0 : 0.0;
    double ux = refY * dirZ;
    double uy = -refX * dirZ;
    double uz = refX * dirY - refY * dirX;
    const double uLen = std::sqrt(ux * ux + uy * uy + uz * uz);
    ux /= uLen; uy /= uLen; uz /= uLen;
    const double vx = dirY * uz - dirZ * uy;
    const double vy = dirZ * ux - dirX * uz;
    const double vz = dirX * uy - dirY * ux;
    return Mat4dColMajor{.cols = {
        ux * radius, uy * radius, uz * radius, 0.0,
        vx * radius, vy * radius, vz * radius, 0.0,
        dirX * len,  dirY * len,  dirZ * len,  0.0,
        0.5 * (a.x + b.x), 0.5 * (a.y + b.y), 0.5 * (a.z + b.z), 1.0
    }};
}

} // namespace

int main(int argc, char** argv) {
    using namespace stucanvas::art;
    using namespace stucanvas::geometry;
    using namespace stucanvas::graphics;

    bool smoke = false;
    for (int i = 1; i < argc; ++i) {
        if (std::string_view(argv[i]) == "--smoke") {
            smoke = true;
        }
    }

    GraphicsHubConfig cfg{};
    cfg.enableValidation = true;
    cfg.enableShaderBinaryCache = true;
    cfg.enableWindowPresentation = true;
    GraphicsHub hub(cfg);

    PresentWindowConfig winCfg{};
    winCfg.title = "StuCanvas Mobile Lattice Crane (Clay White Model)";
    winCfg.width = 1600;
    winCfg.height = 960;
    winCfg.resizable = true;
    winCfg.presentMode = WindowPresentMode::VSync;
    const PresentWindowHandle win = hub.createPresentWindow(winCfg);

    GeoArtDag dag;

    // -------------------------------------------------------------------------
    // 1. Undercarriage: Beveled Chassis, Carrier Cab, Axles, 8 Wheels, 4 Outriggers
    // -------------------------------------------------------------------------
    const auto chassisRaw = dag.createBoxMesh3({.size = {1.58, 0.28, 4.40}, .centered = true});
    const auto chassisBevel = dag.createBevelEdgesMesh3({.meshNode = chassisRaw, .widthMeters = 0.04, .angleThresholdRadians = 0.5});

    const auto carrierCabRaw = dag.createBoxMesh3({.size = {1.52, 0.72, 1.02}, .centered = true});
    const auto carrierCab = dag.createBevelEdgesMesh3({.meshNode = carrierCabRaw, .widthMeters = 0.04, .angleThresholdRadians = 0.5});
    const auto windshieldInset = dag.createBoxMesh3({.size = {1.30, 0.34, 0.08}, .centered = true});
    const auto bumperMesh = dag.createBevelEdgesMesh3({
        .meshNode = dag.createBoxMesh3({.size = {1.64, 0.18, 0.20}, .centered = true}),
        .widthMeters = 0.03,
        .angleThresholdRadians = 0.5,
    });
    const auto grilleBars = dag.createArrayLinearMesh3({
        .meshNode = dag.createBoxMesh3({.size = {1.15, 0.03, 0.06}, .centered = true}),
        .count = 4,
        .offsetMeters = {0.0, 0.065, 0.0},
        .stepScale = 1.0,
    });

    // Wheel assembly: Tire + Rim Gear + Hub Cap (explicitly X-aligned)
    const auto tireMesh = dag.createCylinderMesh3({.height = 0.28, .radiusLow = 0.40, .radiusHigh = 0.40, .circularSegments = 28, .centered = true, .axis = Axis3::X});
    const auto rimGear = dag.createGearMesh3({.teethCount = 12, .outerRadiusMeters = 0.26, .innerRadiusMeters = 0.21, .thicknessMeters = 0.30, .boreRadiusMeters = 0.08, .axis = Axis3::X});
    const auto hubCap = dag.createCylinderMesh3({.height = 0.33, .radiusLow = 0.11, .radiusHigh = 0.09, .circularSegments = 16, .centered = true, .axis = Axis3::X});
    const auto axleBeam = dag.createCylinderMesh3({.height = 1.76, .radiusLow = 0.08, .radiusHigh = 0.08, .circularSegments = 16, .centered = true, .axis = Axis3::X});

    // Outrigger beams, hydraulic jack cylinders & ground pads (explicitly Y-aligned)
    const auto outriggerArm = dag.createBoxMesh3({.size = {0.18, 0.16, 1.15}, .centered = true});
    const auto jackBarrel = dag.createCylinderMesh3({.height = 0.52, .radiusLow = 0.085, .radiusHigh = 0.085, .circularSegments = 16, .centered = true, .axis = Axis3::Y});
    const auto jackPiston = dag.createCylinderMesh3({.height = 0.48, .radiusLow = 0.055, .radiusHigh = 0.055, .circularSegments = 16, .centered = true, .axis = Axis3::Y});
    const auto jackPad = dag.createCylinderMesh3({.height = 0.06, .radiusLow = 0.22, .radiusHigh = 0.25, .circularSegments = 20, .centered = true, .axis = Axis3::Y});

    // -------------------------------------------------------------------------
    // 2. Slewing Ring & Upper Rotating House (Deck, Engine, Counterweights, Operator Cab, Gantry)
    // -------------------------------------------------------------------------
    const auto slewGear = dag.createGearMesh3({
        .teethCount = 28,
        .outerRadiusMeters = 0.68,
        .innerRadiusMeters = 0.61,
        .thicknessMeters = 0.12,
        .boreRadiusMeters = 0.35,
        .axis = Axis3::Y,
    });
    const auto upperDeck = dag.createBevelEdgesMesh3({
        .meshNode = dag.createBoxMesh3({.size = {1.50, 0.20, 2.35}, .centered = true}),
        .widthMeters = 0.03,
        .angleThresholdRadians = 0.5,
    });
    const auto engineHouse = dag.createBevelEdgesMesh3({
        .meshNode = dag.createBoxMesh3({.size = {1.28, 0.64, 1.10}, .centered = true}),
        .widthMeters = 0.04,
        .angleThresholdRadians = 0.5,
    });
    const auto exhaustPipe = dag.createCylinderMesh3({.height = 0.42, .radiusLow = 0.045, .radiusHigh = 0.045, .circularSegments = 14, .centered = true, .axis = Axis3::Y});
    const auto counterweightStack = dag.createArrayLinearMesh3({
        .meshNode = dag.createBevelEdgesMesh3({
            .meshNode = dag.createBoxMesh3({.size = {1.44, 0.14, 0.62}, .centered = true}),
            .widthMeters = 0.025,
            .angleThresholdRadians = 0.5,
        }),
        .count = 4,
        .offsetMeters = {0.0, 0.16, 0.0},
        .stepScale = 1.0,
    });

    // Operator Cabin (side-mounted with sloped roof & window frame)
    const auto opCabBody = dag.createBevelEdgesMesh3({
        .meshNode = dag.createBoxMesh3({.size = {0.66, 0.88, 1.06}, .centered = true}),
        .widthMeters = 0.03,
        .angleThresholdRadians = 0.5,
    });
    const auto opCabWin = dag.createBoxMesh3({.size = {0.54, 0.42, 0.06}, .centered = true});

    // -------------------------------------------------------------------------
    // 3. Lattice Boom (Wireframe Bays + Corner Chords + Tip Head + Pulleys + Hook + Load)
    // -------------------------------------------------------------------------
    // Single triangulated box bay -> WireframeMesh3 -> 11-bay Linear Array along +Z!
    const auto boomBayCube = dag.createBoxMesh3({.size = {0.46, 0.46, 0.50}, .centered = true});
    const auto boomBayWire = dag.createWireframeMesh3({
        .meshNode = boomBayCube,
        .thicknessMeters = 0.036,
        .radialSegments = 8,
    });
    const auto boomLattice = dag.createArrayLinearMesh3({
        .meshNode = boomBayWire,
        .count = 11,
        .offsetMeters = {0.0, 0.0, 0.50},
        .stepScale = 1.0,
    });
    const auto boomPivotBlock = dag.createBevelEdgesMesh3({
        .meshNode = dag.createBoxMesh3({.size = {0.56, 0.52, 0.48}, .centered = true}),
        .widthMeters = 0.03,
        .angleThresholdRadians = 0.5,
    });
    const auto boomHeadFrame = dag.createBevelEdgesMesh3({
        .meshNode = dag.createBoxMesh3({.size = {0.44, 0.42, 0.52}, .centered = true}),
        .widthMeters = 0.03,
        .angleThresholdRadians = 0.5,
    });
    const auto sheavePulley = dag.createCylinderMesh3({.height = 0.07, .radiusLow = 0.16, .radiusHigh = 0.16, .circularSegments = 24, .centered = true, .axis = Axis3::X});
    const auto sheaveRim = dag.createTorusMesh3({.majorRadius = 0.16, .minorRadius = 0.025, .circularSegments = 24, .axis = Axis3::X});

    // Unit cylinder for struts, hydraulic cylinders, gantry legs, and cables
    const auto unitStrut = dag.createCylinderMesh3({.height = 1.0, .radiusLow = 1.0, .radiusHigh = 1.0, .circularSegments = 14, .centered = true});

    // Hook Block: Beveled block + Sheave + Curved J-Hook (PipePathMesh3)
    const auto hookBody = dag.createBevelEdgesMesh3({
        .meshNode = dag.createBoxMesh3({.size = {0.22, 0.28, 0.16}, .centered = true}),
        .widthMeters = 0.025,
        .angleThresholdRadians = 0.5,
    });
    const auto hookNeck = dag.createCylinderMesh3({.height = 0.14, .radiusLow = 0.032, .radiusHigh = 0.032, .circularSegments = 14, .centered = true, .axis = Axis3::Y});
    const auto hookCurve = dag.createPipePathMesh3({
        .spinePoints = {
            {0.0, 0.0, 0.0},
            {0.0, -0.10, 0.0},
            {0.06, -0.18, 0.0},
            {0.13, -0.15, 0.0},
            {0.15, -0.07, 0.0},
        },
        .radius = 0.028,
    });

    // Suspended Structural Beam Load + 4-leg Sling Pyramid
    const auto loadBeam = dag.createBevelEdgesMesh3({
        .meshNode = dag.createBoxMesh3({.size = {1.50, 0.22, 0.28}, .centered = true}),
        .widthMeters = 0.02,
        .angleThresholdRadians = 0.5,
    });

    // Studio Ground Floor
    const auto studioFloor = dag.createGridMesh3({
        .sizeUMeters = 18.0,
        .sizeVMeters = 18.0,
        .subdivisionsU = 24,
        .subdivisionsV = 24,
        .normalAxis = Axis3::Y,
    });

    dag.evaluate();

    // -------------------------------------------------------------------------
    // White-Clay ("白模") Matte Studio Materials & Soft Three-Point Lighting
    // -------------------------------------------------------------------------
    const auto clayMat = dag.createArt(ArtPayload{makeCyclesPrincipled({
        .baseColor = {0.88f, 0.89f, 0.91f, 1.0f},
        .metallic = 0.04f,
        .roughness = 0.62f,
        .clearCoat = 0.05f,
    })});
    const auto clayDarkMat = dag.createArt(ArtPayload{makeCyclesPrincipled({
        .baseColor = {0.72f, 0.74f, 0.77f, 1.0f},
        .metallic = 0.06f,
        .roughness = 0.68f,
    })});
    const auto floorMat = dag.createArt(ArtPayload{makeCyclesPrincipled({
        .baseColor = {0.16f, 0.18f, 0.22f, 1.0f},
        .metallic = 0.05f,
        .roughness = 0.78f,
    })});

    for (const auto id : {
             chassisBevel, carrierCab, windshieldInset, bumperMesh, grilleBars,
             tireMesh, rimGear, hubCap, axleBeam,
             outriggerArm, jackBarrel, jackPiston, jackPad,
             slewGear, upperDeck, engineHouse, exhaustPipe, counterweightStack,
             opCabBody, opCabWin,
             boomLattice, boomPivotBlock, boomHeadFrame, sheavePulley, sheaveRim,
             unitStrut, hookBody, hookNeck, hookCurve, loadBeam}) {
        dag.modifyArt(id, clayMat);
    }
    dag.modifyArt(studioFloor, floorMat);
    // Subtle slightly darker clay for tires & recessed windows so white-model contrast reads clearly
    dag.modifyArt(tireMesh, clayDarkMat);
    dag.modifyArt(windshieldInset, clayDarkMat);
    dag.modifyArt(opCabWin, clayDarkMat);

    dag.setEnvironment(EnvironmentNode{
        .zenithColorLinearRgb = {0.58f, 0.64f, 0.74f},
        .horizonColor = {0.42f, 0.46f, 0.54f},
        .groundColor = {0.14f, 0.16f, 0.20f},
        .environmentIntensityScale = 42000.0f,
    });
    static_cast<void>(dag.createLight(LightNode{
        .kind = LightKind::Directional,
        .travelDirection = {-0.55, -0.82, -0.45},
        .colorLinearRgb = {1.0f, 0.98f, 0.95f},
        .intensityInSelectedUnit = 95000.0f,
        .castShadows = true,
    }));
    static_cast<void>(dag.createLight(LightNode{
        .kind = LightKind::Directional,
        .travelDirection = {0.65, -0.35, 0.55},
        .colorLinearRgb = {0.82f, 0.90f, 1.0f},
        .intensityInSelectedUnit = 32000.0f,
    }));

    float camYaw = 0.72f;
    float camHeight = 3.55f;
    float camDist = 12.60f;
    float slewDeg = 28.0f;
    float boomPitchDeg = 44.0f;
    float hookDrop = 2.15f;
    bool autoOrbit = true;

    std::uint32_t winW = winCfg.width;
    std::uint32_t winH = winCfg.height;
    int ticks = 0;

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
        if (!hub.presentWindowAlive(win)) {
            break;
        }

        if (autoOrbit && !smoke) {
            camYaw += 0.008f;
        }

        DrawRequest req{};
        req.width = winW;
        req.height = winH;
        req.dag = &dag;
        req.clearColor = {0.11f, 0.13f, 0.17f, 1.0f};
        req.camera.eyePositionMeters = {
            static_cast<double>(camDist) * std::cos(camYaw),
            static_cast<double>(camHeight),
            static_cast<double>(camDist) * std::sin(camYaw),
        };
        req.camera.targetPositionMeters = {0.0, 2.55, 0.85};
        req.camera.verticalFovDegrees = 38.0;

        // Studio Floor
        req.items.push_back({.nodeId = studioFloor, .modelMatrixColMajor = toGfx(mat4F64ColMajorIdentity())});

        // 1. Undercarriage & Carrier Cab
        req.items.push_back({.nodeId = chassisBevel, .modelMatrixColMajor = toGfx(mat4F64ColMajorTranslation({0.0, 0.56, 0.0}))});
        req.items.push_back({.nodeId = carrierCab, .modelMatrixColMajor = toGfx(mat4F64ColMajorTranslation({0.0, 0.94, 1.72}))});
        req.items.push_back({.nodeId = windshieldInset, .modelMatrixColMajor = toGfx(mat4F64ColMajorTranslation({0.0, 1.04, 2.21}))});
        req.items.push_back({.nodeId = bumperMesh, .modelMatrixColMajor = toGfx(mat4F64ColMajorTranslation({0.0, 0.45, 2.26}))});
        req.items.push_back({.nodeId = grilleBars, .modelMatrixColMajor = toGfx(mat4F64ColMajorTranslation({0.0, 0.58, 2.22}))});

        // 4 Axles + 8 Wheels (already X-aligned via Axis3::X)
        const double axleZs[4]{-1.65, -0.75, 0.75, 1.65};
        for (const double az : axleZs) {
            req.items.push_back({.nodeId = axleBeam, .modelMatrixColMajor = toGfx(mat4F64ColMajorTranslation({0.0, 0.40, az}))});
            for (const double sx : {-0.92, 0.92}) {
                const Mat4dColMajor wheelPose = toGfx(mat4F64ColMajorTranslation({sx, 0.40, az}));
                req.items.push_back({.nodeId = tireMesh, .modelMatrixColMajor = wheelPose});
                req.items.push_back({.nodeId = rimGear, .modelMatrixColMajor = wheelPose});
                req.items.push_back({.nodeId = hubCap, .modelMatrixColMajor = wheelPose});
            }
        }

        // 4 Outriggers splayed outward with vertical hydraulic jacks & ground pads
        const struct { double bx, bz, px, pz, yaw; } outriggers[4]{
            {-0.76,  1.25, -1.62,  1.88, -0.62},
            { 0.76,  1.25,  1.62,  1.88,  0.62},
            {-0.76, -1.25, -1.62, -1.88,  0.62},
            { 0.76, -1.25,  1.62, -1.88, -0.62},
        };
        for (const auto& og : outriggers) {
            req.items.push_back({
                .nodeId = outriggerArm,
                .modelMatrixColMajor = toGfx(
                    mat4F64ColMajorTranslation({0.5 * (og.bx + og.px), 0.52, 0.5 * (og.bz + og.pz)}) *
                    mat4F64ColMajorRotationY(og.yaw)),
            });
            req.items.push_back({.nodeId = jackBarrel, .modelMatrixColMajor = toGfx(mat4F64ColMajorTranslation({og.px, 0.44, og.pz}))});
            req.items.push_back({.nodeId = jackPiston, .modelMatrixColMajor = toGfx(mat4F64ColMajorTranslation({og.px, 0.24, og.pz}))});
            req.items.push_back({.nodeId = jackPad, .modelMatrixColMajor = toGfx(mat4F64ColMajorTranslation({og.px, 0.03, og.pz}))});
        }

        // 2. Slewing Ring & Upper Rotating Structure
        const Mat4F64ColMajor slewMat =
            mat4F64ColMajorTranslation({0.0, 0.76, -0.15}) *
            mat4F64ColMajorRotationY(static_cast<double>(slewDeg) * kDegToRad);
        req.items.push_back({.nodeId = slewGear, .modelMatrixColMajor = toGfx(mat4F64ColMajorTranslation({0.0, 0.74, -0.15}))});
        req.items.push_back({.nodeId = upperDeck, .modelMatrixColMajor = toGfx(slewMat * mat4F64ColMajorTranslation({0.0, 0.14, -0.15}))});
        req.items.push_back({.nodeId = engineHouse, .modelMatrixColMajor = toGfx(slewMat * mat4F64ColMajorTranslation({0.0, 0.56, -0.58}))});
        req.items.push_back({.nodeId = exhaustPipe, .modelMatrixColMajor = toGfx(slewMat * mat4F64ColMajorTranslation({-0.48, 0.96, -0.92}))});
        req.items.push_back({.nodeId = counterweightStack, .modelMatrixColMajor = toGfx(slewMat * mat4F64ColMajorTranslation({0.0, 0.30, -1.42}))});
        req.items.push_back({.nodeId = opCabBody, .modelMatrixColMajor = toGfx(slewMat * mat4F64ColMajorTranslation({0.84, 0.62, 0.42}))});
        req.items.push_back({.nodeId = opCabWin, .modelMatrixColMajor = toGfx(slewMat * mat4F64ColMajorTranslation({0.84, 0.74, 0.93}))});

        // A-Frame Gantry Mast on Upper Deck
        const Vec3F64 gantryTopL = mat4F64ColMajorTransformPoint(slewMat, {-0.34, 1.85, -0.45});
        const Vec3F64 gantryTopR = mat4F64ColMajorTransformPoint(slewMat, { 0.34, 1.85, -0.45});
        const Vec3F64 gantryBaseFL = mat4F64ColMajorTransformPoint(slewMat, {-0.46, 0.24,  0.15});
        const Vec3F64 gantryBaseFR = mat4F64ColMajorTransformPoint(slewMat, { 0.46, 0.24,  0.15});
        const Vec3F64 gantryBaseRL = mat4F64ColMajorTransformPoint(slewMat, {-0.46, 0.24, -1.05});
        const Vec3F64 gantryBaseRR = mat4F64ColMajorTransformPoint(slewMat, { 0.46, 0.24, -1.05});
        req.items.push_back({.nodeId = unitStrut, .modelMatrixColMajor = strutPose(gantryBaseFL, gantryTopL, 0.042)});
        req.items.push_back({.nodeId = unitStrut, .modelMatrixColMajor = strutPose(gantryBaseFR, gantryTopR, 0.042)});
        req.items.push_back({.nodeId = unitStrut, .modelMatrixColMajor = strutPose(gantryBaseRL, gantryTopL, 0.042)});
        req.items.push_back({.nodeId = unitStrut, .modelMatrixColMajor = strutPose(gantryBaseRR, gantryTopR, 0.042)});
        req.items.push_back({.nodeId = unitStrut, .modelMatrixColMajor = strutPose(gantryTopL, gantryTopR, 0.045)});

        // Backstay tension rods (Gantry Top -> Counterweight Rear)
        const Vec3F64 cwRearL = mat4F64ColMajorTransformPoint(slewMat, {-0.46, 0.78, -1.35});
        const Vec3F64 cwRearR = mat4F64ColMajorTransformPoint(slewMat, { 0.46, 0.78, -1.35});
        req.items.push_back({.nodeId = unitStrut, .modelMatrixColMajor = strutPose(gantryTopL, cwRearL, 0.020)});
        req.items.push_back({.nodeId = unitStrut, .modelMatrixColMajor = strutPose(gantryTopR, cwRearR, 0.020)});

        // 3. Lattice Boom (pivoted at local (0, 0.34, 0.35), pitched upward by boomPitchDeg)
        const Mat4F64ColMajor boomMat =
            slewMat *
            mat4F64ColMajorTranslation({0.0, 0.34, 0.35}) *
            mat4F64ColMajorRotationX(-static_cast<double>(boomPitchDeg) * kDegToRad);
        req.items.push_back({.nodeId = boomPivotBlock, .modelMatrixColMajor = toGfx(boomMat)});
        req.items.push_back({.nodeId = boomLattice, .modelMatrixColMajor = toGfx(boomMat * mat4F64ColMajorTranslation({0.0, 0.0, 0.48}))});
        req.items.push_back({.nodeId = boomHeadFrame, .modelMatrixColMajor = toGfx(boomMat * mat4F64ColMajorTranslation({0.0, 0.0, 5.95}))});

        // Boom tip dual sheaves (already X-aligned via Axis3::X)
        for (const double sx : {-0.08, 0.08}) {
            const Mat4dColMajor shMat = toGfx(boomMat * mat4F64ColMajorTranslation({sx, 0.0, 6.26}));
            req.items.push_back({.nodeId = sheavePulley, .modelMatrixColMajor = shMat});
            req.items.push_back({.nodeId = sheaveRim, .modelMatrixColMajor = shMat});
        }

        // Forestay cables (Gantry Top -> Boom Tip)
        const Vec3F64 boomHeadL = mat4F64ColMajorTransformPoint(boomMat, {-0.20, 0.22, 5.85});
        const Vec3F64 boomHeadR = mat4F64ColMajorTransformPoint(boomMat, { 0.20, 0.22, 5.85});
        req.items.push_back({.nodeId = unitStrut, .modelMatrixColMajor = strutPose(gantryTopL, boomHeadL, 0.018)});
        req.items.push_back({.nodeId = unitStrut, .modelMatrixColMajor = strutPose(gantryTopR, boomHeadR, 0.018)});

        // Twin hydraulic luffing cylinders (Deck -> Boom underside)
        for (const double sx : {-0.26, 0.26}) {
            const Vec3F64 cylBase = mat4F64ColMajorTransformPoint(slewMat, {sx, 0.22, 0.78});
            const Vec3F64 cylMid = mat4F64ColMajorTransformPoint(boomMat, {sx, -0.20, 1.95});
            const Vec3F64 cylMidHalf{
                cylBase.x + 0.58 * (cylMid.x - cylBase.x),
                cylBase.y + 0.58 * (cylMid.y - cylBase.y),
                cylBase.z + 0.58 * (cylMid.z - cylBase.z),
            };
            req.items.push_back({.nodeId = unitStrut, .modelMatrixColMajor = strutPose(cylBase, cylMidHalf, 0.065)});
            req.items.push_back({.nodeId = unitStrut, .modelMatrixColMajor = strutPose(cylMidHalf, cylMid, 0.038)});
        }

        // 4. Vertical Hoist Cables, Hook Block & Suspended Beam Load
        const Vec3F64 tipCenter = mat4F64ColMajorTransformPoint(boomMat, {0.0, -0.02, 6.26});
        const double hookY = std::max(0.95, tipCenter.y - static_cast<double>(hookDrop));
        for (const double sx : {-0.07, 0.07}) {
            const Vec3F64 topC{tipCenter.x + sx, tipCenter.y, tipCenter.z};
            const Vec3F64 botC{tipCenter.x + sx, hookY + 0.14, tipCenter.z};
            req.items.push_back({.nodeId = unitStrut, .modelMatrixColMajor = strutPose(topC, botC, 0.014)});
        }
        const Mat4dColMajor hookMat = toGfx(mat4F64ColMajorTranslation({tipCenter.x, hookY, tipCenter.z}));
        req.items.push_back({.nodeId = hookBody, .modelMatrixColMajor = hookMat});
        req.items.push_back({.nodeId = hookNeck, .modelMatrixColMajor = toGfx(mat4F64ColMajorTranslation({tipCenter.x, hookY - 0.18, tipCenter.z}))});
        req.items.push_back({.nodeId = hookCurve, .modelMatrixColMajor = toGfx(mat4F64ColMajorTranslation({tipCenter.x - 0.02, hookY - 0.22, tipCenter.z}))});

        // 4-leg sling cables + suspended structural beam
        const Vec3F64 slingTop{tipCenter.x, hookY - 0.38, tipCenter.z};
        const double loadY = hookY - 0.88;
        const Vec3F64 loadCorners[4]{
            {tipCenter.x - 0.62, loadY + 0.11, tipCenter.z - 0.10},
            {tipCenter.x - 0.62, loadY + 0.11, tipCenter.z + 0.10},
            {tipCenter.x + 0.62, loadY + 0.11, tipCenter.z - 0.10},
            {tipCenter.x + 0.62, loadY + 0.11, tipCenter.z + 0.10},
        };
        for (const auto& lc : loadCorners) {
            req.items.push_back({.nodeId = unitStrut, .modelMatrixColMajor = strutPose(slingTop, lc, 0.010)});
        }
        req.items.push_back({.nodeId = loadBeam, .modelMatrixColMajor = toGfx(mat4F64ColMajorTranslation({tipCenter.x, loadY, tipCenter.z}))});

        const GpuImageHandle sceneImg = hub.cmdDraw(req);
        const GpuImageHandle uiOverlay = hub.cmdDraw(DrawRequest{.width = winW, .height = winH, .imguiWindow = win, .imguiCallback = [&]() {
            ImGui::SetNextWindowPos(ImVec2(20.0f, 20.0f), ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowSize(ImVec2(320.0f, 210.0f), ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowBgAlpha(0.82f);
            if (ImGui::Begin("Crane Clay Preview")) {
                ImGui::Checkbox("Auto Turntable", &autoOrbit);
                ImGui::SliderFloat("Camera Yaw", &camYaw, -3.14f, 6.28f);
                ImGui::SliderFloat("Camera Height", &camHeight, 0.6f, 6.0f);
                ImGui::SliderFloat("Camera Dist", &camDist, 4.5f, 14.0f);
                ImGui::SliderFloat("Slew (deg)", &slewDeg, -180.0f, 180.0f);
                ImGui::SliderFloat("Boom Pitch (deg)", &boomPitchDeg, 18.0f, 68.0f);
                ImGui::SliderFloat("Hook Drop (m)", &hookDrop, 0.8f, 3.8f);
            }
            ImGui::End();
        }});

        const GpuImageHandle frame = hub.cmdBlendImages(sceneImg, {{.image = uiOverlay}});
        if (smoke && ticks == 1) {
            std::filesystem::create_directories("export");
            hub.exportPng(frame, "export/crane_clay_preview.png");
        }
        hub.cmdPresentImage(win, frame);
        hub.submitAndReclaim();

        if (smoke && ++ticks >= 2) {
            break;
        }
    }

    hub.submitAndReclaim();
    return 0;
}
