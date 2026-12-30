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

constexpr std::uint32_t kWidth = 1920U;
constexpr std::uint32_t kHeight = 1080U;
constexpr std::uint32_t kFps = 60U;
constexpr std::uint32_t kActFrames = 360U; // 6.0 seconds per act
constexpr std::uint32_t kTotalFrames = kActFrames * 3U; // 18.0 seconds total
constexpr double kPi = 3.14159265358979323846;

// 2D orthographic world bounds: [-8, +8] x [-4.5, +4.5] (16:9 exact match)
constexpr double kHalfW = 8.0;
constexpr double kHalfH = 4.5;

using VectorArtId = std::uint32_t;

double quatToAngleZ(const std::array<double, 4>& q) {
    // q = {x, y, z, w}
    const double siny = 2.0 * (q[3] * q[2] + q[0] * q[1]);
    const double cosy = 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]);
    return std::atan2(siny, cosy);
}

// Helper: 2D circle polyline in XY plane at given z
Polyline3d makeCircle2D(double cx, double cy, double r, int segments, double z, VectorArtId artId) {
    std::vector<Point3d> pts;
    pts.reserve(static_cast<std::size_t>(segments) + 1U);
    for (int i = 0; i <= segments; ++i) {
        const double a = (static_cast<double>(i) / static_cast<double>(segments)) * 2.0 * kPi;
        pts.push_back({cx + r * std::cos(a), cy + r * std::sin(a), z});
    }
    return Polyline3d::fromPoints(pts).withVectorArt(artId);
}

// Helper: 2D arc polyline in XY plane
Polyline3d makeArc2D(double cx, double cy, double r, double a0, double a1, int segments, double z, VectorArtId artId) {
    std::vector<Point3d> pts;
    pts.reserve(static_cast<std::size_t>(segments) + 1U);
    for (int i = 0; i <= segments; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(segments);
        const double a = a0 + (a1 - a0) * t;
        pts.push_back({cx + r * std::cos(a), cy + r * std::sin(a), z});
    }
    return Polyline3d::fromPoints(pts).withVectorArt(artId);
}

// Helper: 2D line segment in XY plane
Polyline3d makeSegment2D(double x0, double y0, double x1, double y1, double z, VectorArtId artId) {
    return Polyline3d::fromPoints({{x0, y0, z}, {x1, y1, z}}).withVectorArt(artId);
}

// Helper: 2D filled flat rectangle (thin box in XY plane)
Mesh3d makeRect2D(double cx, double cy, double w, double h, double angleRad, double z, VectorArtId artId) {
    const double deg = angleRad * (180.0 / kPi);
    return Mesh3d::box({.x = w, .y = h, .z = 0.04}, true)
        .rotate({.z = deg})
        .translate({.x = cx, .y = cy, .z = z})
        .withVectorArt(artId);
}

// Helper: 2D filled disk (cylinder already has axis along Z in XY plane)
Mesh3d makeDisk2D(double cx, double cy, double r, double z, VectorArtId artId) {
    return Mesh3d::cylinder(r, 0.04, 48, true)
        .translate({.x = cx, .y = cy, .z = z})
        .withVectorArt(artId);
}

// Helper: 2D hollow ring (torus already lies in XY plane)
Mesh3d makeRing2D(double cx, double cy, double majorR, double tubeR, double z, VectorArtId artId) {
    return Mesh3d::torus(majorR, tubeR, 48)
        .translate({.x = cx, .y = cy, .z = z})
        .withVectorArt(artId);
}

// Helper: 2D arrow (shaft + V-head)
void appendArrow2D(std::vector<DrawItem>& items,
                   double x0, double y0, double x1, double y1,
                   double headLen, double z, VectorArtId artId) {
    const double dx = x1 - x0;
    const double dy = y1 - y0;
    const double len = std::hypot(dx, dy);
    if (len < 1e-4) return;
    const double ux = dx / len;
    const double uy = dy / len;
    const double px = -uy;
    const double py = ux;
    const double hl = std::min(headLen, len * 0.45);
    const double hw = hl * 0.45;
    items.push_back({.geometry = makeSegment2D(x0, y0, x1, y1, z, artId)});
    items.push_back({.geometry = Polyline3d::fromPoints({
        {x1 - ux * hl + px * hw, y1 - uy * hl + py * hw, z},
        {x1, y1, z},
        {x1 - ux * hl - px * hw, y1 - uy * hl - py * hw, z},
    }).withVectorArt(artId)});
}

// Subtle 2D engineering blueprint grid
void appendGrid2D(std::vector<DrawItem>& items, VectorArtId minorArt, VectorArtId majorArt) {
    for (int x = -8; x <= 8; ++x) {
        items.push_back({.geometry = makeSegment2D(
            static_cast<double>(x), -kHalfH, static_cast<double>(x), kHalfH,
            -2.0, (x % 2 == 0) ? majorArt : minorArt)});
    }
    for (int y = -4; y <= 4; ++y) {
        items.push_back({.geometry = makeSegment2D(
            -kHalfW, static_cast<double>(y), kHalfW, static_cast<double>(y),
            -2.0, (y % 2 == 0) ? majorArt : minorArt)});
    }
}

// Render Shadow UI overlay layer to transparent GpuImageHandle
GpuImageHandle renderShadowOverlay(GraphicsHub& hub, const Element& root) {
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

// Build top header HUD using Shadow UI
Element makeHeaderHud(const std::string& actBadge,
                      const std::string& title,
                      const std::string& formula,
                      const std::string& engineBadge,
                      std::string_view accentHex,
                      const std::string& footerLeft,
                      const std::string& footerMid,
                      const std::string& footerRight,
                      double progress01) {
    auto topBar = Row(
        Column(
            Row(
                Badge(actBadge)
                    .background(accentHex)
                    .color("#081018")
                    .fontSize(15_px)
                    .fontWeight(FontWeight::Bold),
                Badge(engineBadge)
                    .background("#142238")
                    .color("#93C5FD")
                    .border(1_px, "#2E4A73")
                    .fontSize(15_px)
                    .fontWeight(FontWeight::Bold)
            ).gap(12_px),
            Text(title)
                .fontSize(30_px)
                .fontWeight(FontWeight::Bold)
                .color("#F8FAFC")
        ).gap(8_px),
        Spacer(),
        Box(
            Text(formula)
                .fontSize(26_px)
                .fontWeight(FontWeight::Bold)
                .color(accentHex)
        )
        .padding(14_px, 24_px)
        .background("#0D1729E0")
        .border(1.5_px, accentHex)
        .radius(14_px)
    )
    .width(100_pct)
    .align(Align::Center)
    .padding(20_px, 36_px)
    .background("#08101DE6")
    .border(1_px, "#1E2D45");

    auto bottomBar = Column(
        Row(
            Text(footerLeft).fontSize(19_px).fontWeight(FontWeight::SemiBold).color("#38BDF8"),
            Spacer(),
            Text(footerMid).fontSize(19_px).fontWeight(FontWeight::SemiBold).color("#FBBF24"),
            Spacer(),
            Text(footerRight).fontSize(19_px).fontWeight(FontWeight::SemiBold).color("#F472B6")
        )
        .width(100_pct)
        .align(Align::Center),
        Progress(progress01)
            .height(6_px)
            .radius(3_px)
            .foreground(accentHex)
            .background("#17253D")
    )
    .width(100_pct)
    .gap(10_px)
    .padding(14_px, 36_px)
    .background("#08101DE6")
    .border(1_px, "#1E2D45");

    return Column(
        topBar,
        Spacer(),
        bottomBar
    )
    .width(1920_px)
    .height(1080_px)
    .fontFamily("Noto Sans CJK SC");
}

} // namespace

int main() {
    std::filesystem::create_directories("output");
    const std::string outVideo = "output/moment_of_inertia_2d.mp4";

    const PhysicsCachePolicy cachePolicy{};

    // =========================================================================
    // SIMULATION 1: Box2D v3 — Same Mass, Different Radius (I = sum m r^2)
    // =========================================================================
    std::cout << "[1/3] Simulating Act 1 in Box2D v3 (Barbell Mass Distribution)...\n";
    constexpr double kBarLen = 3.8;
    constexpr double kSmallR = 0.45;
    constexpr double kLargeR = 1.65;
    constexpr double kPivotY = 0.75;
    constexpr double kLeftPivotX = -3.9;
    constexpr double kRightPivotX = 3.9;

    const auto box2dResult = PhysicsScene2D{}
        .withGravity({0.0, 0.0})
        .withFixedTimeStep(1.0 / 60.0)
        .withSubSteps(8U)
        .withCache(cachePolicy)
        // Static pivot anchors for Box2D revolute joints
        .addBody("pivotL", {.motionType = BodyMotionType::Static,
                            .shape = {.kind = Shape2DKind::Circle, .radius = 0.02},
                            .position = {kLeftPivotX, kPivotY}})
        .addBody("pivotR", {.motionType = BodyMotionType::Static,
                            .shape = {.kind = Shape2DKind::Circle, .radius = 0.02},
                            .position = {kRightPivotX, kPivotY}})
        // Left barbell: compact mass distribution (small I)
        .addBody("barL", {.motionType = BodyMotionType::Dynamic,
                          .shape = {.kind = Shape2DKind::Box, .halfWidth = kBarLen * 0.5, .halfHeight = 0.07},
                          .position = {kLeftPivotX, kPivotY},
                          .density = 0.4,
                          .angularDamping = 0.0})
        .addBody("massL1", {.motionType = BodyMotionType::Dynamic,
                            .shape = {.kind = Shape2DKind::Box, .halfWidth = 0.26, .halfHeight = 0.26},
                            .position = {kLeftPivotX - kSmallR, kPivotY},
                            .density = 12.0,
                            .angularDamping = 0.0})
        .addBody("massL2", {.motionType = BodyMotionType::Dynamic,
                            .shape = {.kind = Shape2DKind::Box, .halfWidth = 0.26, .halfHeight = 0.26},
                            .position = {kLeftPivotX + kSmallR, kPivotY},
                            .density = 12.0,
                            .angularDamping = 0.0})
        .addJoint("pivotL", "barL", {.kind = Joint2DKind::Revolute,
                                     .anchorAMeters = {kLeftPivotX, kPivotY},
                                     .enableMotor = true,
                                     .motorSpeed = 12.0,
                                     .motorMaxForceOrTorque = 12.0})
        .addJoint("barL", "massL1", {.kind = Joint2DKind::Weld, .anchorAMeters = {kLeftPivotX - kSmallR, kPivotY}})
        .addJoint("barL", "massL2", {.kind = Joint2DKind::Weld, .anchorAMeters = {kLeftPivotX + kSmallR, kPivotY}})
        // Right barbell: spread-out mass distribution (large I, IDENTICAL mass & torque!)
        .addBody("barR", {.motionType = BodyMotionType::Dynamic,
                          .shape = {.kind = Shape2DKind::Box, .halfWidth = kBarLen * 0.5, .halfHeight = 0.07},
                          .position = {kRightPivotX, kPivotY},
                          .density = 0.4,
                          .angularDamping = 0.0})
        .addBody("massR1", {.motionType = BodyMotionType::Dynamic,
                            .shape = {.kind = Shape2DKind::Box, .halfWidth = 0.26, .halfHeight = 0.26},
                            .position = {kRightPivotX - kLargeR, kPivotY},
                            .density = 12.0,
                            .angularDamping = 0.0})
        .addBody("massR2", {.motionType = BodyMotionType::Dynamic,
                            .shape = {.kind = Shape2DKind::Box, .halfWidth = 0.26, .halfHeight = 0.26},
                            .position = {kRightPivotX + kLargeR, kPivotY},
                            .density = 12.0,
                            .angularDamping = 0.0})
        .addJoint("pivotR", "barR", {.kind = Joint2DKind::Revolute,
                                     .anchorAMeters = {kRightPivotX, kPivotY},
                                     .enableMotor = true,
                                     .motorSpeed = 12.0,
                                     .motorMaxForceOrTorque = 12.0})
        .addJoint("barR", "massR1", {.kind = Joint2DKind::Weld, .anchorAMeters = {kRightPivotX - kLargeR, kPivotY}})
        .addJoint("barR", "massR2", {.kind = Joint2DKind::Weld, .anchorAMeters = {kRightPivotX + kLargeR, kPivotY}})
        .simulate(kActFrames);

    // =========================================================================
    // SIMULATION 2: Project Chrono 10.0.0 — Shape Factor Torsion Pendulums
    // Solid Sphere (2/5 mR^2) vs Solid Disk (1/2 mR^2) vs Hollow Ring (1 mR^2)
    // =========================================================================
    std::cout << "[2/3] Simulating Act 2 in Project Chrono 10.0.0 (Torsional RSDA Oscillators)...\n";
    constexpr double kRotorM = 4.0;
    constexpr double kRotorR = 0.90;
    constexpr double kISphere = 0.4 * kRotorM * kRotorR * kRotorR; // 1.296
    constexpr double kIDisk = 0.5 * kRotorM * kRotorR * kRotorR;   // 1.620
    constexpr double kIRing = 1.0 * kRotorM * kRotorR * kRotorR;   // 3.240
    constexpr std::uint32_t kChronoSub = 4U; // 240 Hz internal -> 60 fps display

    const auto chronoResult = ChronoScene3D{}
        .withGravity({0.0, 0.0, 0.0})
        .withTimeStep(1.0 / (static_cast<double>(kFps) * static_cast<double>(kChronoSub)))
        .withCache(cachePolicy)
        .addBody("sphere", {.massKg = kRotorM, .positionMeters = {-4.6, 1.0, 0.0}, .inertiaDiagKgM2 = {kISphere, kISphere, kISphere}})
        .addBody("disk", {.massKg = kRotorM, .positionMeters = {0.0, 1.0, 0.0}, .inertiaDiagKgM2 = {kIDisk, kIDisk, kIDisk}})
        .addBody("ring", {.massKg = kRotorM, .positionMeters = {4.6, 1.0, 0.0}, .inertiaDiagKgM2 = {kIRing, kIRing, kIRing}})
        .addRevoluteJoint("", "sphere", {-4.6, 1.0, 0.0}, {0.0, 0.0, 1.0})
        .addRevoluteJoint("", "disk", {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0})
        .addRevoluteJoint("", "ring", {4.6, 1.0, 0.0}, {0.0, 0.0, 1.0})
        .addRotationalSpringDamper("", "sphere", {-4.6, 1.0, 0.0}, 16.0, 0.12, 2.2, {0.0, 0.0, 1.0})
        .addRotationalSpringDamper("", "disk", {0.0, 1.0, 0.0}, 16.0, 0.12, 2.2, {0.0, 0.0, 1.0})
        .addRotationalSpringDamper("", "ring", {4.6, 1.0, 0.0}, 16.0, 0.12, 2.2, {0.0, 0.0, 1.0})
        .simulate(kActFrames * kChronoSub);

    // =========================================================================
    // SIMULATION 3: Jolt Physics — Inclined Plane Rolling Race (2D XY projection)
    // Frictionless Slider vs Solid Sphere (2/5 mR^2) vs Solid Cylinder (1/2 mR^2)
    // =========================================================================
    std::cout << "[3/3] Simulating Act 3 in Jolt Physics (Inclined Ramp Rolling Race)...\n";
    constexpr double kRampDeg = -17.0;
    constexpr double kRampRad = kRampDeg * (kPi / 180.0);
    constexpr double kRampLen = 14.5;
    constexpr double kRampThick = 0.24;
    constexpr double kRampCenterX = 0.0;
    constexpr double kRampCenterY = -0.35;
    constexpr double kRollR = 0.42;
    const double rampNx = -std::sin(kRampRad);
    const double rampNy = std::cos(kRampRad);
    const double rampTx = std::cos(kRampRad);
    const double rampTy = std::sin(kRampRad);
    const double startAlong = -6.0;
    const double startX = kRampCenterX + startAlong * rampTx + (kRampThick * 0.5 + kRollR + 0.01) * rampNx;
    const double startY = kRampCenterY + startAlong * rampTy + (kRampThick * 0.5 + kRollR + 0.01) * rampNy;

    const std::array<double, 4> qRamp{0.0, 0.0, std::sin(kRampRad * 0.5), std::cos(kRampRad * 0.5)};
    const std::array<double, 4> qCylX{std::sin(kPi * 0.25), 0.0, 0.0, std::cos(kPi * 0.25)};

    const auto joltResult = PhysicsScene3D{}
        .withGravity({0.0, -9.81, 0.0})
        .withFixedTimeStep(1.0 / 120.0)
        .withCache(cachePolicy)
        // Three parallel non-colliding tracks along Z (-4, 0, +4) projected onto 2D XY
        .addBody("rampSlider", {.motionType = BodyMotionType::Static,
                                .shape = {.kind = Shape3DKind::Box, .halfExtents = {kRampLen * 0.5, kRampThick * 0.5, 0.8}},
                                .position = {kRampCenterX, kRampCenterY, -4.0},
                                .rotationQuat = qRamp,
                                .friction = 0.0, .restitution = 0.0})
        .addBody("rampSphere", {.motionType = BodyMotionType::Static,
                                .shape = {.kind = Shape3DKind::Box, .halfExtents = {kRampLen * 0.5, kRampThick * 0.5, 0.8}},
                                .position = {kRampCenterX, kRampCenterY, 0.0},
                                .rotationQuat = qRamp,
                                .friction = 0.95, .restitution = 0.0})
        .addBody("rampCyl", {.motionType = BodyMotionType::Static,
                             .shape = {.kind = Shape3DKind::Box, .halfExtents = {kRampLen * 0.5, kRampThick * 0.5, 0.8}},
                             .position = {kRampCenterX, kRampCenterY, 4.0},
                             .rotationQuat = qRamp,
                             .friction = 0.95, .restitution = 0.0})
        // 1. Frictionless Slider (no rotational energy loss: a = g sin(theta))
        .addBody("slider", {.motionType = BodyMotionType::Dynamic,
                            .shape = {.kind = Shape3DKind::Box, .halfExtents = {kRollR, kRollR, 0.25}},
                            .position = {startX, startY, -4.0},
                            .rotationQuat = qRamp,
                            .massKg = 3.0, .friction = 0.0, .restitution = 0.0,
                            .linearDamping = 0.0, .angularDamping = 0.0})
        // 2. Solid Sphere (I = 2/5 mR^2 -> a = 5/7 g sin(theta))
        .addBody("sphere", {.motionType = BodyMotionType::Dynamic,
                            .shape = {.kind = Shape3DKind::Sphere, .radius = kRollR},
                            .position = {startX, startY, 0.0},
                            .massKg = 3.0, .friction = 0.95, .restitution = 0.0,
                            .linearDamping = 0.0, .angularDamping = 0.0})
        // 3. Solid Cylinder (I = 1/2 mR^2 -> a = 2/3 g sin(theta))
        .addBody("cyl", {.motionType = BodyMotionType::Dynamic,
                         .shape = {.kind = Shape3DKind::Cylinder, .radius = kRollR, .halfHeight = 0.25},
                         .position = {startX, startY, 4.0},
                         .rotationQuat = qCylX,
                         .massKg = 3.0, .friction = 0.95, .restitution = 0.0,
                         .linearDamping = 0.0, .angularDamping = 0.0})
        .simulate(kActFrames * 2U); // 120 Hz -> sample every 2 steps for 60 fps

    // =========================================================================
    // VECTOR ART PALETTE (2D Unlit Technical Vector Aesthetics)
    // =========================================================================
    ArtStore art;
    const auto gridMinorArt = art.addVectorArt(VectorArtNode{
        .primaryColor = {0.10F, 0.16F, 0.26F, 1.0F}, .strokeWidthPx = 1.0F, .enableLighting = false});
    const auto gridMajorArt = art.addVectorArt(VectorArtNode{
        .primaryColor = {0.16F, 0.25F, 0.40F, 1.0F}, .strokeWidthPx = 1.6F, .enableLighting = false});
    const auto axisLineArt = art.addVectorArt(VectorArtNode{
        .primaryColor = {0.35F, 0.47F, 0.65F, 1.0F}, .strokeWidthPx = 2.0F, .enableLighting = false});

    const auto cyanFillArt = art.addVectorArt(VectorArtNode{
        .primaryColor = {0.15F, 0.76F, 0.98F, 1.0F}, .enableLighting = false});
    const auto cyanLineArt = art.addVectorArt(VectorArtNode{
        .primaryColor = {0.22F, 0.85F, 1.0F, 1.0F}, .strokeWidthPx = 3.5F, .glowIntensity = 0.55F, .enableLighting = false});
    const auto cyanTrailArt = art.addVectorArt(VectorArtNode{
        .primaryColor = {0.15F, 0.72F, 0.98F, 1.0F}, .strokeWidthPx = 2.2F, .glowIntensity = 0.35F, .enableLighting = false});

    const auto amberFillArt = art.addVectorArt(VectorArtNode{
        .primaryColor = {0.98F, 0.68F, 0.16F, 1.0F}, .enableLighting = false});
    const auto amberLineArt = art.addVectorArt(VectorArtNode{
        .primaryColor = {1.0F, 0.76F, 0.24F, 1.0F}, .strokeWidthPx = 3.5F, .glowIntensity = 0.55F, .enableLighting = false});

    const auto pinkFillArt = art.addVectorArt(VectorArtNode{
        .primaryColor = {0.96F, 0.34F, 0.58F, 1.0F}, .enableLighting = false});
    const auto pinkLineArt = art.addVectorArt(VectorArtNode{
        .primaryColor = {1.0F, 0.44F, 0.68F, 1.0F}, .strokeWidthPx = 3.5F, .glowIntensity = 0.55F, .enableLighting = false});

    const auto greenFillArt = art.addVectorArt(VectorArtNode{
        .primaryColor = {0.22F, 0.88F, 0.56F, 1.0F}, .enableLighting = false});
    const auto greenLineArt = art.addVectorArt(VectorArtNode{
        .primaryColor = {0.30F, 0.96F, 0.64F, 1.0F}, .strokeWidthPx = 3.5F, .glowIntensity = 0.55F, .enableLighting = false});

    const auto slateBarArt = art.addVectorArt(VectorArtNode{
        .primaryColor = {0.58F, 0.68F, 0.82F, 1.0F}, .enableLighting = false});
    const auto hubPivotArt = art.addVectorArt(VectorArtNode{
        .primaryColor = {0.95F, 0.98F, 1.0F, 1.0F}, .enableLighting = false});
    const auto rampArt = art.addVectorArt(VectorArtNode{
        .primaryColor = {0.20F, 0.28F, 0.42F, 1.0F}, .enableLighting = false});
    const auto spokeArt = art.addVectorArt(VectorArtNode{
        .primaryColor = {0.06F, 0.09F, 0.15F, 1.0F}, .strokeWidthPx = 3.2F, .enableLighting = false});

    // =========================================================================
    // GRAPHICS HUB + VIDEO ENCODER
    // =========================================================================
    GraphicsHub hub({.enableValidation = false});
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

    const Camera3DConfig orthoCam{
        .projection = CameraProjection::Orthographic,
        .eyePositionMeters = {0.0, 0.0, 10.0},
        .targetPositionMeters = {0.0, 0.0, 0.0},
        .upDirection = {0.0, 1.0, 0.0},
        .nearClipPlaneMeters = 0.1,
        .farClipPlaneMeters = 50.0,
        .orthoLeftMeters = -kHalfW,
        .orthoRightMeters = kHalfW,
        .orthoBottomMeters = -kHalfH,
        .orthoTopMeters = kHalfH,
        .orthographicViewHeightMeters = kHalfH * 2.0,
    };

    // Pre-extract histories for real-time 2D Vector curve plotting
    std::vector<double> act1OmegaL(kActFrames, 0.0), act1OmegaR(kActFrames, 0.0);
    for (std::uint32_t i = 0; i < kActFrames; ++i) {
        if (const auto* bL = box2dResult.findBody(i, "barL")) act1OmegaL[i] = bL->angularVelocity;
        if (const auto* bR = box2dResult.findBody(i, "barR")) act1OmegaR[i] = bR->angularVelocity;
    }

    std::vector<double> act2ThetaS(kActFrames, 0.0), act2ThetaD(kActFrames, 0.0), act2ThetaR(kActFrames, 0.0);
    auto unwrapSeries = [](std::vector<double>& series) {
        for (std::size_t i = 1; i < series.size(); ++i) {
            double d = series[i] - series[i - 1];
            while (d > kPi) { d -= 2.0 * kPi; }
            while (d < -kPi) { d += 2.0 * kPi; }
            series[i] = series[i - 1] + d;
        }
    };
    for (std::uint32_t i = 0; i < kActFrames; ++i) {
        const std::uint32_t cf = i * kChronoSub;
        if (const auto* s = chronoResult.findBody(cf, "sphere")) act2ThetaS[i] = quatToAngleZ(s->rotationQuat);
        if (const auto* d = chronoResult.findBody(cf, "disk")) act2ThetaD[i] = quatToAngleZ(d->rotationQuat);
        if (const auto* r = chronoResult.findBody(cf, "ring")) act2ThetaR[i] = quatToAngleZ(r->rotationQuat);
    }
    unwrapSeries(act2ThetaS);
    unwrapSeries(act2ThetaD);
    unwrapSeries(act2ThetaR);

    std::cout << "Rendering " << kTotalFrames << " frames (" << kWidth << "x" << kHeight << " @ " << kFps << " fps)...\n";

    for (std::uint32_t frame = 0; frame < kTotalFrames; ++frame) {
        const std::uint32_t act = frame / kActFrames;
        const std::uint32_t localF = frame % kActFrames;
        const double totalProgress = static_cast<double>(frame + 1U) / static_cast<double>(kTotalFrames);

        std::vector<DrawItem> items;
        items.reserve(160U);
        appendGrid2D(items, gridMinorArt, gridMajorArt);

        Element hud;

        if (act == 0U) {
            // -----------------------------------------------------------------
            // ACT 1: Box2D v3 — Barbell Mass Distribution (I = sum m r^2)
            // -----------------------------------------------------------------
            const auto* barL = box2dResult.findBody(localF, "barL");
            const auto* barR = box2dResult.findBody(localF, "barR");
            const double angL = barL ? barL->angleRad : 0.0;
            const double angR = barR ? barR->angleRad : 0.0;
            const double wL = act1OmegaL[localF];
            const double wR = act1OmegaR[localF];

            // Outer reference rings showing radius of mass concentration
            items.push_back({.geometry = makeCircle2D(kLeftPivotX, kPivotY, kSmallR, 64, -1.0, cyanTrailArt)});
            items.push_back({.geometry = makeCircle2D(kRightPivotX, kPivotY, kLargeR, 64, -1.0, amberLineArt)});
            items.push_back({.geometry = makeCircle2D(kLeftPivotX, kPivotY, kBarLen * 0.5, 72, -1.2, gridMajorArt)});
            items.push_back({.geometry = makeCircle2D(kRightPivotX, kPivotY, kBarLen * 0.5, 72, -1.2, gridMajorArt)});

            // Left barbell (small I)
            items.push_back({.geometry = makeRect2D(kLeftPivotX, kPivotY, kBarLen, 0.14, angL, 0.0, slateBarArt)});
            const double lx1 = kLeftPivotX - kSmallR * std::cos(angL);
            const double ly1 = kPivotY - kSmallR * std::sin(angL);
            const double lx2 = kLeftPivotX + kSmallR * std::cos(angL);
            const double ly2 = kPivotY + kSmallR * std::sin(angL);
            items.push_back({.geometry = makeRect2D(lx1, ly1, 0.52, 0.52, angL, 0.1, cyanFillArt)});
            items.push_back({.geometry = makeRect2D(lx2, ly2, 0.52, 0.52, angL, 0.1, cyanFillArt)});
            items.push_back({.geometry = makeDisk2D(kLeftPivotX, kPivotY, 0.15, 0.2, hubPivotArt)});

            // Tangential velocity vector arrow on left barbell tip
            const double tipLX = kLeftPivotX + (kBarLen * 0.5) * std::cos(angL);
            const double tipLY = kPivotY + (kBarLen * 0.5) * std::sin(angL);
            const double vScaleL = std::clamp(wL * 0.14, 0.0, 1.8);
            appendArrow2D(items, tipLX, tipLY,
                          tipLX - std::sin(angL) * vScaleL,
                          tipLY + std::cos(angL) * vScaleL,
                          0.22, 0.3, cyanLineArt);

            // Right barbell (large I)
            items.push_back({.geometry = makeRect2D(kRightPivotX, kPivotY, kBarLen, 0.14, angR, 0.0, slateBarArt)});
            const double rx1 = kRightPivotX - kLargeR * std::cos(angR);
            const double ry1 = kPivotY - kLargeR * std::sin(angR);
            const double rx2 = kRightPivotX + kLargeR * std::cos(angR);
            const double ry2 = kPivotY + kLargeR * std::sin(angR);
            items.push_back({.geometry = makeRect2D(rx1, ry1, 0.52, 0.52, angR, 0.1, amberFillArt)});
            items.push_back({.geometry = makeRect2D(rx2, ry2, 0.52, 0.52, angR, 0.1, amberFillArt)});
            items.push_back({.geometry = makeDisk2D(kRightPivotX, kPivotY, 0.15, 0.2, hubPivotArt)});

            const double tipRX = kRightPivotX + (kBarLen * 0.5) * std::cos(angR);
            const double tipRY = kPivotY + (kBarLen * 0.5) * std::sin(angR);
            const double vScaleR = std::clamp(wR * 0.14, 0.0, 1.8);
            appendArrow2D(items, tipRX, tipRY,
                          tipRX - std::sin(angR) * vScaleR,
                          tipRY + std::cos(angR) * vScaleR,
                          0.22, 0.3, amberLineArt);

            // Live 2D Vector omega(t) plot at bottom center [-5.5, +5.5] x [-3.4, -1.6]
            const double px0 = -5.5, px1 = 5.5, py0 = -3.35, py1 = -1.65;
            items.push_back({.geometry = makeSegment2D(px0, py0, px1, py0, 0.0, axisLineArt)});
            items.push_back({.geometry = makeSegment2D(px0, py0, px0, py1, 0.0, axisLineArt)});
            if (localF >= 1U) {
                std::vector<Point3d> curveL, curveR;
                curveL.reserve(localF + 1U);
                curveR.reserve(localF + 1U);
                for (std::uint32_t k = 0; k <= localF; ++k) {
                    const double x = px0 + (px1 - px0) * (static_cast<double>(k) / static_cast<double>(kActFrames - 1U));
                    const double yL = py0 + (py1 - py0) * std::clamp(act1OmegaL[k] / 13.0, 0.0, 1.0);
                    const double yR = py0 + (py1 - py0) * std::clamp(act1OmegaR[k] / 13.0, 0.0, 1.0);
                    curveL.push_back({x, yL, 0.2});
                    curveR.push_back({x, yR, 0.2});
                }
                items.push_back({.geometry = Polyline3d::fromPoints(curveL).withVectorArt(cyanLineArt)});
                items.push_back({.geometry = Polyline3d::fromPoints(curveR).withVectorArt(amberLineArt)});
            }

            hud = makeHeaderHud(
                "ACT 1 · 质量分布",
                "什么是转动惯量？相同质量与力矩，质量越靠近转轴越容易加速",
                "I = Σ mᵢ rᵢ²   |   α = τ / I",
                "Box2D v3 · 2D 刚体求解",
                "#38BDF8",
                std::format("左：近轴质量 r=0.45m  |  ω = {:.2f} rad/s", wL),
                std::format("相同恒定驱动力矩 τ = 12.0 N·m"),
                std::format("右：远端质量 r=1.65m  |  ω = {:.2f} rad/s", wR),
                totalProgress);
        } else if (act == 1U) {
            // -----------------------------------------------------------------
            // ACT 2: Project Chrono 10.0.0 — Solid Sphere vs Disk vs Hollow Ring
            // -----------------------------------------------------------------
            const double thS = act2ThetaS[localF];
            const double thD = act2ThetaD[localF];
            const double thR = act2ThetaR[localF];
            constexpr double yC = 0.95;
            constexpr double rVis = 1.25;

            auto drawRotor = [&](double cx, double theta, int kind, VectorArtId fillId, VectorArtId lineId) {
                // Target equilibrium marker (theta = 2.2 rad)
                items.push_back({.geometry = makeSegment2D(
                    cx, yC, cx + (rVis + 0.35) * std::cos(2.2), yC + (rVis + 0.35) * std::sin(2.2), -0.5, axisLineArt)});
                // Torsion displacement arc
                items.push_back({.geometry = makeArc2D(cx, yC, rVis + 0.22, 0.0, theta, 48, 0.1, lineId)});
                if (kind == 0) {
                    // Solid Sphere cross-section (dense core + inner concentric highlight)
                    items.push_back({.geometry = makeDisk2D(cx, yC, rVis, 0.0, fillId)});
                    items.push_back({.geometry = makeCircle2D(cx, yC, rVis * 0.55, 48, 0.1, spokeArt)});
                    items.push_back({.geometry = makeCircle2D(cx, yC, rVis * 0.25, 36, 0.1, spokeArt)});
                } else if (kind == 1) {
                    // Solid Disk (uniform density)
                    items.push_back({.geometry = makeDisk2D(cx, yC, rVis, 0.0, fillId)});
                    items.push_back({.geometry = makeCircle2D(cx, yC, rVis, 64, 0.1, lineId)});
                } else {
                    // Hollow Ring (all mass concentrated on outer rim)
                    items.push_back({.geometry = makeRing2D(cx, yC, rVis * 0.90, 0.18, 0.0, fillId)});
                }
                // Rotating radial spoke + pointer arrow
                for (int s = 0; s < 4; ++s) {
                    const double a = theta + static_cast<double>(s) * (kPi * 0.5);
                    items.push_back({.geometry = makeSegment2D(
                        cx, yC, cx + rVis * std::cos(a), yC + rVis * std::sin(a), 0.15, (s == 0) ? hubPivotArt : spokeArt)});
                }
                items.push_back({.geometry = makeDisk2D(cx, yC, 0.14, 0.25, hubPivotArt)});
            };

            drawRotor(-4.6, thS, 0, cyanFillArt, cyanLineArt);
            drawRotor(0.0, thD, 1, amberFillArt, amberLineArt);
            drawRotor(4.6, thR, 2, pinkFillArt, pinkLineArt);

            // Live 3-channel theta(t) waveform oscilloscope at bottom [-6.0, +6.0] x [-3.35, -1.25]
            const double px0 = -6.0, px1 = 6.0, py0 = -3.35, py1 = -1.25;
            const double pyMid = 0.5 * (py0 + py1);
            items.push_back({.geometry = makeSegment2D(px0, py0, px1, py0, 0.0, axisLineArt)});
            items.push_back({.geometry = makeSegment2D(px0, pyMid, px1, pyMid, -0.2, gridMajorArt)});
            items.push_back({.geometry = makeSegment2D(px0, py0, px0, py1, 0.0, axisLineArt)});
            if (localF >= 1U) {
                std::vector<Point3d> cS, cD, cR;
                cS.reserve(localF + 1U);
                cD.reserve(localF + 1U);
                cR.reserve(localF + 1U);
                for (std::uint32_t k = 0; k <= localF; ++k) {
                    const double x = px0 + (px1 - px0) * (static_cast<double>(k) / static_cast<double>(kActFrames - 1U));
                    cS.push_back({x, py0 + (py1 - py0) * std::clamp((act2ThetaS[k] + 0.3) / 4.8, 0.0, 1.0), 0.2});
                    cD.push_back({x, py0 + (py1 - py0) * std::clamp((act2ThetaD[k] + 0.3) / 4.8, 0.0, 1.0), 0.2});
                    cR.push_back({x, py0 + (py1 - py0) * std::clamp((act2ThetaR[k] + 0.3) / 4.8, 0.0, 1.0), 0.2});
                }
                items.push_back({.geometry = Polyline3d::fromPoints(cS).withVectorArt(cyanLineArt)});
                items.push_back({.geometry = Polyline3d::fromPoints(cD).withVectorArt(amberLineArt)});
                items.push_back({.geometry = Polyline3d::fromPoints(cR).withVectorArt(pinkLineArt)});
            }

            hud = makeHeaderHud(
                "ACT 2 · 几何形状因子",
                "同质量同半径：实心球 vs 实心圆盘 vs 空心圆环（扭摆简谐共振）",
                "T = 2π√(I / κ)   |   2/5 < 1/2 < 1",
                "Project Chrono 10.0 · RSDA 多体求解",
                "#FBBF24",
                std::format("实心球 I=2/5 mR²  |  θ={:.2f} rad", thS),
                std::format("实心圆盘 I=1/2 mR²  |  θ={:.2f} rad", thD),
                std::format("空心圆环 I=1.0 mR²  |  θ={:.2f} rad", thR),
                totalProgress);
        } else {
            // -----------------------------------------------------------------
            // ACT 3: Jolt Physics — Inclined Ramp Rolling Race
            // -----------------------------------------------------------------
            const std::uint32_t jf = localF * 2U;
            const auto* bSlide = joltResult.findBody(jf, "slider");
            const auto* bSph = joltResult.findBody(jf, "sphere");
            const auto* bCyl = joltResult.findBody(jf, "cyl");

            // Draw the 2D inclined ramp + finish line
            items.push_back({.geometry = makeRect2D(kRampCenterX, kRampCenterY, kRampLen, kRampThick, kRampRad, -0.5, rampArt)});
            items.push_back({.geometry = makeSegment2D(
                kRampCenterX - (kRampLen * 0.5) * rampTx, kRampCenterY - (kRampLen * 0.5) * rampTy + 0.14,
                kRampCenterX + (kRampLen * 0.5) * rampTx, kRampCenterY + (kRampLen * 0.5) * rampTy + 0.14,
                0.0, axisLineArt)});

            // Vertical offset slightly in 2D visual lanes OR exact physical overlay with distinct z & glowing outlines
            double sSlide = 0.0, sSph = 0.0, sCyl = 0.0;
            if (bSlide) {
                const double x = bSlide->position[0];
                const double y = bSlide->position[1];
                sSlide = (x - startX) * rampTx + (y - startY) * rampTy;
                items.push_back({.geometry = makeRect2D(x, y + 0.95, kRollR * 1.6, kRollR * 1.2, kRampRad, 0.1, greenFillArt)});
                appendArrow2D(items, x, y + 0.95, x + bSlide->linearVelocity[0] * 0.22, y + 0.95 + bSlide->linearVelocity[1] * 0.22, 0.22, 0.3, greenLineArt);
            }
            if (bSph) {
                const double x = bSph->position[0];
                const double y = bSph->position[1];
                const double ang = quatToAngleZ(bSph->rotationQuat);
                sSph = (x - startX) * rampTx + (y - startY) * rampTy;
                items.push_back({.geometry = makeDisk2D(x, y, kRollR, 0.2, cyanFillArt)});
                items.push_back({.geometry = makeCircle2D(x, y, kRollR * 0.52, 36, 0.25, spokeArt)});
                for (int s = 0; s < 4; ++s) {
                    const double a = ang + static_cast<double>(s) * (kPi * 0.5);
                    items.push_back({.geometry = makeSegment2D(x, y, x + kRollR * std::cos(a), y + kRollR * std::sin(a), 0.3, spokeArt)});
                }
                appendArrow2D(items, x, y, x + bSph->linearVelocity[0] * 0.22, y + bSph->linearVelocity[1] * 0.22, 0.22, 0.35, cyanLineArt);
            }
            if (bCyl) {
                const double x = bCyl->position[0];
                const double y = bCyl->position[1];
                const double ang = quatToAngleZ(bCyl->rotationQuat);
                sCyl = (x - startX) * rampTx + (y - startY) * rampTy;
                items.push_back({.geometry = makeRing2D(x, y - 0.95, kRollR * 0.78, 0.14, 0.2, pinkFillArt)});
                for (int s = 0; s < 4; ++s) {
                    const double a = ang + static_cast<double>(s) * (kPi * 0.5);
                    items.push_back({.geometry = makeSegment2D(x, y - 0.95, x + kRollR * std::cos(a), y - 0.95 + kRollR * std::sin(a), 0.3, hubPivotArt)});
                }
                appendArrow2D(items, x, y - 0.95, x + bCyl->linearVelocity[0] * 0.22, y - 0.95 + bCyl->linearVelocity[1] * 0.22, 0.22, 0.35, pinkLineArt);
            }

            // Visual lane guides for the 3 racers
            for (double dy : {0.95, 0.0, -0.95}) {
                items.push_back({.geometry = makeSegment2D(
                    kRampCenterX - (kRampLen * 0.46) * rampTx, kRampCenterY - (kRampLen * 0.46) * rampTy + dy,
                    kRampCenterX + (kRampLen * 0.46) * rampTx, kRampCenterY + (kRampLen * 0.46) * rampTy + dy,
                    -0.4, gridMajorArt)});
            }

            // Bottom progress bars comparing distance traveled along ramp
            const double bx0 = -6.2, bMaxW = 6.5;
            auto drawBar = [&](double y, double s, VectorArtId artId) {
                const double w = std::clamp((s / 12.0) * bMaxW, 0.08, bMaxW);
                items.push_back({.geometry = makeRect2D(bx0 + w * 0.5, y, w, 0.22, 0.0, 0.1, artId)});
            };
            drawBar(-2.55, sSlide, greenFillArt);
            drawBar(-2.90, sSph, cyanFillArt);
            drawBar(-3.25, sCyl, pinkFillArt);

            hud = makeHeaderHud(
                "ACT 3 · 斜坡滚落竞速",
                "重力势能如何分配？转动惯量越小，越少能量被“锁”在转动动能中",
                "mgh = ½mv² + ½Iω²",
                "Jolt Physics · 3D 接触滚动投影",
                "#F472B6",
                std::format("无摩擦滑块 (I=0)  位移={:.2f}m", std::max(0.0, sSlide)),
                std::format("实心球 (2/5 mR²)  位移={:.2f}m", std::max(0.0, sSph)),
                std::format("实心圆柱 (1/2 mR²)  位移={:.2f}m", std::max(0.0, sCyl)),
                totalProgress);
        }

        // 1. Render 2D scene via Vector Vulkan+Slang rasterizer
        const GpuImageHandle vecImg = hub.cmdDraw(DrawRequest{
            .width = kWidth,
            .height = kHeight,
            .art = &art,
            .items = std::move(items),
            .camera = orthoCam,
            .clearColor = {0.032F, 0.048F, 0.082F, 1.0F},
        });

        // 2. Render Shadow UI overlay and composite onto Vector frame
        const GpuImageHandle hudImg = renderShadowOverlay(hub, hud);
        const GpuImageHandle finalFrame = hub.cmdBlendImages(
            vecImg,
            {BlendLayer{.image = hudImg, .destTopLeftX = 0.0F, .destTopLeftY = 0.0F, .opacity = 1.0F}},
            kWidth,
            kHeight);

        // Export 3 representative preview frames (1 per act) for visual verification
        if (frame == 150U) hub.exportPng(finalFrame, "output/moi_act1_box2d.png");
        if (frame == 510U) hub.exportPng(finalFrame, "output/moi_act2_chrono.png");
        if (frame == 870U) hub.exportPng(finalFrame, "output/moi_act3_jolt.png");

        hub.cmdEncodeVideoFrame(encoder, finalFrame, static_cast<std::int64_t>(frame));
        hub.submitAndReclaim();

        if ((frame + 1U) % 180U == 0U) {
            std::cout << "  Encoded " << (frame + 1U) << " / " << kTotalFrames << " frames...\n";
        }
    }

    std::cout << "[DONE] Moment of Inertia 2D Vector video exported to: " << outVideo << "\n";
    return 0;
}
