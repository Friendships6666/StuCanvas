import std;
import stucanvas;

namespace {

using namespace stucanvas::art;
using namespace stucanvas::geometry;
using namespace stucanvas::graphics;

constexpr std::uint32_t kWidth = 752;  // 420p 16:9 (divisible by 4 for H264 yuv420p)
constexpr std::uint32_t kHeight = 420;
constexpr std::uint32_t kFps = 30;
constexpr std::uint64_t kTotalFrames = 300; // 10 seconds, 10 Turing steps @ 1s/step
constexpr double kPi = 3.14159265358979323846;

double clamp01(double v) { return std::clamp(v, 0.0, 1.0); }
double easeInOutCubic(double t) {
    const double x = clamp01(t);
    return (x < 0.5) ? (4.0 * x * x * x) : (1.0 - std::pow(-2.0 * x + 2.0, 3.0) * 0.5);
}
std::uint32_t loadRawRgbaTexture(ArtStore& store, const std::string& path, bool srgb) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs) {
        throw std::runtime_error("Failed to open texture file: " + path);
    }
    std::vector<std::uint8_t> bytes(512U * 512U * 4U);
    ifs.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    if (ifs.gcount() != static_cast<std::streamsize>(bytes.size())) {
        throw std::runtime_error("Incomplete texture file: " + path);
    }
    return store.addTextureRgba8({
        .width = 512,
        .height = 512,
        .rgba = std::move(bytes),
        .srgb = srgb,
        .wrapU = TextureWrap::Repeat,
        .wrapV = TextureWrap::Repeat,
    });
}

CyclesMaterialNode makePbrCyclesMaterial(std::uint32_t diffTex,
                                         std::uint32_t roughTex,
                                         std::uint32_t normTex,
                                         float metallic,
                                         float uvScale,
                                         std::array<float, 3> tint,
                                         float normalStrength) {
    CyclesMaterialNode mat;
    const auto texCoord = mat.graph.addNode({.type = "texture_coordinate"});
    const auto mapping = mat.graph.addNode({
        .type = "mapping",
        .inputs = {
            {.socket = "Type", .value = std::string("point")},
            {.socket = "Scale", .value = std::array<float, 3>{uvScale, uvScale, 1.0f}},
        },
    });
    const auto diffNode = mat.graph.addNode({
        .type = "image_texture",
        .inputs = {{.socket = "Extension", .value = std::string("periodic")}},
        .textureId = diffTex,
    });
    const auto tintMix = mat.graph.addNode({
        .type = "mix_color",
        .inputs = {
            {.socket = "Factor", .value = 0.45f},
            {.socket = "B", .value = tint},
        },
    });
    const auto roughNode = mat.graph.addNode({
        .type = "image_texture",
        .inputs = {{.socket = "Extension", .value = std::string("periodic")}},
        .textureId = roughTex,
    });
    const auto normTexNode = mat.graph.addNode({
        .type = "image_texture",
        .inputs = {{.socket = "Extension", .value = std::string("periodic")}},
        .textureId = normTex,
    });
    const auto normMap = mat.graph.addNode({
        .type = "normal_map",
        .inputs = {{.socket = "Strength", .value = normalStrength}},
    });
    const auto bsdf = mat.graph.addNode({
        .type = "principled_bsdf",
        .inputs = {
            {.socket = "Metallic", .value = metallic},
            {.socket = "IOR", .value = 1.5f},
        },
    });

    mat.graph.connect({.fromNode = texCoord, .output = "UV", .toNode = mapping, .input = "Vector"});
    mat.graph.connect({.fromNode = mapping, .output = "Vector", .toNode = diffNode, .input = "Vector"});
    mat.graph.connect({.fromNode = mapping, .output = "Vector", .toNode = roughNode, .input = "Vector"});
    mat.graph.connect({.fromNode = mapping, .output = "Vector", .toNode = normTexNode, .input = "Vector"});

    mat.graph.connect({.fromNode = diffNode, .output = "Color", .toNode = tintMix, .input = "A"});
    mat.graph.connect({.fromNode = tintMix, .output = "Result", .toNode = bsdf, .input = "Base Color"});
    mat.graph.connect({.fromNode = roughNode, .output = "Color", .toNode = bsdf, .input = "Roughness"});
    mat.graph.connect({.fromNode = normTexNode, .output = "Color", .toNode = normMap, .input = "Color"});
    mat.graph.connect({.fromNode = normMap, .output = "Normal", .toNode = bsdf, .input = "Normal"});
    mat.graph.connect({.fromNode = bsdf, .output = "BSDF", .input = "Surface"});
    return mat;
}

struct UvMesh {
    std::uint32_t nodeId{0};
    std::vector<float> uvs{};
};

// Box mesh with 1:1 world-scale UVs on all 6 faces (zero texture stretching)
UvMesh buildBoxWithWorldUvs(GeoArtDag& dag, double sx, double sy, double sz, std::uint32_t artId) {
    const double hx = sx * 0.5, hy = sy * 0.5, hz = sz * 0.5;
    std::vector<double> pos;
    std::vector<float> uvs;
    std::vector<std::uint32_t> idx;

    auto addQuad = [&](std::array<double, 3> p0,
                       std::array<double, 3> p1,
                       std::array<double, 3> p2,
                       std::array<double, 3> p3,
                       double uw,
                       double vh) {
        const std::uint32_t base = static_cast<std::uint32_t>(pos.size() / 3);
        for (const auto& p : {p0, p1, p2, p3}) {
            pos.push_back(p[0]); pos.push_back(p[1]); pos.push_back(p[2]);
        }
        uvs.push_back(0.0f); uvs.push_back(0.0f);
        uvs.push_back(static_cast<float>(uw)); uvs.push_back(0.0f);
        uvs.push_back(static_cast<float>(uw)); uvs.push_back(static_cast<float>(vh));
        uvs.push_back(0.0f); uvs.push_back(static_cast<float>(vh));
        idx.push_back(base + 0); idx.push_back(base + 1); idx.push_back(base + 2);
        idx.push_back(base + 0); idx.push_back(base + 2); idx.push_back(base + 3);
    };

    addQuad({-hx, -hy, hz}, {hx, -hy, hz}, {hx, hy, hz}, {-hx, hy, hz}, sx, sy);
    addQuad({hx, -hy, -hz}, {-hx, -hy, -hz}, {-hx, hy, -hz}, {hx, hy, -hz}, sx, sy);
    addQuad({hx, -hy, hz}, {hx, -hy, -hz}, {hx, hy, -hz}, {hx, hy, hz}, sz, sy);
    addQuad({-hx, -hy, -hz}, {-hx, -hy, hz}, {-hx, hy, hz}, {-hx, hy, -hz}, sz, sy);
    addQuad({-hx, hy, hz}, {hx, hy, hz}, {hx, hy, -hz}, {-hx, hy, -hz}, sx, sz);
    addQuad({-hx, -hy, -hz}, {hx, -hy, -hz}, {hx, -hy, hz}, {-hx, -hy, hz}, sx, sz);

    UvMesh m;
    m.nodeId = dag.createMesh3(Mesh3Desc{
        .positions = pos.data(),
        .vertexCount = static_cast<std::uint64_t>(pos.size() / 3),
        .indices = idx.data(),
        .triangleCount = static_cast<std::uint64_t>(idx.size() / 3),
    });
    dag.modifyArt(m.nodeId, artId);
    m.uvs = std::move(uvs);
    return m;
}

// Spur gear built around Z axis (axis-aligned with Z; can be rotated onto X via rotY)
UvMesh buildSpurGearMesh(GeoArtDag& dag,
                         double innerR,
                         double rootR,
                         double tipR,
                         double thickness,
                         int nTeeth,
                         std::uint32_t artId) {
    std::vector<double> pos;
    std::vector<float> uvs;
    std::vector<std::uint32_t> idx;
    const int segs = nTeeth * 4;
    const double hz = thickness * 0.5;

    for (int i = 0; i <= segs; ++i) {
        const double u = static_cast<double>(i) / static_cast<double>(segs);
        const double ang = u * 2.0 * kPi;
        const int phase = i % 4;
        const double rOut = (phase == 1 || phase == 2) ? tipR : rootR;
        const double ca = std::cos(ang), sa = std::sin(ang);
        pos.push_back(innerR * ca); pos.push_back(innerR * sa); pos.push_back(hz);
        uvs.push_back(static_cast<float>(innerR * ca)); uvs.push_back(static_cast<float>(innerR * sa));
        pos.push_back(rOut * ca);   pos.push_back(rOut * sa);   pos.push_back(hz);
        uvs.push_back(static_cast<float>(rOut * ca)); uvs.push_back(static_cast<float>(rOut * sa));
        pos.push_back(rOut * ca);   pos.push_back(rOut * sa);   pos.push_back(-hz);
        uvs.push_back(static_cast<float>(rOut * ca)); uvs.push_back(static_cast<float>(rOut * sa));
        pos.push_back(innerR * ca); pos.push_back(innerR * sa); pos.push_back(-hz);
        uvs.push_back(static_cast<float>(innerR * ca)); uvs.push_back(static_cast<float>(innerR * sa));
    }
    for (int i = 0; i < segs; ++i) {
        const std::uint32_t b0 = static_cast<std::uint32_t>(i * 4);
        const std::uint32_t b1 = static_cast<std::uint32_t>((i + 1) * 4);
        for (int face = 0; face < 4; ++face) {
            const std::uint32_t fNext = static_cast<std::uint32_t>((face + 1) % 4);
            const std::uint32_t v0 = b0 + static_cast<std::uint32_t>(face);
            const std::uint32_t v1 = b0 + fNext;
            const std::uint32_t v2 = b1 + fNext;
            const std::uint32_t v3 = b1 + static_cast<std::uint32_t>(face);
            idx.push_back(v0); idx.push_back(v1); idx.push_back(v2);
            idx.push_back(v0); idx.push_back(v2); idx.push_back(v3);
        }
    }
    UvMesh m;
    m.nodeId = dag.createMesh3(Mesh3Desc{
        .positions = pos.data(),
        .vertexCount = static_cast<std::uint64_t>(pos.size() / 3),
        .indices = idx.data(),
        .triangleCount = static_cast<std::uint64_t>(idx.size() / 3),
    });
    dag.modifyArt(m.nodeId, artId);
    m.uvs = std::move(uvs);
    return m;
}

// Helical coil spring mesh along Y axis (for realistic return spring)
UvMesh buildHelicalSpringMesh(GeoArtDag& dag,
                              double coilRadius,
                              double wireRadius,
                              double height,
                              int turns,
                              std::uint32_t artId) {
    const int nSteps = turns * 18;
    const int nSides = 8;
    std::vector<double> pos;
    std::vector<float> uvs;
    std::vector<std::uint32_t> idx;

    std::vector<std::array<double, 3>> spine;
    spine.reserve(static_cast<std::size_t>(nSteps + 1));
    for (int i = 0; i <= nSteps; ++i) {
        const double u = static_cast<double>(i) / static_cast<double>(nSteps);
        const double ang = u * turns * 2.0 * kPi;
        spine.push_back({coilRadius * std::cos(ang), (u - 0.5) * height, coilRadius * std::sin(ang)});
    }
    for (int i = 0; i <= nSteps; ++i) {
        const auto& p = spine[static_cast<std::size_t>(i)];
        const auto& pn = spine[static_cast<std::size_t>(std::min(nSteps, i + 1))];
        const auto& pp = spine[static_cast<std::size_t>(std::max(0, i - 1))];
        double tx = pn[0] - pp[0], ty = pn[1] - pp[1], tz = pn[2] - pp[2];
        const double tl = std::max(1e-8, std::sqrt(tx * tx + ty * ty + tz * tz));
        tx /= tl; ty /= tl; tz /= tl;
        double n1x = -tz, n1y = 0.0, n1z = tx;
        const double n1l = std::max(1e-8, std::hypot(n1x, n1z));
        n1x /= n1l; n1z /= n1l;
        const double n2x = ty * n1z - tz * n1y;
        const double n2y = tz * n1x - tx * n1z;
        const double n2z = tx * n1y - ty * n1x;
        for (int s = 0; s <= nSides; ++s) {
            const double a = (static_cast<double>(s) / nSides) * 2.0 * kPi;
            const double ca = std::cos(a), sa = std::sin(a);
            pos.push_back(p[0] + wireRadius * (ca * n1x + sa * n2x));
            pos.push_back(p[1] + wireRadius * (ca * n1y + sa * n2y));
            pos.push_back(p[2] + wireRadius * (ca * n1z + sa * n2z));
            uvs.push_back(static_cast<float>(i) / static_cast<float>(nSteps));
            uvs.push_back(static_cast<float>(s) / static_cast<float>(nSides));
        }
    }
    const int stride = nSides + 1;
    for (int i = 0; i < nSteps; ++i) {
        for (int s = 0; s < nSides; ++s) {
            const std::uint32_t i0 = static_cast<std::uint32_t>(i * stride + s);
            const std::uint32_t i1 = static_cast<std::uint32_t>((i + 1) * stride + s);
            const std::uint32_t i2 = static_cast<std::uint32_t>((i + 1) * stride + (s + 1));
            const std::uint32_t i3 = static_cast<std::uint32_t>(i * stride + (s + 1));
            idx.push_back(i0); idx.push_back(i1); idx.push_back(i2);
            idx.push_back(i0); idx.push_back(i2); idx.push_back(i3);
        }
    }
    UvMesh m;
    m.nodeId = dag.createMesh3(Mesh3Desc{
        .positions = pos.data(),
        .vertexCount = static_cast<std::uint64_t>(pos.size() / 3),
        .indices = idx.data(),
        .triangleCount = static_cast<std::uint64_t>(idx.size() / 3),
    });
    dag.modifyArt(m.nodeId, artId);
    m.uvs = std::move(uvs);
    return m;
}

// Column-major matrix: Translate(tx,ty,tz) * Ry(rotY) * Rz(rotZ) * Rx(rotX)
Mat4dColMajor makeTransform(double tx, double ty, double tz, double rotX = 0.0, double rotY = 0.0, double rotZ = 0.0) {
    const double cx = std::cos(rotX), sx = std::sin(rotX);
    const double cy = std::cos(rotY), sy = std::sin(rotY);
    const double cz = std::cos(rotZ), sz = std::sin(rotZ);
    // R = Ry * Rz * Rx
    const double r00 = cy * cz;
    const double r01 = cy * (-sz * cx) + sy * sx;
    const double r02 = cy * (sz * sx) + sy * cx;
    const double r10 = sz;
    const double r11 = cz * cx;
    const double r12 = -cz * sx;
    const double r20 = -sy * cz;
    const double r21 = sy * sz * cx + cy * sx;
    const double r22 = -sy * sz * sx + cy * cx;
    return Mat4dColMajor{{
        r00, r10, r20, 0.0,
        r01, r11, r21, 0.0,
        r02, r12, r22, 0.0,
        tx, ty, tz, 1.0,
    }};
}

// Rigid body rotation around X-axis pivot (px, py, pz)
Mat4dColMajor makePivotedPiece(double px, double py, double pz, double pitchX, double lx, double ly, double lz, double extraRotX = 0.0) {
    const double c = std::cos(pitchX), s = std::sin(pitchX);
    const double wx = px + lx;
    const double wy = py + (ly * c - lz * s);
    const double wz = pz + (ly * s + lz * c);
    return makeTransform(wx, wy, wz, pitchX + extraRotX, 0.0, 0.0);
}

struct TuringStep {
    int writeVal;
    int moveDir;
    int nextState;
};

} // namespace

int main(int argc, char** argv) {
    const std::string outPath = (argc > 1) ? argv[1] : "video1/turing_machine_420p.mp4";
    std::filesystem::create_directories(std::filesystem::path(outPath).parent_path());

    GraphicsHub hub{};
    GeoArtDag dag;

    // 1. Load PolyHaven CC0 PBR textures
    const std::string texDir = "exports/tokamak_textures/";
    const std::uint32_t rustDiff = loadRawRgbaTexture(dag.art(), texDir + "rusty_metal_04_diff.rgba", true);
    const std::uint32_t rustRough = loadRawRgbaTexture(dag.art(), texDir + "rusty_metal_04_rough.rgba", false);
    const std::uint32_t rustNorm = loadRawRgbaTexture(dag.art(), texDir + "rusty_metal_04_nor_gl.rgba", false);

    const std::uint32_t metalDiff = loadRawRgbaTexture(dag.art(), texDir + "metal_plate_diff.rgba", true);
    const std::uint32_t metalRough = loadRawRgbaTexture(dag.art(), texDir + "metal_plate_rough.rgba", false);
    const std::uint32_t metalNorm = loadRawRgbaTexture(dag.art(), texDir + "metal_plate_nor_gl.rgba", false);

    const std::uint32_t benchDiff = loadRawRgbaTexture(dag.art(), texDir + "concrete_floor_02_diff.rgba", true);
    const std::uint32_t benchRough = loadRawRgbaTexture(dag.art(), texDir + "concrete_floor_02_rough.rgba", false);
    const std::uint32_t benchNorm = loadRawRgbaTexture(dag.art(), texDir + "concrete_floor_02_nor_gl.rgba", false);

    // 2. Vintage Cycles Materials (zero sci-fi lights)
    const std::uint32_t benchMat = dag.createArt(ArtPayload{
        makePbrCyclesMaterial(benchDiff, benchRough, benchNorm, 0.0f, 0.25f, {0.26f, 0.22f, 0.18f}, 0.55f)});
    const std::uint32_t castIronMat = dag.createArt(ArtPayload{
        makePbrCyclesMaterial(rustDiff, rustRough, rustNorm, 0.86f, 0.60f, {0.19f, 0.21f, 0.24f}, 0.78f)});
    const std::uint32_t bluedSteelMat = dag.createArt(ArtPayload{
        makePbrCyclesMaterial(metalDiff, metalRough, metalNorm, 0.94f, 1.0f, {0.36f, 0.42f, 0.50f}, 0.28f)});
    const std::uint32_t polishedSteelMat = dag.createArt(ArtPayload{
        makePbrCyclesMaterial(metalDiff, metalRough, metalNorm, 0.96f, 1.2f, {0.78f, 0.81f, 0.86f}, 0.22f)});
    const std::uint32_t agedBrassMat = dag.createArt(ArtPayload{
        makePbrCyclesMaterial(metalDiff, metalRough, metalNorm, 0.93f, 0.85f, {0.84f, 0.63f, 0.24f}, 0.32f)});
    const std::uint32_t copperMat = dag.createArt(ArtPayload{
        makePbrCyclesMaterial(metalDiff, metalRough, metalNorm, 0.94f, 0.9f, {0.82f, 0.44f, 0.24f}, 0.30f)});
    const std::uint32_t parchmentMat = dag.createArt(ArtPayload{makeCyclesPrincipled({
        .baseColor = {0.91f, 0.86f, 0.74f, 1.0f},
        .roughness = 0.88f,
    })});
    const std::uint32_t inkOneMat = dag.createArt(ArtPayload{makeCyclesPrincipled({
        .baseColor = {0.09f, 0.10f, 0.13f, 1.0f},
        .roughness = 0.55f,
    })});
    const std::uint32_t inkZeroMat = dag.createArt(ArtPayload{makeCyclesPrincipled({
        .baseColor = {0.58f, 0.20f, 0.12f, 1.0f},
        .roughness = 0.58f,
    })});

    // 3. Detailed Typewriter-Style Mechanical Turing Machine + Infinite Paper Tape
    // Workshop bench + central machine plinth + infinite steel tape channel
    const UvMesh bench = buildBoxWithWorldUvs(dag, 22.0, 0.2, 14.0, benchMat);
    const UvMesh plinthBase = buildBoxWithWorldUvs(dag, 3.8, 0.22, 2.5, castIronMat);
    const UvMesh plinthTop = buildBoxWithWorldUvs(dag, 3.4, 0.14, 2.1, castIronMat);

    // Infinite tape bed & brass edge rails spanning [-9.0, +9.0] beyond camera edges
    const UvMesh tapeBed = buildBoxWithWorldUvs(dag, 18.0, 0.12, 0.88, bluedSteelMat);
    const UvMesh railLip = buildBoxWithWorldUvs(dag, 18.0, 0.05, 0.055, agedBrassMat);
    const UvMesh indexPointer = buildBoxWithWorldUvs(dag, 0.04, 0.04, 0.12, agedBrassMat);
    const UvMesh scaleTick = buildBoxWithWorldUvs(dag, 0.015, 0.02, 0.05, polishedSteelMat);

    const std::uint32_t hexBoltId = dag.createCylinderMesh3({
        .height = 0.065, .radiusLow = 0.055, .radiusHigh = 0.055, .circularSegments = 6, .centered = true, .axis = Axis3::Y});
    dag.modifyArt(hexBoltId, agedBrassMat);

    // Rear Cast-Iron A-Frame Gearbox Stanchions (strictly behind tape at z = -0.58 .. -1.25)
    const UvMesh sideFrameLower = buildBoxWithWorldUvs(dag, 0.18, 0.78, 0.72, castIronMat);
    const UvMesh sideFrameUpper = buildBoxWithWorldUvs(dag, 0.16, 0.42, 0.44, castIronMat);
    const UvMesh rearTieBeam = buildBoxWithWorldUvs(dag, 2.10, 0.16, 0.22, castIronMat);
    const UvMesh pillowBlock = buildBoxWithWorldUvs(dag, 0.14, 0.18, 0.22, agedBrassMat);

    // Horizontal Steel Shafts (aligned along X by rotating Z-cylinder by 90 deg around Y)
    const std::uint32_t mainShaftId = dag.createCylinderMesh3({
        .height = 1.22, .radiusLow = 0.038, .radiusHigh = 0.038, .circularSegments = 20, .centered = true, .axis = Axis3::Z});
    dag.modifyArt(mainShaftId, polishedSteelMat);
    const std::uint32_t pivotShaftId = dag.createCylinderMesh3({
        .height = 2.65, .radiusLow = 0.036, .radiusHigh = 0.036, .circularSegments = 20, .centered = true, .axis = Axis3::Z});
    dag.modifyArt(pivotShaftId, polishedSteelMat);
    const std::uint32_t collarRingId = dag.createCylinderMesh3({
        .height = 0.09, .radiusLow = 0.072, .radiusHigh = 0.072, .circularSegments = 24, .centered = true, .axis = Axis3::Z});
    dag.modifyArt(collarRingId, agedBrassMat);
    const std::uint32_t driveHubId = dag.createCylinderMesh3({
        .height = 0.15, .radiusLow = 0.19, .radiusHigh = 0.19, .circularSegments = 24, .centered = true, .axis = Axis3::Z});
    dag.modifyArt(driveHubId, polishedSteelMat);
    const std::uint32_t followerHubId = dag.createCylinderMesh3({
        .height = 0.15, .radiusLow = 0.13, .radiusHigh = 0.13, .circularSegments = 24, .centered = true, .axis = Axis3::Z});
    dag.modifyArt(followerHubId, agedBrassMat);
    const std::uint32_t indexHubId = dag.createCylinderMesh3({
        .height = 0.12, .radiusLow = 0.065, .radiusHigh = 0.065, .circularSegments = 24, .centered = true, .axis = Axis3::Z});
    dag.modifyArt(indexHubId, polishedSteelMat);

    // External-mesh spur gears use a shared module and the actual shaft center distance.
    // The 18-tooth driver and 12-tooth follower counter-rotate at a 2:3 speed ratio.
    constexpr int kDriveGearTeeth = 18;
    constexpr int kFollowerGearTeeth = 12;
    constexpr double kGearModule = 0.0318;
    constexpr double kDrivePitchRadius = kGearModule * kDriveGearTeeth * 0.5;
    constexpr double kFollowerPitchRadius = kGearModule * kFollowerGearTeeth * 0.5;
    const UvMesh gearLarge = buildSpurGearMesh(dag, 0.18, kDrivePitchRadius - 0.025, kDrivePitchRadius + 0.012, 0.08, kDriveGearTeeth, castIronMat);
    const UvMesh gearMed = buildSpurGearMesh(dag, 0.12, kFollowerPitchRadius - 0.025, kFollowerPitchRadius + 0.012, 0.08, kFollowerGearTeeth, agedBrassMat);
    const UvMesh gearPinion = buildSpurGearMesh(dag, 0.05, 0.13, 0.165, 0.09, 10, polishedSteelMat);
    const std::uint32_t flywheelRimId = dag.createTorusMesh3({
        .majorRadius = 0.44, .minorRadius = 0.065, .circularSegments = 36, .axis = Axis3::Z});
    dag.modifyArt(flywheelRimId, castIronMat);
    const UvMesh flywheelSpoke = buildBoxWithWorldUvs(dag, 0.82, 0.055, 0.045, agedBrassMat);
    const std::uint32_t eccentricCamId = dag.createCylinderMesh3({
        .height = 0.08, .radiusLow = 0.035, .radiusHigh = 0.035, .circularSegments = 24, .centered = true, .axis = Axis3::Z});
    dag.modifyArt(eccentricCamId, copperMat);
    const std::uint32_t crankPinId = dag.createCylinderMesh3({
        .height = 0.20, .radiusLow = 0.018, .radiusHigh = 0.018, .circularSegments = 16, .centered = true, .axis = Axis3::Z});
    dag.modifyArt(crankPinId, polishedSteelMat);

    // Rear Pinch/Feed Roller Assemblies (2 knurled brass rollers pressing the back margin of the infinite tape)
    const UvMesh pinchYoke = buildBoxWithWorldUvs(dag, 0.12, 0.32, 0.26, castIronMat);
    const std::uint32_t pinchWheelId = dag.createCylinderMesh3({
        .height = 0.14, .radiusLow = 0.12, .radiusHigh = 0.12, .circularSegments = 24, .centered = true, .axis = Axis3::Z});
    dag.modifyArt(pinchWheelId, agedBrassMat);
    const UvMesh pinchAxleCap = buildBoxWithWorldUvs(dag, 0.06, 0.06, 0.22, polishedSteelMat);

    // Miniature Vintage Typewriter Ink-Ribbon Spools flanking the read/write head
    const std::uint32_t ribbonSpoolFlangeId = dag.createCylinderMesh3({
        .height = 0.025, .radiusLow = 0.19, .radiusHigh = 0.19, .circularSegments = 24, .centered = true, .axis = Axis3::Y});
    dag.modifyArt(ribbonSpoolFlangeId, agedBrassMat);
    const std::uint32_t ribbonSpoolCoreId = dag.createCylinderMesh3({
        .height = 0.14, .radiusLow = 0.12, .radiusHigh = 0.12, .circularSegments = 24, .centered = true, .axis = Axis3::Y});
    dag.modifyArt(ribbonSpoolCoreId, inkOneMat);
    const UvMesh ribbonStrip = buildBoxWithWorldUvs(dag, 1.35, 0.065, 0.008, inkOneMat);

    // Articulated Cantilever Typewriter Rocker Truss & Multi-Part Metallic Read/Write Head
    const UvMesh rockerUpperBeam = buildBoxWithWorldUvs(dag, 0.09, 0.055, 1.06, bluedSteelMat);
    const UvMesh rockerLowerStrut = buildBoxWithWorldUvs(dag, 0.07, 0.045, 0.88, agedBrassMat);
    const UvMesh rockerCrossPin = buildBoxWithWorldUvs(dag, 0.24, 0.045, 0.045, polishedSteelMat);
    const UvMesh headBridge = buildBoxWithWorldUvs(dag, 0.28, 0.14, 0.24, castIronMat);
    const UvMesh headCheek = buildBoxWithWorldUvs(dag, 0.045, 0.24, 0.22, agedBrassMat);
    const UvMesh stampPlunger = buildBoxWithWorldUvs(dag, 0.11, 0.26, 0.11, polishedSteelMat);
    const UvMesh stampAnvilShoe = buildBoxWithWorldUvs(dag, 0.17, 0.045, 0.17, agedBrassMat);
    const std::uint32_t thumbScrewId = dag.createCylinderMesh3({
        .height = 0.10, .radiusLow = 0.065, .radiusHigh = 0.065, .circularSegments = 16, .centered = true, .axis = Axis3::Y});
    dag.modifyArt(thumbScrewId, copperMat);
    const std::uint32_t feelerProbeId = dag.createCylinderMesh3({
        .height = 0.22, .radiusLow = 0.022, .radiusHigh = 0.042, .circularSegments = 16, .centered = true, .axis = Axis3::Y});
    dag.modifyArt(feelerProbeId, agedBrassMat);

    // Connecting Rod (Cam -> Rocker Tail) + Helical Return Spring
    const std::uint32_t conRodId = dag.createCylinderMesh3({
        .height = 0.42, .radiusLow = 0.014, .radiusHigh = 0.014, .circularSegments = 14, .centered = true, .axis = Axis3::Y});
    dag.modifyArt(conRodId, polishedSteelMat);
    const UvMesh crankArm = buildBoxWithWorldUvs(dag, 0.03, 0.12, 0.035, polishedSteelMat);
    const UvMesh springPedestal = buildBoxWithWorldUvs(dag, 0.18, 0.26, 0.18, castIronMat);
    const std::uint32_t springSeatId = dag.createCylinderMesh3({
        .height = 0.06, .radiusLow = 0.082, .radiusHigh = 0.082, .circularSegments = 24, .centered = true, .axis = Axis3::Y});
    dag.modifyArt(springSeatId, agedBrassMat);
    const UvMesh returnSpring = buildHelicalSpringMesh(dag, 0.055, 0.014, 0.36, 7, copperMat);

    // Mechanical State Index Wheel + Brass Pawl (right side of gearbox)
    const UvMesh statePawl = buildBoxWithWorldUvs(dag, 0.05, 0.05, 0.24, agedBrassMat);

    // Infinite Paper Tape Cells & Flush Ink Symbols (zero clipping!)
    constexpr double kCellPitch = 0.46;
    const std::uint32_t tapeCellId = dag.createBoxMesh3({.size = Point3d{kCellPitch - 0.012, 0.022, 0.74}, .centered = true});
    dag.modifyArt(tapeCellId, parchmentMat);
    const std::uint32_t dividerId = dag.createBoxMesh3({.size = Point3d{0.010, 0.006, 0.72}, .centered = true});
    dag.modifyArt(dividerId, inkOneMat);
    const std::uint32_t symOneId = dag.createBoxMesh3({.size = Point3d{0.050, 0.014, 0.32}, .centered = true});
    dag.modifyArt(symOneId, inkOneMat);
    const std::uint32_t symZeroId = dag.createTorusMesh3({
        .majorRadius = 0.115, .minorRadius = 0.018, .circularSegments = 24, .axis = Axis3::Y});
    dag.modifyArt(symZeroId, inkZeroMat);

    // Warm near-side key light and a cool back fill expose the machined faces and gear teeth.
    static_cast<void>(dag.createLight(LightNode{
        .kind = LightKind::Point,
        .position = {3.2, 4.8, -2.8},
        .color = {1.0f, 0.88f, 0.70f},
        .intensity = 720000.0f,
    }));
    static_cast<void>(dag.createLight(LightNode{
        .kind = LightKind::Point,
        .position = {-3.5, 3.2, 1.8},
        .color = {0.58f, 0.72f, 1.0f},
        .intensity = 320000.0f,
    }));


    dag.evaluate();

    // 4. Deterministic 10-step Turing Machine trace over a wide 45-cell infinite tape
    constexpr int kTapeLen = 45;
    std::array<int, kTapeLen> tape{};
    for (int i = 0; i < kTapeLen; ++i) {
        tape[static_cast<std::size_t>(i)] = ((i * 7 + 3) % 5 < 2) ? 1 : 0;
    }
    const std::vector<TuringStep> steps = {
        {1, +1, 1}, {1, +1, 0}, {0, +1, 1}, {1, -1, 2}, {0, -1, 1},
        {1, +1, 0}, {1, +1, 1}, {0, +1, 2}, {1, -1, 0}, {1, +1, 1},
    };
    std::vector<std::array<int, kTapeLen>> tapeAtStep(steps.size() + 1);
    std::vector<int> headAtStep(steps.size() + 1, kTapeLen / 2);
    tapeAtStep[0] = tape;
    for (std::size_t s = 0; s < steps.size(); ++s) {
        tapeAtStep[s + 1] = tapeAtStep[s];
        tapeAtStep[s + 1][static_cast<std::size_t>(headAtStep[s])] = steps[s].writeVal;
        headAtStep[s + 1] = headAtStep[s] + steps[s].moveDir;
    }

    const VideoEncoder enc = hub.createVideoEncoder(VideoEncodeConfig{
        .outputPath = outPath,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 6'000'000,
        .gopSize = kFps,
        .codec = VideoCodecKind::H264,
    });

    std::cout << "Rendering " << kTotalFrames << " Cycles frames (420p30, intricate typewriter mechanism) -> " << outPath << "...\n";

    for (std::uint64_t f = 0; f < kTotalFrames; ++f) {
        const double tSec = static_cast<double>(f) / static_cast<double>(kFps);
        const int stepIdx = std::min(static_cast<int>(steps.size()) - 1, static_cast<int>(tSec));
        const double u = tSec - static_cast<double>(stepIdx);
        constexpr double kPivotY = 1.06;
        constexpr double kPivotZ = -0.78;
        constexpr double kCamY = 0.66;
        constexpr double kCamZ = -1.04;
        constexpr double kCrankThrow = 0.055;
        constexpr double kRockerTailRadius = 0.26;
        constexpr double kConnectingRodLength = 0.42;
        const double tapeAdv = (u < 0.62) ? 0.0 : easeInOutCubic((u - 0.62) / 0.33);
        const double camAngle = tSec * 2.0 * kPi + kPi; // one crank revolution per Turing step
        const double crankPinY = kCamY + kCrankThrow * std::cos(camAngle);
        const double crankPinZ = kCamZ + kCrankThrow * std::sin(camAngle);
        const double centerDeltaY = crankPinY - kPivotY;
        const double centerDeltaZ = crankPinZ - kPivotZ;
        const double centerDistance = std::hypot(centerDeltaY, centerDeltaZ);
        const double alongCenters = (kRockerTailRadius * kRockerTailRadius - kConnectingRodLength * kConnectingRodLength + centerDistance * centerDistance) / (2.0 * centerDistance);
        const double acrossCenters = std::sqrt(std::max(0.0, kRockerTailRadius * kRockerTailRadius - alongCenters * alongCenters));
        const double unitY = centerDeltaY / centerDistance;
        const double unitZ = centerDeltaZ / centerDistance;
        const double tailAY = kPivotY + alongCenters * unitY - acrossCenters * unitZ;
        const double tailAZ = kPivotZ + alongCenters * unitZ + acrossCenters * unitY;
        const double tailBY = kPivotY + alongCenters * unitY + acrossCenters * unitZ;
        const double tailBZ = kPivotZ + alongCenters * unitZ - acrossCenters * unitY;
        const double pitchA = std::atan2(tailAY - kPivotY, kPivotZ - tailAZ);
        const double pitchB = std::atan2(tailBY - kPivotY, kPivotZ - tailBZ);
        const bool useTailA = std::abs(pitchA) < std::abs(pitchB);
        const double pitch = useTailA ? pitchA : pitchB;
        const double rockerJointY = useTailA ? tailAY : tailBY;
        const double rockerJointZ = useTailA ? tailAZ : tailBZ;
        const double rodAngle = std::atan2(rockerJointZ - crankPinZ, rockerJointY - crankPinY);
        const double rodCenterY = 0.5 * (crankPinY + rockerJointY);
        const double rodCenterZ = 0.5 * (crankPinZ + rockerJointZ);
        constexpr double kLinkageX = 0.0;
        constexpr double kCrankWebX = 0.09;
        constexpr double kSpringX = -0.10;
        constexpr double kSpringLowerY = 0.64;
        constexpr double kSpringLowerZ = -1.04;
        const double crankArmCenterY = kCamY + 0.5 * kCrankThrow * std::cos(camAngle);
        const double crankArmCenterZ = kCamZ + 0.5 * kCrankThrow * std::sin(camAngle);
        const double springUpperY = kPivotY + 0.24 * std::sin(pitch);
        const double springUpperZ = kPivotZ - 0.24 * std::cos(pitch);
        const double springAngle = std::atan2(springUpperZ - kSpringLowerZ, springUpperY - kSpringLowerY);
        const double springCenterY = 0.5 * (kSpringLowerY + springUpperY);
        const double springCenterZ = 0.5 * (kSpringLowerZ + springUpperZ);
        const double springLowerSeatY = kSpringLowerY - 0.03 * std::cos(springAngle);
        const double springLowerSeatZ = kSpringLowerZ - 0.03 * std::sin(springAngle);
        const double springUpperSeatY = springUpperY + 0.03 * std::cos(springAngle);
        const double springUpperSeatZ = springUpperZ + 0.03 * std::sin(springAngle);
        const bool written = pitch > 0.08 || u >= 0.58;

        const int curHeadCell = headAtStep[static_cast<std::size_t>(stepIdx)];
        const double headCellContinuous = static_cast<double>(curHeadCell) + tapeAdv * steps[static_cast<std::size_t>(stepIdx)].moveDir;
        const double driveAngle = -(headCellContinuous - static_cast<double>(kTapeLen / 2)) * (kCellPitch / 0.12);

        // Keep the gearbox on the near side of the tape so its shafts and meshing gears read clearly.
        const double camOrbit = 2.50 + 0.12 * std::sin(tSec * 0.28);
        const double camDist = 3.45 - 0.28 * std::sin(tSec * 0.32);
        const double camY = 1.52 + 0.18 * std::cos(tSec * 0.25);

        DrawRequest req{};
        req.width = kWidth;
        req.height = kHeight;
        req.dag = &dag;
        req.rayTraceSamples = 6;
        req.rayTraceMaxBounces = 4;
        req.rayTraceDenoise = true;
        req.clearColor = {0.035f, 0.04f, 0.055f, 1.0f};
        req.camera.eye = {camDist * std::sin(camOrbit), camY, camDist * std::cos(camOrbit)};
        req.camera.target = {0.0, 0.68, -0.22};
        req.camera.fovDegrees = 38.0;

        // 1. Bench, Central Cast-Iron Plinth & Infinite Tape Channel
        req.items.push_back({.nodeId = bench.nodeId, .modelMatrixColMajor = makeTransform(0.0, -0.10, 0.0), .customUvs = bench.uvs});
        req.items.push_back({.nodeId = plinthBase.nodeId, .modelMatrixColMajor = makeTransform(0.0, 0.11, -0.25), .customUvs = plinthBase.uvs});
        req.items.push_back({.nodeId = plinthTop.nodeId, .modelMatrixColMajor = makeTransform(0.0, 0.29, -0.25), .customUvs = plinthTop.uvs});
        for (double bx : {-1.55, 1.55}) {
            for (double bz : {-1.18, 0.68}) {
                req.items.push_back({.nodeId = hexBoltId, .modelMatrixColMajor = makeTransform(bx, 0.38, bz)});
            }
        }

        // Infinite tape bed & brass edge rails (y top of bed = 0.49)
        req.items.push_back({.nodeId = tapeBed.nodeId, .modelMatrixColMajor = makeTransform(0.0, 0.43, 0.0), .customUvs = tapeBed.uvs});
        req.items.push_back({.nodeId = railLip.nodeId, .modelMatrixColMajor = makeTransform(0.0, 0.502, -0.415), .customUvs = railLip.uvs});
        req.items.push_back({.nodeId = railLip.nodeId, .modelMatrixColMajor = makeTransform(0.0, 0.502, 0.415), .customUvs = railLip.uvs});
        // Front brass index pointer & ruler ticks at active cell x=0
        req.items.push_back({.nodeId = indexPointer.nodeId, .modelMatrixColMajor = makeTransform(0.0, 0.535, 0.44), .customUvs = indexPointer.uvs});
        for (int tk = -5; tk <= 5; ++tk) {
            req.items.push_back({.nodeId = scaleTick.nodeId, .modelMatrixColMajor = makeTransform(tk * kCellPitch, 0.530, 0.42), .customUvs = scaleTick.uvs});
        }

        // 2. Rear A-Frame Gearbox Stanchions & Horizontal Shafts (zero useless front rods!)
        for (double sx : {-0.92, 0.92}) {
            req.items.push_back({.nodeId = sideFrameLower.nodeId, .modelMatrixColMajor = makeTransform(sx, 0.74, -0.88), .customUvs = sideFrameLower.uvs});
            req.items.push_back({.nodeId = sideFrameUpper.nodeId, .modelMatrixColMajor = makeTransform(sx, 1.04, kPivotZ), .customUvs = sideFrameUpper.uvs});
            req.items.push_back({.nodeId = pillowBlock.nodeId, .modelMatrixColMajor = makeTransform(sx, kPivotY, kPivotZ), .customUvs = pillowBlock.uvs});
        }
        req.items.push_back({.nodeId = rearTieBeam.nodeId, .modelMatrixColMajor = makeTransform(0.0, 0.46, -0.96), .customUvs = rearTieBeam.uvs});
        // Shafts run through both bearing posts; the visible gear hubs fill each gear bore.
        req.items.push_back({.nodeId = pivotShaftId, .modelMatrixColMajor = makeTransform(0.0, kPivotY, kPivotZ, 0.0, kPi * 0.5, 0.0)});
        req.items.push_back({.nodeId = mainShaftId, .modelMatrixColMajor = makeTransform(-0.715, kCamY, kCamZ, 0.0, kPi * 0.5, 0.0)});
        req.items.push_back({.nodeId = mainShaftId, .modelMatrixColMajor = makeTransform(0.715, kCamY, kCamZ, 0.0, kPi * 0.5, 0.0)});
        req.items.push_back({.nodeId = collarRingId, .modelMatrixColMajor = makeTransform(-0.20, kPivotY, kPivotZ, 0.0, kPi * 0.5, 0.0)});
        req.items.push_back({.nodeId = collarRingId, .modelMatrixColMajor = makeTransform(0.20, kPivotY, kPivotZ, 0.0, kPi * 0.5, 0.0)});

        // Keep the flywheel on the far shaft end so it does not mask the near-side gear mesh.
        req.items.push_back({.nodeId = flywheelRimId, .modelMatrixColMajor = makeTransform(-1.26, kCamY, kCamZ, 0.0, kPi * 0.5, camAngle)});
        for (int sp = 0; sp < 3; ++sp) {
            req.items.push_back({.nodeId = flywheelSpoke.nodeId, .modelMatrixColMajor = makeTransform(-1.26, kCamY, kCamZ, 0.0, kPi * 0.5, camAngle + sp * (kPi / 3.0)), .customUvs = flywheelSpoke.uvs});
        }
        const double followerAngle = -camAngle * static_cast<double>(kDriveGearTeeth) / static_cast<double>(kFollowerGearTeeth);
        req.items.push_back({.nodeId = gearLarge.nodeId, .modelMatrixColMajor = makeTransform(1.08, kCamY, kCamZ, 0.0, kPi * 0.5, camAngle), .customUvs = gearLarge.uvs});
        req.items.push_back({.nodeId = driveHubId, .modelMatrixColMajor = makeTransform(1.08, kCamY, kCamZ, 0.0, kPi * 0.5, camAngle)});
        req.items.push_back({.nodeId = gearMed.nodeId, .modelMatrixColMajor = makeTransform(1.08, kPivotY, kPivotZ, 0.0, kPi * 0.5, followerAngle), .customUvs = gearMed.uvs});
        req.items.push_back({.nodeId = followerHubId, .modelMatrixColMajor = makeTransform(1.08, kPivotY, kPivotZ, 0.0, kPi * 0.5, followerAngle)});

        // The state pointer indexes five detents on the follower shaft beyond the gear pair.
        const double stateAngle = static_cast<double>(steps[static_cast<std::size_t>(stepIdx)].nextState) * (2.0 * kPi / 5.0);
        req.items.push_back({.nodeId = gearPinion.nodeId, .modelMatrixColMajor = makeTransform(1.24, kPivotY, kPivotZ, 0.0, kPi * 0.5, stateAngle), .customUvs = gearPinion.uvs});
        req.items.push_back({.nodeId = indexHubId, .modelMatrixColMajor = makeTransform(1.24, kPivotY, kPivotZ, 0.0, kPi * 0.5, stateAngle)});
        req.items.push_back({.nodeId = statePawl.nodeId, .modelMatrixColMajor = makeTransform(1.24, kPivotY + 0.19, kPivotZ + 0.06, -0.15, 0.0, 0.0), .customUvs = statePawl.uvs});

        // Crank plates sit outside the centered connecting-rod plane; a cross-pin joins them without crossing the shaft.
        req.items.push_back({.nodeId = eccentricCamId, .modelMatrixColMajor = makeTransform(-0.125, kCamY, kCamZ, 0.0, kPi * 0.5, camAngle)});
        req.items.push_back({.nodeId = eccentricCamId, .modelMatrixColMajor = makeTransform(0.125, kCamY, kCamZ, 0.0, kPi * 0.5, camAngle)});
        req.items.push_back({.nodeId = crankArm.nodeId, .modelMatrixColMajor = makeTransform(-kCrankWebX, crankArmCenterY, crankArmCenterZ, camAngle), .customUvs = crankArm.uvs});
        req.items.push_back({.nodeId = crankArm.nodeId, .modelMatrixColMajor = makeTransform(kCrankWebX, crankArmCenterY, crankArmCenterZ, camAngle), .customUvs = crankArm.uvs});
        req.items.push_back({.nodeId = crankPinId, .modelMatrixColMajor = makeTransform(kLinkageX, crankPinY, crankPinZ, 0.0, kPi * 0.5, 0.0)});
        req.items.push_back({.nodeId = conRodId, .modelMatrixColMajor = makeTransform(kLinkageX, rodCenterY, rodCenterZ, rodAngle)});

        // The return spring is captured between a fixed pedestal and a seat bolted to the rocker tail.
        req.items.push_back({.nodeId = springPedestal.nodeId, .modelMatrixColMajor = makeTransform(kSpringX, 0.49, kSpringLowerZ), .customUvs = springPedestal.uvs});
        req.items.push_back({.nodeId = springSeatId, .modelMatrixColMajor = makeTransform(kSpringX, springLowerSeatY, springLowerSeatZ, springAngle)});
        req.items.push_back({.nodeId = springSeatId, .modelMatrixColMajor = makeTransform(kSpringX, springUpperSeatY, springUpperSeatZ, springAngle)});
        req.items.push_back({.nodeId = returnSpring.nodeId, .modelMatrixColMajor = makeTransform(kSpringX, springCenterY, springCenterZ, springAngle), .customUvs = returnSpring.uvs});

        // 4. Rear Tape-Feed Pinch Rollers (geared rollers pressing back edge of infinite tape at x = ±1.18)
        for (double px : {-1.18, 1.18}) {
            req.items.push_back({.nodeId = pinchYoke.nodeId, .modelMatrixColMajor = makeTransform(px, 0.58, -0.44), .customUvs = pinchYoke.uvs});
            req.items.push_back({.nodeId = pinchWheelId, .modelMatrixColMajor = makeTransform(px, 0.635, -0.34, 0.0, 0.0, driveAngle)});
            req.items.push_back({.nodeId = pinchAxleCap.nodeId, .modelMatrixColMajor = makeTransform(px, 0.635, -0.34), .customUvs = pinchAxleCap.uvs});
        }

        // 5. Miniature Vintage Ink-Ribbon Spools + Ribbon passing cleanly under the stamp head
        for (double rx : {-0.68, 0.68}) {
            req.items.push_back({.nodeId = ribbonSpoolFlangeId, .modelMatrixColMajor = makeTransform(rx, 0.56, -0.52)});
            req.items.push_back({.nodeId = ribbonSpoolFlangeId, .modelMatrixColMajor = makeTransform(rx, 0.70, -0.52)});
            req.items.push_back({.nodeId = ribbonSpoolCoreId, .modelMatrixColMajor = makeTransform(rx, 0.63, -0.52)});
        }
        req.items.push_back({.nodeId = ribbonStrip.nodeId, .modelMatrixColMajor = makeTransform(0.0, 0.60, -0.30), .customUvs = ribbonStrip.uvs});

        // 6. Articulated Cantilever Typewriter Rocker Truss & Multi-Part Metallic Read/Write Head
        // Positive pitch rocks the front striker down; pitch comes from the closed crank-link geometry.
        req.items.push_back({.nodeId = rockerUpperBeam.nodeId, .modelMatrixColMajor = makePivotedPiece(0.0, kPivotY, kPivotZ, pitch, 0.0, 0.04, 0.25), .customUvs = rockerUpperBeam.uvs});
        req.items.push_back({.nodeId = rockerLowerStrut.nodeId, .modelMatrixColMajor = makePivotedPiece(0.0, kPivotY, kPivotZ, pitch, -0.075, -0.04, 0.34, 0.08), .customUvs = rockerLowerStrut.uvs});
        req.items.push_back({.nodeId = rockerLowerStrut.nodeId, .modelMatrixColMajor = makePivotedPiece(0.0, kPivotY, kPivotZ, pitch, 0.075, -0.04, 0.34, 0.08), .customUvs = rockerLowerStrut.uvs});
        req.items.push_back({.nodeId = rockerCrossPin.nodeId, .modelMatrixColMajor = makePivotedPiece(0.0, kPivotY, kPivotZ, pitch, 0.0, 0.0, 0.38), .customUvs = rockerCrossPin.uvs});
        req.items.push_back({.nodeId = rockerCrossPin.nodeId, .modelMatrixColMajor = makePivotedPiece(0.0, kPivotY, kPivotZ, pitch, 0.0, 0.0, -0.24), .customUvs = rockerCrossPin.uvs});

        // Front multi-part machined striker head + side brass cheeks + copper adjustment thumb-screw + reading feeler probe
        req.items.push_back({.nodeId = headBridge.nodeId, .modelMatrixColMajor = makePivotedPiece(0.0, kPivotY, kPivotZ, pitch, 0.0, -0.03, 0.78), .customUvs = headBridge.uvs});
        req.items.push_back({.nodeId = headCheek.nodeId, .modelMatrixColMajor = makePivotedPiece(0.0, kPivotY, kPivotZ, pitch, -0.145, -0.09, 0.78), .customUvs = headCheek.uvs});
        req.items.push_back({.nodeId = headCheek.nodeId, .modelMatrixColMajor = makePivotedPiece(0.0, kPivotY, kPivotZ, pitch, 0.145, -0.09, 0.78), .customUvs = headCheek.uvs});
        req.items.push_back({.nodeId = thumbScrewId, .modelMatrixColMajor = makePivotedPiece(0.0, kPivotY, kPivotZ, pitch, 0.0, 0.08, 0.78)});
        req.items.push_back({.nodeId = stampPlunger.nodeId, .modelMatrixColMajor = makePivotedPiece(0.0, kPivotY, kPivotZ, pitch, 0.0, -0.21, 0.78), .customUvs = stampPlunger.uvs});
        req.items.push_back({.nodeId = stampAnvilShoe.nodeId, .modelMatrixColMajor = makePivotedPiece(0.0, kPivotY, kPivotZ, pitch, 0.0, -0.35, 0.78), .customUvs = stampAnvilShoe.uvs});
        req.items.push_back({.nodeId = feelerProbeId, .modelMatrixColMajor = makePivotedPiece(0.0, kPivotY, kPivotZ, pitch, 0.11, -0.24, 0.70, -0.18)});

        // 7. Infinite Paper Tape Cells extending far beyond both left & right edges of the camera frame
        const auto& curTape = written
            ? tapeAtStep[static_cast<std::size_t>(stepIdx + 1)]
            : tapeAtStep[static_cast<std::size_t>(stepIdx)];
        for (int i = 0; i < kTapeLen; ++i) {
            const double x = (static_cast<double>(i) - headCellContinuous) * kCellPitch;
            if (std::abs(x) > 8.2) continue;
            req.items.push_back({.nodeId = tapeCellId, .modelMatrixColMajor = makeTransform(x, 0.501, 0.0)});
            req.items.push_back({.nodeId = dividerId, .modelMatrixColMajor = makeTransform(x + kCellPitch * 0.5, 0.514, 0.0)});
            const std::uint32_t symId = (curTape[static_cast<std::size_t>(i)] == 1) ? symOneId : symZeroId;
            const double symY = (curTape[static_cast<std::size_t>(i)] == 1) ? 0.519 : 0.530;
            req.items.push_back({.nodeId = symId, .modelMatrixColMajor = makeTransform(x, symY, 0.0)});
        }

        const GpuImageHandle cyclesImg = hub.cmdDraw(req);

        if (f == 15 || f == 98 || f == 190 || f == 275) {
            const int snap = (f == 15) ? 1 : (f == 98) ? 2 : (f == 190) ? 3 : 4;
            hub.exportPng(cyclesImg, "build-clang-cycles/turing_preview_0" + std::to_string(snap) + ".png");
        }
        hub.cmdEncodeVideoFrame(enc, cyclesImg, static_cast<std::int64_t>(f));
        hub.submitAndReclaim();
    }

    std::cout << "Intricate Turing Machine dev video exported: " << outPath << "\n";
    return 0;
}
