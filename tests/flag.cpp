// Build: ninja -C build-clang-dev stucanvas_flag
// Run: build-clang-dev/stucanvas_flag output/flag-frames --ipc --airflow
// For timing without graphics: build-clang-dev/stucanvas_flag --simulate-only --ipc --airflow
// ffmpeg -framerate 30 -i output/flag-frames/%04d.png -c:v libx264 -crf 16 -pix_fmt yuv420p output/flag.mp4
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <span>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>
import stucanvas;
using namespace stucanvas::storm;
using namespace stucanvas::modeling;
using namespace stucanvas::graphics;
using namespace stucanvas::art;
namespace {
using U = std::uint32_t;
using Color = std::array<double, 3>;
constexpr int nx = 42, ny = 24;
constexpr double W = 2.1, H = 1.2;
Color mix(Color a, Color b, double f) {
    for (unsigned k = 0; k < 3; k++)
        a[k] += (b[k] - a[k]) * std::clamp(f, 0., 1.);
    return a;
}
template <class F> U texture(ArtStore &art, U w, U h, F paint) {
    std::vector<std::uint8_t> buf;
    buf.reserve(w * h * 4);
    for (U j = 0; j < h; j++)
        for (U i = 0; i < w; i++) {
            auto c = paint((i + .5) / w, (j + .5) / h);
            for (double a : c)
                buf.push_back(static_cast<std::uint8_t>(std::clamp(a, 0., 255.)));
            buf.push_back(255);
        }
    return art.addTextureRgba8({.width = w,
                                .height = h,
                                .rgba = std::move(buf),
                                .wrapU = TextureWrap::ClampToEdge,
                                .wrapV = TextureWrap::ClampToEdge});
}
Color cloth(double u, double v) {
    const Color navy{10, 39, 78}, gold{255, 162, 48}, ivory{255, 246, 215}, sea{0, 160, 167};
    double x = u * W, y = v * H;
    double dx = x - .89, dy = y - .54, r = std::hypot(dx, dy), a = std::atan2(dy, dx);
    Color c = navy;
    if (r < .26)
        c = mix(gold, {246, 78, 43}, (dy + .2) * 2.5);
    if (r > .285 && r < .372 + .032 * std::cos(24 * a) && std::cos(48 * a) > .76)
        c = gold;
    double crest = y - .67 - .084 * std::sin(x * 4.8 + .7);
    if (crest > -.028)
        c = navy;
    if (crest > 0)
        c = ivory;
    if (crest > .032)
        c = sea;
    if (crest > .098 + .024 * std::cos(5 * x))
        c = {0, 100, 137};
    if (y > .85 + .075 * std::sin(5 * x - 1.3))
        c = ivory;
    if (y > .87 + .075 * std::sin(5 * x - 1.3))
        c = navy;
    if (u < .031)
        c = ivory;
    double edge = std::min({x, W - x, y, H - y});
    if (edge < .026)
        c = mix(c, {0, 0, 0}, .16);
    if ((std::abs(edge - .019) < .0015 || std::abs(edge - .009) < .001 || std::abs(x - .058) < .0015) &&
        std::sin(470 * (x + y)) > .0)
        c = mix(c, ivory, .5);
    double weave = 1 + .055 * std::cos(1930 * x) * std::sin(1840 * y) + .03 * std::cos(1630 * y);
    for (auto &k : c)
        k *= weave;
    return c;
}
Color sky(double u, double v) {
    double n = fbm3d({u * 5, v * 11, 1.98}, 6);
    auto c = mix({36, 107, 171}, {226, 236, 232}, v * 1.6 - .32);
    return mix(c, {255, 249, 231}, (n - .50) * 3.1);
}
std::vector<float> normals(const SoftBodyState3D &s) {
    auto &p = s.vertexPositions;
    std::vector<float> n(p.size());
    for (size_t i = 0; i < s.indices.size(); i += 3) {
        U a = 3 * s.indices[i], b = 3 * s.indices[i + 1], c = 3 * s.indices[i + 2];
        for (U k = 0; k < 3; k++) {
            U l = (k + 1) % 3, m = (k + 2) % 3;
            float f = float((p[b + l] - p[a + l]) * (p[c + m] - p[a + m]) -
                            (p[b + m] - p[a + m]) * (p[c + l] - p[a + l]));
            for (auto j : {a, b, c})
                n[j + k] += f;
        }
    }
    for (size_t i = 0; i < n.size(); i += 3) {
        float length = std::hypot(n[i], n[i + 1], n[i + 2]);
        if (!(length > 1e-10f))
            throw std::runtime_error("Invalid cloth normal");
        for (U k = 0; k < 3; k++)
            n[i + k] /= length;
    }
    return n;
}
} // namespace
int main(int argc, char **argv) {
    bool ipc = false, airflow = false, simulateOnly = false;
    bool resume = false;
    std::filesystem::path folder;
    for (int i = 1; i < argc; i++) {
        const std::string_view arg = argv[i];
        if (arg == "--ipc")
            ipc = true;
        else if (arg == "--airflow")
            airflow = true;
        else if (arg == "--resume")
            resume = true;
        else if (arg == "--simulate-only")
            simulateOnly = true;
        else if (!arg.starts_with("-") && folder.empty())
            folder = argv[i];
        else
            throw std::invalid_argument(
                "Usage: stucanvas_flag [frame-directory] [--ipc] [--airflow] [--simulate-only] [--resume]");
    }
    const bool preview = folder.empty();
    if (preview)
        folder = "/tmp/stuflag";
    if (!simulateOnly)
        std::filesystem::create_directories(folder);
    auto grid = Mesh3d::grid(W, H, nx, ny).rotate({90, 0, 0});
    auto desc = pinVerticesInBox(applyClothPreset(makeSoftBodyFromMesh(grid), ClothMaterialPreset::Silk),
                                 {-1.06, -1, -1}, {-1.049, 1, 1});
    if (std::count(desc.vertexInvMasses.begin(), desc.vertexInvMasses.end(), 0.) != ny + 1)
        throw std::runtime_error("Missing hoist pins");
    desc.compliance = 1e-6;
    desc.bendCompliance = .028;
    desc.numIterations = 8;
    desc.linearDamping = .52;
    std::vector<float> uv;
    for (size_t i = 0; i < desc.meshPositions.size(); i += 3) {
        uv.push_back(float(.5 + desc.meshPositions[i] / W));
        uv.push_back(float(.5 - desc.meshPositions[i + 1] / H));
    }
    PhysicsWorld3D world(
        {.fixedTimeStepSeconds = 1. / 240,
         .maxBodies = 128,
         .workerThreads = 2,
         .enableCache = !simulateOnly,
         .softBodyContact = {.backend = ipc ? SoftBodyContact::JoltIPC : SoftBodyContact::Jolt}});
    world.addSoftBody(desc);
    if (airflow) {
        world.addForceField({.kind = ForceField3DKind::Airflow,
                             .direction = {1, .28, .02},
                             .strength = 13,
                             .gustFrequencyHz = .49,
                             .gustAmplitude = .16});
        for (double sign : {1., -1.})
            world.addForceField({.kind = ForceField3DKind::Airflow,
                                 .originMeters = {-.78, 0, 0},
                                 .direction = {0, 0, sign},
                                 .strength = 4,
                                 .radiusMeters = 1.15,
                                 .gustFrequencyHz = sign > 0 ? 1.68 : 1.24,
                                 .gustAmplitude = .93});
        world.addForceField({.kind = ForceField3DKind::Turbulence, .strength = 3, .turbulenceFrequency = 6.1});
    } else {
        world.addForceField(
            {.direction = {1, .35, 0}, .strength = 24, .gustFrequencyHz = .49, .gustAmplitude = .15});
        world.addForceField({.kind = ForceField3DKind::Turbulence, .strength = 7, .turbulenceFrequency = 6.1});
        world.addForceField({.kind = ForceField3DKind::Drag, .strength = 2.6});
        // Localized crosswind at the hoist drives travelling folds through the constrained sheet.
        for (double sign : {1., -1.})
            world.addForceField({.originMeters = {-.64, 0, 0},
                                 .direction = {0, 0, sign},
                                 .strength = 32,
                                 .radiusMeters = .97,
                                 .gustFrequencyHz = sign > 0 ? 1.68 : 1.24,
                                 .gustAmplitude = .92});
    }
    const auto begin = std::chrono::steady_clock::now();
    world.step(360);
    std::vector<SoftBodyState3D> frames;
    frames.reserve(180);
    double maxPinError = 0, maxStretch = 0;
    for (int i = 0; i < 180; i++) {
        world.step(8);
        const auto &state = world.softBodyStates().front();
        auto &p = state.vertexPositions;
        for (size_t j = 0; j < p.size(); j += 3) {
            if (desc.vertexInvMasses[j / 3] == 0)
                for (int k = 0; k < 3; k++)
                    maxPinError =
                        std::max(maxPinError, std::abs(p[j + size_t(k)] - desc.meshPositions[j + size_t(k)]));
            else
                maxStretch = std::max(
                    maxStretch, std::hypot(p[j] - p[j - 3], p[j + 1] - p[j - 2], p[j + 2] - p[j - 1]) * nx / W);
        }
        if (i % 15 == 0)
            std::cerr << i << " tip " << p[3 * nx] << " " << p[3 * nx + 1] << " " << p[3 * nx + 2] << " pin "
                      << p[0] << " " << p[1] << " " << p[2] << std::endl;
        if (!simulateOnly && (!preview || i % 30 == 0))
            frames.push_back(state);
    }
    std::cerr << "Physics seconds: "
              << std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count() << std::endl;
    std::cerr << "Pin drift (m): " << maxPinError << " max horizontal stretch ratio: " << maxStretch
              << std::endl;
    if (simulateOnly)
        return 0;
    ArtStore art;
    auto map = texture(art, 2100, 1200, cloth);
    auto fabric = art.addOpenPbrMaterial({.baseColor = {1, 1, 1, 1},
                                          .specularWeight = .35f,
                                          .roughness = .58f,
                                          .fuzzWeight = .1f,
                                          .thinWalled = true,
                                          .doubleSided = true,
                                          .baseColorMapId = map});
    auto gold =
        art.addOpenPbrMaterial({.baseColor = {.93f, .54f, .14f, 1}, .metallic = .94f, .roughness = .24f});
    auto silver =
        art.addOpenPbrMaterial({.baseColor = {.52f, .59f, .66f, 1}, .metallic = .84f, .roughness = .29f});
    auto clouds = texture(art, 1600, 900, sky);
    auto skyMat = art.addOpenPbrMaterial(
        {.baseWeight = 0, .specularWeight = 0, .emissionLuminance = 1.0f, .emissiveMapId = clouds});
    DrawRequest req{.width = preview ? 800u : 1920u,
                    .height = preview ? 450u : 1080u,
                    .art = &art,
                    .camera = {.eyePositionMeters = {.93, -.61, 4.2},
                               .targetPositionMeters = {-.035, -.027, 0},
                               .upDirection = {0, 1, 0},
                               .verticalFovDegrees = 25},
                    .rayTraceSamplesPerPixelOverride = preview ? 6u : 16u,
                    .rayTraceMaxTotalBouncesOverride = 2,
                    .rayTraceDenoiseEnabledOverride = false};
    req.sceneSettings.environment.environmentIntensityScale = .94f;
    req.sceneSettings.lights = {{.id = 1,
                                 .kind = LightKind::Directional,
                                 .travelDirection = {.84, -.64, -.48},
                                 .colorLinearRgb = {1, .88f, .70f},
                                 .intensityInSelectedUnit = 5.3,
                                 .directionalAngularDiameterDeg = 3}};
    auto add = [&](Mesh3d mesh, U mat) {
        req.items.push_back({.geometry = std::move(mesh).withMaterial(mat)});
    };
    MeshBuilder back;
    back.addVertex({-8, 5, -8}, {0, 0});
    back.addVertex({-8, -3, -8}, {0, 1});
    back.addVertex({6, -3, -8}, {1, 1});
    back.addVertex({6, 5, -8}, {1, 0});
    back.addQuad(0, 1, 2, 3);
    add(back.build(), skyMat);
    constexpr double pole = -1.097;
    add(Mesh3d::beam({pole, -3, 0}, {pole, .70, 0}, .031, 48), silver);
    add(Mesh3d::sphere(.063, 40).translate({pole, .762, 0}), gold);
    for (double y : {-.59, .59, .67}) {
        add(Mesh3d::beam({pole, y - .016, 0}, {pole, y + .016, 0}, .041, 40), gold);
        if (y < .66)
            add(Mesh3d::beam({pole, y, 0}, {-1.03, y, 0}, .008), gold);
    }
    GraphicsHub hub;
    int i = 0;
    for (const auto &state : frames) {
        req.items.push_back({.geometry = meshFromSoftBodyState(state).withMaterial(fabric),
                             .customUvs = uv,
                             .customNormals = normals(state)});
        char file[32];
        std::snprintf(file, sizeof(file), "%04d.png", i);
        if (!resume || !std::filesystem::is_regular_file(folder / file)) {
            auto im = hub.cmdDraw(req);
            hub.exportPng(im, (folder / file).string());
        }
        req.items.pop_back();
        i += preview ? 30 : 1;
    }
}
