#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <string>
#include <variant>
#include <vector>

import stucanvas;

using namespace stucanvas::art;
using namespace stucanvas::modeling;
using namespace stucanvas::graphics;

int main(int argc, char** argv) {
    bool runDlssBench = false;
    std::string outPng = "/home/friendships666/StuCanvas-Reborn/output/v8_stucanvas_vortex.png";
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--dlss-bench") runDlssBench = true;
        else outPng = arg;
    }

    using Clock = std::chrono::steady_clock;
    const auto tModel0 = Clock::now();

    // --- 1. Materials (OpenPBR) ---
    ArtStore art;
    const auto floorMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.10f, 0.11f, 0.13f, 1.0f}, .metallic = 0.05f, .roughness = 0.28f,
        .clearCoat = 0.15f, .clearCoatRoughness = 0.18f,
    }));
    const auto castAlumMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.72f, 0.74f, 0.77f, 1.0f}, .metallic = 0.92f, .roughness = 0.32f,
    }));
    const auto darkIronMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.16f, 0.17f, 0.19f, 1.0f}, .metallic = 0.85f, .roughness = 0.42f,
    }));
    const auto redCoverMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.78f, 0.06f, 0.06f, 1.0f}, .metallic = 0.35f, .roughness = 0.20f,
        .clearCoat = 0.65f, .clearCoatRoughness = 0.08f,
    }));
    const auto chromeMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.92f, 0.93f, 0.96f, 1.0f}, .metallic = 1.0f, .roughness = 0.08f,
    }));
    const auto titaniumMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.76f, 0.65f, 0.50f, 1.0f}, .metallic = 1.0f, .roughness = 0.18f,
    }));
    const auto rubberMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.05f, 0.055f, 0.06f, 1.0f}, .metallic = 0.0f, .roughness = 0.75f,
    }));
    const auto goldBoltMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.92f, 0.72f, 0.26f, 1.0f}, .metallic = 1.0f, .roughness = 0.16f,
    }));

    // --- 2. V8 Engine FBIP Modeling (Y-up, crankshaft along X, banks at +/-45 deg in YZ) ---
    std::vector<DrawItem> items;
    auto push = [&](Mesh3d m) { items.push_back({.geometry = std::move(m)}); };

    // Studio floor
    push(Mesh3d::box({14.0, 0.10, 14.0}, true).translate({0.0, -0.05, 0.0}).withMaterial(floorMat));

    // Oil pan + cooling fins
    push(Mesh3d::box({0.56, 0.10, 0.26}, true).translate({0.0, 0.06, 0.0}).withMaterial(darkIronMat));
    push(Mesh3d::box({0.52, 0.015, 0.28}, true).arrayLinear(4, {0.0, 0.022, 0.0}).translate({0.0, 0.025, 0.0}).withMaterial(darkIronMat));

    // Lower crankcase + main bearing saddle
    push(Mesh3d::box({0.54, 0.14, 0.24}, true).translate({0.0, 0.18, 0.0}).withMaterial(castAlumMat));
    push(Mesh3d::cylinder(0.055, 0.62, 48, true).rotate({0.0, 90.0, 0.0}).translate({0.0, 0.18, 0.0}).withMaterial(chromeMat));

    // Left & Right 90-degree V cylinder banks (4 cylinders per bank, real boolean bores)
    for (int side : {-1, 1}) {
        const double s = static_cast<double>(side);
        const double bankRotX = s * 45.0; // tilts +Y toward +Z (side=+1) or -Z (side=-1)
        const double xStagger = (side == 1) ? 0.014 : -0.014;

        // Cylinder bank block with 4 boolean-subtracted cylinder bores
        Mesh3d bank = Mesh3d::box({0.50, 0.22, 0.16}, true);
        for (int i = 0; i < 4; ++i) {
            const double cx = -0.1725 + static_cast<double>(i) * 0.115;
            bank = std::move(bank).subtract(
                Mesh3d::cylinder(0.043, 0.26, 36, true).rotate({90.0, 0.0, 0.0}).translate({cx, 0.02, 0.0}));
        }
        push(std::move(bank).translate({0.0, 0.13, 0.0}).rotate({bankRotX, 0.0, 0.0})
                 .translate({xStagger, 0.19, s * 0.04}).withMaterial(castAlumMat));

        // Cylinder head
        push(Mesh3d::box({0.51, 0.075, 0.185}, true).translate({0.0, 0.275, 0.0}).rotate({bankRotX, 0.0, 0.0})
                 .translate({xStagger, 0.19, s * 0.04}).withMaterial(castAlumMat));

        // Red anodized valve cover + cooling ribs + chrome bolts
        push(Mesh3d::box({0.49, 0.065, 0.165}, true).translate({0.0, 0.345, 0.0}).rotate({bankRotX, 0.0, 0.0})
                 .translate({xStagger, 0.19, s * 0.04}).withMaterial(redCoverMat));
        push(Mesh3d::box({0.46, 0.012, 0.014}, true).arrayLinear(4, {0.0, 0.0, 0.036})
                 .translate({0.0, 0.382, -0.054}).rotate({bankRotX, 0.0, 0.0})
                 .translate({xStagger, 0.19, s * 0.04}).withMaterial(chromeMat));
        push(Mesh3d::cylinder(0.008, 0.016, 16, true).rotate({90.0, 0.0, 0.0})
                 .arrayLinear(5, {0.105, 0.0, 0.0}).translate({-0.21, 0.382, s * 0.072})
                 .rotate({bankRotX, 0.0, 0.0}).translate({xStagger, 0.19, s * 0.04}).withMaterial(goldBoltMat));

        // 4-into-1 Titanium exhaust header pipes + collector
        for (int i = 0; i < 4; ++i) {
            const double cx = xStagger - 0.1725 + static_cast<double>(i) * 0.115;
            const std::vector<Point3d> spine{
                {cx, 0.36, s * 0.25},
                {cx, 0.33, s * 0.35},
                {cx * 0.72 - 0.06, 0.23, s * 0.38},
                {-0.18, 0.15, s * 0.32},
                {-0.33, 0.14, s * 0.28},
            };
            push(Mesh3d::pipe(spine, 0.020, 20).withMaterial(titaniumMat));
        }
        push(Mesh3d::cylinder(0.036, 0.14, 32, true).rotate({0.0, 90.0, 0.0})
                 .translate({-0.36, 0.14, s * 0.28}).withMaterial(titaniumMat));
    }

    // Center V-valley intake plenum, fuel rails & 8 polished chrome velocity stacks
    push(Mesh3d::box({0.46, 0.075, 0.16}, true).translate({0.0, 0.42, 0.0}).withMaterial(darkIronMat));
    for (int side : {-1, 1}) {
        const double s = static_cast<double>(side);
        push(Mesh3d::cylinder(0.012, 0.46, 24, true).rotate({0.0, 90.0, 0.0})
                 .translate({0.0, 0.46, s * 0.095}).withMaterial(redCoverMat));
        for (int i = 0; i < 4; ++i) {
            const double cx = -0.1725 + static_cast<double>(i) * 0.115;
            push(Mesh3d::cone(0.022, 0.030, 0.11, 36, true).rotate({90.0, 0.0, 0.0})
                     .translate({cx, 0.505, s * 0.048}).withMaterial(chromeMat));
            push(Mesh3d::torus(0.030, 0.0055, 24).rotate({90.0, 0.0, 0.0})
                     .translate({cx, 0.560, s * 0.048}).withMaterial(chromeMat));
        }
    }

    // Front timing cover, pulley system & serpentine belt
    push(Mesh3d::box({0.055, 0.26, 0.28}, true).translate({0.295, 0.22, 0.0}).withMaterial(castAlumMat));
    const auto addPulley = [&](double y, double z, double r, double w, std::uint32_t mat) {
        push(Mesh3d::cylinder(r, w, 48, true).rotate({0.0, 90.0, 0.0}).translate({0.345, y, z}).withMaterial(mat));
        push(Mesh3d::cylinder(r * 0.35, w + 0.012, 24, true).rotate({0.0, 90.0, 0.0}).translate({0.348, y, z}).withMaterial(goldBoltMat));
    };
    addPulley(0.18, 0.00, 0.072, 0.036, darkIronMat); // Crank pulley
    addPulley(0.32, 0.00, 0.052, 0.030, chromeMat);   // Water pump pulley
    addPulley(0.39, 0.17, 0.056, 0.028, darkIronMat); // Right cam gear
    addPulley(0.39, -0.17, 0.056, 0.028, darkIronMat);// Left cam gear
    addPulley(0.24, 0.14, 0.030, 0.026, chromeMat);   // Tensioner
    addPulley(0.24, -0.14, 0.030, 0.026, chromeMat);  // Idler
    const std::vector<Point3d> beltLoop{
        {0.345, 0.11, 0.0}, {0.345, 0.24, 0.165}, {0.345, 0.44, 0.18},
        {0.345, 0.37, 0.0}, {0.345, 0.44, -0.18}, {0.345, 0.24, -0.165}, {0.345, 0.11, 0.0},
    };
    push(Mesh3d::pipe(beltLoop, 0.011, 12).withMaterial(rubberMat));

    // Rear flywheel with 6 boolean weight-reduction holes + ring gear
    Mesh3d flywheel = Mesh3d::cylinder(0.155, 0.036, 64, true).rotate({0.0, 90.0, 0.0});
    for (int i = 0; i < 6; ++i) {
        const double a = static_cast<double>(i) * (3.14159265358979323846 / 3.0);
        flywheel = std::move(flywheel).subtract(
            Mesh3d::cylinder(0.026, 0.06, 24, true).rotate({0.0, 90.0, 0.0})
                .translate({0.0, 0.088 * std::cos(a), 0.088 * std::sin(a)}));
    }
    push(std::move(flywheel).translate({-0.31, 0.18, 0.0}).withMaterial(darkIronMat));
    push(Mesh3d::torus(0.158, 0.010, 48).rotate({0.0, 90.0, 0.0}).translate({-0.31, 0.18, 0.0}).withMaterial(chromeMat));

    const auto tModel1 = Clock::now();
    const double modelingMs = std::chrono::duration<double, std::milli>(tModel1 - tModel0).count();

    std::size_t totalVerts = 0, totalTris = 0;
    for (const auto& it : items) {
        if (const auto* m = std::get_if<Mesh3d>(&it.geometry)) {
            totalVerts += m->vertexCount();
            totalTris += m->triangleCount();
        }
    }

    // --- 3. Studio Lighting & Camera ---
    SceneSettings3D sceneSettings{};
    sceneSettings.environment = SceneEnvironment3D{
        .kind = EnvironmentKind::Procedural,
        .zenithColorLinearRgb = {0.14f, 0.16f, 0.21f},
        .environmentIntensityScale = 0.80f,
    };
    sceneSettings.lights = {
        SceneLight3D{
            .id = 1U, .kind = LightKind::Area,
            .positionMeters = {1.5, 1.8, 1.6}, .travelDirection = {-0.55, -0.60, -0.58},
            .colorLinearRgb = {1.0f, 0.96f, 0.90f}, .intensityInSelectedUnit = 26.0, .areaSizeXyMeters = {1.6f, 1.6f},
        },
        SceneLight3D{
            .id = 2U, .kind = LightKind::Area,
            .positionMeters = {-1.8, 1.4, -1.4}, .travelDirection = {0.65, -0.45, 0.55},
            .colorLinearRgb = {0.64f, 0.82f, 1.0f}, .intensityInSelectedUnit = 20.0, .areaSizeXyMeters = {1.8f, 1.8f},
        },
        SceneLight3D{
            .id = 3U, .kind = LightKind::Area,
            .positionMeters = {0.1, 2.3, 0.1}, .travelDirection = {-0.04, -0.99, -0.04},
            .colorLinearRgb = {1.0f, 0.99f, 0.97f}, .intensityInSelectedUnit = 16.0, .areaSizeXyMeters = {1.5f, 1.5f},
        },
    };

    const DrawRequest req{
        .width = 1920, .height = 1080, .art = &art, .items = items,
        .camera = {
            .eyePositionMeters = {1.12, 0.72, 1.08},
            .targetPositionMeters = {-0.02, 0.29, 0.0},
            .upDirection = {0.0, 1.0, 0.0},
            .verticalFovDegrees = 34.0,
            .exposureOffsetEv = 0.10,
        },
        .rayTraceSamplesPerPixelOverride = 64,
        .rayTraceMaxTotalBouncesOverride = 8,
        .rayTraceDenoiseEnabledOverride = true,
        .sceneSettings = sceneSettings,
    };

    GraphicsHub hub;
    const auto tCold0 = Clock::now();
    const GpuImageHandle img1 = hub.cmdDraw(req);
    hub.exportPng(img1, outPng);
    const auto tCold1 = Clock::now();
    const double renderColdMs = std::chrono::duration<double, std::milli>(tCold1 - tCold0).count();

    const auto tWarm0 = Clock::now();
    const GpuImageHandle img2 = hub.cmdDraw(req);
    const auto tSubmit = Clock::now();
    const auto px = hub.readbackRgba(img2);
    hub.submitAndReclaim();
    const auto tWarm1 = Clock::now();
    const double submitMs = std::chrono::duration<double, std::milli>(tSubmit - tWarm0).count();
    const double renderWarmMs = std::chrono::duration<double, std::milli>(tWarm1 - tWarm0).count();
    if (px.empty()) return 1;

    DrawRequest reqNoDen = req;
    reqNoDen.rayTraceDenoiseEnabledOverride = false;
    const auto tNoDen0 = Clock::now();
    const GpuImageHandle img3 = hub.cmdDraw(reqNoDen);
    const auto px3 = hub.readbackRgba(img3);
    hub.submitAndReclaim();
    const auto tNoDen1 = Clock::now();
    const double renderNoDenMs = std::chrono::duration<double, std::milli>(tNoDen1 - tNoDen0).count();
    if (px3.empty()) return 1;

    std::cout << std::fixed << std::setprecision(2)
              << "=== StuCanvas-Vortex V8 Engine Benchmark ===\n"
              << "Parts: " << items.size() << " | Verts: " << totalVerts << " | Tris: " << totalTris << "\n"
              << "Modeling time:    " << modelingMs << " ms\n"
              << "Render (cold+PNG):" << renderColdMs << " ms (1920x1080 @ 64 spp, OptiX Denoise)\n"
              << "Render (warm):    " << renderWarmMs << " ms (cmdDraw CPU=" << submitMs << " ms)\n"
              << "Render (nodenoise):" << renderNoDenMs << " ms (1920x1080 @ 64 spp, no denoise)\n"
              << "Output PNG:       " << outPng << "\n";

    if (runDlssBench) {
        auto benchCase = [&](const char* label, DrawRequest r, const char* savePath = nullptr) -> double {
            // Warmup 1 frame (creates NGX feature / settles caches)
            const GpuImageHandle w = hub.cmdDraw(r);
            (void)hub.readbackRgba(w);
            hub.submitAndReclaim();

            constexpr int kIters = 3;
            double totalMs = 0.0;
            for (int it = 0; it < kIters; ++it) {
                const auto t0 = Clock::now();
                const GpuImageHandle img = hub.cmdDraw(r);
                const auto buf = hub.readbackRgba(img);
                hub.submitAndReclaim();
                const auto t1 = Clock::now();
                if (buf.empty()) return -1.0;
                totalMs += std::chrono::duration<double, std::milli>(t1 - t0).count();
                if (savePath != nullptr && it == kIters - 1) {
                    hub.exportPng(img, savePath);
                }
            }
            const double avgMs = totalMs / static_cast<double>(kIters);
            std::cout << "  " << label << ": " << avgMs << " ms (" << (1000.0 / avgMs) << " FPS)\n";
            return avgMs;
        };

        std::cout << "\n=== DLSS 4.5 vs Native Benchmark (1920x1080 V8 Engine) ===\n";
        const double nat64 = benchCase("Native 64spp + OptiX Denoise       ", req);

        DrawRequest nat4Req = req;
        nat4Req.rayTraceSamplesPerPixelOverride = 4;
        const double nat4 = benchCase("Native  4spp + OptiX Denoise       ", nat4Req);

        auto makeDlssReq = [&](DlssMode mode, DlssQuality q, int spp) {
            DrawRequest r = req;
            r.rayTraceSamplesPerPixelOverride = spp;
            r.rayTraceDenoiseEnabledOverride = false;
            r.sceneSettings.dlss = SceneDlss3D{
                .enabled = true,
                .mode = mode,
                .quality = q,
                .controls = DlssControls3D{
                    .modelPreset = DlssPreset::TransformerGen2,
                },
            };
            return r;
        };

        const double rrQ64 = benchCase("DLSS 4.5 RR Quality     64spp      ",
            makeDlssReq(DlssMode::RayReconstruction, DlssQuality::Quality, 64),
            "/home/friendships666/StuCanvas-Reborn/output/v8_dlss45_rr_q64.png");
        const double rrB64 = benchCase("DLSS 4.5 RR Balanced    64spp      ",
            makeDlssReq(DlssMode::RayReconstruction, DlssQuality::Balanced, 64));
        const double rrP64 = benchCase("DLSS 4.5 RR Performance 64spp      ",
            makeDlssReq(DlssMode::RayReconstruction, DlssQuality::Performance, 64));
        const double srP64 = benchCase("DLSS 4.5 SR Performance 64spp      ",
            makeDlssReq(DlssMode::SuperResolution, DlssQuality::Performance, 64));

        const double rrQ4 = benchCase("DLSS 4.5 RR Quality      4spp      ",
            makeDlssReq(DlssMode::RayReconstruction, DlssQuality::Quality, 4),
            "/home/friendships666/StuCanvas-Reborn/output/v8_dlss45_rr_q4.png");
        const double rrB4 = benchCase("DLSS 4.5 RR Balanced     4spp      ",
            makeDlssReq(DlssMode::RayReconstruction, DlssQuality::Balanced, 4));
        const double rrP4 = benchCase("DLSS 4.5 RR Performance  4spp      ",
            makeDlssReq(DlssMode::RayReconstruction, DlssQuality::Performance, 4));
        const double srP4 = benchCase("DLSS 4.5 SR Performance  4spp      ",
            makeDlssReq(DlssMode::SuperResolution, DlssQuality::Performance, 4));

        std::cout << "\n--- Speedup Summary ---\n"
                  << "  64spp RR Quality     vs Native 64spp: " << (nat64 / rrQ64) << "x\n"
                  << "  64spp RR Balanced    vs Native 64spp: " << (nat64 / rrB64) << "x\n"
                  << "  64spp RR Performance vs Native 64spp: " << (nat64 / rrP64) << "x\n"
                  << "  64spp SR Performance vs Native 64spp: " << (nat64 / srP64) << "x\n"
                  << "   4spp RR Quality     vs Native  4spp: " << (nat4 / rrQ4) << "x  (vs Native 64spp: " << (nat64 / rrQ4) << "x)\n"
                  << "   4spp RR Balanced    vs Native  4spp: " << (nat4 / rrB4) << "x  (vs Native 64spp: " << (nat64 / rrB4) << "x)\n"
                  << "   4spp RR Performance vs Native  4spp: " << (nat4 / rrP4) << "x  (vs Native 64spp: " << (nat64 / rrP4) << "x)\n"
                  << "   4spp SR Performance vs Native  4spp: " << (nat4 / srP4) << "x  (vs Native 64spp: " << (nat64 / srP4) << "x)\n";
    }
    return 0;
}
