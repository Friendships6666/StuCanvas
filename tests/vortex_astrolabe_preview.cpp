#include <cmath>
#include <iostream>
#include <string>

import stucanvas;

using namespace stucanvas::art;
using namespace stucanvas::geometry;
using namespace stucanvas::graphics;

int main(int argc, char** argv) {
    const std::string outputPath = (argc > 1)
        ? std::string(argv[1])
        : std::string("/home/friendships666/StuCanvas-Reborn/vortex_astrolabe_render.png");

    ArtStore art;

    // 1. Procedural studio floor texture (subtle dark slate grid)
    const auto floorTex = art.addCheckerTexture({
        .width = 512,
        .height = 512,
        .colorA = {22, 26, 34, 255},
        .colorB = {30, 35, 46, 255},
        .cellsX = 16,
        .cellsY = 16,
    });
    auto floorNode = makeOpenPbrMaterial({
        .baseColor = {1.0f, 1.0f, 1.0f, 1.0f},
        .metallic = 0.05f,
        .roughness = 0.24f,
        .clearCoat = 0.35f,
        .clearCoatRoughness = 0.12f,
        .baseColorMapId = floorTex,
    });
    floorNode.uvScaleX = 6.0f;
    floorNode.uvScaleY = 6.0f;
    const auto floorMat = art.addOpenPbrMaterial(std::move(floorNode));

    // 2. Brushed 24k Gold
    const auto goldMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.96f, 0.76f, 0.30f, 1.0f},
        .metallic = 1.0f,
        .roughness = 0.14f,
        .clearCoat = 0.25f,
        .clearCoatRoughness = 0.08f,
    }));

    // 3. Rose-Copper Bronze
    const auto copperMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.88f, 0.48f, 0.32f, 1.0f},
        .metallic = 1.0f,
        .roughness = 0.18f,
    }));

    // 4. Iridescent Bismuth-Titanium Core
    const auto iridMat = art.addOpenPbrMaterial(makeIridescentMaterial({
        .baseColor = {0.12f, 0.15f, 0.22f, 1.0f},
        .thinFilmThicknessNm = 460.0f,
        .thinFilmIor = 1.42f,
    }));

    // 5. Optical Crown Glass
    const auto glassMat = art.addOpenPbrMaterial(makeGlassMaterial({
        .color = {0.95f, 0.99f, 1.0f},
        .roughness = 0.015f,
        .ior = 1.54f,
        .dispersionScale = 0.45f,
    }));

    // 6. Subsurface Ivory-Jade Pedestal
    const auto waxMat = art.addOpenPbrMaterial(makeSubsurfaceWaxMaterial({
        .baseColor = {0.86f, 0.88f, 0.84f, 1.0f},
        .subsurfaceWeight = 0.75f,
        .subsurfaceRadius = 0.06f,
    }));

    // 7. Glowing Amber Jewel Core
    const auto emberMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {1.0f, 0.65f, 0.22f, 1.0f},
        .roughness = 0.1f,
        .emissive = {1.0f, 0.55f, 0.14f},
        .emissiveIntensity = 4.5f,
    }));

    // Global SceneSettings: lighting & environment (Graphics draw configuration)
    SceneSettings3D sceneSettings{};
    sceneSettings.environment = SceneEnvironment3D{
        .kind = EnvironmentKind::Procedural,
        .zenithColorLinearRgb = {0.14f, 0.17f, 0.24f},
        .environmentIntensityScale = 0.75f,
    };
    sceneSettings.lights = {
        SceneLight3D{
            .id = 1U,
            .kind = LightKind::Area,
            .positionMeters = {3.6, 4.0, 3.4},
            .travelDirection = {-0.58, -0.62, -0.52},
            .colorLinearRgb = {1.0f, 0.94f, 0.84f},
            .intensityInSelectedUnit = 52.0,
            .areaSizeXyMeters = {2.6f, 2.6f},
        },
        SceneLight3D{
            .id = 2U,
            .kind = LightKind::Area,
            .positionMeters = {-3.8, 2.8, -2.2},
            .travelDirection = {0.72, -0.45, 0.52},
            .colorLinearRgb = {0.55f, 0.80f, 1.0f},
            .intensityInSelectedUnit = 38.0,
            .areaSizeXyMeters = {2.8f, 2.8f},
        },
        SceneLight3D{
            .id = 3U,
            .kind = LightKind::Area,
            .positionMeters = {0.0, 4.8, 1.2},
            .travelDirection = {0.0, -0.96, -0.25},
            .colorLinearRgb = {1.0f, 0.98f, 0.96f},
            .intensityInSelectedUnit = 28.0,
            .areaSizeXyMeters = {2.2f, 2.2f},
        },
    };

    // --- FBIP Geometry Modeling ---
    const Mesh3d floorMesh = Mesh3d::box({22.0, 0.2, 22.0}, true)
        .translate({0.0, -1.45, 0.0})
        .withMaterial(floorMat);

    // CAD B-Rep filleted plinth + smooth lofted pedestal
    const Brep3d plinthBrep = Brep3d::cylinder(1.05, 0.18, false)
        .fillet(0.04)
        .rotate({-90.0, 0.0, 0.0})
        .translate({0.0, -1.35, 0.0})
        .withMaterial(waxMat);

    const Mesh3d pedestalCol = Brep3d::loftCircles({0.0, 0.0, 0.0}, 0.86, {0.0, 0.0, 0.50}, 0.44)
        .tessellate(0.004, 0.15)
        .rotate({-90.0, 0.0, 0.0})
        .translate({0.0, -1.20, 0.0})
        .withMaterial(waxMat);

    const Mesh3d pedestalTrim = Mesh3d::torus(0.46, 0.035, 64)
        .rotate({90.0, 0.0, 0.0})
        .translate({0.0, -0.68, 0.0})
        .withMaterial(goldMat);

    // Outer & middle gimbal rings with precision pivot pins
    const Mesh3d outerRing = Mesh3d::torus(1.02, 0.055, 72)
        .rotate({22.0, 18.0, 0.0})
        .translate({0.0, 0.42, 0.0})
        .withMaterial(goldMat);

    const Mesh3d outerPivots = Mesh3d::sweepCircle({-1.08, 0.0, 0.0}, {1.08, 0.0, 0.0}, 0.022, 16)
        .rotate({22.0, 18.0, 0.0})
        .translate({0.0, 0.42, 0.0})
        .withMaterial(goldMat);

    const Mesh3d middleRing = Mesh3d::torus(0.82, 0.042, 72)
        .rotate({-38.0, 42.0, 20.0})
        .translate({0.0, 0.42, 0.0})
        .withMaterial(copperMat);

    // Iridescent trefoil knot & optical glass sphere with glowing ember core
    std::vector<Point3d> trefoilPts;
    trefoilPts.reserve(181);
    for (int i = 0; i <= 180; ++i) {
        const double t = 6.283185307179586 * static_cast<double>(i) / 180.0;
        const double rScale = 0.22;
        trefoilPts.push_back({
            rScale * (std::sin(t) + 2.0 * std::sin(2.0 * t)),
            rScale * (std::cos(t) - 2.0 * std::cos(2.0 * t)),
            rScale * (-std::sin(3.0 * t)),
        });
    }
    const Mesh3d trefoil = Mesh3d::pipe(trefoilPts, 0.068, 32)
        .rotate({15.0, 30.0, 0.0})
        .translate({0.0, 0.42, 0.0})
        .withMaterial(iridMat);

    const Mesh3d crystalOrb = Mesh3d::sphere(0.24, 64)
        .translate({0.0, 0.42, 0.0})
        .withMaterial(glassMat);

    const Mesh3d emberCore = Mesh3d::icosphere(0.085, 3)
        .translate({0.0, 0.42, 0.0})
        .withMaterial(emberMat);

    // Render with Vortex via GraphicsHub
    GraphicsHub hub;
    const GpuImageHandle img = hub.cmdDraw(DrawRequest{
        .width = 1280,
        .height = 720,
        .art = &art,
        .items = {
            {.geometry = floorMesh},
            {.geometry = plinthBrep},
            {.geometry = pedestalCol},
            {.geometry = pedestalTrim},
            {.geometry = outerRing},
            {.geometry = outerPivots},
            {.geometry = middleRing},
            {.geometry = trefoil},
            {.geometry = crystalOrb},
            {.geometry = emberCore},
        },
        .camera = {
            .eyePositionMeters = {0.0, 0.85, 4.55},
            .targetPositionMeters = {0.0, -0.02, 0.0},
            .upDirection = {0.0, 1.0, 0.0},
            .verticalFovDegrees = 38.0,
            .exposureOffsetEv = 0.25,
        },
        .rayTraceSamplesPerPixelOverride = 128,
        .rayTraceMaxTotalBouncesOverride = 8,
        .rayTraceDenoiseEnabledOverride = true,
        .sceneSettings = sceneSettings,
    });

    hub.exportPng(img, outputPath);
    std::cout << "Rendered Vortex astrolabe image to: " << outputPath << '\n';
    return 0;
}
