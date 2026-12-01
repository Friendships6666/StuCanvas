#include <imgui.h>
#include <stuplot/stuplot.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

import stucanvas;

namespace {

using namespace stucanvas::art;
using namespace stucanvas::geometry;
using namespace stucanvas::graphics;

constexpr double kPi = 3.14159265358979323846;

Mat4d matMul(const Mat4d& a, const Mat4d& b) {
    Mat4d out{};
    for (int col = 0; col < 4; ++col) {
        for (int row = 0; row < 4; ++row) {
            double s = 0.0;
            for (int k = 0; k < 4; ++k) {
                s += a.cols[static_cast<std::size_t>(k * 4 + row)] *
                     b.cols[static_cast<std::size_t>(col * 4 + k)];
            }
            out.cols[static_cast<std::size_t>(col * 4 + row)] = s;
        }
    }
    return out;
}

Mat4d makeRotationY(double rad) {
    Mat4d m = Mat4d::identity();
    const double c = std::cos(rad), s = std::sin(rad);
    m.cols[0] = c;  m.cols[8] = s;
    m.cols[2] = -s; m.cols[10] = c;
    return m;
}

Mat4d makeRotationX(double rad) {
    Mat4d m = Mat4d::identity();
    const double c = std::cos(rad), s = std::sin(rad);
    m.cols[5] = c; m.cols[9] = -s;
    m.cols[6] = s; m.cols[10] = c;
    return m;
}

Mat4d makeTranslation(double x, double y, double z) {
    Mat4d m = Mat4d::identity();
    m.cols[12] = x;
    m.cols[13] = y;
    m.cols[14] = z;
    return m;
}

Mat4d buildViewProj(double eyeX, double eyeY, double eyeZ,
                    double tgtX, double tgtY, double tgtZ,
                    double fovDeg, double aspect) {
    double fx = tgtX - eyeX, fy = tgtY - eyeY, fz = tgtZ - eyeZ;
    const double fLen = std::sqrt(fx * fx + fy * fy + fz * fz);
    fx /= fLen; fy /= fLen; fz /= fLen;

    double rx = fy * 0.0 - fz * 1.0;
    double ry = fz * 0.0 - fx * 0.0;
    double rz = fx * 1.0 - fy * 0.0;
    const double rLen = std::sqrt(rx * rx + ry * ry + rz * rz);
    rx /= rLen; ry /= rLen; rz /= rLen;

    const double ux = ry * fz - rz * fy;
    const double uy = rz * fx - rx * fz;
    const double uz = rx * fy - ry * fx;

    Mat4d view = Mat4d::identity();
    view.cols[0] = rx;  view.cols[4] = ry;  view.cols[8]  = rz;  view.cols[12] = -(rx * eyeX + ry * eyeY + rz * eyeZ);
    view.cols[1] = ux;  view.cols[5] = uy;  view.cols[9]  = uz;  view.cols[13] = -(ux * eyeX + uy * eyeY + uz * eyeZ);
    view.cols[2] = -fx; view.cols[6] = -fy; view.cols[10] = -fz; view.cols[14] = (fx * eyeX + fy * eyeY + fz * eyeZ);

    const double tanHalf = std::tan(fovDeg * kPi / 360.0);
    const double n = 0.1, farP = 100.0;
    Mat4d proj{};
    proj.cols[0] = 1.0 / (aspect * tanHalf);
    proj.cols[5] = -1.0 / tanHalf; // Vulkan Y-down clip space
    proj.cols[10] = farP / (n - farP);
    proj.cols[11] = -1.0;
    proj.cols[14] = (n * farP) / (n - farP);
    return matMul(proj, view);
}

} // namespace

int main(int argc, char** argv) {
    bool smokePreview = false;
    for (int i = 1; i < argc; ++i) {
        if (std::string(argv[i]) == "--smoke-preview") {
            smokePreview = true;
        }
    }

    std::filesystem::create_directories("export");

    GraphicsHub hub({
        .enableValidation = false,
        .enableShaderBinaryCache = true,
        .enableWindowPresentation = true,
    });

    std::uint32_t winW = 1600;
    std::uint32_t winH = 900;
    PresentWindowHandle win = hub.createPresentWindow(PresentWindowConfig{
        .title = "SCanvas Vector3D Engine (Vulkan 1.4 + Slang + BDA + DynamicRendering)",
        .width = winW,
        .height = winH,
        .resizable = true,
        .presentMode = WindowPresentMode::VSync,
    });

    GeometryGraph geom;

    // 1. 12-Edge SDF Wireframe Cube (Segment3d)
    const std::array<Point3d, 8> cubeVerts{{
        {-1.2, -1.2, -1.2}, { 1.2, -1.2, -1.2}, { 1.2,  1.2, -1.2}, {-1.2,  1.2, -1.2},
        {-1.2, -1.2,  1.2}, { 1.2, -1.2,  1.2}, { 1.2,  1.2,  1.2}, {-1.2,  1.2,  1.2},
    }};
    const std::array<std::pair<int, int>, 12> cubeEdges{{
        {0,1}, {1,2}, {2,3}, {3,0},
        {4,5}, {5,6}, {6,7}, {7,4},
        {0,4}, {1,5}, {2,6}, {3,7},
    }};
    std::vector<std::uint32_t> cubeEdgeNodes;
    for (const auto& [a, b] : cubeEdges) {
        const auto pA = geom.createPoint3(cubeVerts[static_cast<std::size_t>(a)]);
        const auto pB = geom.createPoint3(cubeVerts[static_cast<std::size_t>(b)]);
        cubeEdgeNodes.push_back(geom.createSegment3({.a = pA, .b = pB}));
    }

    // 2. Discretized 3D Parametric Helix + Orbiting Circle3d (Polyline3d)
    const auto helixParam = geom.createParametricPlot3({.xFunc = [](const PlotInterval& u, const PlotInterval&) { return StuPlot::cos(u * PlotInterval(8.0)) * PlotInterval(1.65); }, .yFunc = [](const PlotInterval& u, const PlotInterval&) { return (u - PlotInterval(0.5)) * PlotInterval(2.6); }, .zFunc = [](const PlotInterval& u, const PlotInterval&) { return StuPlot::sin(u * PlotInterval(8.0)) * PlotInterval(1.65); }, .uMin = 0.0, .uMax = 1.0, .vMin = 0.0, .vMax = 0.01, .xMin = -3.0, .xMax = 3.0, .yMin = -3.0, .yMax = 3.0, .zMin = -3.0, .zMax = 3.0, .pointSpacing = 0.08, .maxDepth = 10});
    const auto cp0 = geom.createPoint3({2.1, 0.0, 0.0});
    const auto cp1 = geom.createPoint3({0.0, 0.0, 2.1});
    const auto cp2 = geom.createPoint3({-2.1, 0.0, 0.0});
    const auto circle3 = geom.createCircle3({.p0Id = cp0, .p1Id = cp1, .p2Id = cp2});
    const auto discCircle = geom.createDiscretizeCurve3({.curveNodeId = circle3, .segments = 96});

    // 3. ImplicitPlot3 SDF Sphere PointCloud (StuPlot)
    const auto sphereCloud = geom.createImplicitPlot3({.func = [](const PlotInterval& x, const PlotInterval& y, const PlotInterval& z) {
            return x * x + y * y + z * z - PlotInterval(0.95);
        }, .xMin = -1.15, .xMax = 1.15, .yMin = -1.15, .yMax = 1.15, .zMin = -1.15, .zMax = 1.15, .samplingThreshold = 0.24, .maxDepth = 7});

    // 4. Discretized Translucent B-Rep Core (Brep3d -> DiscretizeSurface3 -> Mesh3d)
    const auto coreBrep = geom.createBoxBrep3({.minimum = {-0.55, -0.55, -0.55}, .maximum = {0.55, 0.55, 0.55}});
    const auto discCore = geom.createDiscretizeSurface3({.surfaceNodeId = coreBrep, .tolerance = 0.02});

    // 5. RGB Coordinate Axes (Segment3d)
    const auto oPt = geom.createPoint3({0.0, 0.0, 0.0});
    const auto xAxis = geom.createSegment3({.a = oPt, .b = geom.createPoint3({2.6, 0.0, 0.0})});
    const auto yAxis = geom.createSegment3({.a = oPt, .b = geom.createPoint3({0.0, 2.6, 0.0})});
    const auto zAxis = geom.createSegment3({.a = oPt, .b = geom.createPoint3({0.0, 0.0, 2.6})});

    // 6. Neural Network 3D Connection Graph Scene
    struct NnLayerDesc {
        double x;
        int rows;
        int cols;
        double spacing;
    };
    const std::array<NnLayerDesc, 4> nnLayers{{
        {-2.7, 3, 3, 0.92},
        {-0.9, 4, 4, 0.78},
        { 0.9, 3, 4, 0.85},
        { 2.7, 2, 2, 1.05},
    }};
    struct NnLayerNodes {
        std::vector<std::uint32_t> ptNodes;
        std::vector<Point3d> pts;
        std::uint32_t slabNode{0};
    };
    std::array<NnLayerNodes, 4> nnGraph;
    for (std::size_t li = 0; li < nnLayers.size(); ++li) {
        const auto& ld = nnLayers[li];
        const double halfH = 0.5 * static_cast<double>(ld.rows - 1) * ld.spacing;
        const double halfW = 0.5 * static_cast<double>(ld.cols - 1) * ld.spacing;
        for (int r = 0; r < ld.rows; ++r) {
            for (int c = 0; c < ld.cols; ++c) {
                const double y = static_cast<double>(r) * ld.spacing - halfH;
                const double z = static_cast<double>(c) * ld.spacing - halfW;
                const Point3d p{ld.x, y, z};
                nnGraph[li].pts.push_back(p);
                nnGraph[li].ptNodes.push_back(geom.createPoint3(p));
            }
        }
        const double slabY = halfH + 0.45;
        const double slabZ = halfW + 0.45;
        const auto slabBrep = geom.createBoxBrep3({.minimum = {ld.x - 0.03, -slabY, -slabZ}, .maximum = {ld.x + 0.03,  slabY,  slabZ}});
        nnGraph[li].slabNode = geom.createDiscretizeSurface3({.surfaceNodeId = slabBrep, .tolerance = 0.03});
    }

    struct NnEdgeGroup {
        std::size_t srcLayer;
        std::vector<std::uint32_t> strongEdges;
        std::vector<std::uint32_t> secondaryEdges;
    };
    std::array<NnEdgeGroup, 3> nnEdgeGroups;
    for (std::size_t li = 0; li + 1 < nnGraph.size(); ++li) {
        nnEdgeGroups[li].srcLayer = li;
        const auto& src = nnGraph[li];
        const auto& dst = nnGraph[li + 1];
        for (std::size_t i = 0; i < src.ptNodes.size(); ++i) {
            for (std::size_t j = 0; j < dst.ptNodes.size(); ++j) {
                const double dy = src.pts[i].y - dst.pts[j].y;
                const double dz = src.pts[i].z - dst.pts[j].z;
                const double dist2 = dy * dy + dz * dz;
                const std::uint32_t hash = static_cast<std::uint32_t>((li + 1) * 73856093U ^ i * 19349663U ^ j * 83492791U);
                if (dist2 < 1.35) {
                    nnEdgeGroups[li].strongEdges.push_back(geom.createSegment3({.a = src.ptNodes[i], .b = dst.ptNodes[j]}));
                } else if ((hash % 5U) == 0U && dist2 < 3.6) {
                    nnEdgeGroups[li].secondaryEdges.push_back(geom.createSegment3({.a = src.ptNodes[i], .b = dst.ptNodes[j]}));
                }
            }
        }
    }

    // Residual skip-connection arcs over the top & bottom of the 3D network
    std::vector<std::uint32_t> nnSkipArcs;
    {
        const auto a0 = geom.createPoint3({-2.7,  0.92, 0.0});
        const auto m0 = geom.createPoint3({-0.9,  2.15, 0.45});
        const auto b0 = geom.createPoint3({ 0.9,  0.85, 0.0});
        nnSkipArcs.push_back(geom.createDiscretizeCurve3({.curveNodeId = geom.createArc3ByThreePoints({.pStartId = a0, .pMidId = m0, .pEndId = b0}), .segments = 40}));

        const auto a1 = geom.createPoint3({-0.9, -1.17, 0.0});
        const auto m1 = geom.createPoint3({ 0.9, -2.25, -0.45});
        const auto b1 = geom.createPoint3({ 2.7, -0.525, 0.0});
        nnSkipArcs.push_back(geom.createDiscretizeCurve3({.curveNodeId = geom.createArc3ByThreePoints({.pStartId = a1, .pMidId = m1, .pEndId = b1}), .segments = 40}));
    }

    // 7. 5 Canonical Platonic Solids for 10x10x10 Large-Scale Lattice (DAG-native: faceCount + centerPoint + radiusScalar)
    const auto platonicCenter = geom.createPoint3({0.0, 0.0, 0.0});
    const auto platonicR0 = geom.createScalar(1.55);
    const auto platonicR1 = geom.createScalar(1.45);
    const auto platonicR2 = geom.createScalar(1.50);
    const std::array<std::uint32_t, 5> platonicMeshes{{
        geom.createPlatonicMesh3FromFaceCount({.faceCountScalarId = geom.createScalar(4.0), .centerPointId = platonicCenter, .radiusScalarId = platonicR0}),
        geom.createPlatonicMesh3FromFaceCount({.faceCountScalarId = geom.createScalar(6.0), .centerPointId = platonicCenter, .radiusScalarId = platonicR1}),
        geom.createPlatonicMesh3FromFaceCount({.faceCountScalarId = geom.createScalar(8.0), .centerPointId = platonicCenter, .radiusScalarId = platonicR0}),
        geom.createPlatonicMesh3FromFaceCount({.faceCountScalarId = geom.createScalar(12.0), .centerPointId = platonicCenter, .radiusScalarId = platonicR2}),
        geom.createPlatonicMesh3FromFaceCount({.faceCountScalarId = geom.createScalar(20.0), .centerPointId = platonicCenter, .radiusScalarId = platonicR0}),
    }};

    // Interactive parameters
    int sceneIdx = 0; // 0 = Platonic 10x10x10 Lattice, 1 = Neural Net 3D Graph, 2 = Geometric Showcase
    bool playing = true;
    float timeSec = 0.0f;
    float speed = 1.0f;
    float lineWidthPx = 4.2f;
    float pointRadiusPx = 9.5f;
    float glowIntensity = 0.55f;
    float surfaceAlpha = 0.92f;
    float outlineWidthPx = 1.2f;
    float dashPeriodPx = 20.0f;
    float dashDuty = 0.55f;
    float pulseIntensity = 1.15f;
    float pulseWidth = 0.16f;
    float pulseSpeed = 0.85f;
    float fresnelStrength = 0.45f;
    float gridScale = 6.0f;
    bool wireframeOverlay = true;
    bool enableLighting = true;
    int shadingModeIdx = 1; // 0=Lit, 1=TwoSided, 2=Unlit, 3=Toon
    float emissiveIntensity = 0.08f;
    float backlightWrap = 0.35f;
    float ambientIntensity = 1.0f;
    bool enableKeyLight = true;
    float keyLightIntensity = 1.15f;
    bool enableFillLight = true;
    float fillLightIntensity = 0.75f;
    bool enablePointLight = true;
    float pointLightIntensity = 2.4f;
    float camOrbit = 0.72f;
    float camHeight = 24.0f;
    float camRadius = 86.0f;
    bool autoOrbit = true;
    int colorModeIdx = 1;   // 0=Solid, 1=GradU, 2=GradV, 3=Radial
    int pointShapeIdx = 4;  // 0=Circle, 1=Ring, 2=Diamond, 3=Cross, 4=TargetNode
    int linePatternIdx = 0; // 0=Solid, 1=Dashed, 2=Dotted

    auto prevTick = std::chrono::steady_clock::now();
    int smokeTicks = 0;

    while (hub.presentWindowAlive(win)) {
        const auto events = hub.pollWindowEvents();
        for (const auto& ev : events) {
            if (ev.resized && ev.width > 0 && ev.height > 0) {
                winW = ev.width;
                winH = ev.height;
            }
        }
        if (!hub.presentWindowAlive(win)) break;

        const auto now = std::chrono::steady_clock::now();
        const double dt = std::chrono::duration<double>(now - prevTick).count();
        prevTick = now;
        if (playing && dt > 0.0 && dt < 0.25) {
            timeSec += static_cast<float>(dt) * speed;
            if (autoOrbit) {
                camOrbit += static_cast<float>(dt) * 0.45f * speed;
            }
        }

        // Build per-frame VectorArt styles in a fresh ArtStore
        ArtStore art;
        const auto mode = static_cast<VectorColorMode>(colorModeIdx);
        const auto pShape = static_cast<VectorPointShape>(pointShapeIdx);
        const auto lPattern = static_cast<VectorLinePattern>(linePatternIdx);
        const auto sMode = static_cast<VectorShadingMode>(shadingModeIdx);
        const float animPulse = timeSec * pulseSpeed;

        const double effRadius = (sceneIdx == 0) ? static_cast<double>(camRadius) : static_cast<double>(std::min(camRadius, 14.0f));
        const double effHeight = (sceneIdx == 0) ? static_cast<double>(camHeight) : static_cast<double>(std::clamp(camHeight, -4.0f, 6.0f));
        const double eyeX = effRadius * std::cos(camOrbit);
        const double eyeY = effHeight;
        const double eyeZ = effRadius * std::sin(camOrbit);
        const double aspect = static_cast<double>(winW) / std::max(1U, winH);
        const Mat4d vp = buildViewProj(eyeX, eyeY, eyeZ, 0.0, 0.0, 0.0, 42.0, aspect);

        VectorScene3DConfig vcfg{};
        vcfg.viewProjectionMatrix = vp;
        vcfg.cameraPosition = {eyeX, eyeY, eyeZ};
        vcfg.lightDirection = {-0.45, -0.80, -0.45};
        vcfg.ambientColor = {0.26f, 0.32f, 0.46f};
        vcfg.ambientIntensity = ambientIntensity;
        vcfg.clearColor = {0.020f, 0.028f, 0.065f, 1.0f};

        if (enableKeyLight) {
            vcfg.lights.push_back(VectorLight{
                .kind = VectorLightKind::Directional,
                .direction = {-0.45, -0.80, -0.45},
                .color = {1.0f, 0.96f, 0.90f},
                .intensity = keyLightIntensity,
            });
        }
        if (enableFillLight) {
            vcfg.lights.push_back(VectorLight{
                .kind = VectorLightKind::Directional,
                .direction = {0.65, 0.35, 0.55},
                .color = {0.28f, 0.72f, 1.0f},
                .intensity = fillLightIntensity,
            });
        }
        if (enablePointLight) {
            const double ptOrbitR = (sceneIdx == 0) ? 28.0 : 3.2;
            vcfg.lights.push_back(VectorLight{
                .kind = VectorLightKind::Point,
                .position = {ptOrbitR * std::cos(timeSec * 1.15),
                             (sceneIdx == 0 ? 12.0 : 1.4) * std::sin(timeSec * 0.7),
                             ptOrbitR * std::sin(timeSec * 1.15)},
                .color = {1.0f, 0.35f, 0.85f},
                .intensity = pointLightIntensity,
                .range = (sceneIdx == 0) ? 58.0f : 9.0f,
            });
        }

        if (sceneIdx == 0) {
            // 10x10x10 = 1,000 Platonic Solids Large-Scale Spatial Lattice
            const std::array<std::array<float, 4>, 5> pPrimary{{
                {0.18f, 0.88f, 1.00f, surfaceAlpha},
                {1.00f, 0.72f, 0.22f, surfaceAlpha},
                {0.88f, 0.32f, 0.98f, surfaceAlpha},
                {0.25f, 0.98f, 0.58f, surfaceAlpha},
                {1.00f, 0.38f, 0.48f, surfaceAlpha},
            }};
            const std::array<std::array<float, 4>, 5> pSecondary{{
                {0.18f, 0.42f, 0.98f, surfaceAlpha},
                {0.98f, 0.32f, 0.14f, surfaceAlpha},
                {0.42f, 0.22f, 0.98f, surfaceAlpha},
                {0.12f, 0.78f, 0.88f, surfaceAlpha},
                {0.98f, 0.78f, 0.22f, surfaceAlpha},
            }};
            std::array<std::uint32_t, 5> pArts{};
            for (std::size_t k = 0; k < 5; ++k) {
                pArts[k] = art.addVectorArt(VectorArtNode{
                    .primaryColor = pPrimary[k],
                    .secondaryColor = pSecondary[k],
                    .colorMode = mode,
                    .shadingMode = sMode,
                    .enableLighting = enableLighting,
                    .ambientStrength = 0.38f,
                    .diffuseStrength = 0.80f,
                    .specularStrength = 0.40f,
                    .shininess = 36.0f,
                    .emissiveIntensity = emissiveIntensity,
                    .backlightWrap = backlightWrap,
                    .fresnelStrength = fresnelStrength,
                    .gridScale = gridScale,
                    .wireframeOverlay = wireframeOverlay,
                });
            }

            constexpr int N = 10;
            constexpr double spacing = 6.8;
            constexpr double halfSpan = 0.5 * static_cast<double>(N - 1) * spacing;
            vcfg.items.reserve(1000);
            for (int ix = 0; ix < N; ++ix) {
                for (int iy = 0; iy < N; ++iy) {
                    for (int iz = 0; iz < N; ++iz) {
                        const std::size_t kindIdx = static_cast<std::size_t>((ix + iy * 2 + iz * 3) % 5);
                        const double wx = static_cast<double>(ix) * spacing - halfSpan;
                        const double wy = static_cast<double>(iy) * spacing - halfSpan;
                        const double wz = static_cast<double>(iz) * spacing - halfSpan;
                        const double phase = 0.35 * (ix + iy + iz);
                        const Mat4d rot = matMul(
                            makeRotationY(timeSec * (0.65 + 0.08 * static_cast<double>(kindIdx)) + phase),
                            makeRotationX(timeSec * (0.45 + 0.06 * static_cast<double>(kindIdx)) + phase * 0.7));
                        const Mat4d model = matMul(makeTranslation(wx, wy, wz), rot);
                        vcfg.items.push_back({
                            .geometryNodeId = platonicMeshes[kindIdx],
                            .modelMatrix = model,
                            .overrideVectorArtId = pArts[kindIdx],
                        });
                    }
                }
            }
        } else if (sceneIdx == 1) {
            // Neural Network 3D Connection Graph Animation
            const std::array<std::array<float, 4>, 4> layerPrimary{{
                {0.15f, 0.90f, 1.00f, 1.0f}, // Input: Cyan
                {1.00f, 0.80f, 0.22f, 1.0f}, // Hidden 1: Gold
                {0.92f, 0.35f, 0.98f, 1.0f}, // Hidden 2: Magenta
                {0.25f, 1.00f, 0.58f, 1.0f}, // Output: Emerald
            }};
            const std::array<std::array<float, 4>, 4> layerSecondary{{
                {0.18f, 0.45f, 1.00f, 1.0f},
                {1.00f, 0.38f, 0.14f, 1.0f},
                {0.48f, 0.28f, 1.00f, 1.0f},
                {0.10f, 0.85f, 0.82f, 1.0f},
            }};

            // Layer holographic slabs first (translucent depthWrite=false)
            for (std::size_t li = 0; li < nnGraph.size(); ++li) {
                const auto slabArt = art.addVectorArt(VectorArtNode{
                    .primaryColor = {layerPrimary[li][0], layerPrimary[li][1], layerPrimary[li][2], surfaceAlpha},
                    .secondaryColor = {layerSecondary[li][0], layerSecondary[li][1], layerSecondary[li][2], surfaceAlpha},
                    .colorMode = VectorColorMode::LinearGradientV,
                    .enableLighting = enableLighting,
                    .fresnelStrength = fresnelStrength,
                    .fresnelPower = 2.6f,
                    .gridScale = gridScale,
                    .wireframeOverlay = wireframeOverlay,
                    .depthWrite = false,
                });
                vcfg.items.push_back({.geometryNodeId = nnGraph[li].slabNode, .overrideVectorArtId = slabArt});
            }

            // Weighted forward-prop & secondary synaptic edges
            for (std::size_t li = 0; li < nnEdgeGroups.size(); ++li) {
                const float layerPhase = animPulse - static_cast<float>(li) * 0.28f;
                const auto strongArt = art.addVectorArt(VectorArtNode{
                    .primaryColor = {layerPrimary[li][0], layerPrimary[li][1], layerPrimary[li][2], 0.88f},
                    .secondaryColor = {layerPrimary[li + 1][0], layerPrimary[li + 1][1], layerPrimary[li + 1][2], 0.92f},
                    .accentColor = {0.95f, 0.98f, 1.0f, 1.0f},
                    .colorMode = mode,
                    .linePattern = lPattern,
                    .strokeWidthPx = lineWidthPx,
                    .aaFeatherPx = 1.5f,
                    .glowIntensity = glowIntensity,
                    .outlineWidthPx = outlineWidthPx * 0.4f,
                    .dashPeriodPx = dashPeriodPx,
                    .dashDuty = dashDuty,
                    .dashPhase = -animPulse * 0.6f,
                    .pulsePhase = layerPhase,
                    .pulseWidth = pulseWidth,
                    .pulseIntensity = pulseIntensity,
                });
                const auto secArt = art.addVectorArt(VectorArtNode{
                    .primaryColor = {layerSecondary[li][0], layerSecondary[li][1], layerSecondary[li][2], 0.42f},
                    .secondaryColor = {layerSecondary[li + 1][0], layerSecondary[li + 1][1], layerSecondary[li + 1][2], 0.48f},
                    .accentColor = {1.0f, 0.75f, 0.35f, 1.0f},
                    .colorMode = mode,
                    .linePattern = VectorLinePattern::Dashed,
                    .strokeWidthPx = std::max(1.5f, lineWidthPx * 0.55f),
                    .aaFeatherPx = 1.25f,
                    .glowIntensity = glowIntensity * 0.5f,
                    .dashPeriodPx = dashPeriodPx,
                    .dashDuty = 0.45f,
                    .dashPhase = animPulse * 0.45f,
                    .pulsePhase = -layerPhase,
                    .pulseWidth = pulseWidth * 1.2f,
                    .pulseIntensity = pulseIntensity * 0.6f,
                });
                for (const auto eid : nnEdgeGroups[li].strongEdges) {
                    vcfg.items.push_back({.geometryNodeId = eid, .overrideVectorArtId = strongArt});
                }
                for (const auto eid : nnEdgeGroups[li].secondaryEdges) {
                    vcfg.items.push_back({.geometryNodeId = eid, .overrideVectorArtId = secArt});
                }
            }

            // Residual skip-connection arcs
            const auto skipArt = art.addVectorArt(VectorArtNode{
                .primaryColor = {0.20f, 0.95f, 1.0f, 0.95f},
                .secondaryColor = {1.00f, 0.45f, 0.90f, 0.95f},
                .accentColor = {1.0f, 1.0f, 0.85f, 1.0f},
                .colorMode = VectorColorMode::LinearGradientU,
                .linePattern = VectorLinePattern::Dashed,
                .strokeWidthPx = lineWidthPx * 1.15f,
                .aaFeatherPx = 1.5f,
                .glowIntensity = glowIntensity * 1.15f,
                .dashPeriodPx = dashPeriodPx * 1.1f,
                .dashDuty = 0.62f,
                .dashPhase = -animPulse * 0.9f,
                .pulsePhase = animPulse * 0.75f,
                .pulseWidth = pulseWidth,
                .pulseIntensity = pulseIntensity * 1.1f,
            });
            for (const auto aid : nnSkipArcs) {
                vcfg.items.push_back({.geometryNodeId = aid, .overrideVectorArtId = skipArt});
            }

            // Layer neuron nodes
            for (std::size_t li = 0; li < nnGraph.size(); ++li) {
                const auto nodeArt = art.addVectorArt(VectorArtNode{
                    .primaryColor = layerPrimary[li],
                    .secondaryColor = layerSecondary[li],
                    .accentColor = {0.06f, 0.08f, 0.14f, 1.0f},
                    .colorMode = VectorColorMode::RadialGradient,
                    .pointShape = pShape,
                    .strokeWidthPx = pointRadiusPx * (li == 3 ? 1.25f : 1.0f),
                    .aaFeatherPx = 1.5f,
                    .glowIntensity = glowIntensity * 1.1f,
                    .ringThicknessRatio = 0.34f,
                    .outlineWidthPx = outlineWidthPx,
                    .pulsePhase = animPulse - static_cast<float>(li) * 0.25f,
                    .pulseWidth = 0.28f,
                    .pulseIntensity = pulseIntensity * 0.55f,
                    .enableLighting = enableLighting,
                });
                for (const auto pid : nnGraph[li].ptNodes) {
                    vcfg.items.push_back({.geometryNodeId = pid, .overrideVectorArtId = nodeArt});
                }
            }
        } else {
            // Geometric Showcase Scene
            const auto cubeArt = art.addVectorArt(VectorArtNode{
                .primaryColor = {0.10f, 0.92f, 1.0f, 1.0f},
                .secondaryColor = {0.98f, 0.28f, 0.85f, 1.0f},
                .accentColor = {1.0f, 1.0f, 1.0f, 1.0f},
                .colorMode = mode,
                .linePattern = lPattern,
                .strokeWidthPx = lineWidthPx,
                .aaFeatherPx = 1.5f,
                .glowIntensity = glowIntensity,
                .outlineWidthPx = outlineWidthPx * 0.35f,
                .dashPeriodPx = dashPeriodPx,
                .dashDuty = dashDuty,
                .dashPhase = -animPulse * 0.5f,
                .pulsePhase = animPulse,
                .pulseWidth = pulseWidth,
                .pulseIntensity = pulseIntensity * 0.7f,
            });
            const auto ringArt = art.addVectorArt(VectorArtNode{
                .primaryColor = {0.25f, 1.0f, 0.55f, 1.0f},
                .secondaryColor = {0.15f, 0.65f, 1.0f, 1.0f},
                .accentColor = {1.0f, 1.0f, 0.85f, 1.0f},
                .colorMode = mode,
                .linePattern = lPattern,
                .strokeWidthPx = lineWidthPx * 1.15f,
                .aaFeatherPx = 1.5f,
                .glowIntensity = glowIntensity * 1.1f,
                .dashPeriodPx = dashPeriodPx,
                .dashDuty = dashDuty,
                .dashPhase = animPulse * 0.5f,
                .pulsePhase = animPulse,
                .pulseWidth = pulseWidth,
                .pulseIntensity = pulseIntensity * 0.8f,
            });
            const auto ptArt = art.addVectorArt(VectorArtNode{
                .primaryColor = {1.0f, 0.92f, 0.25f, 1.0f},
                .secondaryColor = {1.0f, 0.32f, 0.12f, 0.92f},
                .accentColor = {0.06f, 0.08f, 0.14f, 1.0f},
                .colorMode = VectorColorMode::RadialGradient,
                .pointShape = pShape,
                .strokeWidthPx = pointRadiusPx,
                .aaFeatherPx = 1.5f,
                .glowIntensity = glowIntensity,
                .outlineWidthPx = outlineWidthPx,
                .enableLighting = enableLighting,
            });
            const auto surfArt = art.addVectorArt(VectorArtNode{
                .primaryColor = {0.18f, 0.58f, 0.98f, std::max(0.45f, surfaceAlpha)},
                .secondaryColor = {0.65f, 0.25f, 0.98f, std::max(0.45f, surfaceAlpha)},
                .colorMode = VectorColorMode::LinearGradientV,
                .enableLighting = enableLighting,
                .fresnelStrength = fresnelStrength,
                .gridScale = gridScale,
                .wireframeOverlay = wireframeOverlay,
            });
            const auto xArt = art.addVectorArt(VectorArtNode{.primaryColor = {1.0f, 0.28f, 0.28f, 0.9f}, .strokeWidthPx = 2.5f});
            const auto yArt = art.addVectorArt(VectorArtNode{.primaryColor = {0.28f, 1.0f, 0.35f, 0.9f}, .strokeWidthPx = 2.5f});
            const auto zArt = art.addVectorArt(VectorArtNode{.primaryColor = {0.32f, 0.58f, 1.0f, 0.9f}, .strokeWidthPx = 2.5f});

            const Mat4d cubeModel = matMul(makeRotationY(timeSec * 0.75), makeRotationX(timeSec * 0.45));
            const Mat4d ringModel = matMul(makeRotationX(0.45 + std::sin(timeSec * 0.8) * 0.25), makeRotationY(-timeSec * 0.9));
            const Mat4d coreModel = matMul(makeRotationY(-timeSec * 0.6), makeRotationX(timeSec * 0.35));

            vcfg.items.push_back({.geometryNodeId = xAxis, .overrideVectorArtId = xArt});
            vcfg.items.push_back({.geometryNodeId = yAxis, .overrideVectorArtId = yArt});
            vcfg.items.push_back({.geometryNodeId = zAxis, .overrideVectorArtId = zArt});
            vcfg.items.push_back({.geometryNodeId = discCore, .modelMatrix = coreModel, .overrideVectorArtId = surfArt});
            for (const auto eid : cubeEdgeNodes) {
                vcfg.items.push_back({.geometryNodeId = eid, .modelMatrix = cubeModel, .overrideVectorArtId = cubeArt});
            }
            vcfg.items.push_back({.geometryNodeId = discCircle, .modelMatrix = ringModel, .overrideVectorArtId = ringArt});
            vcfg.items.push_back({.geometryNodeId = helixParam, .modelMatrix = makeRotationY(timeSec * 0.35), .overrideVectorArtId = ptArt});
            vcfg.items.push_back({.geometryNodeId = sphereCloud, .modelMatrix = coreModel, .overrideVectorArtId = ptArt});
        }

        const GpuImageHandle vecScene = hub.drawVector3D(winW, winH, geom, art, vcfg);
        const GpuImageHandle uiLayer = hub.drawImGui(win, winW, winH, [&]() {
            ImGui::SetNextWindowPos(ImVec2(24.0f, 24.0f), ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowSize(ImVec2(360.0f, 560.0f), ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowBgAlpha(0.84f);
            if (ImGui::Begin("SCanvas Vector3D Engine")) {
                ImGui::Text("Vulkan 1.4 | Slang | BDA | DynamicRendering");
                const char* scenes[] = {"Platonic 10x10x10 Lattice", "Neural Net 3D Graph", "Geometric Showcase"};
                if (ImGui::Combo("Scene", &sceneIdx, scenes, 3)) {
                    if (sceneIdx == 0) {
                        camRadius = 86.0f;
                        camHeight = 24.0f;
                        surfaceAlpha = 0.92f;
                    } else {
                        camRadius = 7.4f;
                        camHeight = 1.85f;
                        surfaceAlpha = (sceneIdx == 1) ? 0.24f : 0.72f;
                    }
                }
                ImGui::Separator();
                if (ImGui::Button(playing ? "Pause" : "Play")) playing = !playing;
                ImGui::SameLine();
                ImGui::Checkbox("Auto Orbit", &autoOrbit);
                ImGui::SliderFloat("Speed", &speed, 0.1f, 3.0f, "%.2fx");

                ImGui::Separator();
                ImGui::Text("Lighting & Shading:");
                const char* shadings[] = {"Lit (Single)", "TwoSided", "Unlit (Always Bright)", "Toon"};
                ImGui::Combo("Shading Mode", &shadingModeIdx, shadings, 4);
                ImGui::SliderFloat("Emissive", &emissiveIntensity, 0.0f, 1.5f, "%.2f");
                ImGui::SliderFloat("Backlight Wrap", &backlightWrap, 0.0f, 0.9f, "%.2f");
                ImGui::SliderFloat("Ambient", &ambientIntensity, 0.0f, 2.5f, "%.2f");
                ImGui::Checkbox("Key Dir Light", &enableKeyLight);
                ImGui::SameLine();
                ImGui::SliderFloat("##KeyInt", &keyLightIntensity, 0.0f, 3.0f, "%.2f");
                ImGui::Checkbox("Fill Rim Light", &enableFillLight);
                ImGui::SameLine();
                ImGui::SliderFloat("##FillInt", &fillLightIntensity, 0.0f, 3.0f, "%.2f");
                ImGui::Checkbox("Orbit Point Light", &enablePointLight);
                ImGui::SameLine();
                ImGui::SliderFloat("##PtInt", &pointLightIntensity, 0.0f, 5.0f, "%.2f");

                ImGui::Separator();
                ImGui::Text("VectorArt Style:");
                const char* modes[] = {"Solid", "LinearGrad U", "LinearGrad V", "RadialGrad"};
                ImGui::Combo("Color Mode", &colorModeIdx, modes, 4);
                const char* shapes[] = {"Circle", "Ring", "Diamond", "Cross", "TargetNode"};
                ImGui::Combo("Point Shape", &pointShapeIdx, shapes, 5);
                const char* patterns[] = {"Solid", "Dashed", "Dotted"};
                ImGui::Combo("Line Pattern", &linePatternIdx, patterns, 3);
                ImGui::SliderFloat("SDF Line Width", &lineWidthPx, 1.0f, 14.0f, "%.1f px");
                ImGui::SliderFloat("SDF Point Radius", &pointRadiusPx, 1.5f, 18.0f, "%.1f px");
                ImGui::SliderFloat("Outline Width", &outlineWidthPx, 0.0f, 4.0f, "%.1f px");
                ImGui::SliderFloat("SDF Glow", &glowIntensity, 0.0f, 1.5f, "%.2f");
                ImGui::SliderFloat("Dash Period", &dashPeriodPx, 6.0f, 48.0f, "%.1f px");
                ImGui::SliderFloat("Dash Duty", &dashDuty, 0.15f, 0.90f, "%.2f");
                ImGui::SliderFloat("Pulse Intensity", &pulseIntensity, 0.0f, 2.5f, "%.2f");
                ImGui::SliderFloat("Pulse Width", &pulseWidth, 0.05f, 0.45f, "%.2f");
                ImGui::SliderFloat("Pulse Speed", &pulseSpeed, 0.1f, 2.5f, "%.2fx");
                ImGui::SliderFloat("Surface Alpha", &surfaceAlpha, 0.05f, 1.0f, "%.2f");
                ImGui::SliderFloat("Fresnel Rim", &fresnelStrength, 0.0f, 1.5f, "%.2f");
                ImGui::SliderFloat("Grid Scale", &gridScale, 2.0f, 20.0f, "%.1f");
                ImGui::Checkbox("Surface Wireframe Grid", &wireframeOverlay);
                ImGui::Checkbox("Scientific Lighting", &enableLighting);

                ImGui::Separator();
                ImGui::Text("Camera:");
                ImGui::SliderFloat("Orbit", &camOrbit, 0.0f, 6.283f);
                ImGui::SliderFloat("Height", &camHeight, -40.0f, 60.0f);
                ImGui::SliderFloat("Radius", &camRadius, 3.0f, 140.0f);
            }
            ImGui::End();
        });

        BlendLayer uiOverlay{};
        uiOverlay.image = uiLayer;
        const GpuImageHandle presented = hub.blendImages(vecScene, {uiOverlay});
        if (smokePreview && smokeTicks == 2) {
            hub.exportPng(presented, "export/scanvas_preview_smoke.png");
        }
        hub.presentImage(win, presented);
        static_cast<void>(hub.submitAndReclaim());

        if (smokePreview && ++smokeTicks >= 3) {
            break;
        }
    }
    return 0;
}
