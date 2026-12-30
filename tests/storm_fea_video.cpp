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
constexpr std::uint32_t kActFrames = 300U;      // 5.0 seconds per act
constexpr std::uint32_t kTotalFrames = kActFrames * 4U; // 20.0 seconds total
constexpr double kPi = 3.14159265358979323846;

// Smooth ANSYS/Turbo 5-stop colormap: deep navy -> cyan -> emerald -> amber -> crimson
std::array<float, 4> evalTurbo(double tIn) noexcept {
    const double t = std::clamp(tIn, 0.0, 1.0);
    constexpr std::array<std::array<double, 3>, 5> stops = {{
        {0.07, 0.16, 0.48},
        {0.04, 0.70, 0.94},
        {0.16, 0.88, 0.44},
        {0.98, 0.84, 0.14},
        {0.95, 0.14, 0.12},
    }};
    const double scaled = t * 4.0;
    const std::size_t idx = std::min<std::size_t>(static_cast<std::size_t>(scaled), 3U);
    const double f = scaled - static_cast<double>(idx);
    const auto& a = stops[idx];
    const auto& b = stops[idx + 1U];
    return {
        static_cast<float>(a[0] + (b[0] - a[0]) * f),
        static_cast<float>(a[1] + (b[1] - a[1]) * f),
        static_cast<float>(a[2] + (b[2] - a[2]) * f),
        1.0F,
    };
}

// Smooth Inferno/Thermal 5-stop colormap: deep indigo -> magenta -> crimson -> orange -> white-gold
std::array<float, 4> evalInferno(double tIn) noexcept {
    const double t = std::clamp(tIn, 0.0, 1.0);
    constexpr std::array<std::array<double, 3>, 5> stops = {{
        {0.06, 0.08, 0.28},
        {0.42, 0.10, 0.56},
        {0.82, 0.22, 0.28},
        {0.98, 0.58, 0.08},
        {0.99, 0.96, 0.62},
    }};
    const double scaled = t * 4.0;
    const std::size_t idx = std::min<std::size_t>(static_cast<std::size_t>(scaled), 3U);
    const double f = scaled - static_cast<double>(idx);
    const auto& a = stops[idx];
    const auto& b = stops[idx + 1U];
    return {
        static_cast<float>(a[0] + (b[0] - a[0]) * f),
        static_cast<float>(a[1] + (b[1] - a[1]) * f),
        static_cast<float>(a[2] + (b[2] - a[2]) * f),
        1.0F,
    };
}

double smoothstep(double x) noexcept {
    const double t = std::clamp(x, 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

// Build deformed Mesh3d with custom per-node scalar field & colormap
Mesh3d buildColoredDeformedMesh(const std::vector<double>& restPos,
                                const std::vector<double>& dispMeters,
                                const std::vector<std::uint32_t>& surfTris,
                                const std::vector<double>& scalars,
                                double deformScale,
                                double scalarMin,
                                double scalarMax,
                                bool useInferno) {
    const std::size_t nNodes = restPos.size() / 3U;
    std::vector<double> pos(restPos.size(), 0.0);
    std::vector<float> vCols;
    vCols.reserve(nNodes * 4U);
    const double denom = std::max(1e-12, scalarMax - scalarMin);
    for (std::size_t i = 0; i < nNodes; ++i) {
        pos[i * 3U + 0U] = restPos[i * 3U + 0U] + dispMeters[i * 3U + 0U] * deformScale;
        pos[i * 3U + 1U] = restPos[i * 3U + 1U] + dispMeters[i * 3U + 1U] * deformScale;
        pos[i * 3U + 2U] = restPos[i * 3U + 2U] + dispMeters[i * 3U + 2U] * deformScale;
        const double s = (i < scalars.size()) ? scalars[i] : scalarMin;
        const double t = (s - scalarMin) / denom;
        const auto c = useInferno ? evalInferno(t) : evalTurbo(t);
        vCols.insert(vCols.end(), {c[0], c[1], c[2], c[3]});
    }
    return Mesh3d::fromRaw(std::move(pos), surfTris).withVertexColors(std::move(vCols));
}

// Build subtle 3D engineering floor grid at y = floorY
std::vector<RenderObject> buildFloorGrid(double cx, double cz, double halfSpan, double floorY, int divs) {
    const auto minorArt = VectorArtNode{}
        .primary({0.14F, 0.21F, 0.34F, 0.55F})
        .strokeWidth(1.4F)
        .shading(VectorShadingMode::Unlit);
    const auto majorArt = VectorArtNode{}
        .primary({0.22F, 0.34F, 0.52F, 0.75F})
        .strokeWidth(2.0F)
        .shading(VectorShadingMode::Unlit);

    std::vector<RenderObject> objs;
    objs.reserve(static_cast<std::size_t>(divs * 2 + 2));
    for (int i = -divs; i <= divs; ++i) {
        const double u = (static_cast<double>(i) / static_cast<double>(divs)) * halfSpan;
        const auto& art = (i % 4 == 0) ? majorArt : minorArt;
        objs.push_back(Vector::fromPolyline(
            Polyline3d::fromPoints({{cx + u, floorY, cz - halfSpan}, {cx + u, floorY, cz + halfSpan}}),
            art).toRenderObject());
        objs.push_back(Vector::fromPolyline(
            Polyline3d::fromPoints({{cx - halfSpan, floorY, cz + u}, {cx + halfSpan, floorY, cz + u}}),
            art).toRenderObject());
    }
    return objs;
}

// Build 3D force arrow (shaft + cone) pointing from start -> end
std::vector<RenderObject> buildForceArrow(std::array<double, 3> start,
                                          std::array<double, 3> end,
                                          double radius,
                                          std::array<float, 4> color) {
    const auto arrowArt = VectorArtNode{}
        .primary(color)
        .shading(VectorShadingMode::Lit)
        .emissive(0.45F);
    const double dx = end[0] - start[0];
    const double dy = end[1] - start[1];
    const double dz = end[2] - start[2];
    const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (len < 1e-5) return {};
    const double headLen = std::min(len * 0.35, radius * 4.5);
    const double shaftFrac = std::max(0.1, (len - headLen) / len);
    const std::array<double, 3> mid = {
        start[0] + dx * shaftFrac,
        start[1] + dy * shaftFrac,
        start[2] + dz * shaftFrac,
    };
    const auto shaft = Mesh3d::beam({.x = start[0], .y = start[1], .z = start[2]},
                                    {.x = mid[0], .y = mid[1], .z = mid[2]},
                                    radius, 16);
    const auto tip = Mesh3d::beam({.x = mid[0], .y = mid[1], .z = mid[2]},
                                  {.x = end[0], .y = end[1], .z = end[2]},
                                  radius * 2.3, 16);
    return {
        Vector::fromMesh(shaft, arrowArt).toRenderObject(),
        Vector::fromMesh(tip, arrowArt).toRenderObject(),
    };
}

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

struct HudSpec {
    std::string actBadge;
    std::string title;
    std::string subtitle;
    std::string mathTypst;
    std::string solverTag;
    std::string accentHex;
    std::string card1Label, card1Value, card1Color;
    std::string card2Label, card2Value, card2Color;
    std::string card3Label, card3Value, card3Color;
    std::string barMinLabel, barMidLabel, barMaxLabel;
    bool useInfernoBar{false};
    double totalProgress{0.0};
};

Element buildEngineeringHud(const HudSpec& s) {
    const auto makeCard = [](const std::string& label, const std::string& val, const std::string& col) {
        return Box(
            Column(
                Text(label).fontSize(12_px).fontWeight(FontWeight::Bold).color("#94A3B8"),
                Text(val).fontSize(26_px).fontWeight(FontWeight::Bold).color(Color(col))
            ).gap(4_px)
        )
        .padding(12_px, 18_px)
        .radius(12_px)
        .background("#0B1224D9")
        .border(1.2_px, "#334155");
    };

    const auto gradient = s.useInfernoBar
        ? LinearGradient(90.0, {
              {0.00, Color("#0F1447")},
              {0.25, Color("#6B1A8F")},
              {0.50, Color("#D13847")},
              {0.75, Color("#FA9414")},
              {1.00, Color("#FCF59E")},
          })
        : LinearGradient(90.0, {
              {0.00, Color("#12297A")},
              {0.25, Color("#0AB3F0")},
              {0.50, Color("#29E070")},
              {0.75, Color("#FAD624")},
              {1.00, Color("#F2241F")},
          });

    const Color accentCol(s.accentHex);
    const double barPx = std::clamp(s.totalProgress, 0.0, 1.0) * 1848.0;

    return Box(
        Column(
            // Top header bar
            Row(
                Column(
                    Row(
                        Box(Text(s.actBadge).fontSize(13_px).fontWeight(FontWeight::Bold).color("#090D16"))
                            .padding(4_px, 12_px).radius(999_px).background(accentCol),
                        Box(Text(s.solverTag).fontSize(13_px).fontWeight(FontWeight::Medium).color("#CBD5E1"))
                            .padding(4_px, 12_px).radius(999_px).background("#111B33CC").border(1_px, "#334155")
                    ).gap(10_px).align(Align::Center),
                    Text(s.title).fontSize(32_px).fontWeight(FontWeight::Bold).color("#F8FAFC"),
                    Text(s.subtitle).fontSize(15_px).color("#94A3B8")
                ).gap(6_px),
                Spacer(),
                Box(
                    Column(
                        Text("GOVERNING EQUATION").fontSize(11_px).fontWeight(FontWeight::Bold).color("#64748B"),
                        InlineMath(s.mathTypst).fontSize(24_px).color("#F8FAFC")
                    ).gap(6_px).align(Align::End)
                )
                .padding(14_px, 22_px)
                .radius(14_px)
                .background("#0A1224D9")
                .border(1.2_px, accentCol)
            ).align(Align::Start),

            // Live telemetry cards row
            Row(
                makeCard(s.card1Label, s.card1Value, s.card1Color),
                makeCard(s.card2Label, s.card2Value, s.card2Color),
                makeCard(s.card3Label, s.card3Value, s.card3Color)
            ).gap(14_px),

            Spacer(),

            // Bottom colorbar + global progress timeline
            Column(
                Row(
                    Box(
                        Row(
                            Text(s.barMinLabel).fontSize(13_px).fontWeight(FontWeight::Bold).color("#CBD5E1"),
                            Box().width(560_px).height(16_px).radius(8_px)
                                .background(gradient)
                                .border(1_px, "#475569"),
                            Text(s.barMidLabel).fontSize(12_px).color("#94A3B8"),
                            Text(s.barMaxLabel).fontSize(13_px).fontWeight(FontWeight::Bold).color("#F8FAFC")
                        ).gap(12_px).align(Align::Center)
                    )
                    .padding(10_px, 18_px)
                    .radius(12_px)
                    .background("#0A1224D9")
                    .border(1_px, "#334155"),
                    Spacer(),
                    Box(
                        Text("StuCanvas Storm FEA · CalculiX 2.23 + CGAL 6.2.1 + Vector Vulkan")
                            .fontSize(13_px).fontWeight(FontWeight::Medium).color("#94A3B8")
                    )
                    .padding(10_px, 16_px)
                    .radius(12_px)
                    .background("#0A1224C8")
                    .border(1_px, "#1E293B")
                ).align(Align::Center),

                // Global 4-act timeline bar
                Box(
                    Box().width(Length::px(std::max(8.0, barPx))).height(5_px).radius(3_px).background(accentCol)
                )
                .width(1848_px).height(5_px).radius(3_px).background("#1E293B")
            ).gap(10_px)
        ).gap(14_px).padding(28_px, 36_px).fill()
    ).fill();
}

} // namespace

int main() {
    std::filesystem::create_directories("output");
    const std::string outVideo = "output/storm_fea_showcase.mp4";
    const std::string cacheDir = defaultPhysicsCacheDir() + "/_storm_fea_video";
    const PhysicsCachePolicy cachePolicy{
        .enabled = true,
        .cacheDirectory = cacheDir,
        .maxCacheBytes = 512ULL * 1024ULL * 1024ULL,
        .maxAgeDays = 30U,
    };

    if (!calculixBackendAvailable()) {
        std::cerr << "[ERROR] CalculiX 2.23 backend not available.\n";
        return 1;
    }

    // =========================================================================
    // SOLVE 1: Industrial H-Beam Aluminum 6061-T6 (CGAL C3D10 Nonlinear FEA)
    // =========================================================================
    std::cout << "[1/4] Solving Act 1: Aluminum 6061-T6 H-Beam (CGAL C3D10 Nonlinear FEA)...\n";
    constexpr double hw = 0.075, hh = 0.095, tf = 0.016, htw = 0.009;
    const std::vector<Point2d> hProfile = {
        {.x = -hw,  .y = -hh},
        {.x =  hw,  .y = -hh},
        {.x =  hw,  .y = -hh + tf},
        {.x =  htw, .y = -hh + tf},
        {.x =  htw, .y =  hh - tf},
        {.x =  hw,  .y =  hh - tf},
        {.x =  hw,  .y =  hh},
        {.x = -hw,  .y =  hh},
        {.x = -hw,  .y =  hh - tf},
        {.x = -htw, .y =  hh - tf},
        {.x = -htw, .y = -hh + tf},
        {.x = -hw,  .y = -hh + tf},
    };
    const Brep3d hBeamBrep = Brep3d::extrudePolygon(hProfile, 1.20, true)
        .rotate({.y = 90.0})
        .translate({.x = 0.60, .y = 0.0, .z = 0.0});
    const TetMesh3D hTet = tetMeshFromBrep(hBeamBrep, 0.055, 0.015);
    const FeaResult3D hBeamRes = FeaScene3D{}
        .withTetMesh(hTet)
        .withMaterialPreset(FeaMaterialPreset::Aluminum6061)
        .withAnalysis(FeaAnalysisKind::StaticNonlinear)
        .withQuadraticElements(true)
        .withGravity({0.0, -9.81, 0.0})
        .withFixedBox({-0.02, -0.15, -0.15}, {0.03, 0.15, 0.15})
        .withForceBox({1.15, -0.15, -0.15}, {1.22, 0.15, 0.15}, {0.0, -28000.0, 0.0})
        .withCache(cachePolicy)
        .solve();
    std::cout << "  -> H-Beam C3D10 tets=" << hTet.tetCount()
              << ", maxVM=" << (hBeamRes.maxVonMisesPa / 1e6) << " MPa"
              << ", maxDisp=" << (hBeamRes.maxDisplacementMeters * 1e3) << " mm\n";

    // =========================================================================
    // SOLVE 2: Slender Steel Column Eigenvalue Buckling (*BUCKLE, C3D20R)
    // =========================================================================
    std::cout << "[2/4] Solving Act 2: Slender Steel Column Eigenvalue Buckling (*BUCKLE C3D20R)...\n";
    const FeaResult3D buckleRes = FeaScene3D{}
        .withHexBoxMesh(16U, 2U, 2U, {0.0, -0.022, -0.022}, {1.20, 0.022, 0.022}, true)
        .withMaterialPreset(FeaMaterialPreset::SteelA36)
        .withAnalysis(FeaAnalysisKind::Buckling)
        .withModalCount(2U)
        .withFixedBox({-0.01, -0.05, -0.05}, {0.01, 0.05, 0.05})
        .withForceBox({1.19, -0.05, -0.05}, {1.21, 0.05, 0.05}, {-1000.0, 0.0, 0.0})
        .withCache(cachePolicy)
        .solve();
    const double buckleLambda1 = buckleRes.bucklingLoadFactors.empty() ? 0.0 : buckleRes.bucklingLoadFactors[0];
    std::vector<double> buckleDispMag(buckleRes.nodeCount(), 0.0);
    for (std::size_t i = 0; i < buckleRes.nodeCount(); ++i) {
        const double ux = buckleRes.displacementsMeters[i * 3U + 0U];
        const double uy = buckleRes.displacementsMeters[i * 3U + 1U];
        const double uz = buckleRes.displacementsMeters[i * 3U + 2U];
        buckleDispMag[i] = std::sqrt(ux * ux + uy * uy + uz * uz);
    }
    const Mesh3d buckleRestWireMesh = Mesh3d::fromRaw(buckleRes.restPositionsXyz, buckleRes.surfaceTriIndices);
    std::cout << "  -> Buckling lambda_1=" << buckleLambda1 << "x (P_cr=" << (buckleLambda1 * 1.0) << " kN)\n";

    // =========================================================================
    // SOLVE 3: Transient Impact Dynamics (*DYNAMIC HHT-alpha + Rayleigh Damping)
    // =========================================================================
    std::cout << "[3/4] Solving Act 3: Cantilever Transient Impact Dynamics (*DYNAMIC HHT-alpha)...\n";
    const FeaResult3D dynRes = FeaScene3D{}
        .withHexBoxMesh(14U, 2U, 2U, {0.0, -0.032, -0.032}, {0.90, 0.032, 0.032}, false)
        .withMaterialPreset(FeaMaterialPreset::Aluminum6061)
        .withAnalysis(FeaAnalysisKind::DynamicTransient)
        .withDynamicTime(0.0012, 0.060)
        .withRayleighDamping(6.0, 2.0e-5)
        .withFixedBox({-0.01, -0.05, -0.05}, {0.01, 0.05, 0.05})
        .withForceBox({0.89, -0.05, -0.05}, {0.91, 0.05, 0.05}, {0.0, -3200.0, 0.0})
        .withCache(cachePolicy)
        .solve();
    double dynGlobalMaxVm = 1.0;
    for (const auto& fr : dynRes.dynamicFrames) {
        for (double vm : fr.vonMisesPa) dynGlobalMaxVm = std::max(dynGlobalMaxVm, vm);
    }
    std::cout << "  -> Dynamic frames=" << dynRes.dynamicFrames.size()
              << ", peakVM=" << (dynGlobalMaxVm / 1e6) << " MPa\n";

    // =========================================================================
    // SOLVE 4: Coupled Thermo-Mechanical Heat Sink (*COUPLED + *FILM + *RADIATE)
    // =========================================================================
    std::cout << "[4/4] Solving Act 4: Coupled Thermo-Mechanical Block (*COUPLED + *FILM + *RADIATE)...\n";
    const FeaResult3D thermalRes = FeaScene3D{}
        .withHexBoxMesh(14U, 4U, 3U, {0.0, -0.06, -0.045}, {0.70, 0.06, 0.045}, false)
        .withMaterialPreset(FeaMaterialPreset::Aluminum6061)
        .withAnalysis(FeaAnalysisKind::ThermalMechanical)
        .withInitialTemperature(300.0)
        .withFixedBox({-0.01, -0.08, -0.08}, {0.01, 0.08, 0.08})
        .withTemperatureBox({-0.01, -0.08, -0.08}, {0.01, 0.08, 0.08}, 540.0)
        .withConvectionFilmBox({0.05, -0.08, -0.08}, {0.72, 0.08, 0.08}, 95.0, 300.0)
        .withRadiationBox({0.05, -0.08, -0.08}, {0.72, 0.08, 0.08}, 0.85, 300.0)
        .withCache(cachePolicy)
        .solve();
    std::cout << "  -> Thermal T=" << thermalRes.minTemperatureK << "K.." << thermalRes.maxTemperatureK
              << "K, maxDisp=" << (thermalRes.maxDisplacementMeters * 1e3) << " mm\n";

    // =========================================================================
    // RENDER 1920x1080 @ 60fps MP4 via GraphicsHub (Vector Vulkan + Shadow HUD)
    // =========================================================================
    std::cout << "[RENDER] Encoding " << kTotalFrames << " frames (1920x1080 @ 60fps) -> " << outVideo << "\n";
    GraphicsHub hub({.enableValidation = false});
    const VideoEncoder encoder = hub.createVideoEncoder(VideoEncodeConfig{
        .outputPath = outVideo,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 16'000'000,
        .gopSize = kFps,
        .codec = VideoCodecKind::H264,
        .enableAudio = false,
    });

    const auto litVertexColorArt = VectorArtNode{}
        .primary({1.0F, 1.0F, 1.0F, 1.0F})
        .colorModeOf(VectorColorMode::VertexColor)
        .shading(VectorShadingMode::Lit)
        .emissive(0.42F)
        .wireframe(false);
    const auto clampWallArt = VectorArtNode{}
        .primary({0.18F, 0.24F, 0.34F, 1.0F})
        .shading(VectorShadingMode::Lit)
        .emissive(0.15F);
    const auto ghostWireArt = VectorArtNode{}
        .primary({0.58F, 0.72F, 0.90F, 0.45F})
        .shading(VectorShadingMode::Unlit)
        .wireframe(true);

    for (std::uint32_t frame = 0; frame < kTotalFrames; ++frame) {
        const std::uint32_t act = frame / kActFrames;
        const std::uint32_t localFrame = frame % kActFrames;
        const double u = static_cast<double>(localFrame) / static_cast<double>(kActFrames - 1U);
        const double totalProgress = static_cast<double>(frame) / static_cast<double>(kTotalFrames - 1U);

        std::vector<RenderObject> objects;
        decltype(DrawRequest::camera) cam{};
        HudSpec hud{};

        if (act == 0U) {
            // ACT 1: H-Beam Aluminum 6061-T6 Nonlinear C3D10
            const double loadFrac = smoothstep(std::min(1.0, u * 1.45));
            const double deformScale = 26.0 * loadFrac;
            const std::vector<double> scaledVm = [&]() {
                std::vector<double> v(hBeamRes.vonMisesPa.size());
                for (std::size_t i = 0; i < v.size(); ++i) v[i] = hBeamRes.vonMisesPa[i] * loadFrac;
                return v;
            }();
            const Mesh3d mesh = buildColoredDeformedMesh(
                hBeamRes.restPositionsXyz, hBeamRes.displacementsMeters, hBeamRes.surfaceTriIndices,
                scaledVm, deformScale, 0.0, hBeamRes.maxVonMisesPa, false);

            objects = buildFloorGrid(0.60, 0.0, 1.4, -0.32, 12);
            objects.push_back(Vector::fromMesh(
                Mesh3d::box({.x = 0.06, .y = 0.34, .z = 0.34}, true).translate({.x = -0.03, .y = 0.0, .z = 0.0}),
                clampWallArt).toRenderObject());
            objects.push_back(Vector::fromMesh(mesh, litVertexColorArt).toRenderObject());
            if (loadFrac > 0.02) {
                const double tipY = -0.004 * deformScale;
                for (auto& a : buildForceArrow({1.16, 0.34 + tipY, 0.0}, {1.16, 0.12 + tipY, 0.0}, 0.012,
                                               {0.98F, 0.35F, 0.25F, 1.0F})) {
                    objects.push_back(std::move(a));
                }
            }

            const double az = 0.55 + 0.55 * std::sin(u * kPi);
            const double el = 0.32 + 0.10 * std::cos(u * 2.0 * kPi);
            const double dist = 1.65;
            cam = {
                .eyePositionMeters = {0.58 + dist * std::sin(az) * std::cos(el),
                                      0.02 + dist * std::sin(el),
                                      dist * std::cos(az) * std::cos(el)},
                .targetPositionMeters = {0.58, -0.04, 0.0},
                .upDirection = {0.0, 1.0, 0.0},
                .verticalFovDegrees = 35.0,
            };

            const double curVm = (hBeamRes.maxVonMisesPa / 1e6) * loadFrac;
            const double curDisp = (hBeamRes.maxDisplacementMeters * 1e3) * loadFrac;
            const double curLoadKn = 28.0 * loadFrac;
            hud = {
                .actBadge = "ACT 1 / 4 · 非线性弹塑性静力",
                .title = "工业 H 型铝合金悬臂梁有限元分析",
                .subtitle = std::format("CGAL 6.2.1 自动四面体剖分 ({} 个 C3D10 二次单元) · 端部载荷 -{:.1f} kN · 形变放大 26x",
                                        hTet.tetCount(), curLoadKn),
                .mathTypst = R"(sigma_"vM" = sqrt(1/2 [(sigma_1 - sigma_2)^2 + (sigma_2 - sigma_3)^2 + (sigma_3 - sigma_1)^2]))",
                .solverTag = "CalculiX 2.23 · *STATIC NLGEOM + J2 *PLASTIC",
                .accentHex = "#38BDF8",
                .card1Label = "MAX VON MISES 应力",
                .card1Value = std::format("{:.2f} MPa", curVm),
                .card1Color = "#F97316",
                .card2Label = "最大端部挠度",
                .card2Value = std::format("{:.2f} mm", curDisp),
                .card2Color = "#38BDF8",
                .card3Label = "屈服安全系数 (Al 6061)",
                .card3Value = std::format("{:.2f}x", hBeamRes.minSafetyFactor),
                .card3Color = "#4ADE80",
                .barMinLabel = "0 MPa",
                .barMidLabel = std::format("{:.1f} MPa", (hBeamRes.maxVonMisesPa / 1e6) * 0.5),
                .barMaxLabel = std::format("{:.2f} MPa", hBeamRes.maxVonMisesPa / 1e6),
                .useInfernoBar = false,
                .totalProgress = totalProgress,
            };
        } else if (act == 1U) {
            // ACT 2: Slender Steel Column Buckling (*BUCKLE, C3D20R)
            const double amp = 0.24 * std::sin(u * 2.0 * kPi) * smoothstep(std::min(1.0, u * 5.0));
            const double absAmp = std::abs(amp) / 0.24;
            const double maxBuckleDisp = std::max(1e-9, buckleRes.maxDisplacementMeters);
            const double deformScale = amp / maxBuckleDisp;
            const std::vector<double> curMag = [&]() {
                std::vector<double> v(buckleDispMag.size());
                for (std::size_t i = 0; i < v.size(); ++i) v[i] = buckleDispMag[i] * absAmp;
                return v;
            }();
            const Mesh3d mesh = buildColoredDeformedMesh(
                buckleRes.restPositionsXyz, buckleRes.displacementsMeters, buckleRes.surfaceTriIndices,
                curMag, deformScale, 0.0, maxBuckleDisp, false);

            objects = buildFloorGrid(0.60, 0.0, 1.4, -0.32, 12);
            objects.push_back(Vector::fromMesh(
                Mesh3d::box({.x = 0.06, .y = 0.26, .z = 0.26}, true).translate({.x = -0.03, .y = 0.0, .z = 0.0}),
                clampWallArt).toRenderObject());
            objects.push_back(Vector::fromMesh(buckleRestWireMesh, ghostWireArt).toRenderObject());
            objects.push_back(Vector::fromMesh(mesh, litVertexColorArt).toRenderObject());
            for (auto& a : buildForceArrow({1.48, 0.0, 0.0}, {1.22, 0.0, 0.0}, 0.011,
                                           {0.96F, 0.45F, 0.72F, 1.0F})) {
                objects.push_back(std::move(a));
            }

            const double az = -0.35 + 0.70 * u;
            const double el = 0.34;
            const double dist = 1.72;
            cam = {
                .eyePositionMeters = {0.60 + dist * std::sin(az) * std::cos(el),
                                      0.02 + dist * std::sin(el),
                                      dist * std::cos(az) * std::cos(el)},
                .targetPositionMeters = {0.60, 0.0, 0.0},
                .upDirection = {0.0, 1.0, 0.0},
                .verticalFovDegrees = 34.0,
            };

            hud = {
                .actBadge = "ACT 2 / 4 · 特征值屈曲失稳",
                .title = "细长钢柱 Euler 临界屈曲模态求解",
                .subtitle = "16×2×2 C3D20R 二次六面体单元 · 轴向压力 1.0 kN 预载 · 虚线为未变形参考构型",
                .mathTypst = R"((K + lambda_i K_G) phi_i = 0, quad P_"cr" = (pi^2 E I)/(4 L^2))",
                .solverTag = "CalculiX 2.23 · *BUCKLE (ARPACK)",
                .accentHex = "#F472B6",
                .card1Label = "一阶临界载荷因子 λ₁",
                .card1Value = std::format("{:.2f}x", buckleLambda1),
                .card1Color = "#F472B6",
                .card2Label = "临界失稳载荷 P_cr",
                .card2Value = std::format("{:.1f} kN", buckleLambda1),
                .card2Color = "#FBBF24",
                .card3Label = "当前模态相位幅值",
                .card3Value = std::format("{:+.2f}", std::sin(u * 2.0 * kPi)),
                .card3Color = "#38BDF8",
                .barMinLabel = "0.00 (固定端)",
                .barMidLabel = "0.50 |φ₁|",
                .barMaxLabel = "1.00 (最大屈曲)",
                .useInfernoBar = false,
                .totalProgress = totalProgress,
            };
        } else if (act == 2U) {
            // ACT 3: Transient Impact Dynamics (*DYNAMIC HHT-alpha)
            const std::size_t nFrames = dynRes.dynamicFrames.size();
            const double fPos = u * static_cast<double>(nFrames > 1U ? (nFrames - 1U) : 0U);
            const std::size_t i0 = std::min<std::size_t>(static_cast<std::size_t>(fPos), nFrames - 1U);
            const std::size_t i1 = std::min<std::size_t>(i0 + 1U, nFrames - 1U);
            const double alpha = fPos - static_cast<double>(i0);

            const auto& fr0 = dynRes.dynamicFrames[i0];
            const auto& fr1 = dynRes.dynamicFrames[i1];
            const double curTimeMs = (fr0.timeSeconds + (fr1.timeSeconds - fr0.timeSeconds) * alpha) * 1000.0;

            std::vector<double> interpDisp(fr0.displacementsMeters.size(), 0.0);
            std::vector<double> interpVm(fr0.vonMisesPa.size(), 0.0);
            double curMaxDispMm = 0.0;
            double curMaxVmMpa = 0.0;
            for (std::size_t k = 0; k < interpDisp.size(); ++k) {
                interpDisp[k] = fr0.displacementsMeters[k] + (fr1.displacementsMeters[k] - fr0.displacementsMeters[k]) * alpha;
            }
            for (std::size_t i = 0; i < interpVm.size(); ++i) {
                interpVm[i] = fr0.vonMisesPa[i] + (fr1.vonMisesPa[i] - fr0.vonMisesPa[i]) * alpha;
                curMaxVmMpa = std::max(curMaxVmMpa, interpVm[i] / 1e6);
                const double d = std::sqrt(
                    interpDisp[i * 3U] * interpDisp[i * 3U] +
                    interpDisp[i * 3U + 1U] * interpDisp[i * 3U + 1U] +
                    interpDisp[i * 3U + 2U] * interpDisp[i * 3U + 2U]);
                curMaxDispMm = std::max(curMaxDispMm, d * 1000.0);
            }

            constexpr double kDynDeformScale = 14.0;
            const Mesh3d mesh = buildColoredDeformedMesh(
                dynRes.restPositionsXyz, interpDisp, dynRes.surfaceTriIndices,
                interpVm, kDynDeformScale, 0.0, dynGlobalMaxVm, false);

            objects = buildFloorGrid(0.45, 0.0, 1.2, -0.32, 12);
            objects.push_back(Vector::fromMesh(
                Mesh3d::box({.x = 0.05, .y = 0.24, .z = 0.24}, true).translate({.x = -0.025, .y = 0.0, .z = 0.0}),
                clampWallArt).toRenderObject());
            objects.push_back(Vector::fromMesh(mesh, litVertexColorArt).toRenderObject());
            for (auto& a : buildForceArrow({0.89, 0.24, 0.0}, {0.89, 0.07, 0.0}, 0.010,
                                           {0.98F, 0.72F, 0.16F, 1.0F})) {
                objects.push_back(std::move(a));
            }

            const double az = 0.42 - 0.50 * u;
            const double el = 0.30;
            const double dist = 1.38;
            cam = {
                .eyePositionMeters = {0.45 + dist * std::sin(az) * std::cos(el),
                                      0.0 + dist * std::sin(el),
                                      dist * std::cos(az) * std::cos(el)},
                .targetPositionMeters = {0.45, -0.06, 0.0},
                .upDirection = {0.0, 1.0, 0.0},
                .verticalFovDegrees = 35.0,
            };

            hud = {
                .actBadge = "ACT 3 / 4 · 瞬态冲击动力学",
                .title = "悬臂梁阶跃冲击弹性波与阻尼振动",
                .subtitle = std::format("隐式 HHT-α 时间积分 ({} 真实时间步) · Rayleigh 阻尼 (α=6, β=2e-5) · 端部冲击 -3.2 kN",
                                        nFrames),
                .mathTypst = R"(M accent(u, diaer) + C accent(u, dot) + K u = F(t))",
                .solverTag = "CalculiX 2.23 · *DYNAMIC (ALPHA=-0.05)",
                .accentHex = "#FBBF24",
                .card1Label = "仿真物理时间 t",
                .card1Value = std::format("{:.1f} ms", curTimeMs),
                .card1Color = "#FBBF24",
                .card2Label = "瞬态峰值应力",
                .card2Value = std::format("{:.2f} MPa", curMaxVmMpa),
                .card2Color = "#F97316",
                .card3Label = "瞬态最大位移",
                .card3Value = std::format("{:.2f} mm", curMaxDispMm),
                .card3Color = "#38BDF8",
                .barMinLabel = "0 MPa",
                .barMidLabel = std::format("{:.1f} MPa", (dynGlobalMaxVm / 1e6) * 0.5),
                .barMaxLabel = std::format("{:.2f} MPa", dynGlobalMaxVm / 1e6),
                .useInfernoBar = false,
                .totalProgress = totalProgress,
            };
        } else {
            // ACT 4: Coupled Thermo-Mechanical (*COUPLED + *FILM + *RADIATE)
            const double heatFrac = smoothstep(std::min(1.0, u * 1.4));
            const double deformScale = 42.0 * heatFrac;
            std::vector<double> curTemp(thermalRes.temperaturesK.size(), 300.0);
            double curMaxT = 300.0;
            double curMinT = 540.0;
            for (std::size_t i = 0; i < curTemp.size(); ++i) {
                curTemp[i] = 300.0 + (thermalRes.temperaturesK[i] - 300.0) * heatFrac;
                curMaxT = std::max(curMaxT, curTemp[i]);
                curMinT = std::min(curMinT, curTemp[i]);
            }
            const Mesh3d mesh = buildColoredDeformedMesh(
                thermalRes.restPositionsXyz, thermalRes.displacementsMeters, thermalRes.surfaceTriIndices,
                curTemp, deformScale, 300.0, thermalRes.maxTemperatureK, true);

            objects = buildFloorGrid(0.35, 0.0, 1.0, -0.24, 10);
            objects.push_back(Vector::fromMesh(
                Mesh3d::box({.x = 0.045, .y = 0.20, .z = 0.18}, true).translate({.x = -0.0225, .y = 0.0, .z = 0.0}),
                VectorArtNode{}.primary({0.98F, 0.36F, 0.12F, 1.0F}).shading(VectorShadingMode::Lit).emissive(0.75F))
                .toRenderObject());
            objects.push_back(Vector::fromMesh(mesh, litVertexColorArt).toRenderObject());

            const double az = -0.45 + 0.95 * u;
            const double el = 0.34 + 0.06 * std::sin(u * kPi);
            const double dist = 1.15;
            cam = {
                .eyePositionMeters = {0.35 + dist * std::sin(az) * std::cos(el),
                                      0.02 + dist * std::sin(el),
                                      dist * std::cos(az) * std::cos(el)},
                .targetPositionMeters = {0.35, -0.01, 0.0},
                .upDirection = {0.0, 1.0, 0.0},
                .verticalFovDegrees = 35.0,
            };

            hud = {
                .actBadge = "ACT 4 / 4 · 热-力全耦合仿真",
                .title = "铝合金热源传导 · 对流 · 辐射与热膨胀耦合",
                .subtitle = "左端恒温热源 540 K · 表面对流 h=95 W/m²K (*FILM) + Stefan-Boltzmann 辐射 ε=0.85 (*RADIATE) · 热膨胀放大 42x",
                .mathTypst = R"(q = -k nabla T, quad epsilon_"th" = alpha Delta T)",
                .solverTag = "CalculiX 2.23 · *COUPLED TEMPERATURE-DISPLACEMENT",
                .accentHex = "#FB923C",
                .card1Label = "热源峰值温度",
                .card1Value = std::format("{:.1f} K", curMaxT),
                .card1Color = "#FACC15",
                .card2Label = "远端稳态温度",
                .card2Value = std::format("{:.1f} K", curMinT),
                .card2Color = "#FB923C",
                .card3Label = "热膨胀最大位移",
                .card3Value = std::format("{:.2f} mm", thermalRes.maxDisplacementMeters * 1000.0 * heatFrac),
                .card3Color = "#38BDF8",
                .barMinLabel = "300 K",
                .barMidLabel = "420 K",
                .barMaxLabel = "540 K",
                .useInfernoBar = true,
                .totalProgress = totalProgress,
            };
        }

        const GpuImageHandle vecImg = hub.cmdDraw(DrawRequest{
            .width = kWidth,
            .height = kHeight,
            .objects = std::move(objects),
            .camera = cam,
            .clearColor = {0.030F, 0.045F, 0.078F, 1.0F},
        });
        const GpuImageHandle hudImg = renderShadowOverlay(hub, buildEngineeringHud(hud));
        const GpuImageHandle finalFrame = hub.cmdBlendImages(
            vecImg,
            {BlendLayer{.image = hudImg, .destTopLeftX = 0.0F, .destTopLeftY = 0.0F, .opacity = 1.0F}},
            kWidth,
            kHeight);

        if (frame == 210U) hub.exportPng(finalFrame, "output/fea_video_act1.png");
        if (frame == 375U) hub.exportPng(finalFrame, "output/fea_video_act2.png");
        if (frame == 720U) hub.exportPng(finalFrame, "output/fea_video_act3.png");
        if (frame == 1110U) hub.exportPng(finalFrame, "output/fea_video_act4.png");

        hub.cmdEncodeVideoFrame(encoder, finalFrame, static_cast<std::int64_t>(frame));
        hub.submitAndReclaim();

        if ((frame + 1U) % 150U == 0U) {
            std::cout << "  Encoded " << (frame + 1U) << " / " << kTotalFrames << " frames...\n";
        }
    }

    std::cout << "[DONE] Storm Industrial FEA Showcase video exported to: " << outVideo << "\n";
    return 0;
}
