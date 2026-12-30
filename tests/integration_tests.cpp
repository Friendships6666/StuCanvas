#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <variant>
#include <vector>
#include <stuplot/utils/interval.hpp>

#if defined(__GNUC__) && !defined(__clang__)
// GCC 16 false positive: -Wmaybe-uninitialized fires inside inlined std::vector
// cleanup paths of module-imported SvgXDocument/SvgXNode defaults
// (SvgXConvolveMatrix::kernel has a default member initializer).
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif

import stucanvas;

using namespace stucanvas::timeline;
using namespace stucanvas::modeling;
using namespace stucanvas::svgx;

namespace {

void assertValidClosedMesh(const Mesh3d& mesh, const char* label = "mesh") {
    const auto result = mesh.validate();
    if (!result.valid || !result.closed || result.selfIntersecting) {
        std::cerr << "mesh validation failed for " << label
                  << ": valid=" << result.valid
                  << " closed=" << result.closed
                  << " selfIntersecting=" << result.selfIntersecting << "\n";
    }
    assert(result.valid);
    assert(result.closed);
    assert(!result.selfIntersecting);
}

struct MeshBounds {
    Point3d min{};
    Point3d max{};
};

MeshBounds meshBounds(const Mesh3d& mesh) {
    const auto pos = mesh.positions();
    assert(mesh.vertexCount() > 0);
    MeshBounds bounds{Point3d{pos[0], pos[1], pos[2]}, Point3d{pos[0], pos[1], pos[2]}};
    for (std::size_t i = 1; i < mesh.vertexCount(); ++i) {
        bounds.min.x = std::min(bounds.min.x, pos[i * 3 + 0]);
        bounds.min.y = std::min(bounds.min.y, pos[i * 3 + 1]);
        bounds.min.z = std::min(bounds.min.z, pos[i * 3 + 2]);
        bounds.max.x = std::max(bounds.max.x, pos[i * 3 + 0]);
        bounds.max.y = std::max(bounds.max.y, pos[i * 3 + 1]);
        bounds.max.z = std::max(bounds.max.z, pos[i * 3 + 2]);
    }
    return bounds;
}

} // namespace

int main() {
    Timeline timeline(FrameRate{30000, 1001});
    assert(timeline.frameRate() == FrameRate(30000, 1001));
    timeline.addClip({.id = 10, .start = {.frame = 5}, .duration = 4,
                      .loopCount = 1, .reversed = false, .easing = Easing::Linear});
    timeline.addClip({.id = 20, .start = {.frame = 0}, .duration = 8,
                      .loopCount = 2, .reversed = true, .easing = Easing::SmoothStep});
    assert(timeline.activeClips(FrameTime{5}).size() == 2);
    assert(timeline.activeClips(FrameTime{8}).size() == 1);
    assert(timeline.activeClips(FrameTime{9}).empty());
    assert(std::abs(timeline.findClip(10)->progressAt(FrameTime{7}) - 2.0 / 3.0) < 1e-12);
    assert(timeline.findClip(20)->progressAt(FrameTime{0}) == 1.0);
    timeline.seek(FrameTime{12});
    timeline.advance(-4);
    assert(timeline.currentTime() == FrameTime{8});

    constexpr auto firstFrame = std::numeric_limits<std::int64_t>::min();
    constexpr auto lastFrame = std::numeric_limits<std::int64_t>::max();
    const Clip earlyClip{.start = {.frame = firstFrame}, .duration = 2};
    assert(earlyClip.activeAt(FrameTime{.frame = firstFrame + 1}));
    assert(!earlyClip.activeAt(FrameTime{.frame = lastFrame}));
    assert(earlyClip.progressAt(FrameTime{.frame = lastFrame}) == 1.0);
    const Clip lateClip{.start = {.frame = lastFrame - 2}, .duration = 2};
    assert(lateClip.progressAt(FrameTime{.frame = firstFrame}) == 0.0);

    RatingTrack incrementalTrack;
    incrementalTrack.addKeyframe(0.0, 0.0, rating::smooth).addKeyframe(1.0, 1.0);
    assert(std::abs(incrementalTrack.evaluate(0.25) - 0.15625) < 1e-12);

    DependencyGraph graph;
    graph.addNode(3);
    graph.addNode(1);
    graph.addNode(2);
    graph.setDependencies(2, {1});
    graph.setDependencies(3, {2});
    assert((graph.topologicalOrder() == std::vector<NodeId>{1, 2, 3}));
    graph.markClean(1);
    graph.markClean(2);
    graph.markClean(3);
    graph.markDirty(1);
    assert((graph.dirtyOrder() == std::vector<NodeId>{1, 2, 3}));
    graph.markClean(1);
    assert((graph.dirtyOrder() == std::vector<NodeId>{2, 3}));

    graph.markDirty(1);
    std::vector<NodeId> evaluated;
    graph.evaluateDirty([&](NodeId id) { evaluated.push_back(id); }, 2);
    assert((evaluated == std::vector<NodeId>{1, 2, 3}));

    DependencyGraph parallelGraph;
    for (NodeId id = 1; id <= 256; ++id) parallelGraph.addNode(id);
    std::atomic_size_t evaluatedCount{};
    parallelGraph.evaluateDirty([&](NodeId) { evaluatedCount.fetch_add(1, std::memory_order_relaxed); }, 4);
    assert(evaluatedCount.load(std::memory_order_relaxed) == 256);

    DependencyGraph cycleGraph;
    cycleGraph.addNode(1);
    cycleGraph.addNode(2);
    cycleGraph.setDependencies(1, {2});
    cycleGraph.setDependencies(2, {1});
    bool cycleRejected = false;
    try { static_cast<void>(cycleGraph.topologicalOrder()); }
    catch (const std::logic_error&) { cycleRejected = true; }
    assert(cycleRejected);
    assert((graph.topologicalOrder() == std::vector<NodeId>{1, 2, 3}));

    bool duplicateClipRejected = false;
    try { timeline.addClip({.id = 10, .start = {.frame = 0}, .duration = 1}); }
    catch (const std::invalid_argument&) { duplicateClipRejected = true; }
    assert(duplicateClipRejected);

    // FBIP OCCT B-Rep + Mesh3d file export tests.
    {
        const Brep3d box = Brep3d::boxBounds({0.0, 0.0, 0.0}, {1.0, 2.0, 3.0});
        assertValidClosedMesh(box.tessellate(0.02), "tessellatedBox");
        const Mesh3d mBox = Mesh3d::box({1.0, 2.0, 3.0}, false);
        assertValidClosedMesh(mBox, "mBox");

        const auto exportDir = std::filesystem::temp_directory_path() / "stucanvas_export_test";
        std::filesystem::create_directories(exportDir);
        auto readText = [](const std::filesystem::path& p) {
            std::ifstream in(p, std::ios::binary);
            assert(in.good());
            return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
        };

        const auto stlPath = exportDir / "box.stl";
        const auto objPath = exportDir / "box.obj";
        const auto plyPath = exportDir / "box.ply";
        const auto brepPath = exportDir / "box.brep";

        mBox.exportTo(stlPath.string(), GeometryExportFormat::Stl);
        mBox.exportTo(objPath.string(), GeometryExportFormat::Obj);
        mBox.exportTo(plyPath.string(), GeometryExportFormat::Ply);
        box.exportTo(brepPath.string());

        assert(std::filesystem::file_size(stlPath) > 84);
        const auto objData = readText(objPath);
        assert(objData.find("\nv ") != std::string::npos || objData.rfind("v ", 0) == 0);
        assert(objData.find("\nf ") != std::string::npos);
        assert(readText(plyPath).rfind("ply", 0) == 0);
        assert(readText(brepPath).find("DBRep_DrawableShape") != std::string::npos);
        std::filesystem::remove_all(exportDir);
    }
    // Animation without DAG nodes: RatingTrack + Track::onUpdateRating driving GeometryGraph mutations.
    {
        RatingTrack rTrack(OutOfBoundsMode::PingPong);
        rTrack.addKeyframe(0.0, 0.0, rating::linear)
              .addKeyframe(1.0, 10.0, rating::smooth)
              .addKeyframe(2.0, 20.0);
        assert(std::abs(rTrack.evaluate(0.5) - 5.0) < 1e-12);
        assert(std::abs(rTrack.evaluate(1.5) - 15.0) < 1e-12);
        assert(std::abs(rTrack.evaluate(2.5) - 15.0) < 1e-12); // PingPong back from 20 toward 10

        const auto bezier = rating::cubicBezier(0.42, 0.0, 0.58, 1.0);
        assert(std::abs(bezier(0.5, 0.0, 1.0, 0.0, 1.0) - 0.5) < 1e-6);

        const Mesh3d baseBox = Mesh3d::box({1.0, 1.0, 1.0}, false);
        Mesh3d movedHull = baseBox;

        Track track(60.0);
        bool activeSignal = false;
        auto clipA = track.append(11, rating::easeInOut, [&](double p) {
            movedHull = baseBox.translate({p * 10.0, 0.0, 0.0}).hull();
        });
        clipA.onActivity([&](bool isActive) { activeSignal = isActive; });
        track.resolve();
        assert(track.maxFrames() == 11);

        track.evaluate(0);
        assert(activeSignal);
        assert(std::abs(meshBounds(movedHull).min.x - 0.0) < 1e-9);

        track.evaluate(5);
        assert(std::abs(meshBounds(movedHull).min.x - 5.0) < 1e-9);

        track.evaluate(10);
        assert(std::abs(meshBounds(movedHull).min.x - 10.0) < 1e-9);

        // Cycle detection in Track::resolve.
        Track cyclicTrack;
        auto c0 = cyclicTrack.addClip(5);
        auto c1 = cyclicTrack.addClip(5);
        c0.after(c1);
        c1.after(c0);
        bool trackCycleRejected = false;
        try { cyclicTrack.resolve(); }
        catch (const std::runtime_error&) { trackCycleRejected = true; }
        assert(trackCycleRejected);

        // Orthogonal TimeSpan + literals + appendTrack (zero geometry dependency).
        using namespace stucanvas::timeline::literals;
        double scalarTrackValue = 0.0;
        Track subTrack(60.0);
        subTrack.append(0.5_s, rating::easeOut, [&](double p) { scalarTrackValue = 100.0 * p; });
        Track mainTrack(60.0);
        mainTrack.append(10_f);
        mainTrack.appendTrack(subTrack, 5_f);
        mainTrack.resolve();
        assert(mainTrack.maxFrames() == 10 + 5 + 30);
        mainTrack.evaluate(15);
        assert(std::abs(scalarTrackValue - 0.0) < 1e-9);
        mainTrack.evaluate(44);
        assert(std::abs(scalarTrackValue - 100.0) < 1e-9);

        Track selfTrack(60.0);
        selfTrack.append(4_f);
        selfTrack.append(6_f);
        selfTrack.appendTrack(selfTrack, 3_f);
        selfTrack.resolve();
        assert(selfTrack.maxFrames() == 23U);
    }

    // Export validated FBIP geometries to exports/*.obj for visual and topological inspection.
    {
        const std::filesystem::path outDir("/home/friendships666/StuCanvas-Reborn/exports");
        std::filesystem::create_directories(outDir);

        auto exportValidated = [&](const Mesh3d& m, const char* filename) {
            assertValidClosedMesh(m, filename);
            const auto fullPath = outDir / filename;
            m.exportTo(fullPath.string(), GeometryExportFormat::Obj);
            assert(std::filesystem::file_size(fullPath) > 0);
        };

        const Brep3d box = Brep3d::boxBounds({0.0, 0.0, 0.0}, {1.0, 2.0, 3.0});
        exportValidated(box.fillet(0.1).tessellate(0.01), "fillet_box.obj");
        exportValidated(box.chamfer(0.1).tessellate(0.01), "chamfer_box.obj");
        exportValidated(box.shell([](const BrepFaceSample& f) { return f.normal.z > 0.9; }, 0.08).tessellate(0.01), "shell_box.obj");
        exportValidated(box.subtract(Brep3d::boxBounds({0.5, 0.5, 0.5}, {1.5, 2.5, 3.5})).tessellate(0.01), "boolean_brep_diff.obj");
        exportValidated(Mesh3d::torus(1.5, 0.4, 32), "manifold_torus.obj");
        exportValidated(Mesh3d::sphere(1.2, 24).remesh(0.25, 2), "cgal_remeshed_sphere.obj");
    }

    // SvgX (usvg Rust FFI -> non-OOP nested C++ tree + Skia attributes, orthogonal to geometry).
    {
        assert(usvgBackendVersion() == 2);
        const char* svgSample = R"SVG(
            <svg xmlns="http://www.w3.org/2000/svg" width="800" height="600" viewBox="0 0 800 600">
              <defs>
                <linearGradient id="grad1" x1="0" y1="0" x2="1" y2="1">
                  <stop offset="0" stop-color="#ff3366"/>
                  <stop offset="1" stop-color="#3366ff" stop-opacity="0.5"/>
                </linearGradient>
                <radialGradient id="rad1" cx="0.5" cy="0.5" r="0.5" fx="0.3" fy="0.3" fr="0.1">
                  <stop offset="0" stop-color="#ffffff"/>
                  <stop offset="1" stop-color="#000000"/>
                </radialGradient>
                <clipPath id="clip1">
                  <rect x="10" y="10" width="200" height="200"/>
                </clipPath>
                <filter id="fx1" x="-10%" y="-10%" width="120%" height="120%">
                  <feGaussianBlur in="SourceAlpha" stdDeviation="3 4" result="blur"/>
                  <feOffset in="blur" dx="2" dy="5" result="off"/>
                  <feColorMatrix type="saturate" values="0.5" result="sat"/>
                  <feDropShadow dx="1" dy="2" stdDeviation="3" flood-color="#000000" flood-opacity="0.6"/>
                  <feMerge>
                    <feMergeNode in="off"/>
                    <feMergeNode in="SourceGraphic"/>
                  </feMerge>
                </filter>
              </defs>
              <g id="layer1" opacity="0.85" style="mix-blend-mode: multiply" clip-path="url(#clip1)" filter="url(#fx1)">
                <rect id="hero" x="20" y="30" width="160" height="90" rx="12"
                      fill="url(#grad1)" stroke="#112233" stroke-width="4" stroke-dasharray="6,3"/>
                <circle id="dot" cx="300" cy="200" r="25" fill="url(#rad1)" shape-rendering="crispEdges"/>
                <text id="title" x="40" y="300" font-family="sans-serif" font-size="24">
                  <tspan font-weight="700" font-style="italic" text-decoration="underline">Hello</tspan> SVG
                </text>
              </g>
            </svg>
        )SVG";

        SvgXDocument svg = parseSvgX(svgSample);
        assert(svg.width == 800.0 && svg.height == 600.0);
        assert(svg.root.kind() == SvgXNodeKind::Group);
        assert(countSvgXNodes(svg.root) >= 5);

        auto* layer = findSvgXNodeById(svg.root, "layer1");
        assert(layer != nullptr && layer->kind() == SvgXNodeKind::Group);
        const auto& layerGrp = layer->asGroup();
        assert(std::abs(layerGrp.opacity - 0.85) < 1e-5);
        assert(layerGrp.blendMode == SvgXBlendMode::Multiply);
        assert(layer->skia.blendMode == SvgXBlendMode::Multiply);
        assert(layer->skia.saveLayer);
        assert(layerGrp.clipPath.present);
        assert(!layerGrp.clipPath.root.empty());
        assert(layerGrp.filters.size() == 1);
        assert(layerGrp.filters[0].primitives.size() == 5);
        assert(layerGrp.filters[0].primitives[0].kind == SvgXFilterKind::GaussianBlur);
        assert(std::abs(layerGrp.filters[0].primitives[0].f0 - 3.0) < 1e-6);
        assert(std::abs(layerGrp.filters[0].primitives[0].f1 - 4.0) < 1e-6);
        assert(layerGrp.filters[0].primitives[4].kind == SvgXFilterKind::Merge);
        assert(layerGrp.filters[0].primitives[4].mergeInputs.size() == 2);

        auto* dot = findSvgXNodeById(svg.root, "dot");
        assert(dot != nullptr && dot->kind() == SvgXNodeKind::Path);
        const auto& dotPath = dot->asPath();
        assert(dotPath.renderingMode == SvgXShapeRendering::CrispEdges);
        assert(!dot->skia.antiAlias);
        assert(dotPath.fill.paint.kind == SvgXPaintKind::RadialGradient);
        assert(dotPath.fill.paint.fr > 0.0);

        auto hasAnyTextNode = [](auto& self, const SvgXNode& node) -> bool {
            if (node.kind() == SvgXNodeKind::Text) return true;
            if (const auto* g = node.tryGroup()) {
                for (const auto& c : g->children) {
                    if (self(self, c)) return true;
                }
            }
            return false;
        };
        assert(!hasAnyTextNode(hasAnyTextNode, svg.root));

        auto* title = findSvgXNodeById(svg.root, "title");
        assert(title != nullptr && title->kind() == SvgXNodeKind::Group);
        assert(!title->asGroup().children.empty());

        auto* hero = findSvgXNodeById(svg.root, "hero");
        assert(hero != nullptr && hero->kind() == SvgXNodeKind::Path);
        const auto& heroPath = hero->asPath();
        assert(!heroPath.segments.empty());
        assert(heroPath.fill.present);
        assert(heroPath.fill.paint.kind == SvgXPaintKind::LinearGradient);
        assert(heroPath.fill.paint.stops.size() == 2);
        assert(heroPath.stroke.present);
        assert(std::abs(heroPath.stroke.width - 4.0) < 1e-6);
        assert(heroPath.stroke.dasharray.size() == 2);

        // Attach Skia-specific attributes directly on SvgXNode and animate via Track (no DAG nodes).
        hero->skia.blurSigmaX = 0.0;
        hero->skia.blurSigmaY = 0.0;
        hero->skia.dropShadow = SvgXDropShadow{true, false, 4.0, 6.0, 8.0, 8.0, SvgXColor{0, 0, 0, 180}};
        hero->skia.customShader = SvgXSkiaAttrs::SvgXSkSLShader{
            .source = "half4 main(float2 p) { return half4(1,0,0,1); }",
        };

        Track svgTrack(60.0);
        svgTrack.append(11, rating::linear, [&](double p) {
            hero->skia.blurSigmaX = p * 12.0;
            hero->skia.blurSigmaY = p * 12.0;
        });
        svgTrack.resolve();
        svgTrack.evaluate(5);
        assert(std::abs(hero->skia.blurSigmaX - 6.0) < 1e-9);
        svgTrack.evaluate(10);
        assert(std::abs(hero->skia.blurSigmaX - 12.0) < 1e-9);

        bool badSvgRejected = false;
        try { static_cast<void>(parseSvgX("<not-valid-svg")); }
        catch (const std::runtime_error&) { badSvgRejected = true; }
        assert(badSvgRejected);
    }

    {
        // Orthogonal Physics Iteration Center tests (Jolt Physics 3D + Box2D v3 2D)
        using namespace stucanvas::storm;

        // 1. 3D Rigid Body (Jolt)
        PhysicsWorld3D world3d;
        const std::uint32_t floorId = world3d.addBody({
            .motionType = BodyMotionType::Static,
            .shape = {.kind = Shape3DKind::Box, .halfExtents = {10.0, 0.5, 10.0}},
            .position = {0.0, -0.5, 0.0},
        });
        const std::uint32_t ballId = world3d.addBody({
            .motionType = BodyMotionType::Dynamic,
            .shape = {.kind = Shape3DKind::Sphere, .radius = 0.5},
            .position = {0.0, 5.0, 0.0},
            .restitution = 0.4,
        });
        assert(floorId == 1 && ballId == 2);
        assert(world3d.bodyCount() == 2);

        const auto traj3d = world3d.simulateTrajectory(90);
        assert(traj3d.size() == 90);
        assert(traj3d.back().size() == 2);
        assert(traj3d[0][1].position[1] < 5.0);
        assert(traj3d.back()[1].position[1] >= 0.45 && traj3d.back()[1].position[1] < 2.0);
        assert(std::abs(traj3d.back()[0].position[1] - (-0.5)) < 1e-6);

        // 2. 2D Rigid Body (Box2D v3)
        PhysicsWorld2D world2d;
        const std::uint32_t ground2d = world2d.addBody({
            .motionType = BodyMotionType::Static,
            .shape = {.kind = Shape2DKind::Box, .halfWidth = 10.0, .halfHeight = 0.5},
            .position = {0.0, -0.5},
        });
        const std::uint32_t box2d = world2d.addBody({
            .motionType = BodyMotionType::Dynamic,
            .shape = {.kind = Shape2DKind::Box, .halfWidth = 0.5, .halfHeight = 0.5},
            .position = {0.0, 4.0},
            .restitution = 0.3,
        });
        assert(ground2d == 1 && box2d == 2);
        assert(world2d.bodyCount() == 2);

        const auto traj2d = world2d.simulateTrajectory(90);
        assert(traj2d.size() == 90);
        assert(traj2d.back().size() == 2);
        assert(traj2d[0][1].position[1] < 4.0);
        assert(traj2d.back()[1].position[1] >= 0.45 && traj2d.back()[1].position[1] < 1.5);
        assert(std::abs(traj2d.back()[0].position[1] - (-0.5)) < 1e-6);
    }

    {
        // Symmetric B-Rep <-> Mesh counterpart FBIP factories & modifiers
        const std::vector<Point2d> polyTri{{0.0, 0.0}, {1.2, 0.0}, {0.6, 1.0}};
        const Rectangle2d r0{{1.0, -0.5}, {2.0, 0.5}};
        const Rectangle2d r1{{0.5, -0.3}, {1.2, 0.3}};

        assert(Brep3d::screw(1.8, 0.45, 0.30, 0.45, true).stats().faces > 0);
        assert(Brep3d::extrudePolygon(polyTri, 0.8, true).stats().faces > 0);
        assert(Brep3d::box({1.2, 1.2, 1.2}, true).stats().faces == 6);

        const std::vector<Point3d> spinePts{{0, 0, 0}, {0.5, 0.3, 0.8}, {1.0, 0, 1.6}};
        for (const auto& m : {
            Mesh3d::cone(0.6, 0.0, 1.4, 24, true),
            Mesh3d::wedge({1.2, 0.9, 1.0}, 0.5),
            Mesh3d::revolveRectangle(r0, 180.0, 24),
            Mesh3d::loftCircles({0, 0, 0}, 0.6, {0, 0, 1.2}, 0.35),
            Mesh3d::loftRectangles(r0, 0.0, r1, 1.0),
            Mesh3d::sweepCircle({0, 0, 0}, {0.3, 0.4, 1.4}, 0.2),
            Mesh3d::pipe(spinePts, 0.2),
            Mesh3d::box({1.4, 1.4, 1.4}, true).offset(0.12),
            Mesh3d::box({1.4, 1.4, 1.4}, true).shell(0.18),
            Mesh3d::box({1.4, 1.4, 1.4}, true).slice({{0, 0, 0}, {0, 1, 0}})
        }) {
            assert(m.vertexCount() >= 4 && m.triangleCount() >= 4);
        }
        assert(Mesh3d::box({1.4, 1.4, 1.4}, true).toBrep(1e-4).stats().faces > 0);
    }

    {
        // StuPlot interval-arithmetic plotting functions (Unified FBIP Implicit 2D/3D + Parametric 2D/3D)
        const auto cImp2 = PointCloud2d::fromImplicit([](const PlotInterval& x, const PlotInterval& y) {
            return x * x + y * y - 1.0;
        }, {{-1.5, -1.5}, {1.5, 1.5}}, 48);
        const auto cImp3 = PointCloud3d::fromImplicit([](const PlotInterval& x, const PlotInterval& y, const PlotInterval& z) {
            return x * x + y * y + z * z - 1.0;
        }, {-1.5, -1.5, -1.5}, {1.5, 1.5, 1.5}, 16);
        const auto cPar2 = PointCloud2d::fromParametric([](const PlotInterval& t) -> std::array<PlotInterval, 2> {
            return {stucanvas::modeling::interval::cos(t), stucanvas::modeling::interval::sin(t)};
        }, 0.0, 6.283185307179586, 64);
        const auto cPar3 = PointCloud3d::fromParametric([](const PlotInterval& u, const PlotInterval& v) -> std::array<PlotInterval, 3> {
            return {stucanvas::modeling::interval::cos(u) * stucanvas::modeling::interval::sin(v), stucanvas::modeling::interval::sin(u) * stucanvas::modeling::interval::sin(v), stucanvas::modeling::interval::cos(v)};
        }, 0.0, 6.283185307179586, 0.0, 3.141592653589793, 16, 16);

        assert(cImp2.points().size() > 40);
        assert(cImp3.points().size() > 40);
        assert(cPar2.points().size() > 40);
        assert(cPar3.points().size() > 40);
        for (const auto& p : cImp2.points()) {
            assert(std::abs(std::hypot(p.x, p.y) - 1.0) < 0.15);
        }
    }

    {
        // PlatonicMesh3 & PlatonicBrep3 + Jolt 3D Mesh3d Physics
        const Mesh3d m0 = Mesh3d::platonic(PlatonicKind::Tetrahedron, 1.5).translate({1.0, -2.0, 3.0});
        const Brep3d b0 = Brep3d::platonic(PlatonicKind::Tetrahedron, 1.5).translate({1.0, -2.0, 3.0});
        assert(m0.triangleCount() == 4);
        assert(b0.stats().faces == 4);

        const Mesh3d m1 = Mesh3d::platonic(PlatonicKind::Icosahedron, 2.5);
        const Brep3d b1 = Brep3d::platonic(PlatonicKind::Icosahedron, 2.5);
        assert(m1.triangleCount() == 20);
        assert(b1.stats().faces == 20);

        const Mesh3d floorMesh = Brep3d::boxBounds({-8.0, -0.5, -8.0}, {8.0, 0.0, 8.0}).tessellate(0.05);
        const auto floorPos = floorMesh.positions();

        stucanvas::storm::PhysicsWorld3D world3d;
        stucanvas::storm::RigidBody3DDesc floorDesc{};
        floorDesc.motionType = stucanvas::storm::BodyMotionType::Static;
        floorDesc.shape.kind = stucanvas::storm::Shape3DKind::TriangleMesh;
        floorDesc.shape.meshPositions = floorPos;
        floorDesc.shape.meshIndices = floorMesh.indices();
        const auto floorBodyId = world3d.addBody(floorDesc);
        (void)floorBodyId;

        const auto icoPos = m1.positions();
        stucanvas::storm::RigidBody3DDesc icoDesc{};
        icoDesc.motionType = stucanvas::storm::BodyMotionType::Dynamic;
        icoDesc.shape.kind = stucanvas::storm::Shape3DKind::ConvexHull;
        icoDesc.shape.meshPositions = icoPos;
        icoDesc.position = {0.0, 6.0, 0.0};
        const auto icoBodyId = world3d.addBody(icoDesc);

        const auto statesAfter = world3d.step(120U, 1.0 / 60.0);
        assert(statesAfter.size() == 2U);
        const double settledY = statesAfter[icoBodyId - 1U].position[1];
        assert(settledY > 1.5 && settledY < 3.2);
    }

    // SVGX ConicTo + SvgXWriteAnimationFactory (stroke first, then fill)
    {
        using namespace stucanvas::svgx;
        SvgXDocument conicDoc{};
        conicDoc.width = 256.0;
        conicDoc.height = 256.0;
        conicDoc.root.payload = SvgXGroup{};

        SvgXNode circleNode{};
        circleNode.id = "conic_circle";
        SvgXPath circlePath{};
        const double w = 0.7071067811865476;
        circlePath.segments = {
            {SvgXPathVerb::MoveTo, 208.0, 128.0},
            {SvgXPathVerb::ConicTo, 208.0, 208.0, 128.0, 208.0, 0.0, 0.0, w},
            {SvgXPathVerb::ConicTo, 48.0, 208.0, 48.0, 128.0, 0.0, 0.0, w},
            {SvgXPathVerb::ConicTo, 48.0, 48.0, 128.0, 48.0, 0.0, 0.0, w},
            {SvgXPathVerb::ConicTo, 208.0, 48.0, 208.0, 128.0, 0.0, 0.0, w},
            {SvgXPathVerb::Close},
        };
        circlePath.fill.present = true;
        circlePath.fill.paint.kind = SvgXPaintKind::Color;
        circlePath.fill.paint.color = {64, 196, 255, 255};
        circleNode.payload = std::move(circlePath);
        conicDoc.root.asGroup().children.push_back(std::move(circleNode));

        SvgXWriteAnimationConfig wcfg{};
        wcfg.strokeRatio = 0.65;
        wcfg.fillStartRatio = 0.65;
        wcfg.synthesizeStrokeIfMissing = true;
        wcfg.synthesizedStrokeWidth = 3.0;
        wcfg.fadeOutSynthesizedStrokeAfterFill = true;
        wcfg.enableStrokeGlow = true;

        const SvgX2d conicSrc(conicDoc);
        const SvgX2d fStroke = conicSrc.write(0.32, wcfg);
        const auto& nStroke = fStroke.document().root.asGroup().children[0].asPath();
        assert(nStroke.stroke.present);
        assert(fStroke.document().root.asGroup().children[0].skia.trimPath.enabled);
        assert(fStroke.document().root.asGroup().children[0].skia.trimPath.strokeOnly);
        assert(!nStroke.fill.present);

        const SvgX2d fFill = conicSrc.write(0.85, wcfg);
        const auto& nFill = fFill.document().root.asGroup().children[0].asPath();
        assert(nFill.fill.present);
        assert(nFill.fill.opacity > 0.1 && nFill.fill.opacity < 0.99);

        const SvgX2d fDone = conicSrc.write(1.0, wcfg);
        const auto& nDone = fDone.document().root.asGroup().children[0].asPath();
        assert(nDone.fill.present);
        assert(std::abs(nDone.fill.opacity - 1.0) < 1e-6);
        assert(!nDone.stroke.present);

        stucanvas::graphics::GraphicsHub svgHub;
        const auto imgDone = svgHub.cmdDraw({.width = 256, .height = 256, .items = {{.geometry = fDone}}});
        (void)imgDone;

        {
            using namespace stucanvas::modeling;
            using namespace stucanvas::graphics;
            const SvgX2d svg = SvgX2d::fromSvg(R"svg(<svg xmlns="http://www.w3.org/2000/svg" width="128" height="96"><path fill="none" stroke="#a04060" stroke-width="2" d="M10 16 H118 M10 32 H118 M10 48 H118 M20 8 V58 M40 8 V58 M60 8 V58"/><path fill="#ff4050" fill-rule="evenodd" d="M72 25 Q94 4 116 25 L116 80 C105 88 82 88 72 80 Z M84 40 H104 V66 H84 Z"/></svg>)svg");
            const Vector vector = svg.toVector();
            const Mat4dColMajor orthoVp{.cols = {
                2.0 / 128.0, 0.0, 0.0, 0.0,
                0.0, 2.0 / 96.0, 0.0, 0.0,
                0.0, 0.0, 1.0, 0.0,
                -1.0, -1.0, 0.5, 1.0,
            }};
            const auto render = [&](const DrawGeometryVariant& g) {
                const bool isVec = std::holds_alternative<Vector>(g);
                return svgHub.readbackRgba(svgHub.cmdDraw({
                    .width = 128,
                    .height = 96,
                    .items = {{.geometry = g}},
                    .viewProjectionMatrixColMajor = orthoVp,
                    .useExplicitViewProjection = isVec,
                    .clearColor = {0, 0, 0, 0},
                }));
            };
            const auto gpu = render(vector);
            const auto skia = render(svg);
            const auto pixel = [](const auto& data, std::size_t x, std::size_t y, std::size_t c) {
                return data[(y * 128 + x) * 4 + c];
            };
            assert(pixel(gpu, 78, 45, 0) > 200 && pixel(skia, 78, 45, 0) > 200);
            assert(pixel(gpu, 94, 54, 3) == 0 && pixel(skia, 94, 54, 3) == 0);
            assert(pixel(gpu, 50, 16, 0) > 70 && pixel(skia, 50, 16, 0) > 70);
            const SvgX2d thin = SvgX2d::fromSvg(R"svg(<svg xmlns="http://www.w3.org/2000/svg" width="128" height="96"><path fill="none" stroke="white" stroke-width="0.85" d="M10 20 H110"/></svg>)svg");
            const auto thinGpu = render(thin.toVector());
            const auto thinSkia = render(thin);
            for (const auto y : {19U, 20U}) {
                const int actual = pixel(thinGpu, 50, y, 3);
                const int reference = pixel(thinSkia, 50, y, 3);
                assert(actual > 70 && std::abs(actual - reference) <= 32);
            }
            const SvgX2d writable = SvgX2d::fromSvg(R"svg(<svg xmlns="http://www.w3.org/2000/svg" width="128" height="96"><path fill="none" stroke="white" stroke-width="3" d="M10 20 H30 V80 H110"/></svg>)svg");
            const Vector writableCanvas = writable.toVector();
            const SvgXWriteAnimationConfig wAnim{.strokeRatio = 1.0, .strokeEasing = SvgXWriteEasing::Linear};
            const auto emptyWrite = render(writableCanvas.write(0.0, wAnim));
            assert(pixel(emptyWrite, 20, 20, 3) == 0);
            const auto halfWrite = render(writableCanvas.write(0.5, wAnim));
            assert(pixel(halfWrite, 20, 20, 3) > 200);
            assert(pixel(halfWrite, 30, 70, 3) > 200);
            assert(pixel(halfWrite, 80, 80, 3) == 0);
            assert(pixel(render(writableCanvas.write(1.0, wAnim)), 80, 80, 3) > 200);
            assert(render(writableCanvas.write(0.0, wAnim)) == emptyWrite);
            const Vector native = Vector::fromVectorPath({
                .segments = {{.verb = VectorPathVerb::MoveTo, .p0 = {-0.65, -0.6, 0}},
                             {.verb = VectorPathVerb::ConicTo, .p0 = {0.8, -0.6, 0.2}, .p1 = {0.65, 0.6, 0.2}, .weight = 0.7},
                             {.verb = VectorPathVerb::CubicTo, .p0 = {0.3, 0.7, 0.2}, .p1 = {-0.7, 0.7, 0}, .p2 = {-0.65, -0.6, 0}},
                             {.verb = VectorPathVerb::Close}},
                .style = {.stroke = stucanvas::svgx::SvgXColor{0, 255, 0, 255}, .strokeWidth = 3},
            });
            const auto curve = svgHub.readbackRgba(svgHub.cmdDraw({.width = 128, .height = 96,
                .items = {{.geometry = native}}, .useExplicitViewProjection = true, .clearColor = {0, 0, 0, 0}}));
            bool greenStroke = false;
            for (std::size_t i = 1; i < curve.size(); i += 4) greenStroke |= curve[i] > 245;
            assert(greenStroke);

            VectorAsset mixedAsset{};
            mixedAsset.draws = Vector::fromVectorPath({
                .segments = {{.verb = VectorPathVerb::MoveTo, .p0 = {0, -0.6, 0.2}},
                             {.verb = VectorPathVerb::LineTo, .p0 = {0.8, -0.6, 0.4}},
                             {.verb = VectorPathVerb::QuadTo, .p0 = {0.4, 0.5, 0.3}, .p1 = {0, 0.2, 0.2}},
                             {.verb = VectorPathVerb::Close}},
                .style = {.fill = stucanvas::svgx::SvgXColor{255, 0, 0, 255}},
            }).asset().draws;
            mixedAsset.pointClouds = {{.points = {{-0.5, 0.5, 0.2}},
                                       .style = {.primaryColor = {0, 1, 0, 1}, .strokeWidthPx = 6, .enableLighting = false}}};
            mixedAsset.meshes = {{.positions = {{-0.9, -0.8, 0.2}, {-0.25, -0.8, 0.2}, {-0.6, -0.15, 0.2}},
                                  .indices = {0, 1, 2}, .style = {.primaryColor = {0, 0, 1, 1}, .enableLighting = false}}};
            const Vector mixed(std::move(mixedAsset));
            const auto combined = svgHub.readbackRgba(svgHub.cmdDraw({.width = 128, .height = 96,
                .items = {{.geometry = mixed}}, .useExplicitViewProjection = true, .clearColor = {0, 0, 0, 0}}));
            assert(pixel(combined, 82, 30, 0) > 230);
            assert(pixel(combined, 32, 72, 1) > 230);
            assert(pixel(combined, 27, 21, 2) > 230);
        }

        // Unified FBIP Geometry + ArtStore + GraphicsHub::draw(DrawRequest) Single-Engine Dispatch
        {
            using namespace stucanvas::art;
            using namespace stucanvas::modeling;
            using namespace stucanvas::graphics;

            ArtStore artStore;
            const auto unifiedSvg = svgHub.cmdDraw(DrawRequest{
                .width = 256,
                .height = 256,
                .items = {{.geometry = fDone}},
            });
            (void)unifiedSvg;

            // 2. 3D objects require Art mounted; missing Art throws; mixed engines in one draw() throw
            const Mesh3d uBox = Mesh3d::platonic(PlatonicKind::Hexahedron, 1.0);
            const Polyline3d uLineBase = Polyline3d::fromPoints(std::vector<Point3d>{{-1.5, 0.0, 0.0}, {1.5, 0.0, 0.0}});

            bool missingArtThrew = false;
            try {
                static_cast<void>(svgHub.cmdDraw(DrawRequest{
                    .width = 128,
                    .height = 128,
                    .art = &artStore,
                    .items = {{.geometry = uBox}},
                }));
            } catch (const std::invalid_argument&) {
                missingArtThrew = true;
            }
            assert(missingArtThrew);

            const auto matId = artStore.addOpenPbrMaterial(makeOpenPbrMaterial({
                .baseColor = {0.82f, 0.44f, 0.25f, 1.0f},
                .metallic = 0.85f,
                .roughness = 0.28f,
            }));
            const auto vecId = artStore.addVectorArt(VectorArtNode{
                .primaryColor = {0.1f, 0.9f, 1.0f, 1.0f},
                .strokeWidthPx = 4.0f,
            });
            const Mesh3d uBoxMat = uBox.withMaterial(matId);
            const Polyline3d uLine = uLineBase.withVectorArt(vecId);

            bool mixedEngineThrew = false;
            try {
                static_cast<void>(svgHub.cmdDraw(DrawRequest{
                    .width = 320,
                    .height = 240,
                    .art = &artStore,
                    .items = {{.geometry = uBoxMat}, {.geometry = uLine}},
                }));
            } catch (const std::invalid_argument&) {
                mixedEngineThrew = true;
            }
            assert(mixedEngineThrew);

            const auto unifiedVortex = svgHub.cmdDraw(DrawRequest{
                .width = 128,
                .height = 128,
                .art = &artStore,
                .items = {{.geometry = uBoxMat}},
                .camera = {.eyePositionMeters = {2.4, 1.8, 3.0}, .targetPositionMeters = {0.0, 0.0, 0.0}},
                .rayTraceSamplesPerPixelOverride = 4,
                .rayTraceMaxTotalBouncesOverride = 2,
                .rayTraceDenoiseEnabledOverride = false,
            });
            const auto vortexPx = svgHub.readbackRgba(unifiedVortex);
            assert(vortexPx.size() == 128U * 128U * 4U);

            // Native Vortex HDR path: an unreachable threshold must suppress only its own effect.
            const auto emitter = artStore.addOpenPbrMaterial({
                .baseWeight = 0.0f, .specularWeight = 0.0f, .emissionLuminance = 3.0f,
            });
            DrawRequest photo{
                .width = 128, .height = 128, .art = &artStore,
                .items = {{.geometry = uBox.withMaterial(emitter)}},
                .camera = {.eyePositionMeters = {2.4, 1.8, 3.0}, .targetPositionMeters = {0.0, 0.0, 0.0}},
                .rayTraceSamplesPerPixelOverride = 4,
                .rayTraceMaxTotalBouncesOverride = 2,
                .rayTraceDenoiseEnabledOverride = false,
            };
            photo.sceneSettings.environment.environmentIntensityScale = 0.0f;
            auto renderPhoto = [&](float bloom, float bloomThreshold, float glare, float glareThreshold) {
                photo.sceneSettings.postProcess = PostProcessConfig{}
                    .withBloom(bloom, bloomThreshold, 6.0f)
                    .withGlare(glare, glareThreshold);
                return svgHub.readbackRgba(svgHub.cmdDraw(photo));
            };
            const auto bloomOnly = renderPhoto(0.4f, 0.42f, 0.0f, 0.7f);
            const auto glareOnly = renderPhoto(0.0f, 0.42f, 0.3f, 0.7f);
            const auto both = renderPhoto(0.4f, 0.42f, 0.3f, 0.7f);
            assert(both != bloomOnly && both != glareOnly);
            assert(renderPhoto(0.4f, 0.42f, 0.3f, 100.0f) == bloomOnly);
            assert(renderPhoto(0.4f, 100.0f, 0.3f, 0.7f) == glareOnly);
            assert(renderPhoto(0.4f, 0.42f, 0.3f, 0.42f) != bloomOnly);

            // The request releases each temporary shape before creating the next one.
            // OCCT may recycle its slot; a stale tessellation would draw the same box twice.
            auto renderBrep = [&](double side) {
                DrawRequest request = photo;
                request.items = {{.geometry = Brep3d::box({side, side, side}, true).withMaterial(emitter)}};
                return svgHub.readbackRgba(svgHub.cmdDraw(request));
            };
            const auto smallBox = renderBrep(0.35);
            const auto largeBox = renderBrep(1.75);
            assert(smallBox != largeBox);

            // 3. CustomShaderArtNode (Slang runtime compilation + memory/disk SPIR-V cache)
            const auto customId = artStore.addCustomShaderArt(CustomShaderArtNode{
                .slangSource = R"SLANG(
float4 shadeCustom(CustomFragIn input) {
    float3 N = normalize(input.worldNormal);
    float band = 0.5 + 0.5 * sin(input.worldPos.y * 8.0 + pc.timeSec * 2.0 + pc.params0.x);
    float3 col = lerp(pc.primaryColor.rgb, pc.secondaryColor.rgb, band);
    return float4(col * (0.45 + 0.55 * abs(N.y)), 1.0);
}
)SLANG",
                .params = {1.5f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
                .primaryColor = {0.1f, 0.95f, 1.0f, 1.0f},
                .secondaryColor = {1.0f, 0.35f, 0.85f, 1.0f},
                .timeSec = 1.25f,
            });
            const Mesh3d uBoxCustom = uBox.withCustomShader(customId);

            const auto customImg1 = svgHub.cmdDraw(DrawRequest{
                .width = 256,
                .height = 256,
                .art = &artStore,
                .items = {{.geometry = uBoxCustom}},
                .camera = {.eyePositionMeters = {2.4, 1.8, 3.0}, .targetPositionMeters = {0.0, 0.0, 0.0}},
            });
            // Second draw hits memory/disk SPIR-V cache
            const auto customImg2 = svgHub.cmdDraw(DrawRequest{
                .width = 256,
                .height = 256,
                .art = &artStore,
                .items = {{.geometry = uBoxCustom}},
                .camera = {.eyePositionMeters = {2.4, 1.8, 3.0}, .targetPositionMeters = {0.0, 0.0, 0.0}},
            });
            const auto customPx = svgHub.readbackRgba(customImg2);
            assert(customPx.size() == 256U * 256U * 4U);
            assert(customPx[(128U * 256U + 128U) * 4U + 3] > 200);
            (void)customImg1;

            // Cold GraphicsHub instance loads VkShaderEXT directly from disk .bin cache
            GraphicsHub warmBinHub(GraphicsHubConfig{
                .enableValidation = true,
            });
            const auto warmImg = warmBinHub.cmdDraw(DrawRequest{
                .width = 256,
                .height = 256,
                .art = &artStore,
                .items = {{.geometry = uBoxCustom}},
                .camera = {.eyePositionMeters = {2.4, 1.8, 3.0}, .targetPositionMeters = {0.0, 0.0, 0.0}},
            });
            const auto warmPx = warmBinHub.readbackRgba(warmImg);
            assert(warmPx.size() == 256U * 256U * 4U);
            assert(warmPx[(128U * 256U + 128U) * 4U + 3] > 200);
            warmBinHub.submitAndReclaim();
        }
        svgHub.submitAndReclaim();

        // Topological Function Plotting (Unified FBIP: Manifold LevelSet/Slice + OCCT BSpline/Tessellation)
        {
            using namespace stucanvas::graphics;
            const auto c2 = LineSegments2d::fromImplicitContour([](double x, double y) { return x * x + y * y - 1.0; }, {{-2.0, -2.0}, {2.0, 2.0}}, 40);
            const auto s3 = Mesh3d::fromImplicit([](double x, double y, double z) { return x * x + y * y + z * z - 1.0; }, {-2.0, -2.0, -2.0}, {2.0, 2.0, 2.0}, 16);
            const auto p2 = LineSegments2d::fromParametricCurve([](double t) -> std::array<double, 2> { return {std::cos(t), std::sin(t)}; }, 0.0, 6.283185307179586, 64);
            const auto p3Mesh = Mesh3d::fromParametric([](double u, double v) -> std::array<double, 3> { return {u, v, 0.25 * (u * u - v * v)}; }, -1.0, 1.0, -1.0, 1.0, 16, 16);

            assert(c2.segments().size() > 10);
            assert(s3.vertexCount() > 20 && s3.triangleCount() > 20);
            assert(p2.segments().size() > 10);
            assert(p3Mesh.vertexCount() > 20 && p3Mesh.triangleCount() > 20);

            stucanvas::art::ArtStore plotArt;
            const auto va = plotArt.addVectorArt(stucanvas::art::VectorArtNode{
                .primaryColor = {0.2f, 0.85f, 1.0f, 1.0f},
                .secondaryColor = {0.9f, 0.4f, 0.2f, 1.0f},
                .strokeWidthPx = 3.0f,
            });
            const auto plotImg = svgHub.cmdDraw(DrawRequest{
                .width = 256,
                .height = 256,
                .art = &plotArt,
                .items = {{.geometry = s3.withVectorArt(va)}},
                .camera = {.eyePositionMeters = {0.0, 0.0, 5.0}, .targetPositionMeters = {0.0, 0.0, 0.0}},
            });
            const auto plotPx = svgHub.readbackRgba(plotImg);
            assert(plotPx.size() == 256U * 256U * 4U);
            svgHub.submitAndReclaim();
        }

        // Jolt SoftBody3D simulation (consistent with PhysicsWorld3D rigid body API)
        {
            using namespace stucanvas::storm;
            PhysicsWorld3D pw(PhysicsWorld3DConfig{
                .gravityMps2 = {0.0, -9.81, 0.0},
                .fixedTimeStepSeconds = 1.0 / 60.0,
                .collisionSteps = 2,
                .workerThreads = 2,
            });
            // Static floor
            (void)pw.addBody(RigidBody3DDesc{
                .motionType = BodyMotionType::Static,
                .shape = {.kind = Shape3DKind::Box, .halfExtents = {5.0, 0.5, 5.0}},
                .position = {0.0, -1.0, 0.0},
            });

            // 4x4 deformable soft sheet above floor with top-left & top-right corners pinned
            std::vector<double> sbPos;
            std::vector<double> sbInvMass;
            std::vector<std::uint32_t> sbIdx;
            constexpr int N = 4;
            for (int r = 0; r < N; ++r) {
                for (int c = 0; c < N; ++c) {
                    sbPos.push_back((c - 1.5) * 0.4);
                    sbPos.push_back(1.5);
                    sbPos.push_back(r * 0.35);
                    const bool pinned = (r == 0 && (c == 0 || c == N - 1));
                    sbInvMass.push_back(pinned ? 0.0 : 1.0);
                }
            }
            for (int r = 0; r + 1 < N; ++r) {
                for (int c = 0; c + 1 < N; ++c) {
                    const std::uint32_t i0 = static_cast<std::uint32_t>(r * N + c);
                    const std::uint32_t i1 = i0 + 1U;
                    const std::uint32_t i2 = i0 + static_cast<std::uint32_t>(N);
                    const std::uint32_t i3 = i2 + 1U;
                    sbIdx.insert(sbIdx.end(), {i0, i2, i1, i1, i2, i3});
                }
            }

            const auto sbId = pw.addSoftBody(SoftBody3DDesc{
                .meshPositions = std::move(sbPos),
                .meshIndices = std::move(sbIdx),
                .vertexInvMasses = std::move(sbInvMass),
                .compliance = 1e-4,
                .bendCompliance = 1e-3,
                .facesDoubleSided = true,
            });
            assert(sbId == 1U);
            assert(pw.softBodyCount() == 1U);

            const double yCorner0 = pw.softBodyStates()[0].vertexPositions[1];
            const double yBottom0 = pw.softBodyStates()[0].vertexPositions[(3U * 4U + 1U) * 3U + 1U];
            static_cast<void>(pw.step(20U));
            const auto sbStates = pw.softBodyStates();
            assert(sbStates.size() == 1U);
            assert(sbStates[0].vertexPositions.size() == 16U * 3U);
            const double yCorner1 = sbStates[0].vertexPositions[1];
            const double yBottom1 = sbStates[0].vertexPositions[(3U * 4U + 1U) * 3U + 1U];
            assert(std::abs(yCorner1 - yCorner0) < 1e-4); // pinned corner stays put
            assert(yBottom1 < yBottom0 - 0.05);          // free bottom sags under gravity
            assert(!pw.cacheDir().empty());

            // Second fresh PhysicsWorld3D with identical setup & soft body must hit disk cache
            PhysicsWorld3D pwCached(PhysicsWorld3DConfig{
                .gravityMps2 = {0.0, -9.81, 0.0},
                .fixedTimeStepSeconds = 1.0 / 60.0,
                .collisionSteps = 2,
                .workerThreads = 2,
            });
            (void)pwCached.addBody(RigidBody3DDesc{
                .motionType = BodyMotionType::Static,
                .shape = {.kind = Shape3DKind::Box, .halfExtents = {5.0, 0.5, 5.0}},
                .position = {0.0, -1.0, 0.0},
            });
            std::vector<double> sbPos2;
            std::vector<double> sbInvMass2;
            std::vector<std::uint32_t> sbIdx2;
            for (int r = 0; r < N; ++r) {
                for (int c = 0; c < N; ++c) {
                    sbPos2.push_back((c - 1.5) * 0.4);
                    sbPos2.push_back(1.5);
                    sbPos2.push_back(r * 0.35);
                    const bool pinned = (r == 0 && (c == 0 || c == N - 1));
                    sbInvMass2.push_back(pinned ? 0.0 : 1.0);
                }
            }
            for (int r = 0; r + 1 < N; ++r) {
                for (int c = 0; c + 1 < N; ++c) {
                    const std::uint32_t i0 = static_cast<std::uint32_t>(r * N + c);
                    const std::uint32_t i1 = i0 + 1U;
                    const std::uint32_t i2 = i0 + static_cast<std::uint32_t>(N);
                    const std::uint32_t i3 = i2 + 1U;
                    sbIdx2.insert(sbIdx2.end(), {i0, i2, i1, i1, i2, i3});
                }
            }
            (void)pwCached.addSoftBody(SoftBody3DDesc{
                .meshPositions = std::move(sbPos2),
                .meshIndices = std::move(sbIdx2),
                .vertexInvMasses = std::move(sbInvMass2),
                .compliance = 1e-4,
                .bendCompliance = 1e-3,
                .facesDoubleSided = true,
            });
            static_cast<void>(pwCached.step(20U));
            assert(pwCached.cacheHits() == 1U);
            assert(pwCached.cacheMisses() == 0U);
            assert(std::abs(pwCached.softBodyStates()[0].vertexPositions[(3U * 4U + 1U) * 3U + 1U] - yBottom1) < 1e-9);

            // PhysicsWorld2D persistent disk cache + invalidation check
            auto run2d = [](double gravityY) {
                PhysicsWorld2D w2(PhysicsWorld2DConfig{.gravityMps2 = {0.0, gravityY}});
                (void)w2.addBody(RigidBody2DDesc{
                    .motionType = BodyMotionType::Dynamic,
                    .shape = {.kind = Shape2DKind::Circle, .radius = 0.25},
                    .position = {0.0, 2.0},
                });
                static_cast<void>(w2.step(10U));
                return std::tuple{w2.cacheHits(), w2.cacheMisses(), w2.states()[0].position[1]};
            };
            const auto [h1, m1, y1] = run2d(-9.81);
            const auto [h2, m2, y2] = run2d(-9.81);
            (void)h1; (void)m1;
            assert(h2 == 1U && m2 == 0U);
            assert(std::abs(y2 - y1) < 1e-12);
            const double uniqueGrav = -19.62 - static_cast<double>(
                std::chrono::steady_clock::now().time_since_epoch().count() % 100000LL) * 1e-7;
            const auto [h3, m3, y3] = run2d(uniqueGrav);
            const auto [h4, m4, y4] = run2d(uniqueGrav);
            assert(h3 == 0U && m3 == 1U);
            assert(h4 == 1U && m4 == 0U);
            assert(std::abs(y4 - y3) < 1e-12);
            assert(y3 < y1 - 0.05);

            // IPC Toolkit exact Continuous Collision Detection check
            const std::vector<double> ipcV0 = {
                -1.0, 0.0, -1.0,   1.0, 0.0, -1.0,   0.0, 0.0, 1.0,   // tri 0 at y = 0
                -1.0, 0.5, -1.0,   1.0, 0.5, -1.0,   0.0, 0.5, 1.0    // tri 1 at y = +0.5
            };
            const std::vector<double> ipcV1Free = {
                -1.0, 0.0, -1.0,   1.0, 0.0, -1.0,   0.0, 0.0, 1.0,
                -1.0, 0.2, -1.0,   1.0, 0.2, -1.0,   0.0, 0.2, 1.0    // still above y = 0
            };
            const std::vector<double> ipcV1Collide = {
                -1.0, 0.0, -1.0,   1.0, 0.0, -1.0,   0.0, 0.0, 1.0,
                -1.0, -0.5, -1.0,  1.0, -0.5, -1.0,  0.0, -0.5, 1.0   // passes through tri 0
            };
            const std::vector<std::uint32_t> ipcIdx = {0, 1, 2, 3, 4, 5};
            assert(checkStepCollisionFreeIPC(ipcV0, ipcV1Free, ipcIdx, 0.0));
            assert(!checkStepCollisionFreeIPC(ipcV0, ipcV1Collide, ipcIdx, 0.0));

            // Zero iterations must not consume the target or set velocity for a later step.
            {
                PhysicsWorld3D kw(PhysicsWorld3DConfig{
                    .gravityMps2 = {0.0, 0.0, 0.0},
                    .fixedTimeStepSeconds = 1.0 / 60.0,
                    .enableCache = false,
                });
                const auto kId = kw.addBody(RigidBody3DDesc{
                    .motionType = BodyMotionType::Kinematic,
                    .shape = {.kind = Shape3DKind::Sphere, .radius = 0.5},
                    .position = {0.0, 0.0, 0.0},
                });
                kw.setKinematicTarget(kId, {3.0, 0.0, 0.0});
                const auto before = kw.step(0U, 1.0 / 60.0);
                assert(std::abs(before[0].position[0]) < 1e-4);
                assert(std::abs(before[0].linearVelocity[0]) < 1e-4);
                const auto after = kw.step(4U, 1.0 / 120.0);
                assert(std::abs(after[0].position[0] - 3.0) < 1e-4);
            }
        }
    }

    // Vortex-aligned OpenPbrMaterialNode, AnimeMaterialNode, VolumeMaterialNode & COW tests
    {
        using namespace stucanvas::art;
        ArtStore store;

        const std::uint32_t sssMatId = store.addOpenPbrMaterial(makeSubsurfaceWaxMaterial({
            .baseColor = {0.9f, 0.35f, 0.2f, 1.0f},
            .subsurfaceWeight = 0.8f,
            .subsurfaceRadius = 0.04f,
        }));
        const std::uint32_t glassMatId = store.addOpenPbrMaterial(makeGlassMaterial({
            .color = {0.95f, 0.99f, 1.0f},
            .roughness = 0.05f,
            .ior = 1.52f,
            .dispersionScale = 0.4f,
        }));
        const std::uint32_t thinMatId = store.addOpenPbrMaterial(makeIridescentMaterial({
            .baseColor = {0.1f, 0.15f, 0.25f, 1.0f},
            .thinFilmThicknessNm = 420.0f,
            .thinFilmIor = 1.42f,
        }));
        const std::uint32_t animeId = store.addAnimeMaterial(AnimeMaterialNode{
            .baseColor = {0.95f, 0.82f, 0.78f},
            .enableHairAngelRing = true,
        });
        const std::uint32_t smokeId = store.addVolumeMaterial(makeSmokeVolume({.densityPerMeter = 2.0f}));

        assert(store.findOpenPbrMaterial(sssMatId)->subsurfaceWeight == 0.8f);
        assert(store.findOpenPbrMaterial(glassMatId)->ior == 1.52f);
        assert(store.findOpenPbrMaterial(glassMatId)->dispersionScale == 0.4f);
        assert(store.findOpenPbrMaterial(thinMatId)->thinFilmThicknessNm == 420.0f);
        assert(store.findAnimeMaterial(animeId)->enableHairAngelRing);
        assert(store.findVolumeMaterial(smokeId)->densityPerMeter == 2.0f);
    }

    {
        using namespace stucanvas::svgx;
        constexpr std::string_view source = "#block[Title] <hero-title>\n\n#box[Inline] <inline-box>";
        const auto svg = compileTypstToSvgString(source);
        assert(svg.find("data-typst-label=\"hero-title\"") != std::string::npos);
        assert(svg.find(" id=\"hero-title\"") != std::string::npos);
        assert(svg.find(" id=\"inline-box\"") != std::string::npos);
        auto doc = createSVGXFromTypstString({
            .typstUtf8 = source, .targetCanvasRect = {.maxX = 320.0, .maxY = 240.0},
        });
        assert(doc.requireById("hero-title").isGroup());
        assert(doc.requireById("inline-box").isGroup());
        assert(doc.setNodeOpacity("hero-title", 0.5));

        constexpr std::string_view twoPages =
            "#block[First] <panel>\n#pagebreak()\n#block[Second] <panel>\n#block[Third] <panel-2>";
        auto merged = parseSvgX(compileTypstToSvgString(twoPages, -1));
        assert(merged.requireById("panel").isGroup());
        assert(merged.requireById("panel-2").isGroup());
        assert(merged.requireById("panel-3").isGroup());
    }

    // Verify SvgXNode / SvgXDocument member query/mutation APIs and GeoArtDag direct SvgX accessors
    {
        auto doc = stucanvas::svgx::parseSvgX(
            "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"200\" height=\"100\" viewBox=\"0 0 200 100\">"
            "<g id=\"layer_main\"><rect id=\"box_a\" x=\"10\" y=\"10\" width=\"50\" height=\"30\" fill=\"#ff0000\"/></g>"
            "</svg>");
        assert(doc.containsId("layer_main"));
        assert(doc.containsId("box_a"));
        assert(doc.findAllByKind(stucanvas::svgx::SvgXNodeKind::Path).size() == 1);
        assert(doc.findByIdPrefix("box_").size() == 1);
        assert(!doc.allIds().empty());

        assert(doc.setNodeFillColor("box_a", {10, 20, 30, 255}));
        assert(doc.setNodeStrokeWidth("box_a", 3.5));
        assert(doc.setNodeOpacity("box_a", 0.75));
        assert(doc.setNodeTrimPath("box_a", 0.1, 0.9, false));
        const auto& boxNode = doc.requireById("box_a");
        assert(boxNode.fillPaint() != nullptr);
        assert(boxNode.fillPaint()->color == (stucanvas::svgx::SvgXColor{10, 20, 30, 255}));
        assert(boxNode.stroke() != nullptr && std::abs(boxNode.stroke()->width - 3.5) < 1e-6);
        assert(boxNode.skia.trimPath.enabled && std::abs(boxNode.skia.trimPath.stopT - 0.9) < 1e-6);

        const SvgX2d svgBase(doc);
        const SvgX2d svgWritten = svgBase.write(0.5);
        assert(svgBase.document().containsId("box_a"));
        assert(svgWritten.document().nodeCount() > 0);
    }

    {
        using namespace stucanvas::svgx;
        SvgXDocument doc;
        auto& layer = doc.appendToRoot(makeSvgXGroup({.id = "layer"})).asGroup();
        layer.appendGroup({.id = "labels", .children = {{.id = "title", .payload = SvgXPath{}}}});
        layer.insertChild(0, makeSvgXGroup({.id = "background"}));
        assert(layer.childCount() == 2);
        assert(layer.findChildById("title") == nullptr);
        assert(layer.findChildById("labels") != nullptr);
        assert(doc.findGroupById("title") == nullptr);
        assert(std::as_const(doc).requireGroupById("labels").findChildById("title") != nullptr);
        layer.moveChild(0, 1);
        assert(layer.children.front().id == "labels");
        layer.moveChild(1, 0);
        assert(layer.children.front().id == "background");
        bool badIndex = false;
        try { layer.moveChild(0, 2); }
        catch (const std::out_of_range&) { badIndex = true; }
        assert(badIndex && layer.children.front().id == "background");
        bool wrongKind = false;
        try { static_cast<void>(doc.requireGroupById("title")); }
        catch (const std::invalid_argument&) { wrongKind = true; }
        assert(wrongKind);

        const SvgX2d source(std::move(doc));
        const SvgX2d derived = source.write(1.0);
        assert(derived.document().containsId("background"));
    }

    // Verify stucanvas.sound synchronous stateless immediate-mode audio & f64 sub-frame resolution
    {
        using namespace stucanvas::sound;
        using namespace stucanvas::graphics;

        SoundHub soundHub(SoundHubConfig{
            .outputSampleRate = 48000,
            .outputChannels = 2,
            .masterVolume = 1.0f,
            .enableSdlPlayback = false,
        });

        // Build a 1-second 440 Hz sine wave at 48 kHz stereo
        constexpr std::uint32_t kRate = 48000;
        constexpr std::uint32_t kCh = 2;
        std::vector<float> sinePcm(kRate * kCh, 0.0f);
        for (std::uint32_t i = 0; i < kRate; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(kRate);
            const float s = static_cast<float>(0.25 * std::sin(2.0 * 3.14159265358979323846 * 440.0 * t));
            sinePcm[i * 2U + 0U] = s;
            sinePcm[i * 2U + 1U] = s;
        }
        const SoundHandle snd = soundHub.cmdCreateSoundFromPcm({
            .interleavedSamples = sinePcm,
            .sampleRate = kRate,
            .channels = kCh,
        });
        assert(static_cast<bool>(snd));
        const SoundInfo info = soundHub.soundInfo(snd);
        assert(info.sampleRate == kRate);
        assert(info.channels == kCh);
        assert(info.frameCount == kRate);
        assert(std::abs(info.durationSeconds - 1.0) < 1e-6);

        // Trigger once vs trigger twice -> twice superimposes 2x amplitude
        soundHub.playSound(snd);
        assert(soundHub.activeVoiceCount() == 1U);
        const auto onceMix = soundHub.renderStep(0.01);
        assert(onceMix.size() == 480U * 2U);

        soundHub.stopAll();
        assert(soundHub.activeVoiceCount() == 0U);
        soundHub.playSound(snd);
        soundHub.playSound(snd);
        assert(soundHub.activeVoiceCount() == 2U);
        const auto twiceMix = soundHub.renderStep(0.01);
        assert(twiceMix.size() == onceMix.size());
        for (std::size_t idx = 0; idx < onceMix.size(); ++idx) {
            assert(std::abs(twiceMix[idx] - 2.0f * onceMix[idx]) < 1e-5f);
        }

        // Verify f64 sub-frame offset precision independent of video FPS
        soundHub.stopAll();
        constexpr double kSubFrameDelay = 0.000123456789; // ~5.925925872 samples at 48 kHz
        soundHub.playSound(snd, {.atTimeSec = 0.02 + kSubFrameDelay});
        const auto delayedMix = soundHub.renderStep(0.002);
        // Samples before 5.925925872 (indices 0..5) must be strictly zero
        for (std::size_t f = 0; f < 6U; ++f) {
            assert(delayedMix[f * 2U] == 0.0f);
        }
        // Sample at index 6 is at source sample 0.074074128 -> non-zero interpolated value
        assert(delayedMix[6U * 2U] > 0.0f);

        const auto renderSchedule = [&](int fps) {
            SoundHub scheduleHub({.outputSampleRate = kRate, .outputChannels = 1,
                                  .enableSdlPlayback = false});
            const std::array<float, 8> pulse{0.25f, 0.25f, 0.25f, 0.25f, 0.25f, 0.25f, 0.25f, 0.25f};
            const auto clip = scheduleHub.cmdCreateSoundFromPcm({
                .interleavedSamples = pulse, .sampleRate = kRate, .channels = 1,
            });
            // Calls need not be ordered by timestamp, and the same clip can overlap itself.
            scheduleHub.playSound(clip, {.atTimeSec = 0.9});
            scheduleHub.playSound(clip, {.atTimeSec = 0.25});
            scheduleHub.playSound(clip, {.atTimeSec = 0.25});
            std::vector<float> pcm;
            for (int i = 0; i < fps; ++i) {
                const auto block = scheduleHub.renderStep(1.0 / fps);
                pcm.insert(pcm.end(), block.begin(), block.end());
            }
            assert(pcm.size() == kRate);
            assert(pcm[11999] == 0.0f && std::abs(pcm[12000] - 0.5f) < 1e-6f);
            assert(std::abs(pcm[43200] - 0.25f) < 1e-6f);
            assert(scheduleHub.activeVoiceCount() == 0U);
            bool rejectedPastStart = false;
            try {
                scheduleHub.playSound(clip, {.atTimeSec = 0.25});
            } catch (const std::invalid_argument&) {
                rejectedPastStart = true;
            }
            assert(rejectedPastStart);
            return pcm;
        };
        const auto wholeMix = renderSchedule(1);
        assert(renderSchedule(30) == wholeMix);
        assert(renderSchedule(59) == wholeMix);

        // Verify WAV decoding from memory and file via FFmpeg
        std::vector<std::uint8_t> wavBytes;
        const auto pushU32 = [&](std::uint32_t v) {
            wavBytes.push_back(static_cast<std::uint8_t>(v & 0xFFU));
            wavBytes.push_back(static_cast<std::uint8_t>((v >> 8U) & 0xFFU));
            wavBytes.push_back(static_cast<std::uint8_t>((v >> 16U) & 0xFFU));
            wavBytes.push_back(static_cast<std::uint8_t>((v >> 24U) & 0xFFU));
        };
        const auto pushU16 = [&](std::uint16_t v) {
            wavBytes.push_back(static_cast<std::uint8_t>(v & 0xFFU));
            wavBytes.push_back(static_cast<std::uint8_t>((v >> 8U) & 0xFFU));
        };
        constexpr std::uint32_t kWavFrames = 2400;
        constexpr std::uint32_t kDataBytes = kWavFrames * 2U * sizeof(std::int16_t);
        wavBytes.insert(wavBytes.end(), {'R', 'I', 'F', 'F'});
        pushU32(36U + kDataBytes);
        wavBytes.insert(wavBytes.end(), {'W', 'A', 'V', 'E', 'f', 'm', 't', ' '});
        pushU32(16U);
        pushU16(1U); // PCM
        pushU16(2U); // stereo
        pushU32(48000U);
        pushU32(48000U * 4U);
        pushU16(4U);
        pushU16(16U);
        wavBytes.insert(wavBytes.end(), {'d', 'a', 't', 'a'});
        pushU32(kDataBytes);
        for (std::uint32_t i = 0; i < kWavFrames; ++i) {
            const double t = static_cast<double>(i) / 48000.0;
            const auto sample16 = static_cast<std::int16_t>(
                12000.0 * std::sin(2.0 * 3.14159265358979323846 * 880.0 * t));
            pushU16(static_cast<std::uint16_t>(sample16));
            pushU16(static_cast<std::uint16_t>(sample16));
        }

        const SoundHandle memWav = soundHub.cmdCreateSoundFromMemory({
            .encodedBytes = wavBytes,
            .formatHint = "wav",
        });
        assert(static_cast<bool>(memWav));
        assert(soundHub.soundInfo(memWav).frameCount >= kWavFrames - 64U);

        const auto tmpWavPath = std::filesystem::temp_directory_path() / "stucanvas_sound_test.wav";
        {
            std::ofstream ofs(tmpWavPath, std::ios::binary);
            ofs.write(reinterpret_cast<const char*>(wavBytes.data()),
                      static_cast<std::streamsize>(wavBytes.size()));
        }
        const SoundHandle fileWav = soundHub.cmdCreateSound(tmpWavPath.string());
        assert(static_cast<bool>(fileWav));
        assert(soundHub.soundInfo(fileWav).frameCount >= kWavFrames - 64U);
        std::filesystem::remove(tmpWavPath);
    }

    std::cout << "backend tests passed\n";
}
