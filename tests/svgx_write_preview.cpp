#include <imgui.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

import stucanvas;

namespace {

using namespace stucanvas::svgx;
using stucanvas::geometry::SvgXWriteAnimationConfig;
using stucanvas::geometry::SvgXWriteEasing;
using stucanvas::geometry::SvgXWriteOrder;
using namespace stucanvas::graphics;

SvgXDocument buildConicEmblemDoc(double w, double h) {
    SvgXDocument doc{};
    doc.width = w;
    doc.height = h;
    doc.root.payload = SvgXGroup{};

    const double cx = w * 0.5;
    const double cy = h * 0.34;
    const double sqrt2_2 = 0.7071067811865476;

    auto addConicCircle = [&](double r, SvgXColor fillCol, SvgXColor strokeCol, double sw) {
        SvgXNode n{};
        SvgXPath p{};
        p.segments = {
            {SvgXPathVerb::MoveTo, cx + r, cy},
            {SvgXPathVerb::ConicTo, cx + r, cy + r, cx, cy + r, 0.0, 0.0, sqrt2_2},
            {SvgXPathVerb::ConicTo, cx - r, cy + r, cx - r, cy, 0.0, 0.0, sqrt2_2},
            {SvgXPathVerb::ConicTo, cx - r, cy - r, cx, cy - r, 0.0, 0.0, sqrt2_2},
            {SvgXPathVerb::ConicTo, cx + r, cy - r, cx + r, cy, 0.0, 0.0, sqrt2_2},
            {SvgXPathVerb::Close},
        };
        p.fill.present = true;
        p.fill.paint.kind = SvgXPaintKind::Color;
        p.fill.paint.color = fillCol;
        p.fill.opacity = 0.35;
        p.stroke.present = true;
        p.stroke.width = sw;
        p.stroke.lineCap = SvgXLineCap::Round;
        p.stroke.lineJoin = SvgXLineJoin::Round;
        p.stroke.paint.kind = SvgXPaintKind::Color;
        p.stroke.paint.color = strokeCol;
        n.payload = std::move(p);
        doc.root.asGroup().children.push_back(std::move(n));
    };

    addConicCircle(130.0, {30, 140, 255, 255}, {90, 225, 255, 255}, 3.5);
    addConicCircle(92.0, {180, 75, 255, 255}, {235, 130, 255, 255}, 3.0);

    // 6-petal rational ConicTo star
    {
        SvgXNode star{};
        SvgXPath p{};
        constexpr int kPetals = 6;
        constexpr double kPi = 3.14159265358979323846;
        for (int i = 0; i < kPetals; ++i) {
            const double a0 = (2.0 * kPi * i) / kPetals;
            const double a1 = (2.0 * kPi * (i + 1)) / kPetals;
            const double am = 0.5 * (a0 + a1);
            const double rIn = 42.0;
            const double rCtrl = 148.0;
            const double x0 = cx + rIn * std::cos(a0);
            const double y0 = cy + rIn * std::sin(a0);
            const double xc = cx + rCtrl * std::cos(am);
            const double yc = cy + rCtrl * std::sin(am);
            const double x1 = cx + rIn * std::cos(a1);
            const double y1 = cy + rIn * std::sin(a1);
            if (i == 0) {
                p.segments.push_back({SvgXPathVerb::MoveTo, x0, y0});
            }
            p.segments.push_back({SvgXPathVerb::ConicTo, xc, yc, x1, y1, 0.0, 0.0, 1.35});
        }
        p.segments.push_back({SvgXPathVerb::Close});
        p.fill.present = true;
        p.fill.paint.kind = SvgXPaintKind::LinearGradient;
        p.fill.paint.x1 = cx - 120.0;
        p.fill.paint.y1 = cy - 120.0;
        p.fill.paint.x2 = cx + 120.0;
        p.fill.paint.y2 = cy + 120.0;
        p.fill.paint.stops = {
            {0.0, {70, 235, 255, 220}},
            {0.5, {255, 195, 70, 220}},
            {1.0, {255, 95, 210, 220}},
        };
        p.stroke.present = true;
        p.stroke.width = 2.8;
        p.stroke.paint.kind = SvgXPaintKind::Color;
        p.stroke.paint.color = {255, 230, 140, 255};
        star.payload = std::move(p);
        doc.root.asGroup().children.push_back(std::move(star));
    }

    return doc;
}

SvgXDocument buildTypstFormulaDoc(double w, double h) {
    const std::string typstSrc = R"(
#set page(width: auto, height: auto, margin: 14pt, fill: none)
#set text(fill: rgb("#eaf6ff"), size: 22pt)
$
  nabla times bold(E) = - frac(partial bold(B), partial t), quad
  e^(i pi) + 1 = 0, quad
  integral_(-infinity)^(infinity) e^(-x^2) dif x = sqrt(pi)
$
)";
    SvgXDocument typstDoc = createSVGXFromTypstString({
        .typstUtf8 = typstSrc,
        .targetCanvasRect = {.maxX = w * 0.78, .maxY = h * 0.25},
    });

    SvgXDocument doc = buildConicEmblemDoc(w, h);
    if (typstDoc.width > 1.0 && typstDoc.height > 1.0) {
        const double targetW = w * 0.78;
        const double scale = targetW / typstDoc.width;
        const double tx = (w - typstDoc.width * scale) * 0.5;
        const double ty = h * 0.64;
        stucanvas::geometry::GeoArtDag placement;
        const auto source = placement.createSvgX(std::move(typstDoc));
        const auto placed = placement.createSvgXTransform({
            .svgxNodeId = source,
            .transform = {.sx = scale, .sy = scale, .tx = tx, .ty = ty},
            .replaceExisting = true,
        });
        placement.evaluate();
        typstDoc = placement.svgx(placed);
        doc.root.asGroup().children.push_back(std::move(typstDoc.root));
    }
    return doc;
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

    GraphicsHub hub(GraphicsHubConfig{.enableWindowPresentation = true});
    std::uint32_t winW = 1600;
    std::uint32_t winH = 900;
    auto win = hub.createPresentWindow(PresentWindowConfig{
        .title = "SVGX Write Animation + ConicTo (Skia + Vulkan)",
        .width = winW,
        .height = winH,
        .resizable = true,
        .presentMode = WindowPresentMode::VSync,
    });

    const SvgXDocument formulaScene = buildTypstFormulaDoc(static_cast<double>(winW), static_cast<double>(winH));
    const SvgXDocument conicScene = buildConicEmblemDoc(static_cast<double>(winW), static_cast<double>(winH));

    SvgXDocument darkBgDoc{};
    darkBgDoc.width = static_cast<double>(winW);
    darkBgDoc.height = static_cast<double>(winH);
    darkBgDoc.root.payload = SvgXGroup{};
    {
        SvgXNode bgRect{};
        SvgXPath p{};
        const double w = darkBgDoc.width;
        const double h = darkBgDoc.height;
        p.segments = {
            {SvgXPathVerb::MoveTo, 0.0, 0.0},
            {SvgXPathVerb::LineTo, w, 0.0},
            {SvgXPathVerb::LineTo, w, h},
            {SvgXPathVerb::LineTo, 0.0, h},
            {SvgXPathVerb::Close},
        };
        p.fill.present = true;
        p.fill.paint.kind = SvgXPaintKind::Color;
        p.fill.paint.color = {8, 12, 26, 255};
        bgRect.payload = std::move(p);
        darkBgDoc.root.asGroup().children.push_back(std::move(bgRect));
    }

    int sceneIdx = 0; // 0 = Typst + ConicTo, 1 = ConicTo Only
    bool playing = true;
    bool pingPong = false;
    float durationSec = 5.0f;
    float progress = smokePreview ? 0.56f : 0.0f;
    float direction = 1.0f;

    SvgXWriteAnimationConfig cfg{};
    cfg.strokeRatio = 0.65;
    cfg.fillStartRatio = 0.65;
    cfg.order = SvgXWriteOrder::Staggered;
    cfg.lagRatio = 0.22;
    cfg.strokeEasing = SvgXWriteEasing::EaseInOutCubic;
    cfg.fillEasing = SvgXWriteEasing::SmoothStep;
    cfg.synthesizeStrokeIfMissing = true;
    cfg.inheritFillColorForSynthesizedStroke = true;
    cfg.synthesizedStrokeWidth = 1.9;
    cfg.fadeOutSynthesizedStrokeAfterFill = true;
    cfg.enableStrokeGlow = true;
    cfg.strokeGlowSigma = 3.0;
    cfg.strokeGlowColor = {90, 230, 255, 210};

    int orderIdx = static_cast<int>(cfg.order);
    int strokeEaseIdx = static_cast<int>(cfg.strokeEasing);
    int fillEaseIdx = static_cast<int>(cfg.fillEasing);
    float strokeRatioF = static_cast<float>(cfg.strokeRatio);
    float fillStartF = static_cast<float>(cfg.fillStartRatio);
    float lagRatioF = static_cast<float>(cfg.lagRatio);
    float synthWidthF = static_cast<float>(cfg.synthesizedStrokeWidth);
    float glowSigmaF = static_cast<float>(cfg.strokeGlowSigma);

    auto prevTick = std::chrono::steady_clock::now();
    int smokeTicks = 0;

    stucanvas::geometry::GeoArtDag dag;
    const std::uint32_t bgNode = dag.createSvgX(darkBgDoc);
    const std::uint32_t formulaSrcNode = dag.createSvgX(formulaScene);
    const std::uint32_t conicSrcNode = dag.createSvgX(conicScene);
    const std::uint32_t writeFormulaNode = dag.createSvgXWrite({
        .svgxNodeId = formulaSrcNode,
        .progress = static_cast<double>(progress),
        .config = cfg,
    });
    const std::uint32_t writeConicNode = dag.createSvgXWrite({
        .svgxNodeId = conicSrcNode,
        .progress = static_cast<double>(progress),
        .config = cfg,
    });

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

        if (!smokePreview && playing && dt > 0.0 && dt < 0.25) {
            const float step = static_cast<float>(dt) / std::max(0.2f, durationSec);
            progress += direction * step;
            if (pingPong) {
                if (progress >= 1.0f) { progress = 1.0f; direction = -1.0f; }
                if (progress <= 0.0f) { progress = 0.0f; direction = 1.0f; }
            } else {
                if (progress > 1.15f) progress = 0.0f;
            }
        }

        cfg.order = static_cast<SvgXWriteOrder>(orderIdx);
        cfg.strokeEasing = static_cast<SvgXWriteEasing>(strokeEaseIdx);
        cfg.fillEasing = static_cast<SvgXWriteEasing>(fillEaseIdx);
        cfg.strokeRatio = static_cast<double>(strokeRatioF);
        cfg.fillStartRatio = static_cast<double>(fillStartF);
        cfg.lagRatio = static_cast<double>(lagRatioF);
        cfg.synthesizedStrokeWidth = static_cast<double>(synthWidthF);
        cfg.strokeGlowSigma = static_cast<double>(glowSigmaF);

        const std::uint32_t activeWriteNode = (sceneIdx == 0) ? writeFormulaNode : writeConicNode;
        dag.modifySvgXWrite({
            .nodeId = activeWriteNode,
            .progress = static_cast<double>(std::clamp(progress, 0.0f, 1.0f)),
            .config = cfg,
        });

        const GpuImageHandle composite = hub.cmdDraw(DrawRequest{
            .width = winW,
            .height = winH,
            .dag = &dag,
            .items = {{.nodeId = bgNode}, {.nodeId = activeWriteNode}},
        });
        const GpuImageHandle ui = hub.cmdDraw(DrawRequest{.width = winW, .height = winH, .imguiWindow = win, .imguiCallback = [&]() {
            ImGui::SetNextWindowPos(ImVec2(24.0f, 24.0f), ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowSize(ImVec2(360.0f, 470.0f), ImGuiCond_FirstUseEver);
            ImGui::SetNextWindowBgAlpha(0.85f);
            if (ImGui::Begin("SVGX Write Animation Factory")) {
                const char* scenes[] = {"Typst Formula + ConicTo Emblem", "ConicTo Emblem Only"};
                ImGui::Combo("Scene", &sceneIdx, scenes, 2);
                ImGui::Separator();

                if (ImGui::Button(playing ? "Pause" : "Play")) playing = !playing;
                ImGui::SameLine();
                if (ImGui::Button("Restart")) { progress = 0.0f; direction = 1.0f; }
                ImGui::SameLine();
                ImGui::Checkbox("PingPong", &pingPong);
                ImGui::SliderFloat("Progress", &progress, 0.0f, 1.0f, "%.3f");
                ImGui::SliderFloat("Duration", &durationSec, 1.0f, 12.0f, "%.1f s");

                ImGui::Separator();
                const char* orders[] = {"Sequential", "Staggered", "Simultaneous"};
                ImGui::Combo("Write Order", &orderIdx, orders, 3);
                ImGui::SliderFloat("Lag Ratio", &lagRatioF, 0.0f, 1.0f, "%.2f");
                ImGui::SliderFloat("Stroke Ratio", &strokeRatioF, 0.1f, 1.0f, "%.2f");
                ImGui::SliderFloat("Fill Start", &fillStartF, 0.0f, 0.98f, "%.2f");
                const char* easings[] = {"Linear", "SmoothStep", "EaseInOutCubic", "EaseOutCubic", "EaseInOutQuad"};
                ImGui::Combo("Stroke Easing", &strokeEaseIdx, easings, 5);
                ImGui::Combo("Fill Easing", &fillEaseIdx, easings, 5);

                ImGui::Separator();
                ImGui::Checkbox("Synthesize Stroke", &cfg.synthesizeStrokeIfMissing);
                ImGui::Checkbox("Inherit Fill Color", &cfg.inheritFillColorForSynthesizedStroke);
                ImGui::Checkbox("Fade Out Synth Stroke", &cfg.fadeOutSynthesizedStrokeAfterFill);
                ImGui::SliderFloat("Synth Stroke Width", &synthWidthF, 0.5f, 6.0f, "%.1f px");
                ImGui::Checkbox("Stroke Glow", &cfg.enableStrokeGlow);
                ImGui::SliderFloat("Glow Sigma", &glowSigmaF, 0.5f, 10.0f, "%.1f");
                ImGui::Checkbox("Reverse (Unwrite)", &cfg.reverse);
            }
            ImGui::End();
        }});

        BlendLayer uiLayer{};
        uiLayer.image = ui;
        const GpuImageHandle finalImg = hub.cmdBlendImages(composite, {uiLayer});
        if (smokePreview && smokeTicks == 1) {
            hub.exportPng(finalImg, "export/svgx_write_smoke.png");
        }
        hub.cmdPresentImage(win, finalImg);
        hub.submitAndReclaim();

        if (smokePreview && ++smokeTicks >= 2) {
            break;
        }
    }
    return 0;
}
