module;

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <numbers>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

module stucanvas.shadow;

namespace stucanvas::shadow {

namespace {

using namespace stucanvas::svgx;

SvgXPath makeCirclePath(double cx, double cy, double r, SvgXColor fill) {
    constexpr double k = 0.5522847498307936;
    const double kr = r * k;
    SvgXPath p{};
    p.segments = {
        SvgXPathSegment{SvgXPathVerb::MoveTo, cx, cy - r},
        SvgXPathSegment{SvgXPathVerb::CubicTo, cx + kr, cy - r, cx + r, cy - kr, cx + r, cy},
        SvgXPathSegment{SvgXPathVerb::CubicTo, cx + r, cy + kr, cx + kr, cy + r, cx, cy + r},
        SvgXPathSegment{SvgXPathVerb::CubicTo, cx - kr, cy + r, cx - r, cy + kr, cx - r, cy},
        SvgXPathSegment{SvgXPathVerb::CubicTo, cx - r, cy - kr, cx - kr, cy - r, cx, cy - r},
        SvgXPathSegment{SvgXPathVerb::Close},
    };
    p.fill.present = true;
    p.fill.paint.kind = SvgXPaintKind::Color;
    p.fill.paint.color = fill;
    return p;
}

std::vector<SvgXPathSegment> makeArcSegments(double cx,
                                             double cy,
                                             double r,
                                             double startAngleRad,
                                             double sweepRad,
                                             int steps = 64) {
    std::vector<SvgXPathSegment> segs;
    if (std::abs(sweepRad) <= 1e-6 || r <= 0.0) return segs;
    const int n = std::max(8, static_cast<int>(std::ceil(std::abs(sweepRad) / (2.0 * std::numbers::pi) * static_cast<double>(steps))));
    segs.reserve(static_cast<std::size_t>(n) + 1U);
    for (int i = 0; i <= n; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(n);
        const double ang = startAngleRad + sweepRad * t;
        const double px = cx + r * std::cos(ang);
        const double py = cy + r * std::sin(ang);
        segs.push_back(SvgXPathSegment{i == 0 ? SvgXPathVerb::MoveTo : SvgXPathVerb::LineTo, px, py});
    }
    return segs;
}

} // namespace

// =========================================================================
// GlassCard — Frosted glassmorphism surface
// =========================================================================

Element GlassCard(std::vector<Element> children) {
    return Column(std::move(children))
        .padding(Length::px(24.0))
        .gap(Length::px(16.0))
        .background(LinearGradient(Color{255, 255, 255, 22}, Color{255, 255, 255, 8}, 135.0))
        .backdropBlur(Length::px(18.0))
        .border(Length::px(1.0), Color{255, 255, 255, 42})
        .radius(Length::px(20.0))
        .shadow({
            .offsetX = Length::px(0.0),
            .offsetY = Length::px(14.0),
            .blur = Length::px(32.0),
            .color = rgba(0, 0, 0, 0.42),
        });
}

// =========================================================================
// GradientText & NeonText — Artistic Vector Typography
// =========================================================================

Element GradientText(std::string_view content, LinearGradient gradient) {
    return Text(content)
        .fontSize(Length::px(36.0))
        .fontWeight(FontWeight::Bold)
        .textFill(Paint(std::move(gradient)));
}

Element NeonText(std::string_view content, Color glowColor) {
    return Text(content)
        .fontSize(Length::px(32.0))
        .fontWeight(FontWeight::Bold)
        .color(Color{255, 255, 255, 255})
        .textStroke(Length::px(1.2), Paint(glowColor))
        .textShadow({
            .offsetX = Length::px(0.0),
            .offsetY = Length::px(0.0),
            .blur = Length::px(18.0),
            .color = glowColor,
        });
}

// =========================================================================
// Callout — Editorial Notice Box
// =========================================================================

Element Callout(CalloutKind kind, std::string_view title, std::string_view body) {
    Color accent{"#3B82F6"};
    Color bg = rgba(59, 130, 246, 0.12);
    Color borderCol = rgba(59, 130, 246, 0.35);

    switch (kind) {
        case CalloutKind::Info:
            accent = Color{"#38BDF8"};
            bg = rgba(56, 189, 248, 0.12);
            borderCol = rgba(56, 189, 248, 0.35);
            break;
        case CalloutKind::Tip:
            accent = Color{"#4ADE80"};
            bg = rgba(74, 222, 128, 0.12);
            borderCol = rgba(74, 222, 128, 0.35);
            break;
        case CalloutKind::Warning:
            accent = Color{"#FACC15"};
            bg = rgba(250, 204, 21, 0.12);
            borderCol = rgba(250, 204, 21, 0.35);
            break;
        case CalloutKind::Danger:
            accent = Color{"#F87171"};
            bg = rgba(248, 113, 113, 0.12);
            borderCol = rgba(248, 113, 113, 0.35);
            break;
    }

    return Row(
        Box().width(Length::px(4.0)).background(accent).radius(Length::px(2.0)),
        Column(
            Text(title).fontSize(Length::px(15.0)).fontWeight(FontWeight::Bold).color(accent),
            Text(body).fontSize(Length::px(14.0)).lineHeight(1.5).color(Color{"#E4E4E7"})
        ).gap(Length::px(4.0)).grow(1.0)
    )
    .align(Align::Stretch)
    .gap(Length::px(14.0))
    .padding(Length::px(14.0), Length::px(16.0))
    .background(bg)
    .border(Length::px(1.0), borderCol)
    .radius(Length::px(12.0));
}

// =========================================================================
// Sparkline — Procedural SVGX Vector Curve + Area Gradient
// =========================================================================

Element Sparkline(const SparklineDesc& desc) {
    SparklineDesc cfg = desc;
    return Canvas([cfg = std::move(cfg)](const LayoutRect& box, SvgXGroup& out) {
        if (cfg.values.size() < 2 || box.widthPx <= 2.0 || box.heightPx <= 2.0) return;

        double minV = cfg.values.front();
        double maxV = cfg.values.front();
        for (double v : cfg.values) {
            if (std::isfinite(v)) {
                minV = std::min(minV, v);
                maxV = std::max(maxV, v);
            }
        }
        const double span = (maxV - minV) > 1e-9 ? (maxV - minV) : 1.0;
        const double padY = std::max(4.0, cfg.strokeWidthPx * 1.5);
        const double innerH = std::max(1.0, box.heightPx - padY * 2.0);
        const double n = static_cast<double>(cfg.values.size() - 1);

        std::vector<std::pair<double, double>> pts;
        pts.reserve(cfg.values.size());
        for (std::size_t i = 0; i < cfg.values.size(); ++i) {
            const double x = box.xPx + (static_cast<double>(i) / n) * box.widthPx;
            const double norm = (cfg.values[i] - minV) / span;
            const double y = box.bottomPx() - padY - norm * innerH;
            pts.emplace_back(x, y);
        }

        std::vector<SvgXPathSegment> curveSegs;
        curveSegs.push_back(SvgXPathSegment{SvgXPathVerb::MoveTo, pts[0].first, pts[0].second});
        if (cfg.smoothCurve && pts.size() >= 3) {
            for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
                const auto p0 = pts[i > 0 ? i - 1 : i];
                const auto p1 = pts[i];
                const auto p2 = pts[i + 1];
                const auto p3 = pts[i + 2 < pts.size() ? i + 2 : i + 1];
                const double c1x = p1.first + (p2.first - p0.first) / 6.0;
                const double c1y = p1.second + (p2.second - p0.second) / 6.0;
                const double c2x = p2.first - (p3.first - p1.first) / 6.0;
                const double c2y = p2.second - (p3.second - p1.second) / 6.0;
                curveSegs.push_back(SvgXPathSegment{SvgXPathVerb::CubicTo, c1x, c1y, c2x, c2y, p2.first, p2.second});
            }
        } else {
            for (std::size_t i = 1; i < pts.size(); ++i) {
                curveSegs.push_back(SvgXPathSegment{SvgXPathVerb::LineTo, pts[i].first, pts[i].second});
            }
        }

        if (cfg.fillArea) {
            SvgXPath area{};
            area.segments = curveSegs;
            area.segments.push_back(SvgXPathSegment{SvgXPathVerb::LineTo, pts.back().first, box.bottomPx()});
            area.segments.push_back(SvgXPathSegment{SvgXPathVerb::LineTo, pts.front().first, box.bottomPx()});
            area.segments.push_back(SvgXPathSegment{SvgXPathVerb::Close});
            area.fill.present = true;
            area.fill.paint.kind = SvgXPaintKind::LinearGradient;
            area.fill.paint.x1 = box.xPx;
            area.fill.paint.y1 = box.yPx;
            area.fill.paint.x2 = box.xPx;
            area.fill.paint.y2 = box.bottomPx();
            area.fill.paint.stops = {
                SvgXGradientStop{0.0, cfg.areaTopColor.toSvgX()},
                SvgXGradientStop{1.0, cfg.areaBottomColor.toSvgX()},
            };
            SvgXNode areaNode{};
            areaNode.payload = std::move(area);
            out.children.push_back(std::move(areaNode));
        }

        SvgXPath line{};
        line.segments = std::move(curveSegs);
        line.stroke.present = true;
        line.stroke.width = std::max(0.5, cfg.strokeWidthPx);
        line.stroke.lineCap = SvgXLineCap::Round;
        line.stroke.lineJoin = SvgXLineJoin::Round;
        line.stroke.paint.kind = SvgXPaintKind::Color;
        line.stroke.paint.color = cfg.strokeColor.toSvgX();
        SvgXNode lineNode{};
        lineNode.payload = std::move(line);
        out.children.push_back(std::move(lineNode));

        if (cfg.highlightLastPoint) {
            SvgXNode dotNode{};
            dotNode.payload = makeCirclePath(pts.back().first, pts.back().second, cfg.strokeWidthPx * 1.6, cfg.strokeColor.toSvgX());
            dotNode.skia.dropShadow = SvgXDropShadow{
                .enabled = true,
                .shadowOnly = false,
                .dx = 0.0,
                .dy = 0.0,
                .sigmaX = 4.0,
                .sigmaY = 4.0,
                .color = cfg.strokeColor.toSvgX(),
            };
            out.children.push_back(std::move(dotNode));
        }
    })
    .width(Length::pct(100.0))
    .height(Length::px(64.0));
}

// =========================================================================
// BarChart — Clean Vector Bar Chart
// =========================================================================

Element BarChart(const BarChartDesc& desc) {
    double maxVal = desc.maxValue;
    if (maxVal <= 0.0) {
        for (const auto& it : desc.items) {
            if (std::isfinite(it.value)) {
                maxVal = std::max(maxVal, it.value);
            }
        }
    }
    if (maxVal <= 0.0) maxVal = 1.0;

    std::vector<Element> cols;
    cols.reserve(desc.items.size());
    for (const auto& it : desc.items) {
        const double frac = std::clamp((std::isfinite(it.value) ? it.value : 0.0) / maxVal, 0.0, 1.0);
        const Color col = it.color.value_or(desc.defaultBarColor);
        const std::string valStr = (std::abs(it.value - std::round(it.value)) < 0.05)
                                       ? std::format("{:.0f}", it.value)
                                       : std::format("{:.1f}", it.value);
        cols.push_back(
            Column(
                Text(valStr).fontSize(Length::px(12.0)).fontWeight(FontWeight::SemiBold).color(desc.valueColor).alignSelf(Align::Center),
                Box(
                    Box()
                        .width(Length::pct(100.0))
                        .height(Length::pct(std::max(4.0, frac * 100.0)))
                        .background(LinearGradient(col, col.withAlpha(0.65), 180.0))
                        .radius(Length::px(desc.barRadiusPx), Length::px(desc.barRadiusPx), Length::px(2.0), Length::px(2.0))
                )
                .width(Length::pct(100.0))
                .grow(1.0)
                .justify(Justify::End),
                Text(it.label).fontSize(Length::px(12.0)).color(desc.labelColor).alignSelf(Align::Center)
            )
            .gap(Length::px(6.0))
            .basis(Length::px(0.0))
            .grow(1.0)
        );
    }

    return Row(std::move(cols))
        .align(Align::Stretch)
        .gap(Length::px(12.0))
        .basis(Length::px(0.0))
        .grow(1.0)
        .height(Length::px(180.0));
}

// =========================================================================
// RingGauge — Circular Arc Vector Gauge with Center Label
// =========================================================================

Element RingGauge(const RingGaugeDesc& desc) {
    RingGaugeDesc cfg = desc;
    const double dia = std::max(24.0, cfg.diameterPx);

    auto arcCanvas = Canvas([cfg](const LayoutRect& box, SvgXGroup& out) {
        const double cx = box.centerXPx();
        const double cy = box.centerYPx();
        const double r = std::max(2.0, std::min(box.widthPx, box.heightPx) * 0.5 - cfg.thicknessPx * 0.5 - 2.0);
        constexpr double startRad = -std::numbers::pi * 0.5;
        constexpr double fullRad = std::numbers::pi * 2.0;

        // Track ring
        SvgXPath track{};
        track.segments = makeArcSegments(cx, cy, r, 0.0, fullRad, 72);
        track.segments.push_back(SvgXPathSegment{SvgXPathVerb::Close});
        track.stroke.present = true;
        track.stroke.width = cfg.thicknessPx;
        track.stroke.paint.kind = SvgXPaintKind::Color;
        track.stroke.paint.color = cfg.trackColor.toSvgX();
        SvgXNode trackNode{};
        trackNode.payload = std::move(track);
        out.children.push_back(std::move(trackNode));

        // Active arc
        const double v = std::clamp(std::isfinite(cfg.value01) ? cfg.value01 : 0.0, 0.0, 1.0);
        if (v > 0.001) {
            SvgXPath arc{};
            arc.segments = makeArcSegments(cx, cy, r, startRad, fullRad * v, 72);
            arc.stroke.present = true;
            arc.stroke.width = cfg.thicknessPx;
            arc.stroke.lineCap = SvgXLineCap::Round;
            arc.stroke.paint.kind = SvgXPaintKind::LinearGradient;
            arc.stroke.paint.x1 = box.xPx;
            arc.stroke.paint.y1 = box.yPx;
            arc.stroke.paint.x2 = box.rightPx();
            arc.stroke.paint.y2 = box.bottomPx();
            arc.stroke.paint.stops = {
                SvgXGradientStop{0.0, cfg.arcStartColor.toSvgX()},
                SvgXGradientStop{1.0, cfg.arcEndColor.toSvgX()},
            };
            SvgXNode arcNode{};
            if (cfg.glowArc) {
                arcNode.skia.dropShadow = SvgXDropShadow{
                    .enabled = true,
                    .shadowOnly = false,
                    .dx = 0.0,
                    .dy = 0.0,
                    .sigmaX = 4.5,
                    .sigmaY = 4.5,
                    .color = cfg.arcEndColor.withAlpha(0.55).toSvgX(),
                };
            }
            arcNode.payload = std::move(arc);
            out.children.push_back(std::move(arcNode));
        }
    }).fill();

    std::vector<Element> labels;
    if (!desc.centerText.empty()) {
        labels.push_back(Text(desc.centerText).fontSize(Length::px(dia * 0.20)).fontWeight(FontWeight::Bold).color(Color{"#FFFFFF"}));
    }
    if (!desc.subText.empty()) {
        labels.push_back(Text(desc.subText).fontSize(Length::px(dia * 0.085)).color(Color{"#A1A1AA"}));
    }

    if (labels.empty()) {
        return Stack(std::move(arcCanvas)).size(Length::px(dia)).shrink(0.0);
    }
    return Stack(
        std::move(arcCanvas),
        Column(std::move(labels)).align(Align::Center).gap(Length::px(2.0)).alignSelf(Align::Center)
    ).size(Length::px(dia)).shrink(0.0);
}

// =========================================================================
// StatCard — Metric KPI Card with Optional Sparkline
// =========================================================================

Element StatCard(const StatCardDesc& desc) {
    std::vector<Element> body;
    body.push_back(
        Row(
            Text(desc.label).fontSize(Length::px(13.0)).fontWeight(FontWeight::Medium).color(Color{"#A1A1AA"}),
            Spacer(),
            desc.delta.empty()
                ? Box()
                : Badge(desc.delta).background(desc.deltaColor.withAlpha(0.16)).color(desc.deltaColor)
        )
    );
    body.push_back(
        Text(desc.value).fontSize(Length::px(30.0)).fontWeight(FontWeight::Bold).color(Color{"#FFFFFF"})
    );
    if (desc.sparklineValues.size() >= 2) {
        body.push_back(
            Sparkline({
                .values = desc.sparklineValues,
                .strokeColor = desc.accentColor,
                .strokeWidthPx = 2.2,
                .fillArea = true,
                .areaTopColor = desc.accentColor.withAlpha(0.32),
                .areaBottomColor = desc.accentColor.withAlpha(0.0),
                .highlightLastPoint = true,
                .smoothCurve = true,
            }).height(Length::px(48.0))
        );
    }
    return GlassCard(std::move(body)).gap(Length::px(10.0)).padding(Length::px(20.0));
}

// =========================================================================
// RadialGlow, DotGrid, Tag, Avatar — Ambient & Decorative Primitives
// =========================================================================

Element RadialGlow(Color color, Length diameter) {
    return Box()
        .size(std::move(diameter))
        .background(RadialGradient({
            GradientStop{0.0, color},
            GradientStop{0.55, color.withAlpha(static_cast<double>(color.a) / 255.0 * 0.35)},
            GradientStop{1.0, color.withAlpha(0.0)},
        }));
}

Element DotGrid(const DotGridDesc& desc) {
    DotGridDesc cfg = desc;
    return Canvas([cfg](const LayoutRect& box, SvgXGroup& out) {
        const double step = std::max(6.0, cfg.spacingPx);
        const double r = std::max(0.5, cfg.dotRadiusPx);
        SvgXPath dots{};
        dots.fill.present = true;
        dots.fill.paint.kind = SvgXPaintKind::Color;
        dots.fill.paint.color = cfg.color.toSvgX();

        constexpr double k = 0.5522847498307936;
        const double kr = r * k;
        for (double y = box.yPx + step * 0.5; y < box.bottomPx(); y += step) {
            for (double x = box.xPx + step * 0.5; x < box.rightPx(); x += step) {
                dots.segments.push_back(SvgXPathSegment{SvgXPathVerb::MoveTo, x, y - r});
                dots.segments.push_back(SvgXPathSegment{SvgXPathVerb::CubicTo, x + kr, y - r, x + r, y - kr, x + r, y});
                dots.segments.push_back(SvgXPathSegment{SvgXPathVerb::CubicTo, x + r, y + kr, x + kr, y + r, x, y + r});
                dots.segments.push_back(SvgXPathSegment{SvgXPathVerb::CubicTo, x - kr, y + r, x - r, y + kr, x - r, y});
                dots.segments.push_back(SvgXPathSegment{SvgXPathVerb::CubicTo, x - r, y - kr, x - kr, y - r, x, y - r});
                dots.segments.push_back(SvgXPathSegment{SvgXPathVerb::Close});
            }
        }
        if (!dots.segments.empty()) {
            SvgXNode n{};
            n.payload = std::move(dots);
            out.children.push_back(std::move(n));
        }
    }).fill();
}

Element Tag(std::string_view label, Color accentColor) {
    return Badge(label)
        .background(accentColor.withAlpha(0.16))
        .color(accentColor)
        .border(Length::px(1.0), accentColor.withAlpha(0.35));
}

Element Avatar(std::string_view initials, Color bg, Length diameter) {
    return Box(
        Text(initials)
            .fontSize(Length::px(15.0))
            .fontWeight(FontWeight::Bold)
            .color(Color{"#FFFFFF"})
    )
    .size(diameter)
    .radius(Length::px(999.0))
    .background(LinearGradient(bg, bg.withAlpha(0.75), 135.0))
    .align(Align::Center)
    .justify(Justify::Center);
}

} // namespace stucanvas::shadow
