module;

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <limits>
#include <numbers>
#include <numeric>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

module stucanvas.shadow;

namespace stucanvas::shadow {

namespace {

using namespace stucanvas::svgx;

constexpr double kKappa = 0.5522847498307936;

Color lerpColor(Color a, Color b, double t) noexcept {
    const double u = std::clamp(t, 0.0, 1.0);
    auto mix = [u](std::uint8_t c0, std::uint8_t c1) -> std::uint8_t {
        return static_cast<std::uint8_t>(std::lround(static_cast<double>(c0) + (static_cast<double>(c1) - static_cast<double>(c0)) * u));
    };
    return Color{mix(a.r, b.r), mix(a.g, b.g), mix(a.b, b.b), mix(a.a, b.a)};
}

Color samplePalette(const std::array<Color, 6>& pal, double t01) noexcept {
    const double u = std::clamp(std::isfinite(t01) ? t01 : 0.0, 0.0, 1.0) * 5.0;
    const std::size_t i = std::min<std::size_t>(4U, static_cast<std::size_t>(std::floor(u)));
    return lerpColor(pal[i], pal[i + 1], u - static_cast<double>(i));
}

double relativeLuminance(Color c) noexcept {
    return (0.2126 * static_cast<double>(c.r) +
            0.7152 * static_cast<double>(c.g) +
            0.0722 * static_cast<double>(c.b)) / 255.0;
}

std::string formatCompactNum(double v) {
    if (!std::isfinite(v)) return "0";
    const double av = std::abs(v);
    if (av >= 1000.0 || (av > 0.0 && av < 0.01)) {
        return std::format("{:.1e}", v);
    }
    if (std::abs(v - std::round(v)) < 0.02) {
        return std::format("{:.0f}", v);
    }
    if (av >= 10.0) {
        return std::format("{:.1f}", v);
    }
    return std::format("{:.2f}", v);
}

SvgXNode makeLineNode(double x0, double y0, double x1, double y1, Color color, double widthPx,
                      std::vector<double> dash = {}) {
    SvgXPath p{};
    p.segments = {
        SvgXPathSegment{SvgXPathVerb::MoveTo, x0, y0},
        SvgXPathSegment{SvgXPathVerb::LineTo, x1, y1},
    };
    p.stroke.present = true;
    p.stroke.width = widthPx;
    p.stroke.lineCap = SvgXLineCap::Round;
    p.stroke.paint.kind = SvgXPaintKind::Color;
    p.stroke.paint.color = color.toSvgX();
    p.stroke.dasharray = std::move(dash);
    SvgXNode n{};
    n.payload = std::move(p);
    return n;
}

SvgXNode makeCircleNode(double cx, double cy, double r, Color fill, Color stroke = Color{0, 0, 0, 0}, double strokeW = 0.0) {
    const double kr = r * kKappa;
    SvgXPath p{};
    p.segments = {
        SvgXPathSegment{SvgXPathVerb::MoveTo, cx, cy - r},
        SvgXPathSegment{SvgXPathVerb::CubicTo, cx + kr, cy - r, cx + r, cy - kr, cx + r, cy},
        SvgXPathSegment{SvgXPathVerb::CubicTo, cx + r, cy + kr, cx + kr, cy + r, cx, cy + r},
        SvgXPathSegment{SvgXPathVerb::CubicTo, cx - kr, cy + r, cx - r, cy + kr, cx - r, cy},
        SvgXPathSegment{SvgXPathVerb::CubicTo, cx - r, cy - kr, cx - kr, cy - r, cx, cy - r},
        SvgXPathSegment{SvgXPathVerb::Close},
    };
    if (fill.a > 0) {
        p.fill.present = true;
        p.fill.paint.kind = SvgXPaintKind::Color;
        p.fill.paint.color = fill.toSvgX();
    }
    if (stroke.a > 0 && strokeW > 0.0) {
        p.stroke.present = true;
        p.stroke.width = strokeW;
        p.stroke.paint.kind = SvgXPaintKind::Color;
        p.stroke.paint.color = stroke.toSvgX();
    }
    SvgXNode n{};
    n.payload = std::move(p);
    return n;
}

SvgXNode makeRoundedBoxNode(double x, double y, double w, double h, double r,
                            Color fill, Color stroke = Color{0, 0, 0, 0}, double strokeW = 0.0) {
    r = std::min({std::max(0.0, r), w * 0.5, h * 0.5});
    const double x1 = x + w;
    const double y1 = y + h;
    SvgXPath p{};
    if (r <= 0.1) {
        p.segments = {
            SvgXPathSegment{SvgXPathVerb::MoveTo, x, y},
            SvgXPathSegment{SvgXPathVerb::LineTo, x1, y},
            SvgXPathSegment{SvgXPathVerb::LineTo, x1, y1},
            SvgXPathSegment{SvgXPathVerb::LineTo, x, y1},
            SvgXPathSegment{SvgXPathVerb::Close},
        };
    } else {
        const double kr = r * (1.0 - kKappa);
        p.segments = {
            SvgXPathSegment{SvgXPathVerb::MoveTo, x + r, y},
            SvgXPathSegment{SvgXPathVerb::LineTo, x1 - r, y},
            SvgXPathSegment{SvgXPathVerb::CubicTo, x1 - kr, y, x1, y + kr, x1, y + r},
            SvgXPathSegment{SvgXPathVerb::LineTo, x1, y1 - r},
            SvgXPathSegment{SvgXPathVerb::CubicTo, x1, y1 - kr, x1 - kr, y1, x1 - r, y1},
            SvgXPathSegment{SvgXPathVerb::LineTo, x + r, y1},
            SvgXPathSegment{SvgXPathVerb::CubicTo, x + kr, y1, x, y1 - kr, x, y1 - r},
            SvgXPathSegment{SvgXPathVerb::LineTo, x, y + r},
            SvgXPathSegment{SvgXPathVerb::CubicTo, x, y + kr, x + kr, y, x + r, y},
            SvgXPathSegment{SvgXPathVerb::Close},
        };
    }
    if (fill.a > 0) {
        p.fill.present = true;
        p.fill.paint.kind = SvgXPaintKind::Color;
        p.fill.paint.color = fill.toSvgX();
    }
    if (stroke.a > 0 && strokeW > 0.0) {
        p.stroke.present = true;
        p.stroke.width = strokeW;
        p.stroke.paint.kind = SvgXPaintKind::Color;
        p.stroke.paint.color = stroke.toSvgX();
    }
    SvgXNode n{};
    n.payload = std::move(p);
    return n;
}

std::vector<SvgXPathSegment> buildSmoothPath(const std::vector<std::pair<double, double>>& pts, bool smooth) {
    std::vector<SvgXPathSegment> segs;
    if (pts.empty()) return segs;
    segs.push_back(SvgXPathSegment{SvgXPathVerb::MoveTo, pts[0].first, pts[0].second});
    if (smooth && pts.size() >= 3) {
        for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
            const auto p0 = pts[i > 0 ? i - 1 : i];
            const auto p1 = pts[i];
            const auto p2 = pts[i + 1];
            const auto p3 = pts[i + 2 < pts.size() ? i + 2 : i + 1];
            const double c1x = p1.first + (p2.first - p0.first) / 6.0;
            const double c1y = p1.second + (p2.second - p0.second) / 6.0;
            const double c2x = p2.first - (p3.first - p1.first) / 6.0;
            const double c2y = p2.second - (p3.second - p1.second) / 6.0;
            segs.push_back(SvgXPathSegment{SvgXPathVerb::CubicTo, c1x, c1y, c2x, c2y, p2.first, p2.second});
        }
    } else {
        for (std::size_t i = 1; i < pts.size(); ++i) {
            segs.push_back(SvgXPathSegment{SvgXPathVerb::LineTo, pts[i].first, pts[i].second});
        }
    }
    return segs;
}

Element makeLegendRow(const std::vector<std::pair<std::string, Color>>& entries) {
    std::vector<Element> items;
    items.reserve(entries.size());
    for (const auto& [name, col] : entries) {
        if (name.empty()) continue;
        items.push_back(
            Row(
                Box().size(Length::px(8.0)).radius(Length::px(4.0)).background(col),
                Text(name).fontSize(Length::px(12.0)).color(Color{"#D4D4D8"})
            ).gap(Length::px(6.0))
        );
    }
    return Row(std::move(items)).gap(Length::px(14.0)).wrap(true);
}

Element makeChartHeader(std::string_view title, const std::vector<std::pair<std::string, Color>>& legendEntries, bool showLegend) {
    std::vector<Element> elems;
    if (!title.empty()) {
        elems.push_back(Text(title).fontSize(Length::px(15.0)).fontWeight(FontWeight::Bold).color(Color{"#FFFFFF"}));
    }
    if (showLegend && !legendEntries.empty()) {
        if (!elems.empty()) elems.push_back(Spacer());
        elems.push_back(makeLegendRow(legendEntries));
    }
    return Row(std::move(elems)).align(Align::Center);
}

void drawPlotGrid(const LayoutRect& box, SvgXGroup& out, int xTicks, int yTicks) {
    const Color gridCol = rgba(255, 255, 255, 0.08);
    const Color axisCol = rgba(255, 255, 255, 0.22);
    for (int i = 0; i <= yTicks; ++i) {
        const double y = box.yPx + (static_cast<double>(i) / static_cast<double>(yTicks)) * box.heightPx;
        out.children.push_back(makeLineNode(box.xPx, y, box.rightPx(), y, i == yTicks ? axisCol : gridCol, i == yTicks ? 1.2 : 1.0));
    }
    for (int i = 0; i <= xTicks; ++i) {
        const double x = box.xPx + (static_cast<double>(i) / static_cast<double>(xTicks)) * box.widthPx;
        out.children.push_back(makeLineNode(x, box.yPx, x, box.bottomPx(), i == 0 ? axisCol : gridCol, i == 0 ? 1.2 : 1.0));
    }
}

double quantileSorted(const std::vector<double>& sorted, double p) noexcept {
    if (sorted.empty()) return 0.0;
    if (sorted.size() == 1) return sorted[0];
    const double idx = std::clamp(p, 0.0, 1.0) * static_cast<double>(sorted.size() - 1);
    const std::size_t lo = static_cast<std::size_t>(std::floor(idx));
    const std::size_t hi = std::min(sorted.size() - 1, lo + 1);
    const double frac = idx - static_cast<double>(lo);
    return sorted[lo] * (1.0 - frac) + sorted[hi] * frac;
}

} // namespace

// =========================================================================
// Scientific Perceptually-Uniform Colormaps
// =========================================================================

Color sampleColorMap(ColorMapKind kind, double t01) noexcept {
    static constexpr std::array<Color, 6> kViridis = {
        Color{68, 1, 84, 255},
        Color{59, 82, 139, 255},
        Color{33, 145, 140, 255},
        Color{94, 201, 98, 255},
        Color{181, 222, 43, 255},
        Color{253, 231, 37, 255},
    };
    static constexpr std::array<Color, 6> kPlasma = {
        Color{13, 8, 135, 255},
        Color{106, 0, 168, 255},
        Color{177, 42, 144, 255},
        Color{225, 100, 98, 255},
        Color{252, 166, 54, 255},
        Color{240, 249, 33, 255},
    };
    static constexpr std::array<Color, 6> kInferno = {
        Color{0, 0, 4, 255},
        Color{66, 10, 104, 255},
        Color{147, 38, 103, 255},
        Color{221, 81, 58, 255},
        Color{252, 165, 10, 255},
        Color{252, 255, 164, 255},
    };
    static constexpr std::array<Color, 6> kCoolWarm = {
        Color{59, 76, 192, 255},
        Color{112, 146, 243, 255},
        Color{192, 212, 245, 255},
        Color{242, 203, 183, 255},
        Color{231, 116, 91, 255},
        Color{180, 4, 38, 255},
    };
    static constexpr std::array<Color, 6> kTurbo = {
        Color{48, 18, 59, 255},
        Color{62, 118, 236, 255},
        Color{27, 208, 213, 255},
        Color{162, 252, 60, 255},
        Color{251, 155, 45, 255},
        Color{122, 4, 3, 255},
    };

    switch (kind) {
        case ColorMapKind::Viridis: return samplePalette(kViridis, t01);
        case ColorMapKind::Plasma: return samplePalette(kPlasma, t01);
        case ColorMapKind::Inferno: return samplePalette(kInferno, t01);
        case ColorMapKind::CoolWarm: return samplePalette(kCoolWarm, t01);
        case ColorMapKind::Turbo: return samplePalette(kTurbo, t01);
    }
    return samplePalette(kViridis, t01);
}

// =========================================================================
// 1. LinePlot — Multi-Series Scientific Curve Plot
// =========================================================================

Element LinePlot(const LinePlotDesc& desc) {
    double minX = std::numeric_limits<double>::infinity();
    double maxX = -std::numeric_limits<double>::infinity();
    double minY = std::numeric_limits<double>::infinity();
    double maxY = -std::numeric_limits<double>::infinity();

    std::vector<std::pair<std::string, Color>> legend;
    for (const auto& s : desc.series) {
        if (!s.name.empty()) legend.emplace_back(s.name, s.color);
        for (std::size_t i = 0; i < s.ys.size(); ++i) {
            const double x = (i < s.xs.size()) ? s.xs[i] : static_cast<double>(i);
            const double y = s.ys[i];
            if (std::isfinite(x) && std::isfinite(y)) {
                minX = std::min(minX, x);
                maxX = std::max(maxX, x);
                minY = std::min(minY, y);
                maxY = std::max(maxY, y);
            }
        }
    }
    if (!std::isfinite(minX) || !std::isfinite(minY)) {
        minX = 0.0; maxX = 1.0; minY = 0.0; maxY = 1.0;
    }
    if (desc.yMin.has_value()) minY = *desc.yMin;
    if (desc.yMax.has_value()) maxY = *desc.yMax;
    if (maxX - minX < 1e-9) maxX = minX + 1.0;
    if (maxY - minY < 1e-9) {
        minY -= 0.5;
        maxY += 0.5;
    } else if (!desc.yMin.has_value() && !desc.yMax.has_value()) {
        const double pad = (maxY - minY) * 0.08;
        minY -= pad;
        maxY += pad;
    }

    LinePlotDesc cfg = desc;
    auto plotCanvas = Canvas([cfg, minX, maxX, minY, maxY](const LayoutRect& box, SvgXGroup& out) {
        if (box.widthPx <= 4.0 || box.heightPx <= 4.0) return;
        if (cfg.showGrid) {
            drawPlotGrid(box, out, 5, 4);
        }
        const double spanX = maxX - minX;
        const double spanY = maxY - minY;

        for (const auto& s : cfg.series) {
            if (s.ys.size() < 2) continue;
            std::vector<std::pair<double, double>> pts;
            pts.reserve(s.ys.size());
            for (std::size_t i = 0; i < s.ys.size(); ++i) {
                const double x = (i < s.xs.size()) ? s.xs[i] : static_cast<double>(i);
                const double y = s.ys[i];
                if (!std::isfinite(x) || !std::isfinite(y)) continue;
                const double px = box.xPx + ((x - minX) / spanX) * box.widthPx;
                const double py = box.bottomPx() - ((y - minY) / spanY) * box.heightPx;
                pts.emplace_back(px, py);
            }
            if (pts.size() < 2) continue;

            auto curveSegs = buildSmoothPath(pts, s.smooth);
            if (s.fillArea) {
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
                    SvgXGradientStop{0.0, s.color.withAlpha(0.28).toSvgX()},
                    SvgXGradientStop{1.0, s.color.withAlpha(0.0).toSvgX()},
                };
                SvgXNode areaNode{};
                areaNode.payload = std::move(area);
                out.children.push_back(std::move(areaNode));
            }

            SvgXPath line{};
            line.segments = std::move(curveSegs);
            line.stroke.present = true;
            line.stroke.width = std::max(0.8, s.strokeWidthPx);
            line.stroke.lineCap = SvgXLineCap::Round;
            line.stroke.lineJoin = SvgXLineJoin::Round;
            line.stroke.paint.kind = SvgXPaintKind::Color;
            line.stroke.paint.color = s.color.toSvgX();
            if (s.dashed) {
                line.stroke.dasharray = {6.0, 5.0};
            }
            SvgXNode lineNode{};
            lineNode.payload = std::move(line);
            out.children.push_back(std::move(lineNode));

            if (s.showMarkers) {
                for (const auto& [px, py] : pts) {
                    out.children.push_back(makeCircleNode(px, py, 3.6, Color{"#09090B"}, s.color, 2.0));
                }
            }
        }
    })
    .basis(Length::px(0.0))
    .grow(1.0)
    .height(Length::px(std::max(80.0, desc.heightPx)));

    // Y-axis tick column
    auto yAxis = Column(
        Text(formatCompactNum(maxY)).fontSize(Length::px(11.0)).color(Color{"#71717A"}),
        Spacer(),
        Text(formatCompactNum((minY + maxY) * 0.5)).fontSize(Length::px(11.0)).color(Color{"#71717A"}),
        Spacer(),
        Text(formatCompactNum(minY)).fontSize(Length::px(11.0)).color(Color{"#71717A"})
    )
    .align(Align::End)
    .minWidth(Length::px(38.0))
    .shrink(0.0)
    .height(Length::px(std::max(80.0, desc.heightPx)));

    // X-axis tick row
    auto xAxis = Row(
        Box().width(Length::px(44.0)),
        Text(formatCompactNum(minX)).fontSize(Length::px(11.0)).color(Color{"#71717A"}),
        Spacer(),
        Text(desc.xLabel.empty() ? formatCompactNum((minX + maxX) * 0.5) : desc.xLabel).fontSize(Length::px(11.0)).color(Color{"#A1A1AA"}),
        Spacer(),
        Text(formatCompactNum(maxX)).fontSize(Length::px(11.0)).color(Color{"#71717A"})
    );

    std::vector<Element> body;
    if (!desc.title.empty() || (desc.showLegend && !legend.empty())) {
        body.push_back(makeChartHeader(desc.title, legend, desc.showLegend));
    }
    body.push_back(Row(std::move(yAxis), std::move(plotCanvas)).align(Align::Stretch).gap(Length::px(8.0)));
    body.push_back(std::move(xAxis));
    return Column(std::move(body)).gap(Length::px(8.0));
}

// =========================================================================
// 2. ScatterPlot — Scientific 2D Scatter / Bubble Plot + Trend Line
// =========================================================================

Element ScatterPlot(const ScatterPlotDesc& desc) {
    double minX = std::numeric_limits<double>::infinity();
    double maxX = -std::numeric_limits<double>::infinity();
    double minY = std::numeric_limits<double>::infinity();
    double maxY = -std::numeric_limits<double>::infinity();

    std::vector<std::pair<std::string, Color>> legend;
    for (const auto& s : desc.series) {
        if (!s.name.empty()) legend.emplace_back(s.name, s.color);
        const std::size_t n = std::min(s.xs.size(), s.ys.size());
        for (std::size_t i = 0; i < n; ++i) {
            if (std::isfinite(s.xs[i]) && std::isfinite(s.ys[i])) {
                minX = std::min(minX, s.xs[i]);
                maxX = std::max(maxX, s.xs[i]);
                minY = std::min(minY, s.ys[i]);
                maxY = std::max(maxY, s.ys[i]);
            }
        }
    }
    if (!std::isfinite(minX)) {
        minX = 0.0; maxX = 1.0; minY = 0.0; maxY = 1.0;
    }
    const double padX = (maxX - minX > 1e-9) ? (maxX - minX) * 0.08 : 0.5;
    const double padY = (maxY - minY > 1e-9) ? (maxY - minY) * 0.08 : 0.5;
    minX -= padX; maxX += padX;
    minY -= padY; maxY += padY;

    ScatterPlotDesc cfg = desc;
    auto plotCanvas = Canvas([cfg, minX, maxX, minY, maxY](const LayoutRect& box, SvgXGroup& out) {
        if (box.widthPx <= 4.0 || box.heightPx <= 4.0) return;
        if (cfg.showGrid) drawPlotGrid(box, out, 5, 4);

        const double spanX = maxX - minX;
        const double spanY = maxY - minY;
        auto toPx = [&](double x, double y) -> std::pair<double, double> {
            return {
                box.xPx + ((x - minX) / spanX) * box.widthPx,
                box.bottomPx() - ((y - minY) / spanY) * box.heightPx,
            };
        };

        for (const auto& s : cfg.series) {
            const std::size_t n = std::min(s.xs.size(), s.ys.size());
            if (n == 0) continue;

            if (s.showTrendLine && n >= 2) {
                double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
                double count = 0.0;
                for (std::size_t i = 0; i < n; ++i) {
                    if (!std::isfinite(s.xs[i]) || !std::isfinite(s.ys[i])) continue;
                    sx += s.xs[i];
                    sy += s.ys[i];
                    sxx += s.xs[i] * s.xs[i];
                    sxy += s.xs[i] * s.ys[i];
                    count += 1.0;
                }
                const double denom = count * sxx - sx * sx;
                if (count >= 2.0 && std::abs(denom) > 1e-12) {
                    const double slope = (count * sxy - sx * sy) / denom;
                    const double intercept = (sy - slope * sx) / count;
                    const double x0 = minX + (maxX - minX) * 0.04;
                    const double x1 = maxX - (maxX - minX) * 0.04;
                    const double y0 = std::clamp(slope * x0 + intercept, minY, maxY);
                    const double y1 = std::clamp(slope * x1 + intercept, minY, maxY);
                    const auto [p0x, p0y] = toPx(x0, y0);
                    const auto [p1x, p1y] = toPx(x1, y1);
                    out.children.push_back(makeLineNode(p0x, p0y, p1x, p1y, s.color.withAlpha(0.75), 1.8, {5.0, 4.0}));
                }
            }

            for (std::size_t i = 0; i < n; ++i) {
                if (!std::isfinite(s.xs[i]) || !std::isfinite(s.ys[i])) continue;
                const auto [px, py] = toPx(s.xs[i], s.ys[i]);
                const double r = (i < s.radiiPx.size() && s.radiiPx[i] > 0.0) ? s.radiiPx[i] : s.defaultRadiusPx;
                out.children.push_back(makeCircleNode(px, py, r, s.color.withAlpha(0.38), s.color, 1.5));
            }
        }
    })
    .grow(1.0)
    .height(Length::px(std::max(80.0, desc.heightPx)));

    auto yAxis = Column(
        Text(formatCompactNum(maxY)).fontSize(Length::px(11.0)).color(Color{"#71717A"}),
        Spacer(),
        Text(formatCompactNum((minY + maxY) * 0.5)).fontSize(Length::px(11.0)).color(Color{"#71717A"}),
        Spacer(),
        Text(formatCompactNum(minY)).fontSize(Length::px(11.0)).color(Color{"#71717A"})
    ).align(Align::End).minWidth(Length::px(38.0)).height(Length::px(std::max(80.0, desc.heightPx)));

    auto xAxis = Row(
        Box().width(Length::px(44.0)),
        Text(formatCompactNum(minX)).fontSize(Length::px(11.0)).color(Color{"#71717A"}),
        Spacer(),
        Text(desc.xLabel.empty() ? formatCompactNum((minX + maxX) * 0.5) : desc.xLabel).fontSize(Length::px(11.0)).color(Color{"#A1A1AA"}),
        Spacer(),
        Text(formatCompactNum(maxX)).fontSize(Length::px(11.0)).color(Color{"#71717A"})
    );

    std::vector<Element> body;
    if (!desc.title.empty() || (desc.showLegend && !legend.empty())) {
        body.push_back(makeChartHeader(desc.title, legend, desc.showLegend));
    }
    body.push_back(Row(std::move(yAxis), std::move(plotCanvas)).align(Align::Stretch).gap(Length::px(8.0)));
    body.push_back(std::move(xAxis));
    return Column(std::move(body)).gap(Length::px(8.0));
}

// =========================================================================
// 3. Heatmap — 2D Scalar Matrix + Scientific Colormap + Colorbar
// =========================================================================

Element Heatmap(const HeatmapDesc& desc) {
    const std::size_t nRows = desc.values.size();
    std::size_t nCols = 0;
    double minV = std::numeric_limits<double>::infinity();
    double maxV = -std::numeric_limits<double>::infinity();
    for (const auto& row : desc.values) {
        nCols = std::max(nCols, row.size());
        for (double v : row) {
            if (std::isfinite(v)) {
                minV = std::min(minV, v);
                maxV = std::max(maxV, v);
            }
        }
    }
    if (nRows == 0 || nCols == 0) {
        return Box().height(Length::px(desc.heightPx));
    }
    if (!std::isfinite(minV) || maxV - minV < 1e-9) {
        minV = 0.0;
        maxV = 1.0;
    }

    const bool hasRowLabels = !desc.rowLabels.empty();
    const bool hasColLabels = !desc.colLabels.empty();

    std::vector<Element> gridRows;
    if (hasColLabels) {
        std::vector<Element> headerCells;
        if (hasRowLabels) headerCells.push_back(Box().width(Length::px(54.0)));
        for (std::size_t c = 0; c < nCols; ++c) {
            const std::string lbl = (c < desc.colLabels.size()) ? desc.colLabels[c] : "";
            headerCells.push_back(
                Box(Text(lbl).fontSize(Length::px(11.0)).fontWeight(FontWeight::SemiBold).color(Color{"#A1A1AA"}))
                    .align(Align::Center).justify(Justify::Center).basis(Length::px(0.0)).grow(1.0)
            );
        }
        gridRows.push_back(Row(std::move(headerCells)).gap(Length::px(desc.cellGapPx)));
    }

    for (std::size_t r = 0; r < nRows; ++r) {
        std::vector<Element> cells;
        if (hasRowLabels) {
            const std::string rLbl = (r < desc.rowLabels.size()) ? desc.rowLabels[r] : "";
            cells.push_back(
                Box(Text(rLbl).fontSize(Length::px(11.0)).fontWeight(FontWeight::SemiBold).color(Color{"#A1A1AA"}))
                    .width(Length::px(54.0)).align(Align::End).justify(Justify::Center).padding(Length::px(0.0), Length::px(6.0))
            );
        }
        for (std::size_t c = 0; c < nCols; ++c) {
            const double val = (c < desc.values[r].size()) ? desc.values[r][c] : minV;
            const double norm = (val - minV) / (maxV - minV);
            const Color bg = sampleColorMap(desc.colorMap, norm);
            const Color fg = (relativeLuminance(bg) > 0.52) ? Color{"#09090B"} : Color{"#FAFAFA"};
            Element cell = desc.showValues
                               ? Box(Text(formatCompactNum(val)).fontSize(Length::px(11.0)).fontWeight(FontWeight::SemiBold).color(fg))
                               : Box();
            cells.push_back(
                std::move(cell)
                    .basis(Length::px(0.0))
                    .grow(1.0)
                    .background(bg)
                    .radius(Length::px(desc.cellRadiusPx))
                    .align(Align::Center)
                    .justify(Justify::Center)
            );
        }
        gridRows.push_back(Row(std::move(cells)).align(Align::Stretch).gap(Length::px(desc.cellGapPx)).grow(1.0));
    }

    auto matrixCol = Column(std::move(gridRows))
        .gap(Length::px(desc.cellGapPx))
        .basis(Length::px(0.0))
        .grow(1.0)
        .height(Length::px(std::max(100.0, desc.heightPx)));

    Element mainRow = std::move(matrixCol);
    if (desc.showColorBar) {
        LinearGradient barGrad{180.0, {
            GradientStop{0.0, sampleColorMap(desc.colorMap, 1.0)},
            GradientStop{0.25, sampleColorMap(desc.colorMap, 0.75)},
            GradientStop{0.5, sampleColorMap(desc.colorMap, 0.5)},
            GradientStop{0.75, sampleColorMap(desc.colorMap, 0.25)},
            GradientStop{1.0, sampleColorMap(desc.colorMap, 0.0)},
        }};
        auto colorBar = Row(
            Box().width(Length::px(12.0)).height(Length::pct(100.0)).background(barGrad).radius(Length::px(6.0)),
            Column(
                Text(formatCompactNum(maxV)).fontSize(Length::px(10.0)).color(Color{"#A1A1AA"}),
                Spacer(),
                Text(formatCompactNum((minV + maxV) * 0.5)).fontSize(Length::px(10.0)).color(Color{"#A1A1AA"}),
                Spacer(),
                Text(formatCompactNum(minV)).fontSize(Length::px(10.0)).color(Color{"#A1A1AA"})
            ).height(Length::pct(100.0))
        ).gap(Length::px(6.0)).height(Length::px(std::max(100.0, desc.heightPx))).shrink(0.0);

        mainRow = Row(std::move(mainRow), std::move(colorBar)).align(Align::Stretch).gap(Length::px(12.0));
    }

    if (desc.title.empty()) return mainRow;
    return Column(
        Text(desc.title).fontSize(Length::px(15.0)).fontWeight(FontWeight::Bold).color(Color{"#FFFFFF"}),
        std::move(mainRow)
    ).gap(Length::px(10.0));
}

// =========================================================================
// 4. GraphView — Graph Theory Network Visualizer (Force-Directed / Circular)
// =========================================================================

Element GraphView(const GraphViewDesc& desc) {
    const std::size_t n = desc.nodes.size();
    if (n == 0) {
        return Box().height(Length::px(desc.heightPx));
    }

    std::unordered_map<std::string, std::size_t> idToIdx;
    idToIdx.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
        idToIdx.emplace(desc.nodes[i].id, i);
    }

    // Compute normalized [0, 1] node positions
    std::vector<double> px(n, 0.5);
    std::vector<double> py(n, 0.5);

    auto initCircular = [&]() {
        for (std::size_t i = 0; i < n; ++i) {
            const double ang = -std::numbers::pi * 0.5 + (2.0 * std::numbers::pi * static_cast<double>(i)) / static_cast<double>(n);
            px[i] = 0.5 + 0.36 * std::cos(ang);
            py[i] = 0.5 + 0.36 * std::sin(ang);
        }
    };

    if (desc.layout == GraphLayoutKind::Manual) {
        initCircular();
        for (std::size_t i = 0; i < n; ++i) {
            if (desc.nodes[i].xNorm.has_value()) px[i] = std::clamp(*desc.nodes[i].xNorm, 0.06, 0.94);
            if (desc.nodes[i].yNorm.has_value()) py[i] = std::clamp(*desc.nodes[i].yNorm, 0.08, 0.92);
        }
    } else if (desc.layout == GraphLayoutKind::Circular) {
        initCircular();
    } else {
        // Deterministic Fruchterman-Reingold force-directed layout
        std::uint64_t rng = desc.seed ? static_cast<std::uint64_t>(desc.seed) : 42ULL;
        auto nextRand = [&]() -> double {
            rng = rng * 6364136223846793005ULL + 1442695040888963407ULL;
            return static_cast<double>((rng >> 33) & 0x7FFFFFFFULL) / static_cast<double>(0x7FFFFFFFULL);
        };
        initCircular();
        for (std::size_t i = 0; i < n; ++i) {
            px[i] += (nextRand() - 0.5) * 0.08;
            py[i] += (nextRand() - 0.5) * 0.08;
        }

        const double k = std::sqrt(1.0 / static_cast<double>(n)) * 0.65;
        std::vector<double> dx(n, 0.0), dy(n, 0.0);
        constexpr int kIters = 140;
        for (int iter = 0; iter < kIters; ++iter) {
            std::fill(dx.begin(), dx.end(), 0.0);
            std::fill(dy.begin(), dy.end(), 0.0);

            // Repulsive forces
            for (std::size_t i = 0; i < n; ++i) {
                for (std::size_t j = i + 1; j < n; ++j) {
                    const double vx = px[i] - px[j];
                    const double vy = py[i] - py[j];
                    const double dist = std::max(0.015, std::hypot(vx, vy));
                    const double force = (k * k) / dist;
                    const double fx = (vx / dist) * force;
                    const double fy = (vy / dist) * force;
                    dx[i] += fx; dy[i] += fy;
                    dx[j] -= fx; dy[j] -= fy;
                }
            }

            // Attractive edge forces
            for (const auto& e : desc.edges) {
                auto itA = idToIdx.find(e.from);
                auto itB = idToIdx.find(e.to);
                if (itA == idToIdx.end() || itB == idToIdx.end() || itA->second == itB->second) continue;
                const std::size_t u = itA->second;
                const std::size_t v = itB->second;
                const double vx = px[u] - px[v];
                const double vy = py[u] - py[v];
                const double dist = std::max(0.015, std::hypot(vx, vy));
                const double force = (dist * dist) / k;
                const double fx = (vx / dist) * force;
                const double fy = (vy / dist) * force;
                dx[u] -= fx; dy[u] -= fy;
                dx[v] += fx; dy[v] += fy;
            }

            // Gentle center gravity
            for (std::size_t i = 0; i < n; ++i) {
                dx[i] += (0.5 - px[i]) * 0.08;
                dy[i] += (0.5 - py[i]) * 0.08;
            }

            const double temp = 0.14 * (1.0 - static_cast<double>(iter) / static_cast<double>(kIters));
            for (std::size_t i = 0; i < n; ++i) {
                const double d = std::hypot(dx[i], dy[i]);
                if (d > 1e-9) {
                    const double step = std::min(d, temp);
                    px[i] += (dx[i] / d) * step;
                    py[i] += (dy[i] / d) * step;
                }
            }
        }

        // Normalize into [0.12, 0.88] x [0.15, 0.85]
        double minX = px[0], maxX = px[0], minY = py[0], maxY = py[0];
        for (std::size_t i = 1; i < n; ++i) {
            minX = std::min(minX, px[i]); maxX = std::max(maxX, px[i]);
            minY = std::min(minY, py[i]); maxY = std::max(maxY, py[i]);
        }
        const double sx = (maxX - minX > 1e-6) ? (0.76 / (maxX - minX)) : 0.0;
        const double sy = (maxY - minY > 1e-6) ? (0.70 / (maxY - minY)) : 0.0;
        for (std::size_t i = 0; i < n; ++i) {
            px[i] = (sx > 0.0) ? (0.12 + (px[i] - minX) * sx) : 0.5;
            py[i] = (sy > 0.0) ? (0.15 + (py[i] - minY) * sy) : 0.5;
        }
    }

    GraphViewDesc cfg = desc;
    auto graphCanvas = Canvas([cfg, px, py, idToIdx](const LayoutRect& box, SvgXGroup& out) {
        if (box.widthPx <= 8.0 || box.heightPx <= 8.0) return;

        auto nodePos = [&](std::size_t idx) -> std::pair<double, double> {
            return {box.xPx + px[idx] * box.widthPx, box.yPx + py[idx] * box.heightPx};
        };

        // 1. Edges + Arrowheads
        for (const auto& e : cfg.edges) {
            auto itA = idToIdx.find(e.from);
            auto itB = idToIdx.find(e.to);
            if (itA == idToIdx.end() || itB == idToIdx.end()) continue;
            const std::size_t u = itA->second;
            const std::size_t v = itB->second;
            if (u == v) continue;

            const auto [x0, y0] = nodePos(u);
            const auto [x1, y1] = nodePos(v);
            const double r0 = cfg.nodes[u].radiusPx;
            const double r1 = cfg.nodes[v].radiusPx;
            const double vx = x1 - x0;
            const double vy = y1 - y0;
            const double dist = std::hypot(vx, vy);
            if (dist <= r0 + r1 + 4.0) continue;

            const double ux = vx / dist;
            const double uy = vy / dist;
            const double nx = -uy;
            const double ny = ux;

            const double sx = x0 + ux * (r0 + 2.0);
            const double sy = y0 + uy * (r0 + 2.0);
            const double ex = x1 - ux * (r1 + (e.directed ? 5.0 : 2.0));
            const double ey = y1 - uy * (r1 + (e.directed ? 5.0 : 2.0));

            const double curveOffset = e.curved ? std::min(42.0, dist * 0.22) : 0.0;
            const double cx = (sx + ex) * 0.5 + nx * curveOffset;
            const double cy = (sy + ey) * 0.5 + ny * curveOffset;

            SvgXPath edgePath{};
            if (e.curved) {
                edgePath.segments = {
                    SvgXPathSegment{SvgXPathVerb::MoveTo, sx, sy},
                    SvgXPathSegment{SvgXPathVerb::QuadTo, cx, cy, ex, ey},
                };
            } else {
                edgePath.segments = {
                    SvgXPathSegment{SvgXPathVerb::MoveTo, sx, sy},
                    SvgXPathSegment{SvgXPathVerb::LineTo, ex, ey},
                };
            }
            edgePath.stroke.present = true;
            edgePath.stroke.width = e.highlighted ? std::max(2.8, e.strokeWidthPx + 1.0) : e.strokeWidthPx;
            edgePath.stroke.lineCap = SvgXLineCap::Round;
            edgePath.stroke.paint.kind = SvgXPaintKind::Color;
            edgePath.stroke.paint.color = e.color.toSvgX();
            if (e.dashed) edgePath.stroke.dasharray = {6.0, 4.0};

            SvgXNode edgeNode{};
            if (e.highlighted) {
                edgeNode.skia.dropShadow = SvgXDropShadow{
                    .enabled = true,
                    .shadowOnly = false,
                    .dx = 0.0,
                    .dy = 0.0,
                    .sigmaX = 4.0,
                    .sigmaY = 4.0,
                    .color = e.color.withAlpha(0.7).toSvgX(),
                };
            }
            edgeNode.payload = std::move(edgePath);
            out.children.push_back(std::move(edgeNode));

            if (e.directed) {
                const double tx = e.curved ? (ex - cx) : vx;
                const double ty = e.curved ? (ey - cy) : vy;
                const double td = std::max(1e-6, std::hypot(tx, ty));
                const double ax = tx / td;
                const double ay = ty / td;
                const double pxA = -ay;
                const double pyA = ax;
                const double headLen = 9.0;
                const double headHalfW = 4.5;

                SvgXPath arrow{};
                arrow.segments = {
                    SvgXPathSegment{SvgXPathVerb::MoveTo, ex, ey},
                    SvgXPathSegment{SvgXPathVerb::LineTo, ex - ax * headLen + pxA * headHalfW, ey - ay * headLen + pyA * headHalfW},
                    SvgXPathSegment{SvgXPathVerb::LineTo, ex - ax * headLen - pxA * headHalfW, ey - ay * headLen - pyA * headHalfW},
                    SvgXPathSegment{SvgXPathVerb::Close},
                };
                arrow.fill.present = true;
                arrow.fill.paint.kind = SvgXPaintKind::Color;
                arrow.fill.paint.color = e.color.toSvgX();
                SvgXNode arrowNode{};
                arrowNode.payload = std::move(arrow);
                out.children.push_back(std::move(arrowNode));
            }
        }

        // 2. Nodes (specular radial fill + crisp border + optional highlight halo)
        for (std::size_t i = 0; i < cfg.nodes.size(); ++i) {
            const auto& nd = cfg.nodes[i];
            const auto [nxPos, nyPos] = nodePos(i);
            const double r = std::max(8.0, nd.radiusPx);

            if (nd.highlighted) {
                out.children.push_back(makeCircleNode(nxPos, nyPos, r + 6.0, nd.color.withAlpha(0.22)));
            }

            auto circleNode = makeCircleNode(nxPos, nyPos, r, nd.color.withAlpha(0.26), nd.color, nd.highlighted ? 2.6 : 1.8);
            if (nd.highlighted) {
                circleNode.skia.dropShadow = SvgXDropShadow{
                    .enabled = true,
                    .shadowOnly = false,
                    .dx = 0.0,
                    .dy = 0.0,
                    .sigmaX = 6.0,
                    .sigmaY = 6.0,
                    .color = nd.color.withAlpha(0.65).toSvgX(),
                };
            }
            out.children.push_back(std::move(circleNode));
        }
    }).fill();

    // Overlay crisp vectorized labels for nodes & edge weights
    std::vector<Element> layers;
    layers.push_back(std::move(graphCanvas));

    for (const auto& e : desc.edges) {
        if (e.label.empty()) continue;
        auto itA = idToIdx.find(e.from);
        auto itB = idToIdx.find(e.to);
        if (itA == idToIdx.end() || itB == idToIdx.end()) continue;
        const std::size_t u = itA->second;
        const std::size_t v = itB->second;
        double mx = (px[u] + px[v]) * 0.5;
        double my = (py[u] + py[v]) * 0.5;
        if (e.curved) {
            const double vx = px[v] - px[u];
            const double vy = py[v] - py[u];
            const double d = std::max(1e-6, std::hypot(vx, vy));
            mx += (-vy / d) * 0.06;
            my += (vx / d) * 0.06;
        }
        layers.push_back(
            Box(
                Text(e.label).fontSize(Length::px(11.0)).fontWeight(FontWeight::SemiBold).color(e.highlighted ? e.color : Color{"#CBD5E1"})
            )
            .position(PositionMode::Absolute)
            .left(Length::pct(mx * 100.0) - Length::px(14.0))
            .top(Length::pct(my * 100.0) - Length::px(10.0))
            .padding(Length::px(2.0), Length::px(6.0))
            .background(Color{15, 23, 42, 220})
            .radius(Length::px(6.0))
            .border(Length::px(1.0), rgba(255, 255, 255, 0.12))
        );
    }

    for (std::size_t i = 0; i < n; ++i) {
        const auto& nd = desc.nodes[i];
        const std::string text = nd.label.empty() ? nd.id : nd.label;
        const double r = std::max(8.0, nd.radiusPx);
        layers.push_back(
            Box(
                Text(text).fontSize(Length::px(std::clamp(r * 0.62, 10.0, 15.0))).fontWeight(FontWeight::Bold).color(Color{"#FFFFFF"})
            )
            .position(PositionMode::Absolute)
            .left(Length::pct(px[i] * 100.0) - Length::px(r))
            .top(Length::pct(py[i] * 100.0) - Length::px(r))
            .size(Length::px(r * 2.0))
            .align(Align::Center)
            .justify(Justify::Center)
        );
    }

    auto stage = Stack(std::move(layers))
        .width(Length::pct(100.0))
        .height(Length::px(std::max(140.0, desc.heightPx)));

    if (desc.title.empty()) return stage;
    return Column(
        Text(desc.title).fontSize(Length::px(15.0)).fontWeight(FontWeight::Bold).color(Color{"#FFFFFF"}),
        std::move(stage)
    ).gap(Length::px(8.0));
}

// =========================================================================
// 5. Histogram — Auto-Binned Distribution + Gaussian Density Overlay
// =========================================================================

Element Histogram(const HistogramDesc& desc) {
    std::vector<double> vals;
    vals.reserve(desc.samples.size());
    for (double v : desc.samples) {
        if (std::isfinite(v)) vals.push_back(v);
    }
    if (vals.empty()) {
        return Box().height(Length::px(desc.heightPx));
    }

    const auto [minIt, maxIt] = std::minmax_element(vals.begin(), vals.end());
    double minV = *minIt;
    double maxV = *maxIt;
    if (maxV - minV < 1e-9) {
        minV -= 0.5;
        maxV += 0.5;
    }

    const double mean = std::accumulate(vals.begin(), vals.end(), 0.0) / static_cast<double>(vals.size());
    double varSum = 0.0;
    for (double v : vals) varSum += (v - mean) * (v - mean);
    const double stddev = std::sqrt(varSum / static_cast<double>(vals.size()));

    const std::size_t bins = std::clamp<std::size_t>(desc.binCount, 3U, 48U);
    std::vector<std::uint32_t> counts(bins, 0U);
    const double binW = (maxV - minV) / static_cast<double>(bins);
    std::uint32_t maxCount = 1U;
    for (double v : vals) {
        std::size_t b = static_cast<std::size_t>(std::floor((v - minV) / binW));
        if (b >= bins) b = bins - 1;
        counts[b]++;
        maxCount = std::max(maxCount, counts[b]);
    }

    HistogramDesc cfg = desc;
    auto histCanvas = Canvas([cfg, counts, maxCount, minV, maxV, mean, stddev, binW, sampleCount = vals.size()](const LayoutRect& box, SvgXGroup& out) {
        if (box.widthPx <= 4.0 || box.heightPx <= 4.0) return;
        drawPlotGrid(box, out, 4, 4);

        const std::size_t nb = counts.size();
        const double slotW = box.widthPx / static_cast<double>(nb);
        const double gap = std::min(4.0, slotW * 0.16);
        const double topPad = box.heightPx * 0.08;
        const double usableH = box.heightPx - topPad;

        for (std::size_t i = 0; i < nb; ++i) {
            const double frac = static_cast<double>(counts[i]) / static_cast<double>(maxCount);
            const double bh = frac * usableH;
            if (bh <= 0.5) continue;
            const double bx = box.xPx + static_cast<double>(i) * slotW + gap * 0.5;
            const double bw = std::max(1.0, slotW - gap);
            const double by = box.bottomPx() - bh;

            auto barNode = makeRoundedBoxNode(bx, by, bw, bh, std::min(4.0, bw * 0.25), cfg.barColor.withAlpha(0.75));
            auto& p = barNode.asPath();
            p.fill.paint.kind = SvgXPaintKind::LinearGradient;
            p.fill.paint.x1 = bx;
            p.fill.paint.y1 = by;
            p.fill.paint.x2 = bx;
            p.fill.paint.y2 = box.bottomPx();
            p.fill.paint.stops = {
                SvgXGradientStop{0.0, cfg.barColor.toSvgX()},
                SvgXGradientStop{1.0, cfg.barColor.withAlpha(0.28).toSvgX()},
            };
            out.children.push_back(std::move(barNode));
        }

        if (cfg.showDensityCurve && stddev > 1e-6) {
            constexpr int kSamples = 48;
            std::vector<std::pair<double, double>> pts;
            pts.reserve(kSamples + 1);
            const double invNorm = 1.0 / (stddev * std::sqrt(2.0 * std::numbers::pi));
            for (int i = 0; i <= kSamples; ++i) {
                const double t = static_cast<double>(i) / static_cast<double>(kSamples);
                const double xVal = minV + t * (maxV - minV);
                const double z = (xVal - mean) / stddev;
                const double pdf = invNorm * std::exp(-0.5 * z * z);
                const double expectedCount = pdf * binW * static_cast<double>(sampleCount);
                const double px = box.xPx + t * box.widthPx;
                const double py = box.bottomPx() - std::min(1.05, expectedCount / static_cast<double>(maxCount)) * usableH;
                pts.emplace_back(px, py);
            }
            SvgXPath curve{};
            curve.segments = buildSmoothPath(pts, true);
            curve.stroke.present = true;
            curve.stroke.width = 2.4;
            curve.stroke.lineCap = SvgXLineCap::Round;
            curve.stroke.paint.kind = SvgXPaintKind::Color;
            curve.stroke.paint.color = cfg.curveColor.toSvgX();
            SvgXNode curveNode{};
            curveNode.skia.dropShadow = SvgXDropShadow{
                .enabled = true,
                .shadowOnly = false,
                .dx = 0.0,
                .dy = 0.0,
                .sigmaX = 3.5,
                .sigmaY = 3.5,
                .color = cfg.curveColor.withAlpha(0.5).toSvgX(),
            };
            curveNode.payload = std::move(curve);
            out.children.push_back(std::move(curveNode));
        }
    })
    .width(Length::pct(100.0))
    .height(Length::px(std::max(80.0, desc.heightPx)));

    std::vector<Element> body;
    if (!desc.title.empty() || desc.showSummary) {
        std::vector<Element> hdr;
        if (!desc.title.empty()) {
            hdr.push_back(Text(desc.title).fontSize(Length::px(15.0)).fontWeight(FontWeight::Bold).color(Color{"#FFFFFF"}));
        }
        if (desc.showSummary) {
            if (!hdr.empty()) hdr.push_back(Spacer());
            hdr.push_back(
                Badge(std::format("n={}  μ={}  σ={}", vals.size(), formatCompactNum(mean), formatCompactNum(stddev)))
                    .background(rgba(255, 255, 255, 0.08))
                    .color(Color{"#E4E4E7"})
            );
        }
        body.push_back(Row(std::move(hdr)).align(Align::Center));
    }
    body.push_back(std::move(histCanvas));
    body.push_back(
        Row(
            Text(formatCompactNum(minV)).fontSize(Length::px(11.0)).color(Color{"#71717A"}),
            Spacer(),
            Text(formatCompactNum((minV + maxV) * 0.5)).fontSize(Length::px(11.0)).color(Color{"#71717A"}),
            Spacer(),
            Text(formatCompactNum(maxV)).fontSize(Length::px(11.0)).color(Color{"#71717A"})
        )
    );
    return Column(std::move(body)).gap(Length::px(8.0));
}

// =========================================================================
// 6. BoxPlot — Statistical 5-Number Summary + Mean + Outliers
// =========================================================================

Element BoxPlot(const BoxPlotDesc& desc) {
    struct Stats {
        double q1{0.0}, median{0.0}, q3{0.0}, lowWhisker{0.0}, highWhisker{0.0}, mean{0.0};
        std::vector<double> outliers{};
        Color color{};
        std::string label{};
        bool valid{false};
    };

    double globalMin = std::numeric_limits<double>::infinity();
    double globalMax = -std::numeric_limits<double>::infinity();
    std::vector<Stats> statsList;
    statsList.reserve(desc.groups.size());

    for (const auto& g : desc.groups) {
        std::vector<double> s;
        for (double v : g.samples) {
            if (std::isfinite(v)) s.push_back(v);
        }
        Stats st{};
        st.color = g.color;
        st.label = g.label;
        if (!s.empty()) {
            std::sort(s.begin(), s.end());
            st.q1 = quantileSorted(s, 0.25);
            st.median = quantileSorted(s, 0.50);
            st.q3 = quantileSorted(s, 0.75);
            st.mean = std::accumulate(s.begin(), s.end(), 0.0) / static_cast<double>(s.size());
            const double iqr = st.q3 - st.q1;
            const double loFence = st.q1 - 1.5 * iqr;
            const double hiFence = st.q3 + 1.5 * iqr;
            st.lowWhisker = st.q1;
            st.highWhisker = st.q3;
            for (double v : s) {
                if (v < loFence || v > hiFence) {
                    st.outliers.push_back(v);
                } else {
                    st.lowWhisker = std::min(st.lowWhisker, v);
                    st.highWhisker = std::max(st.highWhisker, v);
                }
            }
            globalMin = std::min(globalMin, s.front());
            globalMax = std::max(globalMax, s.back());
            st.valid = true;
        }
        statsList.push_back(std::move(st));
    }

    if (!std::isfinite(globalMin)) {
        globalMin = 0.0;
        globalMax = 1.0;
    }
    const double pad = (globalMax - globalMin > 1e-9) ? (globalMax - globalMin) * 0.1 : 0.5;
    globalMin -= pad;
    globalMax += pad;

    const bool showOutliers = desc.showOutliers;
    auto plotCanvas = Canvas([statsList, globalMin, globalMax, showOutliers](const LayoutRect& box, SvgXGroup& out) {
        if (box.widthPx <= 4.0 || box.heightPx <= 4.0 || statsList.empty()) return;
        drawPlotGrid(box, out, static_cast<int>(statsList.size()), 4);

        const double spanY = globalMax - globalMin;
        auto toY = [&](double v) {
            return box.bottomPx() - ((v - globalMin) / spanY) * box.heightPx;
        };

        const double slotW = box.widthPx / static_cast<double>(statsList.size());
        const double boxW = std::min(44.0, slotW * 0.48);

        for (std::size_t i = 0; i < statsList.size(); ++i) {
            const auto& st = statsList[i];
            if (!st.valid) continue;
            const double cx = box.xPx + (static_cast<double>(i) + 0.5) * slotW;
            const double yLow = toY(st.lowWhisker);
            const double yQ1 = toY(st.q1);
            const double yMed = toY(st.median);
            const double yQ3 = toY(st.q3);
            const double yHigh = toY(st.highWhisker);

            // Whisker stems & caps
            out.children.push_back(makeLineNode(cx, yHigh, cx, yQ3, st.color.withAlpha(0.85), 1.8));
            out.children.push_back(makeLineNode(cx, yQ1, cx, yLow, st.color.withAlpha(0.85), 1.8));
            out.children.push_back(makeLineNode(cx - boxW * 0.32, yHigh, cx + boxW * 0.32, yHigh, st.color, 1.8));
            out.children.push_back(makeLineNode(cx - boxW * 0.32, yLow, cx + boxW * 0.32, yLow, st.color, 1.8));

            // IQR box
            out.children.push_back(makeRoundedBoxNode(cx - boxW * 0.5, yQ3, boxW, std::max(2.0, yQ1 - yQ3), 5.0,
                                                      st.color.withAlpha(0.28), st.color, 2.0));

            // Median line
            out.children.push_back(makeLineNode(cx - boxW * 0.5, yMed, cx + boxW * 0.5, yMed, Color{"#FFFFFF"}, 2.6));

            // Mean diamond
            const double yMean = toY(st.mean);
            SvgXPath diamond{};
            diamond.segments = {
                SvgXPathSegment{SvgXPathVerb::MoveTo, cx, yMean - 4.0},
                SvgXPathSegment{SvgXPathVerb::LineTo, cx + 4.0, yMean},
                SvgXPathSegment{SvgXPathVerb::LineTo, cx, yMean + 4.0},
                SvgXPathSegment{SvgXPathVerb::LineTo, cx - 4.0, yMean},
                SvgXPathSegment{SvgXPathVerb::Close},
            };
            diamond.fill.present = true;
            diamond.fill.paint.kind = SvgXPaintKind::Color;
            diamond.fill.paint.color = Color{"#FACC15"}.toSvgX();
            SvgXNode dNode{};
            dNode.payload = std::move(diamond);
            out.children.push_back(std::move(dNode));

            // Outliers
            if (showOutliers) {
                for (double ov : st.outliers) {
                    out.children.push_back(makeCircleNode(cx, toY(ov), 3.2, Color{"#F87171"}.withAlpha(0.35), Color{"#F87171"}, 1.5));
                }
            }
        }
    })
    .basis(Length::px(0.0))
    .grow(1.0)
    .height(Length::px(std::max(100.0, desc.heightPx)));

    auto yAxis = Column(
        Text(formatCompactNum(globalMax)).fontSize(Length::px(11.0)).color(Color{"#71717A"}),
        Spacer(),
        Text(formatCompactNum((globalMin + globalMax) * 0.5)).fontSize(Length::px(11.0)).color(Color{"#71717A"}),
        Spacer(),
        Text(formatCompactNum(globalMin)).fontSize(Length::px(11.0)).color(Color{"#71717A"})
    ).align(Align::End).minWidth(Length::px(38.0)).shrink(0.0).height(Length::px(std::max(100.0, desc.heightPx)));

    std::vector<Element> xLabels;
    xLabels.push_back(Box().width(Length::px(44.0)));
    for (const auto& g : desc.groups) {
        xLabels.push_back(
            Box(Text(g.label).fontSize(Length::px(12.0)).color(Color{"#A1A1AA"}))
                .basis(Length::px(0.0)).grow(1.0).align(Align::Center)
        );
    }

    std::vector<Element> body;
    if (!desc.title.empty()) {
        body.push_back(Text(desc.title).fontSize(Length::px(15.0)).fontWeight(FontWeight::Bold).color(Color{"#FFFFFF"}));
    }
    body.push_back(Row(std::move(yAxis), std::move(plotCanvas)).align(Align::Stretch).gap(Length::px(8.0)));
    body.push_back(Row(std::move(xLabels)));
    return Column(std::move(body)).gap(Length::px(8.0));
}

// =========================================================================
// 7. RadarChart — Multi-Series Spider / Polar Metric Chart
// =========================================================================

Element RadarChart(const RadarChartDesc& desc) {
    const std::size_t nAxes = desc.axes.size();
    if (nAxes < 3) {
        return Box().size(Length::px(desc.diameterPx));
    }

    const double dia = std::max(120.0, desc.diameterPx);
    RadarChartDesc cfg = desc;

    auto radarCanvas = Canvas([cfg, nAxes](const LayoutRect& box, SvgXGroup& out) {
        const double cx = box.centerXPx();
        const double cy = box.centerYPx();
        const double rMax = std::min(box.widthPx, box.heightPx) * 0.36;
        const std::uint32_t rings = std::max<std::uint32_t>(2U, cfg.rings);

        auto polar = [&](std::size_t axisIdx, double frac) -> std::pair<double, double> {
            const double ang = -std::numbers::pi * 0.5 + (2.0 * std::numbers::pi * static_cast<double>(axisIdx)) / static_cast<double>(nAxes);
            return {cx + rMax * frac * std::cos(ang), cy + rMax * frac * std::sin(ang)};
        };

        // Web rings
        for (std::uint32_t ring = 1; ring <= rings; ++ring) {
            const double frac = static_cast<double>(ring) / static_cast<double>(rings);
            SvgXPath poly{};
            for (std::size_t a = 0; a < nAxes; ++a) {
                const auto [x, y] = polar(a, frac);
                poly.segments.push_back(SvgXPathSegment{a == 0 ? SvgXPathVerb::MoveTo : SvgXPathVerb::LineTo, x, y});
            }
            poly.segments.push_back(SvgXPathSegment{SvgXPathVerb::Close});
            poly.stroke.present = true;
            poly.stroke.width = 1.0;
            poly.stroke.paint.kind = SvgXPaintKind::Color;
            poly.stroke.paint.color = rgba(255, 255, 255, ring == rings ? 0.20 : 0.09).toSvgX();
            SvgXNode n{};
            n.payload = std::move(poly);
            out.children.push_back(std::move(n));
        }

        // Spokes
        for (std::size_t a = 0; a < nAxes; ++a) {
            const auto [x, y] = polar(a, 1.0);
            out.children.push_back(makeLineNode(cx, cy, x, y, rgba(255, 255, 255, 0.12), 1.0));
        }

        // Series polygons
        for (const auto& s : cfg.series) {
            SvgXPath poly{};
            std::vector<std::pair<double, double>> verts;
            for (std::size_t a = 0; a < nAxes; ++a) {
                const double v = (a < s.values01.size()) ? std::clamp(s.values01[a], 0.0, 1.0) : 0.0;
                const auto [x, y] = polar(a, v);
                verts.emplace_back(x, y);
                poly.segments.push_back(SvgXPathSegment{a == 0 ? SvgXPathVerb::MoveTo : SvgXPathVerb::LineTo, x, y});
            }
            poly.segments.push_back(SvgXPathSegment{SvgXPathVerb::Close});
            poly.fill.present = true;
            poly.fill.paint.kind = SvgXPaintKind::Color;
            poly.fill.paint.color = s.color.withAlpha(0.24).toSvgX();
            poly.stroke.present = true;
            poly.stroke.width = 2.2;
            poly.stroke.lineJoin = SvgXLineJoin::Round;
            poly.stroke.paint.kind = SvgXPaintKind::Color;
            poly.stroke.paint.color = s.color.toSvgX();
            SvgXNode pNode{};
            pNode.payload = std::move(poly);
            out.children.push_back(std::move(pNode));

            for (const auto& [vx, vy] : verts) {
                out.children.push_back(makeCircleNode(vx, vy, 3.2, Color{"#09090B"}, s.color, 1.8));
            }
        }
    }).fill();

    std::vector<Element> stackLayers;
    stackLayers.push_back(std::move(radarCanvas));
    for (std::size_t a = 0; a < nAxes; ++a) {
        const double ang = -std::numbers::pi * 0.5 + (2.0 * std::numbers::pi * static_cast<double>(a)) / static_cast<double>(nAxes);
        const double lx = 50.0 + 44.0 * std::cos(ang);
        const double ly = 50.0 + 44.0 * std::sin(ang);
        stackLayers.push_back(
            Box(Text(desc.axes[a]).fontSize(Length::px(11.0)).fontWeight(FontWeight::SemiBold).color(Color{"#CBD5E1"}))
                .position(PositionMode::Absolute)
                .left(Length::pct(lx) - Length::px(36.0))
                .top(Length::pct(ly) - Length::px(10.0))
                .size(Length::px(72.0), Length::px(20.0))
                .align(Align::Center)
                .justify(Justify::Center)
        );
    }

    std::vector<std::pair<std::string, Color>> legend;
    for (const auto& s : desc.series) {
        if (!s.name.empty()) legend.emplace_back(s.name, s.color);
    }

    std::vector<Element> body;
    if (!desc.title.empty() || (desc.showLegend && !legend.empty())) {
        body.push_back(makeChartHeader(desc.title, legend, desc.showLegend));
    }
    body.push_back(Stack(std::move(stackLayers)).size(Length::px(dia)).alignSelf(Align::Center));
    return Column(std::move(body)).gap(Length::px(8.0));
}

// =========================================================================
// 8. DonutChart — Multi-Segment Donut Chart + Legend
// =========================================================================

Element DonutChart(const DonutChartDesc& desc) {
    double total = 0.0;
    for (const auto& s : desc.slices) {
        if (std::isfinite(s.value) && s.value > 0.0) total += s.value;
    }
    if (total <= 0.0) total = 1.0;

    const double dia = std::max(80.0, desc.diameterPx);
    DonutChartDesc cfg = desc;

    auto ringCanvas = Canvas([cfg, total](const LayoutRect& box, SvgXGroup& out) {
        const double cx = box.centerXPx();
        const double cy = box.centerYPx();
        const double r = std::max(8.0, std::min(box.widthPx, box.heightPx) * 0.5 - cfg.thicknessPx * 0.5 - 2.0);
        const double gapRad = (cfg.slices.size() > 1) ? 0.045 : 0.0;
        double curAng = -std::numbers::pi * 0.5;

        for (const auto& s : cfg.slices) {
            if (!std::isfinite(s.value) || s.value <= 0.0) continue;
            const double fullSweep = (s.value / total) * (2.0 * std::numbers::pi);
            const double sweep = std::max(0.01, fullSweep - gapRad);
            const int steps = std::max(10, static_cast<int>(std::ceil(sweep / (2.0 * std::numbers::pi) * 72.0)));

            SvgXPath arc{};
            for (int i = 0; i <= steps; ++i) {
                const double ang = curAng + sweep * (static_cast<double>(i) / static_cast<double>(steps));
                arc.segments.push_back(SvgXPathSegment{
                    i == 0 ? SvgXPathVerb::MoveTo : SvgXPathVerb::LineTo,
                    cx + r * std::cos(ang),
                    cy + r * std::sin(ang),
                });
            }
            arc.stroke.present = true;
            arc.stroke.width = cfg.thicknessPx;
            arc.stroke.lineCap = SvgXLineCap::Butt;
            arc.stroke.paint.kind = SvgXPaintKind::Color;
            arc.stroke.paint.color = s.color.toSvgX();
            SvgXNode n{};
            n.payload = std::move(arc);
            out.children.push_back(std::move(n));
            curAng += fullSweep;
        }
    }).fill();

    std::vector<Element> centerText;
    if (!desc.centerValue.empty()) {
        centerText.push_back(Text(desc.centerValue).fontSize(Length::px(dia * 0.17)).fontWeight(FontWeight::Bold).color(Color{"#FFFFFF"}));
    }
    if (!desc.centerLabel.empty()) {
        centerText.push_back(Text(desc.centerLabel).fontSize(Length::px(dia * 0.08)).color(Color{"#A1A1AA"}));
    }

    Element donut = centerText.empty()
                        ? Stack(std::move(ringCanvas)).size(Length::px(dia)).shrink(0.0)
                        : Stack(std::move(ringCanvas), Column(std::move(centerText)).align(Align::Center).alignSelf(Align::Center))
                              .size(Length::px(dia)).shrink(0.0);

    Element content = std::move(donut);
    if (desc.showLegend && !desc.slices.empty()) {
        std::vector<Element> rows;
        for (const auto& s : desc.slices) {
            const double pct = (std::max(0.0, s.value) / total) * 100.0;
            rows.push_back(
                Row(
                    Box().size(Length::px(10.0)).radius(Length::px(3.0)).background(s.color),
                    Text(s.label).fontSize(Length::px(13.0)).color(Color{"#E4E4E7"}),
                    Spacer(),
                    Text(std::format("{:.1f}%", pct)).fontSize(Length::px(13.0)).fontWeight(FontWeight::SemiBold).color(Color{"#A1A1AA"})
                ).gap(Length::px(8.0))
            );
        }
        content = Row(std::move(content), Column(std::move(rows)).gap(Length::px(8.0)).basis(Length::px(0.0)).grow(1.0))
                      .align(Align::Center)
                      .gap(Length::px(20.0));
    }

    if (desc.title.empty()) return content;
    return Column(
        Text(desc.title).fontSize(Length::px(15.0)).fontWeight(FontWeight::Bold).color(Color{"#FFFFFF"}),
        std::move(content)
    ).gap(Length::px(12.0));
}

// =========================================================================
// 9. Refined Structured Lists: RankedList, KeyValueList, TimelineList
// =========================================================================

Element RankedList(const RankedListDesc& desc) {
    double maxVal = 0.0;
    for (const auto& it : desc.items) {
        if (std::isfinite(it.value)) maxVal = std::max(maxVal, it.value);
    }
    if (maxVal <= 0.0) maxVal = 1.0;

    std::vector<Element> rows;
    if (!desc.title.empty()) {
        rows.push_back(Text(desc.title).fontSize(Length::px(15.0)).fontWeight(FontWeight::Bold).color(Color{"#FFFFFF"}));
    }

    for (std::size_t i = 0; i < desc.items.size(); ++i) {
        const auto& it = desc.items[i];
        Color rankBg = rgba(255, 255, 255, 0.08);
        Color rankFg = Color{"#A1A1AA"};
        if (i == 0) { rankBg = rgba(250, 204, 21, 0.20); rankFg = Color{"#FACC15"}; }
        else if (i == 1) { rankBg = rgba(226, 232, 240, 0.18); rankFg = Color{"#E2E8F0"}; }
        else if (i == 2) { rankBg = rgba(251, 146, 60, 0.20); rankFg = Color{"#FB923C"}; }

        const double frac = std::clamp((std::isfinite(it.value) ? it.value : 0.0) / maxVal, 0.0, 1.0);
        const std::string valStr = it.valueText.empty() ? formatCompactNum(it.value) : it.valueText;

        rows.push_back(
            Row(
                Box(Text(std::format("{}", i + 1)).fontSize(Length::px(12.0)).fontWeight(FontWeight::Bold).color(rankFg))
                    .size(Length::px(26.0)).radius(Length::px(8.0)).background(rankBg).align(Align::Center).justify(Justify::Center).shrink(0.0),
                Column(
                    Row(
                        Text(it.title).fontSize(Length::px(13.0)).fontWeight(FontWeight::SemiBold).color(Color{"#FAFAFA"}),
                        it.subtitle.empty() ? Box() : Text(it.subtitle).fontSize(Length::px(11.0)).color(Color{"#71717A"}),
                        Spacer(),
                        Text(valStr).fontSize(Length::px(13.0)).fontWeight(FontWeight::Bold).color(Color{"#FFFFFF"}),
                        it.delta.empty() ? Box() : Text(it.delta).fontSize(Length::px(11.0)).fontWeight(FontWeight::SemiBold).color(it.deltaColor)
                    ).gap(Length::px(8.0)),
                    Progress(frac)
                        .height(Length::px(5.0))
                        .radius(Length::px(3.0))
                        .background(rgba(255, 255, 255, 0.08))
                        .foreground(LinearGradient(it.barColor, it.barColor.withAlpha(0.6), 90.0))
                ).gap(Length::px(5.0)).basis(Length::px(0.0)).grow(1.0)
            ).align(Align::Center).gap(Length::px(12.0))
        );
    }

    return Column(std::move(rows)).gap(Length::px(12.0));
}

Element KeyValueList(const KeyValueListDesc& desc) {
    std::vector<Element> rows;
    if (!desc.title.empty()) {
        rows.push_back(Text(desc.title).fontSize(Length::px(15.0)).fontWeight(FontWeight::Bold).color(Color{"#FFFFFF"}));
    }
    for (std::size_t i = 0; i < desc.items.size(); ++i) {
        const auto& it = desc.items[i];
        auto valText = Text(it.value)
            .fontSize(Length::px(13.0))
            .fontWeight(FontWeight::SemiBold)
            .color(it.valueColor.value_or(Color{"#F4F4F5"}));
        if (it.monospace) {
            valText = std::move(valText).fontFamily("Monospace");
        }
        rows.push_back(
            Row(
                Text(it.key).fontSize(Length::px(13.0)).color(Color{"#A1A1AA"}),
                Spacer(),
                std::move(valText),
                it.badge.empty() ? Box() : Tag(it.badge, it.badgeColor)
            ).gap(Length::px(8.0)).padding(Length::px(6.0), Length::px(0.0))
        );
        if (i + 1 < desc.items.size()) {
            rows.push_back(Divider(rgba(255, 255, 255, 0.08), Length::px(1.0)));
        }
    }
    return Column(std::move(rows)).gap(Length::px(2.0));
}

Element TimelineList(const TimelineListDesc& desc) {
    std::vector<Element> rows;
    if (!desc.title.empty()) {
        rows.push_back(Text(desc.title).fontSize(Length::px(15.0)).fontWeight(FontWeight::Bold).color(Color{"#FFFFFF"}));
    }

    for (std::size_t i = 0; i < desc.items.size(); ++i) {
        const auto& it = desc.items[i];
        const bool isLast = (i + 1 == desc.items.size());
        Color dotCol = it.accentColor.value_or(
            it.status == TimelineStatus::Completed ? Color{"#4ADE80"} :
            it.status == TimelineStatus::Active ? Color{"#38BDF8"} : Color{"#52525B"});

        Element dot = Box().size(Length::px(10.0)).radius(Length::px(5.0)).background(dotCol);
        if (it.status == TimelineStatus::Active) {
            dot = std::move(dot).shadow({.offsetX = Length::px(0.0), .offsetY = Length::px(0.0), .blur = Length::px(10.0), .color = dotCol});
        } else if (it.status == TimelineStatus::Pending) {
            dot = Box().size(Length::px(10.0)).radius(Length::px(5.0)).background(Color{"#09090B"}).border(Length::px(2.0), dotCol);
        }

        auto rail = Column(
            Box().height(Length::px(4.0)),
            std::move(dot),
            isLast ? Box() : Box().width(Length::px(2.0)).background(rgba(255, 255, 255, 0.12)).grow(1.0)
        ).align(Align::Center).width(Length::px(16.0)).shrink(0.0);

        std::vector<Element> content;
        content.push_back(
            Row(
                Text(it.title).fontSize(Length::px(13.0)).fontWeight(FontWeight::Bold).color(Color{"#FAFAFA"}),
                Spacer(),
                it.time.empty() ? Box() : Text(it.time).fontSize(Length::px(11.0)).fontFamily("Monospace").color(Color{"#71717A"})
            )
        );
        if (!it.description.empty()) {
            content.push_back(Text(it.description).fontSize(Length::px(12.0)).lineHeight(1.45).color(Color{"#A1A1AA"}));
        }

        rows.push_back(
            Row(
                std::move(rail),
                Column(std::move(content)).gap(Length::px(3.0)).padding(Length::px(0.0), Length::px(0.0), Length::px(isLast ? 0.0 : 12.0), Length::px(0.0)).basis(Length::px(0.0)).grow(1.0)
            ).align(Align::Stretch).gap(Length::px(10.0))
        );
    }

    return Column(std::move(rows)).gap(Length::px(0.0));
}

namespace {

Element buildPointCloudViewImpl(std::vector<std::pair<double, double>> pts,
                                const std::optional<stucanvas::art::VectorArtNode>& art,
                                const PointCloudViewDesc& desc) {
    Color ptCol{56, 189, 248, 255};
    double ptRadius = desc.pointRadiusPx;
    double glowSigma = desc.glowSigmaPx;
    stucanvas::art::VectorPointShape shape = stucanvas::art::VectorPointShape::Circle;

    if (art.has_value()) {
        const auto toB = [](float v) -> std::uint8_t {
            const float cl = std::clamp(v, 0.0f, 1.0f);
            return static_cast<std::uint8_t>(std::lround(cl * 255.0f));
        };
        if (!desc.color.has_value()) {
            ptCol = Color{toB(art->primaryColor[0]), toB(art->primaryColor[1]), toB(art->primaryColor[2]), toB(art->primaryColor[3])};
        }
        if (desc.pointRadiusPx == 2.5 && art->strokeWidthPx > 0.0f) {
            ptRadius = std::max(1.0, static_cast<double>(art->strokeWidthPx) * 0.5);
        }
        if (desc.glowSigmaPx <= 0.0 && art->glowIntensity > 0.0f) {
            glowSigma = static_cast<double>(art->glowIntensity) * 3.0;
        }
        shape = art->pointShape;
    }
    if (desc.color.has_value()) {
        ptCol = *desc.color;
    }

    double minX = 1e30, maxX = -1e30, minY = 1e30, maxY = -1e30;
    for (const auto& [x, y] : pts) {
        minX = std::min(minX, x); maxX = std::max(maxX, x);
        minY = std::min(minY, y); maxY = std::max(maxY, y);
    }
    if (pts.empty()) {
        minX = -1.0; maxX = 1.0; minY = -1.0; maxY = 1.0;
    }
    const double padX = std::max(1e-4, (maxX - minX) * 0.08);
    const double padY = std::max(1e-4, (maxY - minY) * 0.08);
    minX -= padX; maxX += padX;
    minY -= padY; maxY += padY;
    const double spanX = std::max(1e-6, maxX - minX);
    const double spanY = std::max(1e-6, maxY - minY);

    auto plotCanvas = Canvas([pts = std::move(pts), minX, minY, maxX, maxY, spanX, spanY,
                              ptCol, ptRadius, glowSigma, shape,
                              showGrid = desc.showGrid, showAxes = desc.showAxes](const LayoutRect& box, SvgXGroup& out) {
        if (box.widthPx <= 4.0 || box.heightPx <= 4.0) return;
        if (showGrid) {
            drawPlotGrid(box, out, 4, 4);
        }
        if (showAxes) {
            auto drawAxis = [&](double x0, double y0, double x1, double y1) {
                SvgXPath p{};
                p.segments.push_back(SvgXPathSegment{SvgXPathVerb::MoveTo, x0, y0});
                p.segments.push_back(SvgXPathSegment{SvgXPathVerb::LineTo, x1, y1});
                p.stroke.present = true;
                p.stroke.width = 1.2;
                p.stroke.paint.kind = SvgXPaintKind::Color;
                p.stroke.paint.color = SvgXColor{148, 163, 184, 140};
                SvgXNode n{};
                n.payload = std::move(p);
                out.children.push_back(std::move(n));
            };
            if (minY <= 0.0 && maxY >= 0.0) {
                const double ay = box.bottomPx() - ((0.0 - minY) / spanY) * box.heightPx;
                drawAxis(box.xPx, ay, box.rightPx(), ay);
            }
            if (minX <= 0.0 && maxX >= 0.0) {
                const double ax = box.xPx + ((0.0 - minX) / spanX) * box.widthPx;
                drawAxis(ax, box.yPx, ax, box.bottomPx());
            }
        }

        SvgXPath batchPath{};
        const double r = std::max(0.75, ptRadius);
        const bool isRing = (shape == stucanvas::art::VectorPointShape::Ring);
        const bool isDiamond = (shape == stucanvas::art::VectorPointShape::Diamond);
        const bool isCross = (shape == stucanvas::art::VectorPointShape::Cross);

        for (const auto& [x, y] : pts) {
            const double px = box.xPx + ((x - minX) / spanX) * box.widthPx;
            const double py = box.bottomPx() - ((y - minY) / spanY) * box.heightPx;
            if (isCross) {
                batchPath.segments.push_back(SvgXPathSegment{SvgXPathVerb::MoveTo, px - r, py});
                batchPath.segments.push_back(SvgXPathSegment{SvgXPathVerb::LineTo, px + r, py});
                batchPath.segments.push_back(SvgXPathSegment{SvgXPathVerb::MoveTo, px, py - r});
                batchPath.segments.push_back(SvgXPathSegment{SvgXPathVerb::LineTo, px, py + r});
            } else if (isDiamond) {
                batchPath.segments.push_back(SvgXPathSegment{SvgXPathVerb::MoveTo, px, py - r});
                batchPath.segments.push_back(SvgXPathSegment{SvgXPathVerb::LineTo, px + r, py});
                batchPath.segments.push_back(SvgXPathSegment{SvgXPathVerb::LineTo, px, py + r});
                batchPath.segments.push_back(SvgXPathSegment{SvgXPathVerb::LineTo, px - r, py});
                batchPath.segments.push_back(SvgXPathSegment{SvgXPathVerb::Close});
            } else {
                const double k = r * kKappa;
                batchPath.segments.push_back(SvgXPathSegment{SvgXPathVerb::MoveTo, px + r, py});
                batchPath.segments.push_back(SvgXPathSegment{SvgXPathVerb::CubicTo, px + r, py + k, px + k, py + r, px, py + r});
                batchPath.segments.push_back(SvgXPathSegment{SvgXPathVerb::CubicTo, px - k, py + r, px - r, py + k, px - r, py});
                batchPath.segments.push_back(SvgXPathSegment{SvgXPathVerb::CubicTo, px - r, py - k, px - k, py - r, px, py - r});
                batchPath.segments.push_back(SvgXPathSegment{SvgXPathVerb::CubicTo, px + k, py - r, px + r, py - k, px + r, py});
                batchPath.segments.push_back(SvgXPathSegment{SvgXPathVerb::Close});
            }
        }
        if (isRing || isCross) {
            batchPath.stroke.present = true;
            batchPath.stroke.width = std::max(1.2, r * 0.45);
            batchPath.stroke.paint.kind = SvgXPaintKind::Color;
            batchPath.stroke.paint.color = ptCol.toSvgX();
        } else {
            batchPath.fill.present = true;
            batchPath.fill.paint.kind = SvgXPaintKind::Color;
            batchPath.fill.paint.color = ptCol.toSvgX();
        }
        SvgXNode node{};
        if (glowSigma > 0.0) {
            node.skia.dropShadow = SvgXDropShadow{
                .enabled = true,
                .shadowOnly = false,
                .dx = 0.0,
                .dy = 0.0,
                .sigmaX = glowSigma,
                .sigmaY = glowSigma,
                .color = ptCol.withAlpha(0.65).toSvgX(),
            };
        }
        node.payload = std::move(batchPath);
        out.children.push_back(std::move(node));
    }).width(Length::px(desc.widthPx)).height(Length::px(desc.heightPx));

    if (desc.title.empty()) {
        return plotCanvas;
    }
    return Column(
        Text(desc.title).fontSize(Length::px(14.0)).fontWeight(FontWeight::Bold).color(Color{"#FAFAFA"}),
        std::move(plotCanvas)
    ).gap(Length::px(10.0)).padding(Length::px(16.0)).radius(Length::px(14.0)).background(Color{"#111827"}).border(Length::px(1.0), rgba(255, 255, 255, 0.1));
}

} // namespace

Element PointCloudView(const stucanvas::modeling::PointCloud2d& cloud, const PointCloudViewDesc& desc) {
    std::vector<std::pair<double, double>> pts;
    pts.reserve(cloud.points().size());
    for (const auto& p : cloud.points()) {
        pts.emplace_back(p.x, p.y);
    }
    return buildPointCloudViewImpl(std::move(pts), cloud.art().inlineVectorArt, desc);
}

Element PointCloudView(const stucanvas::modeling::PointCloud3d& cloud, const PointCloudViewDesc& desc) {
    std::vector<std::pair<double, double>> pts;
    pts.reserve(cloud.points().size());
    for (const auto& p : cloud.points()) {
        pts.emplace_back(p.x, p.y);
    }
    return buildPointCloudViewImpl(std::move(pts), cloud.art().inlineVectorArt, desc);
}

Element Element::fromPointCloud(const stucanvas::modeling::PointCloud2d& cloud, const PointCloudViewDesc& desc) {
    return PointCloudView(cloud, desc);
}

Element Element::fromPointCloud(const stucanvas::modeling::PointCloud3d& cloud, const PointCloudViewDesc& desc) {
    return PointCloudView(cloud, desc);
}

} // namespace stucanvas::shadow
