module;

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <format>
#include <functional>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

module stucanvas.shadow;

#include "stucanvas.shadow.internal.h"

namespace stucanvas::shadow {

namespace detail {

std::uint64_t nextShadowElementInstanceId() noexcept {
    static std::atomic<std::uint64_t> counter{1U};
    return counter.fetch_add(1U, std::memory_order_relaxed);
}

} // namespace detail

namespace {

int hexNibble(char ch) noexcept {
    if (ch >= '0' && ch <= '9') return ch - '0';
    if (ch >= 'a' && ch <= 'f') return 10 + (ch - 'a');
    if (ch >= 'A' && ch <= 'F') return 10 + (ch - 'A');
    return -1;
}

std::uint8_t clampByte(double v) noexcept {
    if (!std::isfinite(v) || v <= 0.0) return 0U;
    if (v >= 255.0) return 255U;
    return static_cast<std::uint8_t>(std::lround(v));
}

Color parseHexColor(std::string_view hex) {
    while (!hex.empty() && (hex.front() == ' ' || hex.front() == '\t')) hex.remove_prefix(1);
    while (!hex.empty() && (hex.back() == ' ' || hex.back() == '\t')) hex.remove_suffix(1);
    if (!hex.empty() && hex.front() == '#') {
        hex.remove_prefix(1);
    }

    auto parseByte = [&](std::size_t idx) -> int {
        const int hi = hexNibble(hex[idx]);
        const int lo = hexNibble(hex[idx + 1]);
        if (hi < 0 || lo < 0) return -1;
        return (hi << 4) | lo;
    };

    if (hex.size() == 3 || hex.size() == 4) {
        const int r = hexNibble(hex[0]);
        const int g = hexNibble(hex[1]);
        const int b = hexNibble(hex[2]);
        const int a = (hex.size() == 4) ? hexNibble(hex[3]) : 15;
        if (r < 0 || g < 0 || b < 0 || a < 0) {
            throw std::invalid_argument("Shadow Color: invalid hex color");
        }
        return Color{
            static_cast<std::uint8_t>((r << 4) | r),
            static_cast<std::uint8_t>((g << 4) | g),
            static_cast<std::uint8_t>((b << 4) | b),
            static_cast<std::uint8_t>((a << 4) | a),
        };
    }

    if (hex.size() == 6 || hex.size() == 8) {
        const int r = parseByte(0);
        const int g = parseByte(2);
        const int b = parseByte(4);
        const int a = (hex.size() == 8) ? parseByte(6) : 255;
        if (r < 0 || g < 0 || b < 0 || a < 0) {
            throw std::invalid_argument("Shadow Color: invalid hex color");
        }
        return Color{
            static_cast<std::uint8_t>(r),
            static_cast<std::uint8_t>(g),
            static_cast<std::uint8_t>(b),
            static_cast<std::uint8_t>(a),
        };
    }

    throw std::invalid_argument("Shadow Color: expected #RGB, #RGBA, #RRGGBB, or #RRGGBBAA");
}

} // namespace

// =========================================================================
// Length Operators & Evaluation
// =========================================================================

Length operator+(const Length& a, const Length& b) {
    Length out;
    out.unit = LengthUnit::CalcAdd;
    out.lhs = std::make_shared<Length>(a);
    out.rhs = std::make_shared<Length>(b);
    return out;
}

Length operator-(const Length& a, const Length& b) {
    Length out;
    out.unit = LengthUnit::CalcSub;
    out.lhs = std::make_shared<Length>(a);
    out.rhs = std::make_shared<Length>(b);
    return out;
}

Length operator-(const Length& a) {
    return Length::px(0.0) - a;
}

Length minLength(const Length& a, const Length& b) {
    Length out;
    out.unit = LengthUnit::CalcMin;
    out.lhs = std::make_shared<Length>(a);
    out.rhs = std::make_shared<Length>(b);
    return out;
}

Length maxLength(const Length& a, const Length& b) {
    Length out;
    out.unit = LengthUnit::CalcMax;
    out.lhs = std::make_shared<Length>(a);
    out.rhs = std::make_shared<Length>(b);
    return out;
}

Length clampLength(const Length& minVal, const Length& preferred, const Length& maxVal) {
    Length out;
    out.unit = LengthUnit::CalcClamp;
    out.lhs = std::make_shared<Length>(minVal);
    out.rhs = std::make_shared<Length>(preferred);
    out.third = std::make_shared<Length>(maxVal);
    return out;
}

namespace detail {

double evalLengthPx(const Length& len, const ResolvedLengthContext& ctx) noexcept {
    switch (len.unit) {
        case LengthUnit::Auto: return 0.0;
        case LengthUnit::Px: return std::isfinite(len.value) ? len.value : 0.0;
        case LengthUnit::Percent: return std::isfinite(len.value) ? (len.value * 0.01 * ctx.parentPx) : 0.0;
        case LengthUnit::Em: return std::isfinite(len.value) ? (len.value * ctx.fontSizePx) : 0.0;
        case LengthUnit::Rem: return std::isfinite(len.value) ? (len.value * ctx.rootFontSizePx) : 0.0;
        case LengthUnit::Vw: return std::isfinite(len.value) ? (len.value * 0.01 * ctx.viewportWidthPx) : 0.0;
        case LengthUnit::Vh: return std::isfinite(len.value) ? (len.value * 0.01 * ctx.viewportHeightPx) : 0.0;
        case LengthUnit::CalcAdd:
            return (len.lhs ? evalLengthPx(*len.lhs, ctx) : 0.0) +
                   (len.rhs ? evalLengthPx(*len.rhs, ctx) : 0.0);
        case LengthUnit::CalcSub:
            return (len.lhs ? evalLengthPx(*len.lhs, ctx) : 0.0) -
                   (len.rhs ? evalLengthPx(*len.rhs, ctx) : 0.0);
        case LengthUnit::CalcMin:
            return std::min(len.lhs ? evalLengthPx(*len.lhs, ctx) : 0.0,
                            len.rhs ? evalLengthPx(*len.rhs, ctx) : 0.0);
        case LengthUnit::CalcMax:
            return std::max(len.lhs ? evalLengthPx(*len.lhs, ctx) : 0.0,
                            len.rhs ? evalLengthPx(*len.rhs, ctx) : 0.0);
        case LengthUnit::CalcClamp: {
            const double lo = len.lhs ? evalLengthPx(*len.lhs, ctx) : 0.0;
            const double val = len.rhs ? evalLengthPx(*len.rhs, ctx) : 0.0;
            const double hi = len.third ? evalLengthPx(*len.third, ctx) : lo;
            return std::clamp(val, lo, std::max(lo, hi));
        }
    }
    return 0.0;
}

std::optional<double> evalOptionalLengthPx(const std::optional<Length>& len,
                                           const ResolvedLengthContext& ctx) noexcept {
    if (!len.has_value() || len->isAuto()) {
        return std::nullopt;
    }
    return evalLengthPx(*len, ctx);
}

void mergeStyleInto(StyleData& dst, const StyleData& src) {
    auto apply = [](auto& target, const auto& source) {
        if (source.has_value()) {
            target = source;
        }
    };
    apply(dst.width, src.width);
    apply(dst.height, src.height);
    apply(dst.minWidth, src.minWidth);
    apply(dst.maxWidth, src.maxWidth);
    apply(dst.minHeight, src.minHeight);
    apply(dst.maxHeight, src.maxHeight);
    apply(dst.aspectRatio, src.aspectRatio);

    apply(dst.paddingTop, src.paddingTop);
    apply(dst.paddingRight, src.paddingRight);
    apply(dst.paddingBottom, src.paddingBottom);
    apply(dst.paddingLeft, src.paddingLeft);

    apply(dst.marginTop, src.marginTop);
    apply(dst.marginRight, src.marginRight);
    apply(dst.marginBottom, src.marginBottom);
    apply(dst.marginLeft, src.marginLeft);

    apply(dst.display, src.display);
    apply(dst.flexDirection, src.flexDirection);
    apply(dst.rowGap, src.rowGap);
    apply(dst.columnGap, src.columnGap);
    apply(dst.justify, src.justify);
    apply(dst.align, src.align);
    apply(dst.alignSelf, src.alignSelf);
    apply(dst.flexGrow, src.flexGrow);
    apply(dst.flexShrink, src.flexShrink);
    apply(dst.flexBasis, src.flexBasis);
    apply(dst.flexWrap, src.flexWrap);

    apply(dst.gridColumns, src.gridColumns);
    apply(dst.gridRows, src.gridRows);
    apply(dst.gridColumn, src.gridColumn);
    apply(dst.gridRow, src.gridRow);
    apply(dst.columnSpan, src.columnSpan);
    apply(dst.rowSpan, src.rowSpan);

    apply(dst.position, src.position);
    apply(dst.insetLeft, src.insetLeft);
    apply(dst.insetTop, src.insetTop);
    apply(dst.insetRight, src.insetRight);
    apply(dst.insetBottom, src.insetBottom);

    apply(dst.background, src.background);
    apply(dst.foreground, src.foreground);
    apply(dst.color, src.color);
    apply(dst.radiusTopLeft, src.radiusTopLeft);
    apply(dst.radiusTopRight, src.radiusTopRight);
    apply(dst.radiusBottomRight, src.radiusBottomRight);
    apply(dst.radiusBottomLeft, src.radiusBottomLeft);
    apply(dst.border, src.border);
    apply(dst.shadow, src.shadow);
    apply(dst.opacity, src.opacity);
    apply(dst.visible, src.visible);
    apply(dst.blendMode, src.blendMode);
    apply(dst.blur, src.blur);
    apply(dst.backdropBlur, src.backdropBlur);
    apply(dst.filter, src.filter);
    apply(dst.tint, src.tint);
    apply(dst.glow, src.glow);
    apply(dst.morphology, src.morphology);
    apply(dst.sketchy, src.sketchy);
    apply(dst.trimPath, src.trimPath);
    apply(dst.samplingFilter, src.samplingFilter);
    apply(dst.overflow, src.overflow);
    apply(dst.zIndex, src.zIndex);

    apply(dst.translateX, src.translateX);
    apply(dst.translateY, src.translateY);
    apply(dst.scaleX, src.scaleX);
    apply(dst.scaleY, src.scaleY);
    apply(dst.rotateDeg, src.rotateDeg);
    apply(dst.skewXDeg, src.skewXDeg);
    apply(dst.skewYDeg, src.skewYDeg);
    apply(dst.originXNorm, src.originXNorm);
    apply(dst.originYNorm, src.originYNorm);

    apply(dst.fontFamilies, src.fontFamilies);
    apply(dst.fontSize, src.fontSize);
    apply(dst.fontWeight, src.fontWeight);
    apply(dst.fontSlant, src.fontSlant);
    apply(dst.lineHeight, src.lineHeight);
    apply(dst.letterSpacing, src.letterSpacing);
    apply(dst.textAlign, src.textAlign);
    apply(dst.maxLines, src.maxLines);
    apply(dst.textOverflow, src.textOverflow);
    apply(dst.textDecoration, src.textDecoration);
    apply(dst.textFill, src.textFill);
    apply(dst.textStroke, src.textStroke);
    apply(dst.textShadow, src.textShadow);

    apply(dst.imageFit, src.imageFit);
}

} // namespace detail

// =========================================================================
// Color & Gradients
// =========================================================================

Color::Color(std::string_view hex) {
    *this = parseHexColor(hex);
}

Color::Color(const char* hex) {
    *this = parseHexColor(hex ? std::string_view(hex) : std::string_view{});
}

Color Color::withAlpha(double alpha01) const noexcept {
    return Color{r, g, b, clampByte(std::clamp(alpha01, 0.0, 1.0) * 255.0)};
}

Color rgb(std::uint8_t r, std::uint8_t g, std::uint8_t b) noexcept {
    return Color{r, g, b, 255};
}

Color rgba(std::uint8_t r, std::uint8_t g, std::uint8_t b, double alpha01) noexcept {
    return Color{r, g, b, clampByte(std::clamp(alpha01, 0.0, 1.0) * 255.0)};
}

Color hexColor(std::string_view hex) {
    return parseHexColor(hex);
}

LinearGradient::LinearGradient(Color start, Color end, double angleDegrees)
    : angleDeg(angleDegrees),
      stops({GradientStop{0.0, start}, GradientStop{1.0, end}}) {}

LinearGradient::LinearGradient(double angleDegrees, std::initializer_list<GradientStop> gradientStops)
    : angleDeg(angleDegrees), stops(gradientStops) {}

LinearGradient::LinearGradient(std::initializer_list<GradientStop> gradientStops, double angleDegrees)
    : angleDeg(angleDegrees), stops(gradientStops) {}

RadialGradient::RadialGradient(Color inner, Color outer)
    : stops({GradientStop{0.0, inner}, GradientStop{1.0, outer}}) {}

RadialGradient::RadialGradient(std::initializer_list<GradientStop> gradientStops,
                               double cxNorm,
                               double cyNorm,
                               double rNorm)
    : centerXNorm(cxNorm), centerYNorm(cyNorm), radiusNorm(rNorm), stops(gradientStops) {}

ConicGradient::ConicGradient(std::initializer_list<GradientStop> gradientStops,
                             double startDeg,
                             double endDeg,
                             double cxNorm,
                             double cyNorm)
    : centerXNorm(cxNorm),
      centerYNorm(cyNorm),
      startAngleDeg(startDeg),
      endAngleDeg(endDeg),
      stops(gradientStops) {}

// =========================================================================
// Themes
// =========================================================================

Theme darkTheme() {
    return Theme{
        .background = Color{"#09090B"},
        .surface = Color{"#18181B"},
        .surfaceElevated = Color{"#27272A"},
        .border = Color{"#27272A"},
        .primary = Color{"#3B82F6"},
        .success = Color{"#4ADE80"},
        .warning = Color{"#FACC15"},
        .danger = Color{"#F87171"},
        .text = Color{"#FAFAFA"},
        .muted = Color{"#A1A1AA"},
        .radius = Length::px(12.0),
        .spacing = Length::px(8.0),
        .baseFontSize = Length::px(16.0),
        .fontFamily = "Sans",
        .monoFontFamily = "Monospace",
    };
}

Theme lightTheme() {
    return Theme{
        .background = Color{"#F8FAFC"},
        .surface = Color{"#FFFFFF"},
        .surfaceElevated = Color{"#F1F5F9"},
        .border = Color{"#E2E8F0"},
        .primary = Color{"#2563EB"},
        .success = Color{"#16A34A"},
        .warning = Color{"#CA8A04"},
        .danger = Color{"#DC2626"},
        .text = Color{"#0F172A"},
        .muted = Color{"#64748B"},
        .radius = Length::px(12.0),
        .spacing = Length::px(8.0),
        .baseFontSize = Length::px(16.0),
        .fontFamily = "Sans",
        .monoFontFamily = "Monospace",
    };
}

// =========================================================================
// Style (CoW FBIP)
// =========================================================================

Style::Style() : data_(std::make_shared<StyleData>()) {}

void Style::ensureUnique() {
    if (!data_) {
        data_ = std::make_shared<StyleData>();
    } else if (data_.use_count() > 1) {
        data_ = std::make_shared<StyleData>(*data_);
    }
}

Style Style::width(this Style self, Length value) { self.ensureUnique(); self.data_->width = std::move(value); return self; }
Style Style::height(this Style self, Length value) { self.ensureUnique(); self.data_->height = std::move(value); return self; }
Style Style::size(this Style self, Length widthAndHeight) {
    self.ensureUnique();
    self.data_->width = widthAndHeight;
    self.data_->height = std::move(widthAndHeight);
    return self;
}
Style Style::size(this Style self, Length w, Length h) {
    self.ensureUnique();
    self.data_->width = std::move(w);
    self.data_->height = std::move(h);
    return self;
}
Style Style::fill(this Style self) {
    self.ensureUnique();
    self.data_->width = Length::pct(100.0);
    self.data_->height = Length::pct(100.0);
    return self;
}
Style Style::minWidth(this Style self, Length value) { self.ensureUnique(); self.data_->minWidth = std::move(value); return self; }
Style Style::maxWidth(this Style self, Length value) { self.ensureUnique(); self.data_->maxWidth = std::move(value); return self; }
Style Style::minHeight(this Style self, Length value) { self.ensureUnique(); self.data_->minHeight = std::move(value); return self; }
Style Style::maxHeight(this Style self, Length value) { self.ensureUnique(); self.data_->maxHeight = std::move(value); return self; }
Style Style::aspectRatio(this Style self, double ratio) {
    self.ensureUnique();
    if (std::isfinite(ratio) && ratio > 0.0) self.data_->aspectRatio = ratio;
    return self;
}

Style Style::padding(this Style self, Length all) {
    self.ensureUnique();
    self.data_->paddingTop = all;
    self.data_->paddingRight = all;
    self.data_->paddingBottom = all;
    self.data_->paddingLeft = std::move(all);
    return self;
}
Style Style::padding(this Style self, Length vertical, Length horizontal) {
    self.ensureUnique();
    self.data_->paddingTop = vertical;
    self.data_->paddingBottom = std::move(vertical);
    self.data_->paddingLeft = horizontal;
    self.data_->paddingRight = std::move(horizontal);
    return self;
}
Style Style::padding(this Style self, Length top, Length right, Length bottom, Length left) {
    self.ensureUnique();
    self.data_->paddingTop = std::move(top);
    self.data_->paddingRight = std::move(right);
    self.data_->paddingBottom = std::move(bottom);
    self.data_->paddingLeft = std::move(left);
    return self;
}
Style Style::paddingX(this Style self, Length value) {
    self.ensureUnique();
    self.data_->paddingLeft = value;
    self.data_->paddingRight = std::move(value);
    return self;
}
Style Style::paddingY(this Style self, Length value) {
    self.ensureUnique();
    self.data_->paddingTop = value;
    self.data_->paddingBottom = std::move(value);
    return self;
}
Style Style::margin(this Style self, Length all) {
    self.ensureUnique();
    self.data_->marginTop = all;
    self.data_->marginRight = all;
    self.data_->marginBottom = all;
    self.data_->marginLeft = std::move(all);
    return self;
}
Style Style::margin(this Style self, Length vertical, Length horizontal) {
    self.ensureUnique();
    self.data_->marginTop = vertical;
    self.data_->marginBottom = std::move(vertical);
    self.data_->marginLeft = horizontal;
    self.data_->marginRight = std::move(horizontal);
    return self;
}
Style Style::margin(this Style self, Length top, Length right, Length bottom, Length left) {
    self.ensureUnique();
    self.data_->marginTop = std::move(top);
    self.data_->marginRight = std::move(right);
    self.data_->marginBottom = std::move(bottom);
    self.data_->marginLeft = std::move(left);
    return self;
}

Style Style::display(this Style self, Display mode) { self.ensureUnique(); self.data_->display = mode; return self; }
Style Style::direction(this Style self, FlexDirection dir) { self.ensureUnique(); self.data_->flexDirection = dir; return self; }
Style Style::flexDirection(this Style self, FlexDirection dir) { return std::move(self).direction(dir); }
Style Style::gap(this Style self, Length value) {
    self.ensureUnique();
    self.data_->rowGap = value;
    self.data_->columnGap = std::move(value);
    return self;
}
Style Style::rowGap(this Style self, Length value) { self.ensureUnique(); self.data_->rowGap = std::move(value); return self; }
Style Style::columnGap(this Style self, Length value) { self.ensureUnique(); self.data_->columnGap = std::move(value); return self; }
Style Style::justify(this Style self, Justify value) { self.ensureUnique(); self.data_->justify = value; return self; }
Style Style::justifyContent(this Style self, Justify value) { return std::move(self).justify(value); }
Style Style::align(this Style self, Align value) { self.ensureUnique(); self.data_->align = value; return self; }
Style Style::alignItems(this Style self, Align value) { return std::move(self).align(value); }
Style Style::alignSelf(this Style self, Align value) { self.ensureUnique(); self.data_->alignSelf = value; return self; }
Style Style::grow(this Style self, double factor) {
    self.ensureUnique();
    self.data_->flexGrow = std::max(0.0, std::isfinite(factor) ? factor : 0.0);
    return self;
}
Style Style::flexGrow(this Style self, double factor) { return std::move(self).grow(factor); }
Style Style::shrink(this Style self, double factor) {
    self.ensureUnique();
    self.data_->flexShrink = std::max(0.0, std::isfinite(factor) ? factor : 0.0);
    return self;
}
Style Style::flexShrink(this Style self, double factor) { return std::move(self).shrink(factor); }
Style Style::basis(this Style self, Length value) { self.ensureUnique(); self.data_->flexBasis = std::move(value); return self; }
Style Style::flexBasis(this Style self, Length value) { return std::move(self).basis(std::move(value)); }
Style Style::wrap(this Style self, bool enabled) { self.ensureUnique(); self.data_->flexWrap = enabled; return self; }
Style Style::flexWrap(this Style self, bool enabled) { return std::move(self).wrap(enabled); }
Style Style::columns(this Style self, std::initializer_list<TrackSize> tracks) {
    self.ensureUnique();
    self.data_->gridColumns = std::vector<TrackSize>(tracks);
    return self;
}
Style Style::columns(this Style self, std::vector<TrackSize> tracks) {
    self.ensureUnique();
    self.data_->gridColumns = std::move(tracks);
    return self;
}
Style Style::gridTemplateColumns(this Style self, std::initializer_list<TrackSize> tracks) {
    return std::move(self).columns(tracks);
}
Style Style::rows(this Style self, std::initializer_list<TrackSize> tracks) {
    self.ensureUnique();
    self.data_->gridRows = std::vector<TrackSize>(tracks);
    return self;
}
Style Style::rows(this Style self, std::vector<TrackSize> tracks) {
    self.ensureUnique();
    self.data_->gridRows = std::move(tracks);
    return self;
}
Style Style::gridTemplateRows(this Style self, std::initializer_list<TrackSize> tracks) {
    return std::move(self).rows(tracks);
}
Style Style::gridColumn(this Style self, std::int32_t oneBasedCol) { self.ensureUnique(); self.data_->gridColumn = std::max<std::int32_t>(1, oneBasedCol); return self; }
Style Style::gridRow(this Style self, std::int32_t oneBasedRow) { self.ensureUnique(); self.data_->gridRow = std::max<std::int32_t>(1, oneBasedRow); return self; }
Style Style::columnSpan(this Style self, std::int32_t span) { self.ensureUnique(); self.data_->columnSpan = std::max<std::int32_t>(1, span); return self; }
Style Style::rowSpan(this Style self, std::int32_t span) { self.ensureUnique(); self.data_->rowSpan = std::max<std::int32_t>(1, span); return self; }
Style Style::position(this Style self, PositionMode mode) { self.ensureUnique(); self.data_->position = mode; return self; }
Style Style::left(this Style self, Length value) { self.ensureUnique(); self.data_->insetLeft = std::move(value); return self; }
Style Style::top(this Style self, Length value) { self.ensureUnique(); self.data_->insetTop = std::move(value); return self; }
Style Style::right(this Style self, Length value) { self.ensureUnique(); self.data_->insetRight = std::move(value); return self; }
Style Style::bottom(this Style self, Length value) { self.ensureUnique(); self.data_->insetBottom = std::move(value); return self; }

Style Style::background(this Style self, Paint paint) { self.ensureUnique(); self.data_->background = std::move(paint); return self; }
Style Style::backgroundColor(this Style self, Color c) { return std::move(self).background(Paint(c)); }
Style Style::color(this Style self, Color c) { self.ensureUnique(); self.data_->color = c; return self; }
Style Style::radius(this Style self, Length all) {
    self.ensureUnique();
    self.data_->radiusTopLeft = all;
    self.data_->radiusTopRight = all;
    self.data_->radiusBottomRight = all;
    self.data_->radiusBottomLeft = std::move(all);
    return self;
}
Style Style::radius(this Style self, Length tl, Length tr, Length br, Length bl) {
    self.ensureUnique();
    self.data_->radiusTopLeft = std::move(tl);
    self.data_->radiusTopRight = std::move(tr);
    self.data_->radiusBottomRight = std::move(br);
    self.data_->radiusBottomLeft = std::move(bl);
    return self;
}
Style Style::borderRadius(this Style self, Length all) { return std::move(self).radius(std::move(all)); }
Style Style::borderRadius(this Style self, Length tl, Length tr, Length br, Length bl) {
    return std::move(self).radius(std::move(tl), std::move(tr), std::move(br), std::move(bl));
}
Style Style::border(this Style self, Length width, Paint paint) {
    self.ensureUnique();
    self.data_->border = BorderSpec{std::move(width), std::move(paint), {}};
    return self;
}
Style Style::borderDashed(this Style self, Length width, Paint paint, std::vector<double> dashArrayPx) {
    self.ensureUnique();
    self.data_->border = BorderSpec{std::move(width), std::move(paint), std::move(dashArrayPx)};
    return self;
}
Style Style::shadow(this Style self, ShadowSpec spec) { self.ensureUnique(); self.data_->shadow = std::move(spec); return self; }
Style Style::boxShadow(this Style self, ShadowSpec spec) { return std::move(self).shadow(std::move(spec)); }
Style Style::opacity(this Style self, double alpha01) {
    self.ensureUnique();
    self.data_->opacity = std::clamp(std::isfinite(alpha01) ? alpha01 : 1.0, 0.0, 1.0);
    return self;
}
Style Style::visibility(this Style self, bool visible) { self.ensureUnique(); self.data_->visible = visible; return self; }
Style Style::blendMode(this Style self, stucanvas::svgx::SvgXBlendMode mode) { self.ensureUnique(); self.data_->blendMode = mode; return self; }
Style Style::blur(this Style self, Length sigma) { self.ensureUnique(); self.data_->blur = std::move(sigma); return self; }
Style Style::backdropBlur(this Style self, Length sigma) { self.ensureUnique(); self.data_->backdropBlur = std::move(sigma); return self; }
Style Style::filter(this Style self, FilterSpec spec) { self.ensureUnique(); self.data_->filter = spec; return self; }
Style Style::tint(this Style self, Color color, stucanvas::svgx::SvgXBlendMode mode) {
    self.ensureUnique();
    self.data_->tint = stucanvas::svgx::SvgXColorFilterBlend{true, color.toSvgX(), mode};
    return self;
}
Style Style::glow(this Style self, GlowSpec spec) { self.ensureUnique(); self.data_->glow = spec; return self; }
Style Style::morphology(this Style self, MorphologySpec spec) { self.ensureUnique(); self.data_->morphology = spec; return self; }
Style Style::sketchy(this Style self, SketchySpec spec) { self.ensureUnique(); self.data_->sketchy = spec; return self; }
Style Style::trimPath(this Style self, TrimPathSpec spec) { self.ensureUnique(); self.data_->trimPath = spec; return self; }
Style Style::imageSampling(this Style self, stucanvas::svgx::SvgXSamplingFilter filterMode) {
    self.ensureUnique();
    self.data_->samplingFilter = filterMode;
    return self;
}
Style Style::clip(this Style self, bool enabled) {
    self.ensureUnique();
    self.data_->overflow = enabled ? Overflow::Hidden : Overflow::Visible;
    return self;
}
Style Style::overflow(this Style self, Overflow mode) { self.ensureUnique(); self.data_->overflow = mode; return self; }
Style Style::zIndex(this Style self, std::int32_t z) { self.ensureUnique(); self.data_->zIndex = z; return self; }

Style Style::translate(this Style self, Length x, Length y) {
    self.ensureUnique();
    self.data_->translateX = std::move(x);
    self.data_->translateY = std::move(y);
    return self;
}
Style Style::translateX(this Style self, Length x) { self.ensureUnique(); self.data_->translateX = std::move(x); return self; }
Style Style::translateY(this Style self, Length y) { self.ensureUnique(); self.data_->translateY = std::move(y); return self; }
Style Style::scale(this Style self, double uniform) {
    self.ensureUnique();
    const double s = std::isfinite(uniform) ? uniform : 1.0;
    self.data_->scaleX = s;
    self.data_->scaleY = s;
    return self;
}
Style Style::scale(this Style self, double sx, double sy) {
    self.ensureUnique();
    self.data_->scaleX = std::isfinite(sx) ? sx : 1.0;
    self.data_->scaleY = std::isfinite(sy) ? sy : 1.0;
    return self;
}
Style Style::rotate(this Style self, Angle angle) {
    self.ensureUnique();
    self.data_->rotateDeg = std::isfinite(angle.degrees) ? angle.degrees : 0.0;
    return self;
}
Style Style::skew(this Style self, Angle skewX, Angle skewY) {
    self.ensureUnique();
    self.data_->skewXDeg = std::isfinite(skewX.degrees) ? skewX.degrees : 0.0;
    self.data_->skewYDeg = std::isfinite(skewY.degrees) ? skewY.degrees : 0.0;
    return self;
}
Style Style::transformOrigin(this Style self, double originXNorm, double originYNorm) {
    self.ensureUnique();
    self.data_->originXNorm = std::isfinite(originXNorm) ? originXNorm : 0.5;
    self.data_->originYNorm = std::isfinite(originYNorm) ? originYNorm : 0.5;
    return self;
}

Style Style::fontFamily(this Style self, std::string_view family) {
    self.ensureUnique();
    self.data_->fontFamilies = std::vector<std::string>{std::string(family)};
    return self;
}
Style Style::fontFamily(this Style self, std::initializer_list<std::string_view> families) {
    self.ensureUnique();
    std::vector<std::string> list;
    list.reserve(families.size());
    for (auto f : families) list.emplace_back(f);
    self.data_->fontFamilies = std::move(list);
    return self;
}
Style Style::fontSize(this Style self, Length size) { self.ensureUnique(); self.data_->fontSize = std::move(size); return self; }
Style Style::fontWeight(this Style self, FontWeight weight) { self.ensureUnique(); self.data_->fontWeight = weight; return self; }
Style Style::fontSlant(this Style self, FontSlant slant) { self.ensureUnique(); self.data_->fontSlant = slant; return self; }
Style Style::lineHeight(this Style self, double multiplier) {
    self.ensureUnique();
    if (std::isfinite(multiplier) && multiplier > 0.0) self.data_->lineHeight = multiplier;
    return self;
}
Style Style::letterSpacing(this Style self, Length spacing) { self.ensureUnique(); self.data_->letterSpacing = std::move(spacing); return self; }
Style Style::textAlign(this Style self, TextAlign align) { self.ensureUnique(); self.data_->textAlign = align; return self; }
Style Style::maxLines(this Style self, std::uint32_t count) { self.ensureUnique(); self.data_->maxLines = count; return self; }
Style Style::textOverflow(this Style self, TextOverflow mode) { self.ensureUnique(); self.data_->textOverflow = mode; return self; }
Style Style::decoration(this Style self, TextDecoration deco) { self.ensureUnique(); self.data_->textDecoration = deco; return self; }
Style Style::textFill(this Style self, Paint paint) { self.ensureUnique(); self.data_->textFill = std::move(paint); return self; }
Style Style::textStroke(this Style self, Length width, Paint paint) {
    self.ensureUnique();
    self.data_->textStroke = TextStrokeSpec{std::move(width), std::move(paint)};
    return self;
}
Style Style::textShadow(this Style self, ShadowSpec spec) { self.ensureUnique(); self.data_->textShadow = std::move(spec); return self; }

Style Style::merge(this Style self, const Style& overlay) {
    if (!overlay.data_) return self;
    self.ensureUnique();
    detail::mergeStyleInto(*self.data_, *overlay.data_);
    return self;
}

// =========================================================================
// Span (CoW FBIP)
// =========================================================================

Span::Span(std::string_view text) : data_(std::make_shared<TextSpanData>()) {
    data_->text = std::string(text);
}

void Span::ensureUnique() {
    if (!data_) {
        data_ = std::make_shared<TextSpanData>();
    } else if (data_.use_count() > 1) {
        data_ = std::make_shared<TextSpanData>(*data_);
    }
}

Span Span::color(this Span self, Color c) { self.ensureUnique(); self.data_->color = c; return self; }
Span Span::background(this Span self, Color c) { self.ensureUnique(); self.data_->background = c; return self; }
Span Span::fontFamily(this Span self, std::string_view family) { self.ensureUnique(); self.data_->fontFamily = std::string(family); return self; }
Span Span::fontSize(this Span self, Length size) { self.ensureUnique(); self.data_->fontSize = std::move(size); return self; }
Span Span::fontWeight(this Span self, FontWeight w) { self.ensureUnique(); self.data_->fontWeight = w; return self; }
Span Span::weight(this Span self, FontWeight w) { self.ensureUnique(); self.data_->fontWeight = w; return self; }
Span Span::fontSlant(this Span self, FontSlant slant) { self.ensureUnique(); self.data_->fontSlant = slant; return self; }
Span Span::italic(this Span self) { self.ensureUnique(); self.data_->fontSlant = FontSlant::Italic; return self; }
Span Span::letterSpacing(this Span self, Length spacing) { self.ensureUnique(); self.data_->letterSpacing = std::move(spacing); return self; }
Span Span::decoration(this Span self, TextDecoration deco) { self.ensureUnique(); self.data_->decoration = deco; return self; }

// =========================================================================
// Element (CoW FBIP)
// =========================================================================

Element::Element() : data_(std::make_shared<ElementData>()) {}
Element::Element(std::shared_ptr<ElementData> data) : data_(std::move(data)) {}

void Element::ensureUnique() {
    if (!data_) {
        data_ = std::make_shared<ElementData>();
    } else if (data_.use_count() > 1) {
        data_ = std::make_shared<ElementData>(*data_);
        data_->uniqueInstanceId = detail::nextShadowElementInstanceId();
    }
}

Element Element::id(this Element self, std::string_view nodeId) { self.ensureUnique(); self.data_->id = std::string(nodeId); return self; }
Element Element::key(this Element self, std::string_view nodeKey) { self.ensureUnique(); self.data_->key = std::string(nodeKey); return self; }

Element Element::style(this Element self, const Style& s) {
    if (!s.dataPtr()) return self;
    self.ensureUnique();
    detail::mergeStyleInto(self.data_->style, *s.dataPtr());
    return self;
}

Element Element::theme(this Element self, const Theme& t) {
    self.ensureUnique();
    self.data_->style.background = t.background;
    self.data_->style.color = t.text;
    self.data_->style.fontSize = t.baseFontSize;
    self.data_->style.fontFamilies = std::vector<std::string>{t.fontFamily};
    return self;
}

Element Element::width(this Element self, Length value) { self.ensureUnique(); self.data_->style.width = std::move(value); return self; }
Element Element::height(this Element self, Length value) { self.ensureUnique(); self.data_->style.height = std::move(value); return self; }
Element Element::size(this Element self, Length widthAndHeight) {
    self.ensureUnique();
    self.data_->style.width = widthAndHeight;
    self.data_->style.height = std::move(widthAndHeight);
    return self;
}
Element Element::size(this Element self, Length w, Length h) {
    self.ensureUnique();
    self.data_->style.width = std::move(w);
    self.data_->style.height = std::move(h);
    return self;
}
Element Element::fill(this Element self) {
    self.ensureUnique();
    self.data_->style.width = Length::pct(100.0);
    self.data_->style.height = Length::pct(100.0);
    return self;
}
Element Element::minWidth(this Element self, Length value) { self.ensureUnique(); self.data_->style.minWidth = std::move(value); return self; }
Element Element::maxWidth(this Element self, Length value) { self.ensureUnique(); self.data_->style.maxWidth = std::move(value); return self; }
Element Element::minHeight(this Element self, Length value) { self.ensureUnique(); self.data_->style.minHeight = std::move(value); return self; }
Element Element::maxHeight(this Element self, Length value) { self.ensureUnique(); self.data_->style.maxHeight = std::move(value); return self; }
Element Element::aspectRatio(this Element self, double ratio) {
    self.ensureUnique();
    if (std::isfinite(ratio) && ratio > 0.0) self.data_->style.aspectRatio = ratio;
    return self;
}

Element Element::padding(this Element self, Length all) {
    self.ensureUnique();
    self.data_->style.paddingTop = all;
    self.data_->style.paddingRight = all;
    self.data_->style.paddingBottom = all;
    self.data_->style.paddingLeft = std::move(all);
    return self;
}
Element Element::padding(this Element self, Length vertical, Length horizontal) {
    self.ensureUnique();
    self.data_->style.paddingTop = vertical;
    self.data_->style.paddingBottom = std::move(vertical);
    self.data_->style.paddingLeft = horizontal;
    self.data_->style.paddingRight = std::move(horizontal);
    return self;
}
Element Element::padding(this Element self, Length top, Length right, Length bottom, Length left) {
    self.ensureUnique();
    self.data_->style.paddingTop = std::move(top);
    self.data_->style.paddingRight = std::move(right);
    self.data_->style.paddingBottom = std::move(bottom);
    self.data_->style.paddingLeft = std::move(left);
    return self;
}
Element Element::paddingX(this Element self, Length value) {
    self.ensureUnique();
    self.data_->style.paddingLeft = value;
    self.data_->style.paddingRight = std::move(value);
    return self;
}
Element Element::paddingY(this Element self, Length value) {
    self.ensureUnique();
    self.data_->style.paddingTop = value;
    self.data_->style.paddingBottom = std::move(value);
    return self;
}
Element Element::margin(this Element self, Length all) {
    self.ensureUnique();
    self.data_->style.marginTop = all;
    self.data_->style.marginRight = all;
    self.data_->style.marginBottom = all;
    self.data_->style.marginLeft = std::move(all);
    return self;
}
Element Element::margin(this Element self, Length vertical, Length horizontal) {
    self.ensureUnique();
    self.data_->style.marginTop = vertical;
    self.data_->style.marginBottom = std::move(vertical);
    self.data_->style.marginLeft = horizontal;
    self.data_->style.marginRight = std::move(horizontal);
    return self;
}
Element Element::margin(this Element self, Length top, Length right, Length bottom, Length left) {
    self.ensureUnique();
    self.data_->style.marginTop = std::move(top);
    self.data_->style.marginRight = std::move(right);
    self.data_->style.marginBottom = std::move(bottom);
    self.data_->style.marginLeft = std::move(left);
    return self;
}

Element Element::display(this Element self, Display mode) { self.ensureUnique(); self.data_->style.display = mode; return self; }
Element Element::direction(this Element self, FlexDirection dir) { self.ensureUnique(); self.data_->style.flexDirection = dir; return self; }
Element Element::flexDirection(this Element self, FlexDirection dir) { return std::move(self).direction(dir); }
Element Element::gap(this Element self, Length value) {
    self.ensureUnique();
    self.data_->style.rowGap = value;
    self.data_->style.columnGap = std::move(value);
    return self;
}
Element Element::rowGap(this Element self, Length value) { self.ensureUnique(); self.data_->style.rowGap = std::move(value); return self; }
Element Element::columnGap(this Element self, Length value) { self.ensureUnique(); self.data_->style.columnGap = std::move(value); return self; }
Element Element::justify(this Element self, Justify value) { self.ensureUnique(); self.data_->style.justify = value; return self; }
Element Element::justifyContent(this Element self, Justify value) { return std::move(self).justify(value); }
Element Element::align(this Element self, Align value) { self.ensureUnique(); self.data_->style.align = value; return self; }
Element Element::alignItems(this Element self, Align value) { return std::move(self).align(value); }
Element Element::alignSelf(this Element self, Align value) { self.ensureUnique(); self.data_->style.alignSelf = value; return self; }
Element Element::grow(this Element self, double factor) {
    self.ensureUnique();
    self.data_->style.flexGrow = std::max(0.0, std::isfinite(factor) ? factor : 0.0);
    return self;
}
Element Element::flexGrow(this Element self, double factor) { return std::move(self).grow(factor); }
Element Element::shrink(this Element self, double factor) {
    self.ensureUnique();
    self.data_->style.flexShrink = std::max(0.0, std::isfinite(factor) ? factor : 0.0);
    return self;
}
Element Element::flexShrink(this Element self, double factor) { return std::move(self).shrink(factor); }
Element Element::basis(this Element self, Length value) { self.ensureUnique(); self.data_->style.flexBasis = std::move(value); return self; }
Element Element::flexBasis(this Element self, Length value) { return std::move(self).basis(std::move(value)); }
Element Element::wrap(this Element self, bool enabled) { self.ensureUnique(); self.data_->style.flexWrap = enabled; return self; }
Element Element::flexWrap(this Element self, bool enabled) { return std::move(self).wrap(enabled); }
Element Element::columns(this Element self, std::initializer_list<TrackSize> tracks) {
    self.ensureUnique();
    self.data_->style.gridColumns = std::vector<TrackSize>(tracks);
    return self;
}
Element Element::columns(this Element self, std::vector<TrackSize> tracks) {
    self.ensureUnique();
    self.data_->style.gridColumns = std::move(tracks);
    return self;
}
Element Element::gridTemplateColumns(this Element self, std::initializer_list<TrackSize> tracks) {
    return std::move(self).columns(tracks);
}
Element Element::rows(this Element self, std::initializer_list<TrackSize> tracks) {
    self.ensureUnique();
    self.data_->style.gridRows = std::vector<TrackSize>(tracks);
    return self;
}
Element Element::rows(this Element self, std::vector<TrackSize> tracks) {
    self.ensureUnique();
    self.data_->style.gridRows = std::move(tracks);
    return self;
}
Element Element::gridTemplateRows(this Element self, std::initializer_list<TrackSize> tracks) {
    return std::move(self).rows(tracks);
}
Element Element::gridColumn(this Element self, std::int32_t oneBasedCol) {
    self.ensureUnique();
    self.data_->style.gridColumn = std::max<std::int32_t>(1, oneBasedCol);
    return self;
}
Element Element::gridRow(this Element self, std::int32_t oneBasedRow) {
    self.ensureUnique();
    self.data_->style.gridRow = std::max<std::int32_t>(1, oneBasedRow);
    return self;
}
Element Element::columnSpan(this Element self, std::int32_t span) {
    self.ensureUnique();
    self.data_->style.columnSpan = std::max<std::int32_t>(1, span);
    return self;
}
Element Element::rowSpan(this Element self, std::int32_t span) {
    self.ensureUnique();
    self.data_->style.rowSpan = std::max<std::int32_t>(1, span);
    return self;
}
Element Element::position(this Element self, PositionMode mode) { self.ensureUnique(); self.data_->style.position = mode; return self; }
Element Element::left(this Element self, Length value) { self.ensureUnique(); self.data_->style.insetLeft = std::move(value); return self; }
Element Element::top(this Element self, Length value) { self.ensureUnique(); self.data_->style.insetTop = std::move(value); return self; }
Element Element::right(this Element self, Length value) { self.ensureUnique(); self.data_->style.insetRight = std::move(value); return self; }
Element Element::bottom(this Element self, Length value) { self.ensureUnique(); self.data_->style.insetBottom = std::move(value); return self; }

Element Element::background(this Element self, Paint paint) { self.ensureUnique(); self.data_->style.background = std::move(paint); return self; }
Element Element::backgroundColor(this Element self, Color c) { return std::move(self).background(Paint(c)); }
Element Element::foreground(this Element self, Paint paint) { self.ensureUnique(); self.data_->style.foreground = std::move(paint); return self; }
Element Element::color(this Element self, Color c) { self.ensureUnique(); self.data_->style.color = c; return self; }
Element Element::radius(this Element self, Length all) {
    self.ensureUnique();
    self.data_->style.radiusTopLeft = all;
    self.data_->style.radiusTopRight = all;
    self.data_->style.radiusBottomRight = all;
    self.data_->style.radiusBottomLeft = std::move(all);
    return self;
}
Element Element::radius(this Element self, Length tl, Length tr, Length br, Length bl) {
    self.ensureUnique();
    self.data_->style.radiusTopLeft = std::move(tl);
    self.data_->style.radiusTopRight = std::move(tr);
    self.data_->style.radiusBottomRight = std::move(br);
    self.data_->style.radiusBottomLeft = std::move(bl);
    return self;
}
Element Element::borderRadius(this Element self, Length all) { return std::move(self).radius(std::move(all)); }
Element Element::borderRadius(this Element self, Length tl, Length tr, Length br, Length bl) {
    return std::move(self).radius(std::move(tl), std::move(tr), std::move(br), std::move(bl));
}
Element Element::border(this Element self, Length width, Paint paint) {
    self.ensureUnique();
    self.data_->style.border = BorderSpec{std::move(width), std::move(paint), {}};
    return self;
}
Element Element::borderDashed(this Element self, Length width, Paint paint, std::vector<double> dashArrayPx) {
    self.ensureUnique();
    self.data_->style.border = BorderSpec{std::move(width), std::move(paint), std::move(dashArrayPx)};
    return self;
}
Element Element::shadow(this Element self, ShadowSpec spec) { self.ensureUnique(); self.data_->style.shadow = std::move(spec); return self; }
Element Element::boxShadow(this Element self, ShadowSpec spec) { return std::move(self).shadow(std::move(spec)); }
Element Element::opacity(this Element self, double alpha01) {
    self.ensureUnique();
    self.data_->style.opacity = std::clamp(std::isfinite(alpha01) ? alpha01 : 1.0, 0.0, 1.0);
    return self;
}
Element Element::visibility(this Element self, bool visible) { self.ensureUnique(); self.data_->style.visible = visible; return self; }
Element Element::blendMode(this Element self, stucanvas::svgx::SvgXBlendMode mode) { self.ensureUnique(); self.data_->style.blendMode = mode; return self; }
Element Element::blur(this Element self, Length sigma) { self.ensureUnique(); self.data_->style.blur = std::move(sigma); return self; }
Element Element::backdropBlur(this Element self, Length sigma) { self.ensureUnique(); self.data_->style.backdropBlur = std::move(sigma); return self; }
Element Element::filter(this Element self, FilterSpec spec) { self.ensureUnique(); self.data_->style.filter = spec; return self; }
Element Element::tint(this Element self, Color color, stucanvas::svgx::SvgXBlendMode mode) {
    self.ensureUnique();
    self.data_->style.tint = stucanvas::svgx::SvgXColorFilterBlend{true, color.toSvgX(), mode};
    return self;
}
Element Element::glow(this Element self, GlowSpec spec) { self.ensureUnique(); self.data_->style.glow = spec; return self; }
Element Element::morphology(this Element self, MorphologySpec spec) { self.ensureUnique(); self.data_->style.morphology = spec; return self; }
Element Element::sketchy(this Element self, SketchySpec spec) { self.ensureUnique(); self.data_->style.sketchy = spec; return self; }
Element Element::trimPath(this Element self, TrimPathSpec spec) { self.ensureUnique(); self.data_->style.trimPath = spec; return self; }
Element Element::imageSampling(this Element self, stucanvas::svgx::SvgXSamplingFilter filterMode) {
    self.ensureUnique();
    self.data_->style.samplingFilter = filterMode;
    return self;
}
Element Element::clip(this Element self, bool enabled) {
    self.ensureUnique();
    self.data_->style.overflow = enabled ? Overflow::Hidden : Overflow::Visible;
    return self;
}
Element Element::overflow(this Element self, Overflow mode) { self.ensureUnique(); self.data_->style.overflow = mode; return self; }
Element Element::zIndex(this Element self, std::int32_t z) { self.ensureUnique(); self.data_->style.zIndex = z; return self; }

Element Element::translate(this Element self, Length x, Length y) {
    self.ensureUnique();
    self.data_->style.translateX = std::move(x);
    self.data_->style.translateY = std::move(y);
    return self;
}
Element Element::translateX(this Element self, Length x) { self.ensureUnique(); self.data_->style.translateX = std::move(x); return self; }
Element Element::translateY(this Element self, Length y) { self.ensureUnique(); self.data_->style.translateY = std::move(y); return self; }
Element Element::scale(this Element self, double uniform) {
    self.ensureUnique();
    const double s = std::isfinite(uniform) ? uniform : 1.0;
    self.data_->style.scaleX = s;
    self.data_->style.scaleY = s;
    return self;
}
Element Element::scale(this Element self, double sx, double sy) {
    self.ensureUnique();
    self.data_->style.scaleX = std::isfinite(sx) ? sx : 1.0;
    self.data_->style.scaleY = std::isfinite(sy) ? sy : 1.0;
    return self;
}
Element Element::rotate(this Element self, Angle angle) {
    self.ensureUnique();
    self.data_->style.rotateDeg = std::isfinite(angle.degrees) ? angle.degrees : 0.0;
    return self;
}
Element Element::skew(this Element self, Angle skewX, Angle skewY) {
    self.ensureUnique();
    self.data_->style.skewXDeg = std::isfinite(skewX.degrees) ? skewX.degrees : 0.0;
    self.data_->style.skewYDeg = std::isfinite(skewY.degrees) ? skewY.degrees : 0.0;
    return self;
}
Element Element::transformOrigin(this Element self, double originXNorm, double originYNorm) {
    self.ensureUnique();
    self.data_->style.originXNorm = std::isfinite(originXNorm) ? originXNorm : 0.5;
    self.data_->style.originYNorm = std::isfinite(originYNorm) ? originYNorm : 0.5;
    return self;
}

Element Element::fontFamily(this Element self, std::string_view family) {
    self.ensureUnique();
    self.data_->style.fontFamilies = std::vector<std::string>{std::string(family)};
    return self;
}
Element Element::fontFamily(this Element self, std::initializer_list<std::string_view> families) {
    self.ensureUnique();
    std::vector<std::string> list;
    list.reserve(families.size());
    for (auto f : families) list.emplace_back(f);
    self.data_->style.fontFamilies = std::move(list);
    return self;
}
Element Element::fontSize(this Element self, Length size) { self.ensureUnique(); self.data_->style.fontSize = std::move(size); return self; }
Element Element::fontWeight(this Element self, FontWeight weight) { self.ensureUnique(); self.data_->style.fontWeight = weight; return self; }
Element Element::fontSlant(this Element self, FontSlant slant) { self.ensureUnique(); self.data_->style.fontSlant = slant; return self; }
Element Element::lineHeight(this Element self, double multiplier) {
    self.ensureUnique();
    if (std::isfinite(multiplier) && multiplier > 0.0) self.data_->style.lineHeight = multiplier;
    return self;
}
Element Element::letterSpacing(this Element self, Length spacing) { self.ensureUnique(); self.data_->style.letterSpacing = std::move(spacing); return self; }
Element Element::textAlign(this Element self, TextAlign align) { self.ensureUnique(); self.data_->style.textAlign = align; return self; }
Element Element::maxLines(this Element self, std::uint32_t count) { self.ensureUnique(); self.data_->style.maxLines = count; return self; }
Element Element::textOverflow(this Element self, TextOverflow mode) { self.ensureUnique(); self.data_->style.textOverflow = mode; return self; }
Element Element::decoration(this Element self, TextDecoration deco) { self.ensureUnique(); self.data_->style.textDecoration = deco; return self; }
Element Element::textFill(this Element self, Paint paint) { self.ensureUnique(); self.data_->style.textFill = std::move(paint); return self; }
Element Element::textStroke(this Element self, Length width, Paint paint) {
    self.ensureUnique();
    self.data_->style.textStroke = TextStrokeSpec{std::move(width), std::move(paint)};
    return self;
}
Element Element::textShadow(this Element self, ShadowSpec spec) { self.ensureUnique(); self.data_->style.textShadow = std::move(spec); return self; }

Element Element::fit(this Element self, ImageFit mode) { self.ensureUnique(); self.data_->style.imageFit = mode; return self; }

// =========================================================================
// Stateless Easing, Keyframes & Element-Level Animations
// =========================================================================

double evalEase(Ease ease, double t01) noexcept {
    const double t = std::clamp(std::isfinite(t01) ? t01 : 0.0, 0.0, 1.0);
    switch (ease) {
        case Ease::Linear: return t;
        case Ease::InQuad: return t * t;
        case Ease::OutQuad: return 1.0 - (1.0 - t) * (1.0 - t);
        case Ease::InOutQuad: return t < 0.5 ? 2.0 * t * t : 1.0 - std::pow(-2.0 * t + 2.0, 2.0) * 0.5;
        case Ease::InCubic: return t * t * t;
        case Ease::OutCubic: return 1.0 - std::pow(1.0 - t, 3.0);
        case Ease::InOutCubic: return t < 0.5 ? 4.0 * t * t * t : 1.0 - std::pow(-2.0 * t + 2.0, 3.0) * 0.5;
        case Ease::OutBack: {
            constexpr double c1 = 1.70158;
            constexpr double c3 = c1 + 1.0;
            return 1.0 + c3 * std::pow(t - 1.0, 3.0) + c1 * std::pow(t - 1.0, 2.0);
        }
        case Ease::OutElastic: {
            if (t <= 0.0) return 0.0;
            if (t >= 1.0) return 1.0;
            constexpr double c4 = (2.0 * std::numbers::pi) / 3.0;
            return std::pow(2.0, -10.0 * t) * std::sin((t * 10.0 - 0.75) * c4) + 1.0;
        }
        case Ease::SmoothStep: return t * t * (3.0 - 2.0 * t);
    }
    return t;
}

struct KeyframesData {
    std::vector<std::pair<double, Style>> stops{};
};

Keyframes::Keyframes() : data_(std::make_shared<KeyframesData>()) {}

void Keyframes::ensureUnique() {
    if (!data_) {
        data_ = std::make_shared<KeyframesData>();
    } else if (data_.use_count() > 1) {
        data_ = std::make_shared<KeyframesData>(*data_);
    }
}

Keyframes Keyframes::at(this Keyframes self, double stop01, Style style) {
    self.ensureUnique();
    const double s = std::clamp(std::isfinite(stop01) ? stop01 : 0.0, 0.0, 1.0);
    self.data_->stops.emplace_back(s, std::move(style));
    std::stable_sort(self.data_->stops.begin(), self.data_->stops.end(),
                     [](const auto& a, const auto& b) { return a.first < b.first; });
    return self;
}

namespace {

Color lerpAnimColor(Color a, Color b, double t) noexcept {
    auto mix = [t](std::uint8_t c0, std::uint8_t c1) -> std::uint8_t {
        return static_cast<std::uint8_t>(std::clamp(
            std::lround(static_cast<double>(c0) + (static_cast<double>(c1) - static_cast<double>(c0)) * t),
            0L, 255L));
    };
    return Color{mix(a.r, b.r), mix(a.g, b.g), mix(a.b, b.b), mix(a.a, b.a)};
}

} // namespace

Style Keyframes::sample(double progress01) const {
    if (!data_ || data_->stops.empty()) return Style{};
    const double t = std::clamp(std::isfinite(progress01) ? progress01 : 0.0, 0.0, 1.0);
    if (data_->stops.size() == 1 || t <= data_->stops.front().first) return data_->stops.front().second;
    if (t >= data_->stops.back().first) return data_->stops.back().second;

    std::size_t idx = 0;
    while (idx + 1 < data_->stops.size() && data_->stops[idx + 1].first < t) {
        ++idx;
    }
    const auto& [t0, s0] = data_->stops[idx];
    const auto& [t1, s1] = data_->stops[idx + 1];
    const double u = (t1 > t0 + 1e-9) ? std::clamp((t - t0) / (t1 - t0), 0.0, 1.0) : 1.0;

    Style out = s0;
    if (!s0.dataPtr() || !s1.dataPtr()) return out;
    const auto& a = *s0.dataPtr();
    const auto& b = *s1.dataPtr();

    auto lerpOptD = [u](std::optional<double> v0, std::optional<double> v1, double defVal) -> std::optional<double> {
        if (!v0.has_value() && !v1.has_value()) return std::nullopt;
        const double x0 = v0.value_or(defVal);
        const double x1 = v1.value_or(defVal);
        return x0 + (x1 - x0) * u;
    };
    auto lerpOptPx = [u](const std::optional<Length>& v0, const std::optional<Length>& v1) -> std::optional<Length> {
        if (!v0.has_value() && !v1.has_value()) return std::nullopt;
        const double x0 = (v0 && v0->isFixedPx()) ? v0->value : 0.0;
        const double x1 = (v1 && v1->isFixedPx()) ? v1->value : 0.0;
        return Length::px(x0 + (x1 - x0) * u);
    };

    if (auto v = lerpOptD(a.opacity, b.opacity, 1.0)) out = std::move(out).opacity(*v);
    if (auto v = lerpOptD(a.scaleX, b.scaleX, 1.0)) {
        const double sy = lerpOptD(a.scaleY, b.scaleY, 1.0).value_or(*v);
        out = std::move(out).scale(*v, sy);
    }
    if (auto v = lerpOptD(a.rotateDeg, b.rotateDeg, 0.0)) out = std::move(out).rotate(Angle::fromDegrees(*v));
    if (auto v = lerpOptPx(a.translateX, b.translateX)) out = std::move(out).translateX(*v);
    if (auto v = lerpOptPx(a.translateY, b.translateY)) out = std::move(out).translateY(*v);
    if (auto v = lerpOptPx(a.blur, b.blur)) out = std::move(out).blur(*v);
    if (a.color.has_value() && b.color.has_value()) {
        out = std::move(out).color(lerpAnimColor(*a.color, *b.color, u));
    }
    if (a.background.has_value() && b.background.has_value()) {
        if (const auto* c0 = std::get_if<Color>(&a.background->value)) {
            if (const auto* c1 = std::get_if<Color>(&b.background->value)) {
                out = std::move(out).background(lerpAnimColor(*c0, *c1, u));
            }
        }
    }
    return out;
}

Element Element::fadeIn(this Element self, double progress01, Ease ease) {
    const double e = std::clamp(evalEase(ease, progress01), 0.0, 1.0);
    self.ensureUnique();
    const double baseOp = self.data_->style.opacity.value_or(1.0);
    self.data_->style.opacity = baseOp * e;
    return self;
}

Element Element::fadeOut(this Element self, double progress01, Ease ease) {
    const double e = std::clamp(evalEase(ease, progress01), 0.0, 1.0);
    self.ensureUnique();
    const double baseOp = self.data_->style.opacity.value_or(1.0);
    self.data_->style.opacity = baseOp * (1.0 - e);
    return self;
}

Element Element::slideIn(this Element self, double progress01, double offsetXPx, double offsetYPx, Ease ease) {
    const double e = evalEase(ease, progress01);
    const double inv = 1.0 - e;
    self.ensureUnique();
    const double baseOp = self.data_->style.opacity.value_or(1.0);
    self.data_->style.opacity = baseOp * std::clamp(e, 0.0, 1.0);
    const double curTx = (self.data_->style.translateX && self.data_->style.translateX->isFixedPx())
                             ? self.data_->style.translateX->value
                             : 0.0;
    const double curTy = (self.data_->style.translateY && self.data_->style.translateY->isFixedPx())
                             ? self.data_->style.translateY->value
                             : 0.0;
    self.data_->style.translateX = Length::px(curTx + offsetXPx * inv);
    self.data_->style.translateY = Length::px(curTy + offsetYPx * inv);
    return self;
}

Element Element::scaleIn(this Element self, double progress01, double fromScale, Ease ease) {
    const double e = evalEase(ease, progress01);
    const double s = fromScale + (1.0 - fromScale) * e;
    self.ensureUnique();
    const double baseOp = self.data_->style.opacity.value_or(1.0);
    self.data_->style.opacity = baseOp * std::clamp(progress01 * 2.0, 0.0, 1.0);
    self.data_->style.scaleX = self.data_->style.scaleX.value_or(1.0) * s;
    self.data_->style.scaleY = self.data_->style.scaleY.value_or(1.0) * s;
    return self;
}

Element Element::blurIn(this Element self, double progress01, double maxBlurPx, Ease ease) {
    const double e = std::clamp(evalEase(ease, progress01), 0.0, 1.0);
    self.ensureUnique();
    const double baseOp = self.data_->style.opacity.value_or(1.0);
    self.data_->style.opacity = baseOp * e;
    const double blurPx = std::max(0.0, maxBlurPx * (1.0 - e));
    if (blurPx > 0.05) {
        self.data_->style.blur = Length::px(blurPx);
    }
    return self;
}

Element Element::clipReveal(this Element self, double progress01, RevealDirection direction, Ease ease) {
    const double e = std::clamp(evalEase(ease, progress01), 0.0, 1.0);
    self.ensureUnique();
    self.data_->clipRevealAnim = ElementData::ClipRevealState{e, direction};
    return self;
}

Element Element::pulse(this Element self, double phase01, double minScale, double maxScale) {
    const double wave = 0.5 - 0.5 * std::cos(phase01 * 2.0 * std::numbers::pi);
    const double s = minScale + (maxScale - minScale) * wave;
    self.ensureUnique();
    self.data_->style.scaleX = self.data_->style.scaleX.value_or(1.0) * s;
    self.data_->style.scaleY = self.data_->style.scaleY.value_or(1.0) * s;
    return self;
}

Element Element::floatY(this Element self, double phase01, double amplitudePx) {
    const double dy = std::sin(phase01 * 2.0 * std::numbers::pi) * amplitudePx;
    self.ensureUnique();
    const double curTy = (self.data_->style.translateY && self.data_->style.translateY->isFixedPx())
                             ? self.data_->style.translateY->value
                             : 0.0;
    self.data_->style.translateY = Length::px(curTy + dy);
    return self;
}

Element Element::write(this Element self, double progress01, stucanvas::modeling::SvgXWriteAnimationConfig config) {
    self.ensureUnique();
    self.data_->writeAnim = ElementData::WriteAnimState{
        .useTimeWindow = false,
        .directProgress01 = std::clamp(std::isfinite(progress01) ? progress01 : 0.0, 0.0, 1.0),
        .startSeconds = 0.0,
        .durationSeconds = 1.0,
        .ease = Ease::Linear,
        .config = std::move(config),
    };
    return self;
}

Element Element::writeWindow(this Element self, const WriteAnimWindowDesc& desc) {
    self.ensureUnique();
    self.data_->writeAnim = ElementData::WriteAnimState{
        .useTimeWindow = true,
        .directProgress01 = 1.0,
        .startSeconds = desc.startSeconds,
        .durationSeconds = std::max(1e-4, desc.durationSeconds),
        .ease = desc.ease,
        .config = desc.config,
    };
    return self;
}

Element Element::morphTo(this Element self, Element target, double progress01, stucanvas::modeling::SvgXMorphConfig config) {
    self.ensureUnique();
    self.data_->morphAnim = ElementData::MorphAnimState{
        .target = std::move(target),
        .progress01 = std::clamp(std::isfinite(progress01) ? progress01 : 0.0, 0.0, 1.0),
        .config = config,
    };
    return self;
}

Element Element::enter(this Element self, const EnterAnimDesc& desc) {
    self.ensureUnique();
    self.data_->enterAnim = desc;
    return self;
}

Element Element::staggerChildren(this Element self, const StaggerDesc& desc) {
    self.ensureUnique();
    for (std::size_t i = 0; i < self.data_->children.size(); ++i) {
        EnterAnimDesc childEnter{
            .startSeconds = desc.startSeconds + static_cast<double>(i) * desc.stepSeconds,
            .durationSeconds = desc.durationSeconds,
            .kind = desc.kind,
            .ease = desc.ease,
            .distancePx = desc.distancePx,
            .fromScale = desc.fromScale,
        };
        self.data_->children[i] = std::move(self.data_->children[i]).enter(childEnter);
    }
    return self;
}

Element Element::animate(this Element self, const Keyframes& kf, double progress01, Ease ease) {
    const double e = evalEase(ease, progress01);
    return std::move(self).style(kf.sample(e));
}

Element Element::animateWindow(this Element self, const Keyframes& kf, double startSeconds, double durationSeconds, Ease ease) {
    self.ensureUnique();
    self.data_->keyframesWindow = ElementData::KeyframesWindowState{
        .keyframes = kf,
        .startSeconds = startSeconds,
        .durationSeconds = std::max(1e-4, durationSeconds),
        .ease = ease,
    };
    return self;
}

Element Element::child(this Element self, Element c) {
    self.ensureUnique();
    self.data_->children.push_back(std::move(c));
    return self;
}

Element Element::children(this Element self, std::vector<Element> list) {
    self.ensureUnique();
    self.data_->children.reserve(self.data_->children.size() + list.size());
    for (auto& c : list) {
        self.data_->children.push_back(std::move(c));
    }
    return self;
}

ShadowLayout Element::solve(const CompileConfig& config) const {
    return solveLayout(*this, config);
}

stucanvas::svgx::SvgXDocument Element::toSvgXDocument(const CompileConfig& config) const {
    return compileToSvgX(*this, config);
}

stucanvas::modeling::SvgX2d Element::toSvgX2d(const CompileConfig& config) const {
    return compileToSvgX2d(*this, config);
}

// =========================================================================
// ShadowLayout Query Methods
// =========================================================================

namespace {

std::size_t countSolvedNodes(const SolvedNode& n) noexcept {
    std::size_t total = 1;
    for (const auto& c : n.children) {
        total += countSolvedNodes(c);
    }
    return total;
}

const SolvedNode* findSolvedById(const SolvedNode& n, std::string_view id) noexcept {
    if (!id.empty() && n.element && n.element->id == id) {
        return &n;
    }
    for (const auto& c : n.children) {
        if (const auto* hit = findSolvedById(c, id)) {
            return hit;
        }
    }
    return nullptr;
}

void collectSolvedNodes(const SolvedNode& n, std::vector<SolvedNodeInfo>& out) {
    SolvedNodeInfo info;
    if (n.element) {
        info.id = n.element->id;
    }
    info.bounds = n.bounds;
    info.contentBounds = n.contentBounds;
    info.childCount = n.children.size();
    out.push_back(std::move(info));
    for (const auto& c : n.children) {
        collectSolvedNodes(c, out);
    }
}

} // namespace

ShadowLayout::ShadowLayout(std::shared_ptr<ShadowLayoutData> data) : data_(std::move(data)) {}

double ShadowLayout::widthPx() const noexcept {
    return data_ ? data_->config.widthPx : 0.0;
}

double ShadowLayout::heightPx() const noexcept {
    return data_ ? data_->config.heightPx : 0.0;
}

std::size_t ShadowLayout::nodeCount() const noexcept {
    return data_ ? countSolvedNodes(data_->root) : 0U;
}

std::optional<LayoutRect> ShadowLayout::boundsOf(std::string_view id) const noexcept {
    if (!data_) return std::nullopt;
    if (const auto* n = findSolvedById(data_->root, id)) {
        return n->bounds;
    }
    return std::nullopt;
}

std::optional<SolvedNodeInfo> ShadowLayout::findById(std::string_view id) const {
    if (!data_) return std::nullopt;
    if (const auto* n = findSolvedById(data_->root, id)) {
        SolvedNodeInfo info;
        info.id = n->element ? n->element->id : std::string{};
        info.bounds = n->bounds;
        info.contentBounds = n->contentBounds;
        info.childCount = n->children.size();
        return info;
    }
    return std::nullopt;
}

std::vector<SolvedNodeInfo> ShadowLayout::allNodes() const {
    std::vector<SolvedNodeInfo> out;
    if (data_) {
        collectSolvedNodes(data_->root, out);
    }
    return out;
}

stucanvas::svgx::SvgXDocument ShadowLayout::toSvgXDocument() const {
    if (!data_) return stucanvas::svgx::SvgXDocument{};
    return detail::compileShadowLayoutToSvgX(*data_);
}

stucanvas::modeling::SvgX2d ShadowLayout::toSvgX2d() const {
    return stucanvas::modeling::SvgX2d(toSvgXDocument());
}

ShadowLayout solveLayout(const Element& root, const CompileConfig& config) {
    return ShadowLayout(detail::solveShadowTree(root, config));
}

stucanvas::svgx::SvgXDocument compileToSvgX(const Element& root, const CompileConfig& config) {
    return solveLayout(root, config).toSvgXDocument();
}

stucanvas::modeling::SvgX2d compileToSvgX2d(const Element& root, const CompileConfig& config) {
    return stucanvas::modeling::SvgX2d(compileToSvgX(root, config));
}

// =========================================================================
// Core Layout & HTML-Semantic Element Constructors
// =========================================================================

Element Box(std::vector<Element> children) {
    auto d = std::make_shared<ElementData>();
    d->kind = ElementKind::Container;
    d->style.display = Display::Flex;
    d->style.flexDirection = FlexDirection::Column;
    d->children = std::move(children);
    return Element(std::move(d));
}

Element Row(std::vector<Element> children) {
    auto d = std::make_shared<ElementData>();
    d->kind = ElementKind::Container;
    d->style.display = Display::Flex;
    d->style.flexDirection = FlexDirection::Row;
    d->style.align = Align::Center;
    d->children = std::move(children);
    return Element(std::move(d));
}

Element Column(std::vector<Element> children) {
    auto d = std::make_shared<ElementData>();
    d->kind = ElementKind::Container;
    d->style.display = Display::Flex;
    d->style.flexDirection = FlexDirection::Column;
    d->style.align = Align::Stretch;
    d->children = std::move(children);
    return Element(std::move(d));
}

Element Grid(std::vector<Element> children) {
    auto d = std::make_shared<ElementData>();
    d->kind = ElementKind::Container;
    d->style.display = Display::Grid;
    d->children = std::move(children);
    return Element(std::move(d));
}

Element Stack(std::vector<Element> children) {
    auto d = std::make_shared<ElementData>();
    d->kind = ElementKind::Container;
    d->style.display = Display::Stack;
    d->children = std::move(children);
    return Element(std::move(d));
}

Element Center(Element child) {
    auto d = std::make_shared<ElementData>();
    d->kind = ElementKind::Container;
    d->style.display = Display::Flex;
    d->style.flexDirection = FlexDirection::Column;
    d->style.justify = Justify::Center;
    d->style.align = Align::Center;
    d->children.push_back(std::move(child));
    return Element(std::move(d));
}

Element Spacer(double flexGrow) {
    auto d = std::make_shared<ElementData>();
    d->kind = ElementKind::Spacer;
    d->style.flexGrow = std::max(0.0, std::isfinite(flexGrow) ? flexGrow : 1.0);
    d->style.flexShrink = 1.0;
    return Element(std::move(d));
}

Element Divider(Color color, Length thickness) {
    return Box()
        .height(std::move(thickness))
        .width(Length::pct(100.0))
        .background(color);
}

// HTML semantic containers
Element Div(std::vector<Element> children) { return Box(std::move(children)); }
Element Section(std::vector<Element> children) { return Column(std::move(children)); }
Element Article(std::vector<Element> children) { return Column(std::move(children)); }
Element Header(std::vector<Element> children) { return Row(std::move(children)); }
Element Footer(std::vector<Element> children) { return Row(std::move(children)); }
Element Nav(std::vector<Element> children) { return Row(std::move(children)); }
Element Main(std::vector<Element> children) { return Column(std::move(children)); }
Element Aside(std::vector<Element> children) { return Column(std::move(children)); }
Element Figure(std::vector<Element> children) { return Column(std::move(children)).gap(Length::px(8.0)); }
Element Figcaption(std::string_view caption) {
    return Text(caption).fontSize(Length::px(13.0)).color(Color{"#A1A1AA"}).textAlign(TextAlign::Center);
}
Element Blockquote(std::string_view quote) {
    return Row(
        Box().width(Length::px(4.0)).background(Color{"#3B82F6"}).radius(Length::px(2.0)),
        Text(quote).fontSlant(FontSlant::Italic).lineHeight(1.55).color(Color{"#D4D4D8"}).grow(1.0)
    )
    .align(Align::Stretch)
    .gap(Length::px(14.0))
    .padding(Length::px(10.0), Length::px(16.0))
    .background(Color{255, 255, 255, 10})
    .radius(Length::px(8.0));
}
Element Hr(Color color, Length thickness) { return Divider(color, std::move(thickness)); }

// HTML Lists
Element Ul(std::vector<Element> items) {
    std::vector<Element> rows;
    rows.reserve(items.size());
    for (auto& item : items) {
        rows.push_back(
            Row(
                Box().size(Length::px(6.0)).radius(Length::px(3.0)).background(Color{"#60A5FA"}).margin(Length::px(7.0), Length::px(0.0), Length::px(0.0), Length::px(0.0)),
                std::move(item).grow(1.0)
            )
            .align(Align::Start)
            .gap(Length::px(10.0))
        );
    }
    return Column(std::move(rows)).gap(Length::px(6.0));
}

Element Ol(std::vector<Element> items) {
    std::vector<Element> rows;
    rows.reserve(items.size());
    for (std::size_t i = 0; i < items.size(); ++i) {
        rows.push_back(
            Row(
                Text(std::format("{}.", i + 1)).fontWeight(FontWeight::SemiBold).color(Color{"#60A5FA"}).minWidth(Length::px(22.0)),
                std::move(items[i]).grow(1.0)
            )
            .align(Align::Start)
            .gap(Length::px(8.0))
        );
    }
    return Column(std::move(rows)).gap(Length::px(6.0));
}

Element Li(std::string_view text) { return Text(text); }
Element Li(Element content) { return content; }

// HTML Table (auto-column aligned by layout solver)
Element Table(std::vector<Element> rows) {
    auto d = std::make_shared<ElementData>();
    d->kind = ElementKind::Container;
    d->style.display = Display::Table;
    d->style.width = Length::pct(100.0);
    d->style.border = BorderSpec{Length::px(1.0), Paint(Color{"#27272A"}), {}};
    d->style.radiusTopLeft = Length::px(12.0);
    d->style.radiusTopRight = Length::px(12.0);
    d->style.radiusBottomRight = Length::px(12.0);
    d->style.radiusBottomLeft = Length::px(12.0);
    d->style.overflow = Overflow::Hidden;

    // Flatten Thead / Tbody wrappers directly into Table rows
    for (auto& r : rows) {
        if (r.dataPtr() && r.dataPtr()->id == "__shadow_table_section__") {
            for (auto& sub : r.dataPtr()->children) {
                d->children.push_back(sub);
            }
        } else {
            d->children.push_back(std::move(r));
        }
    }
    return Element(std::move(d));
}

Element Thead(std::vector<Element> rows) {
    for (auto& r : rows) {
        r = std::move(r).background(Color{"#1E293B"});
    }
    return Column(std::move(rows)).id("__shadow_table_section__");
}

Element Tbody(std::vector<Element> rows) {
    return Column(std::move(rows)).id("__shadow_table_section__");
}

Element Tr(std::vector<Element> cells) {
    auto d = std::make_shared<ElementData>();
    d->kind = ElementKind::Container;
    d->style.display = Display::TableRow;
    d->children = std::move(cells);
    return Element(std::move(d));
}

Element Th(std::string_view label) {
    return Th(Text(label).fontSize(Length::px(13.0)).fontWeight(FontWeight::Bold).color(Color{"#E2E8F0"}));
}

Element Th(Element content) {
    return Box(std::move(content))
        .padding(Length::px(10.0), Length::px(14.0))
        .background(Color{"#1E293B"});
}

Element Td(std::string_view label) {
    return Td(Text(label).fontSize(Length::px(14.0)).color(Color{"#D4D4D8"}));
}

Element Td(Element content) {
    return Box(std::move(content))
        .padding(Length::px(10.0), Length::px(14.0));
}

// Typography
Element Text(std::string_view content) {
    auto d = std::make_shared<ElementData>();
    d->kind = ElementKind::Text;
    TextSpanData span;
    span.text = std::string(content);
    d->spans.push_back(std::move(span));
    return Element(std::move(d));
}

Element Heading(std::string_view content, std::uint8_t level) {
    double sizePx = 32.0;
    switch (level) {
        case 1: sizePx = 36.0; break;
        case 2: sizePx = 28.0; break;
        case 3: sizePx = 22.0; break;
        case 4: sizePx = 18.0; break;
        case 5: sizePx = 16.0; break;
        default: sizePx = 14.0; break;
    }
    return Text(content)
        .fontSize(Length::px(sizePx))
        .fontWeight(FontWeight::Bold)
        .lineHeight(1.2);
}

Element H1(std::string_view content) { return Heading(content, 1); }
Element H2(std::string_view content) { return Heading(content, 2); }
Element H3(std::string_view content) { return Heading(content, 3); }
Element H4(std::string_view content) { return Heading(content, 4); }
Element H5(std::string_view content) { return Heading(content, 5); }
Element H6(std::string_view content) { return Heading(content, 6); }

Element Paragraph(std::vector<Span> spans) {
    auto d = std::make_shared<ElementData>();
    d->kind = ElementKind::Text;
    d->spans.reserve(spans.size());
    for (const auto& s : spans) {
        if (s.dataPtr()) {
            d->spans.push_back(*s.dataPtr());
        }
    }
    return Element(std::move(d));
}

Element Paragraph(std::string_view content) {
    return Text(content).lineHeight(1.5);
}

Element P(std::string_view content) { return Paragraph(content); }

Element Pre(std::string_view code) {
    return Box(
        Text(code)
            .fontFamily("Monospace")
            .fontSize(Length::px(14.0))
            .lineHeight(1.5)
            .color(Color{"#E2E8F0"})
    )
    .padding(Length::px(14.0))
    .background(Color{"#0F172A"})
    .radius(Length::px(10.0))
    .border(Length::px(1.0), Color{"#334155"});
}

Element Code(std::string_view inlineCode) {
    return Box(
        Text(inlineCode)
            .fontFamily("Monospace")
            .fontSize(Length::px(13.0))
            .color(Color{"#93C5FD"})
    )
    .padding(Length::px(2.0), Length::px(7.0))
    .background(Color{"#1E293B"})
    .radius(Length::px(6.0));
}

Element CodeBlock(std::string_view code, std::string_view title) {
    std::vector<Element> items;
    if (!title.empty()) {
        items.push_back(
            Row(
                Box().size(Length::px(10.0)).radius(Length::px(5.0)).background(Color{"#EF4444"}),
                Box().size(Length::px(10.0)).radius(Length::px(5.0)).background(Color{"#F59E0B"}),
                Box().size(Length::px(10.0)).radius(Length::px(5.0)).background(Color{"#22C55E"}),
                Spacer(),
                Text(title).fontSize(Length::px(12.0)).color(Color{"#94A3B8"})
            )
            .gap(Length::px(6.0))
            .padding(Length::px(10.0), Length::px(14.0))
            .background(Color{"#1E293B"})
        );
    }
    items.push_back(
        Box(
            Text(code)
                .fontFamily("Monospace")
                .fontSize(Length::px(14.0))
                .lineHeight(1.5)
                .color(Color{"#E2E8F0"})
        )
        .padding(Length::px(16.0))
    );
    return Column(std::move(items))
        .background(Color{"#0F172A"})
        .radius(Length::px(12.0))
        .border(Length::px(1.0), Color{"#334155"})
        .clip(true);
}

Element Badge(std::string_view label) {
    return Box(
        Text(label)
            .fontSize(Length::px(12.0))
            .fontWeight(FontWeight::SemiBold)
    )
    .padding(Length::px(4.0), Length::px(10.0))
    .radius(Length::px(999.0))
    .background(Color{"#1E293B"})
    .color(Color{"#E2E8F0"})
    .align(Align::Center)
    .justify(Justify::Center);
}

Element Button(std::string_view label) {
    return Box(
        Text(label)
            .fontSize(Length::px(15.0))
            .fontWeight(FontWeight::SemiBold)
    )
    .padding(Length::px(10.0), Length::px(18.0))
    .radius(Length::px(10.0))
    .background(Color{"#2563EB"})
    .color(Color{"#FFFFFF"})
    .align(Align::Center)
    .justify(Justify::Center);
}

Element Progress(double value01) {
    auto d = std::make_shared<ElementData>();
    d->kind = ElementKind::Progress;
    d->progressValue01 = std::clamp(std::isfinite(value01) ? value01 : 0.0, 0.0, 1.0);
    d->style.height = Length::px(8.0);
    d->style.width = Length::pct(100.0);
    d->style.background = Paint(Color{"#27272A"});
    d->style.foreground = Paint(Color{"#3B82F6"});
    d->style.radiusTopLeft = Length::px(4.0);
    d->style.radiusTopRight = Length::px(4.0);
    d->style.radiusBottomRight = Length::px(4.0);
    d->style.radiusBottomLeft = Length::px(4.0);
    return Element(std::move(d));
}

Element Card(std::vector<Element> children) {
    return Column(std::move(children))
        .padding(Length::px(24.0))
        .gap(Length::px(16.0))
        .background(Color{"#18181B"})
        .radius(Length::px(16.0))
        .border(Length::px(1.0), Color{"#27272A"});
}

Element Svg(const stucanvas::modeling::SvgX2d& svg) {
    return Svg(svg.document());
}

Element Svg(const stucanvas::svgx::SvgXDocument& doc) {
    auto d = std::make_shared<ElementData>();
    d->kind = ElementKind::Svg;
    d->svgDoc = std::make_shared<stucanvas::svgx::SvgXDocument>(doc);
    d->style.imageFit = ImageFit::Contain;
    return Element(std::move(d));
}

Element Image(std::string_view filePath) {
    auto d = std::make_shared<ElementData>();
    d->kind = ElementKind::Image;
    d->imagePath = std::string(filePath);
    d->style.imageFit = ImageFit::Contain;
    return Element(std::move(d));
}

Element Img(std::string_view filePath) {
    return Image(filePath);
}

Element ImageBytes(std::vector<std::uint8_t> encodedBytes, stucanvas::svgx::SvgXImageKind kind) {
    auto d = std::make_shared<ElementData>();
    d->kind = ElementKind::Image;
    d->imageBytes = std::move(encodedBytes);
    d->imageKind = kind;
    d->style.imageFit = ImageFit::Contain;
    return Element(std::move(d));
}

Element Canvas(CanvasDrawFn drawFn) {
    auto d = std::make_shared<ElementData>();
    d->kind = ElementKind::Canvas;
    d->canvasDrawFn = std::move(drawFn);
    return Element(std::move(d));
}

Element Math(std::string_view typstMathExpr) {
    auto d = std::make_shared<ElementData>();
    d->kind = ElementKind::Math;
    d->typstSource = std::string(typstMathExpr);
    d->mathInline = false;
    d->style.imageFit = ImageFit::Contain;
    return Element(std::move(d));
}

Element InlineMath(std::string_view typstMathExpr) {
    auto d = std::make_shared<ElementData>();
    d->kind = ElementKind::Math;
    d->typstSource = std::string(typstMathExpr);
    d->mathInline = true;
    d->style.imageFit = ImageFit::Contain;
    return Element(std::move(d));
}

Element TypstBlock(std::string_view typstSource) {
    auto d = std::make_shared<ElementData>();
    d->kind = ElementKind::TypstBlock;
    d->typstSource = std::string(typstSource);
    d->style.imageFit = ImageFit::Contain;
    return Element(std::move(d));
}

} // namespace stucanvas::shadow
