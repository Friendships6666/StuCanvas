module;

#include "designated_init_only.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

export module stucanvas.shadow;

export import stucanvas.svgx;
export import stucanvas.modeling;

export namespace stucanvas::shadow {

// =========================================================================
// Units: Length, TrackSize, Angle, Duration, Color
// =========================================================================

enum class LengthUnit : std::uint8_t {
    Auto = 0,
    Px,
    Percent,
    Em,
    Rem,
    Vw,
    Vh,
    CalcAdd,
    CalcSub,
    CalcMin,
    CalcMax,
    CalcClamp
};

struct Length {
    LengthUnit unit{LengthUnit::Auto};
    double value{0.0};
    std::shared_ptr<const Length> lhs{};
    std::shared_ptr<const Length> rhs{};
    std::shared_ptr<const Length> third{};

    [[nodiscard]] constexpr bool isAuto() const noexcept { return unit == LengthUnit::Auto; }
    [[nodiscard]] constexpr bool isFixedPx() const noexcept { return unit == LengthUnit::Px; }

    [[nodiscard]] static Length autoLength() noexcept { return Length{}; }
    [[nodiscard]] static Length px(double v) noexcept { return Length{LengthUnit::Px, v}; }
    [[nodiscard]] static Length pct(double v) noexcept { return Length{LengthUnit::Percent, v}; }
    [[nodiscard]] static Length em(double v) noexcept { return Length{LengthUnit::Em, v}; }
    [[nodiscard]] static Length rem(double v) noexcept { return Length{LengthUnit::Rem, v}; }
    [[nodiscard]] static Length vw(double v) noexcept { return Length{LengthUnit::Vw, v}; }
    [[nodiscard]] static Length vh(double v) noexcept { return Length{LengthUnit::Vh, v}; }
};

[[nodiscard]] Length operator+(const Length& a, const Length& b);
[[nodiscard]] Length operator-(const Length& a, const Length& b);
[[nodiscard]] Length operator-(const Length& a);
[[nodiscard]] Length minLength(const Length& a, const Length& b);
[[nodiscard]] Length maxLength(const Length& a, const Length& b);
[[nodiscard]] Length clampLength(const Length& minVal, const Length& preferred, const Length& maxVal);

// Grid track sizing (distinct type so `1_fr` cannot be passed to `.width()`).
enum class TrackSizeKind : std::uint8_t {
    Auto = 0,
    Length,
    Fr
};

struct TrackSize {
    TrackSizeKind kind{TrackSizeKind::Auto};
    Length length{};
    double fr{0.0};

    TrackSize() = default;
    TrackSize(Length len) : kind(len.isAuto() ? TrackSizeKind::Auto : TrackSizeKind::Length), length(std::move(len)) {}

    [[nodiscard]] static TrackSize autoTrack() noexcept { return TrackSize{}; }
    [[nodiscard]] static TrackSize fraction(double value) noexcept {
        TrackSize t;
        t.kind = TrackSizeKind::Fr;
        t.fr = value;
        return t;
    }
};

struct Angle {
    double degrees{0.0};

    [[nodiscard]] static constexpr Angle fromDegrees(double deg) noexcept { return Angle{deg}; }
    [[nodiscard]] static constexpr Angle fromRadians(double rad) noexcept {
        return Angle{rad * 57.2957795130823208768};
    }
    [[nodiscard]] constexpr Angle operator-() const noexcept { return Angle{-degrees}; }
};

struct Duration {
    double seconds{0.0};

    [[nodiscard]] static constexpr Duration fromSeconds(double s) noexcept { return Duration{s}; }
    [[nodiscard]] static constexpr Duration fromMilliseconds(double ms) noexcept { return Duration{ms * 0.001}; }
};

struct Color {
    std::uint8_t r{0};
    std::uint8_t g{0};
    std::uint8_t b{0};
    std::uint8_t a{255};

    constexpr Color() noexcept = default;
    constexpr Color(std::uint8_t red, std::uint8_t green, std::uint8_t blue, std::uint8_t alpha = 255) noexcept
        : r(red), g(green), b(blue), a(alpha) {}
    constexpr Color(stucanvas::svgx::SvgXColor c) noexcept : r(c.r), g(c.g), b(c.b), a(c.a) {}
    Color(std::string_view hex);
    Color(const char* hex);

    [[nodiscard]] constexpr stucanvas::svgx::SvgXColor toSvgX() const noexcept {
        return stucanvas::svgx::SvgXColor{r, g, b, a};
    }
    [[nodiscard]] Color withAlpha(double alpha01) const noexcept;

    bool operator==(const Color&) const = default;
};

[[nodiscard]] Color rgb(std::uint8_t r, std::uint8_t g, std::uint8_t b) noexcept;
[[nodiscard]] Color rgba(std::uint8_t r, std::uint8_t g, std::uint8_t b, double alpha01) noexcept;
[[nodiscard]] Color hexColor(std::string_view hex);

// =========================================================================
// Paint & Shaders (Color, Linear/Radial/Conic Gradient, PerlinNoise, SkSL)
// =========================================================================

struct GradientStop {
    double offset{0.0};
    Color color{};
    bool operator==(const GradientStop&) const = default;
};

struct LinearGradient {
    double angleDeg{180.0}; // CSS convention: 180deg = top-to-bottom, 90deg = left-to-right
    std::vector<GradientStop> stops{};

    LinearGradient() = default;
    LinearGradient(Color start, Color end, double angleDegrees = 180.0);
    LinearGradient(double angleDegrees, std::initializer_list<GradientStop> gradientStops);
    LinearGradient(std::initializer_list<GradientStop> gradientStops, double angleDegrees = 180.0);
};

struct RadialGradient {
    double centerXNorm{0.5};
    double centerYNorm{0.5};
    double radiusNorm{0.5};
    std::vector<GradientStop> stops{};

    RadialGradient() = default;
    RadialGradient(Color inner, Color outer);
    RadialGradient(std::initializer_list<GradientStop> gradientStops,
                   double cxNorm = 0.5,
                   double cyNorm = 0.5,
                   double rNorm = 0.5);
};

// CSS conic-gradient -> Skia SweepGradient
struct ConicGradient {
    double centerXNorm{0.5};
    double centerYNorm{0.5};
    double startAngleDeg{0.0};
    double endAngleDeg{360.0};
    std::vector<GradientStop> stops{};

    ConicGradient() = default;
    ConicGradient(std::initializer_list<GradientStop> gradientStops,
                  double startDeg = 0.0,
                  double endDeg = 360.0,
                  double cxNorm = 0.5,
                  double cyNorm = 0.5);
};

struct PerlinNoiseSpec {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<PerlinNoiseSpec> designatedInitOnly{};
    bool fractal{true};
    double baseFreqX{0.02};
    double baseFreqY{0.02};
    std::int32_t numOctaves{4};
    double seed{0.0};
};

struct SkSLShaderSpec {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SkSLShaderSpec> designatedInitOnly{};
    std::string source{};
    std::vector<float> uniforms{};
};

struct Paint {
    std::variant<std::monostate, Color, LinearGradient, RadialGradient, ConicGradient, PerlinNoiseSpec, SkSLShaderSpec> value{};

    Paint() = default;
    Paint(Color c) : value(c) {}
    Paint(stucanvas::svgx::SvgXColor c) : value(Color(c)) {}
    Paint(std::string_view hex) : value(Color(hex)) {}
    Paint(const char* hex) : value(Color(hex)) {}
    Paint(LinearGradient grad) : value(std::move(grad)) {}
    Paint(RadialGradient grad) : value(std::move(grad)) {}
    Paint(ConicGradient grad) : value(std::move(grad)) {}
    Paint(PerlinNoiseSpec noise) : value(std::move(noise)) {}
    Paint(SkSLShaderSpec sksl) : value(std::move(sksl)) {}

    [[nodiscard]] bool isNone() const noexcept { return std::holds_alternative<std::monostate>(value); }
};

// =========================================================================
// Layout, Typography & Full Skia/CSS Filter Enums & Value Structs
// =========================================================================

enum class Display : std::uint8_t {
    Flex = 0,
    Grid,
    Stack,
    Block,
    Table,
    TableRow,
    None
};

enum class FlexDirection : std::uint8_t {
    Row = 0,
    Column,
    RowReverse,
    ColumnReverse
};

enum class Justify : std::uint8_t {
    Start = 0,
    Center,
    End,
    SpaceBetween,
    SpaceAround,
    SpaceEvenly
};

enum class Align : std::uint8_t {
    Auto = 0,
    Start,
    Center,
    End,
    Stretch
};

enum class PositionMode : std::uint8_t {
    Relative = 0,
    Absolute
};

enum class Overflow : std::uint8_t {
    Visible = 0,
    Hidden
};

enum class FontWeight : std::uint16_t {
    Thin = 100,
    ExtraLight = 200,
    Light = 300,
    Normal = 400,
    Medium = 500,
    SemiBold = 600,
    Bold = 700,
    ExtraBold = 800,
    Black = 900
};

using Weight = FontWeight;

enum class FontSlant : std::uint8_t {
    Upright = 0,
    Italic,
    Oblique
};

enum class TextAlign : std::uint8_t {
    Left = 0,
    Center,
    Right,
    Justify
};

enum class TextOverflow : std::uint8_t {
    Clip = 0,
    Ellipsis
};

enum class TextDecoration : std::uint8_t {
    None = 0,
    Underline = 1,
    LineThrough = 2,
    Overline = 4
};

enum class ImageFit : std::uint8_t {
    Contain = 0,
    Cover,
    Fill,
    None
};

struct BorderSpec {
    Length width{Length::px(0.0)};
    Paint paint{};
    std::vector<double> dashArrayPx{};
};

struct ShadowSpec {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<ShadowSpec> designatedInitOnly{};
    Length offsetX{Length::px(0.0)};
    Length offsetY{Length::px(0.0)};
    Length blur{Length::px(0.0)};
    Color color{0, 0, 0, 96};
};

// CSS-aligned filter chain compiled into Skia ImageFilter / ColorMatrix
struct FilterSpec {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<FilterSpec> designatedInitOnly{};
    double blurPx{0.0};
    double brightness{1.0}; // 1.0 = identity
    double contrast{1.0};   // 1.0 = identity
    double saturate{1.0};   // 1.0 = identity, 0.0 = grayscale
    double grayscale{0.0};  // 0.0..1.0
    double sepia{0.0};      // 0.0..1.0
    double invert{0.0};     // 0.0..1.0
    double hueRotateDeg{0.0};
};

struct GlowSpec {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<GlowSpec> designatedInitOnly{};
    double sigmaPx{0.0};
    stucanvas::svgx::SvgXMaskBlurStyle style{stucanvas::svgx::SvgXMaskBlurStyle::Normal};
};

struct MorphologySpec {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<MorphologySpec> designatedInitOnly{};
    bool dilate{true};
    double radiusXPx{0.0};
    double radiusYPx{0.0};
};

struct SketchySpec {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SketchySpec> designatedInitOnly{};
    double segmentLengthPx{6.0};
    double deviationPx{1.5};
    std::uint32_t seed{0};
};

struct TrimPathSpec {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<TrimPathSpec> designatedInitOnly{};
    double startT{0.0};
    double stopT{1.0};
    bool inverted{false};
};

struct TextStrokeSpec {
    Length width{Length::px(0.0)};
    Paint paint{};
};

// =========================================================================
// Theme (Designated Initializers)
// =========================================================================

struct Theme {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<Theme> designatedInitOnly{};
    Color background{9, 9, 11, 255};
    Color surface{24, 24, 27, 255};
    Color surfaceElevated{39, 39, 42, 255};
    Color border{39, 39, 42, 255};
    Color primary{59, 130, 246, 255};
    Color success{74, 222, 128, 255};
    Color warning{250, 204, 21, 255};
    Color danger{248, 113, 113, 255};
    Color text{250, 250, 250, 255};
    Color muted{161, 161, 170, 255};
    Length radius{Length::px(12.0)};
    Length spacing{Length::px(8.0)};
    Length baseFontSize{Length::px(16.0)};
    std::string fontFamily{"Sans"};
    std::string monoFontFamily{"Monospace"};
};

[[nodiscard]] Theme darkTheme();
[[nodiscard]] Theme lightTheme();

// =========================================================================
// Style (FBIP Reusable Style Object)
// =========================================================================

struct StyleData;

class Style {
public:
    Style();
    Style(const Style&) = default;
    Style(Style&&) noexcept = default;
    Style& operator=(const Style&) = default;
    Style& operator=(Style&&) noexcept = default;
    ~Style() = default;

    // Sizing
    [[nodiscard]] Style width(this Style self, Length value);
    [[nodiscard]] Style height(this Style self, Length value);
    [[nodiscard]] Style size(this Style self, Length widthAndHeight);
    [[nodiscard]] Style size(this Style self, Length w, Length h);
    [[nodiscard]] Style fill(this Style self);
    [[nodiscard]] Style minWidth(this Style self, Length value);
    [[nodiscard]] Style maxWidth(this Style self, Length value);
    [[nodiscard]] Style minHeight(this Style self, Length value);
    [[nodiscard]] Style maxHeight(this Style self, Length value);
    [[nodiscard]] Style aspectRatio(this Style self, double ratio);

    // Spacing
    [[nodiscard]] Style padding(this Style self, Length all);
    [[nodiscard]] Style padding(this Style self, Length vertical, Length horizontal);
    [[nodiscard]] Style padding(this Style self, Length top, Length right, Length bottom, Length left);
    [[nodiscard]] Style paddingX(this Style self, Length value);
    [[nodiscard]] Style paddingY(this Style self, Length value);
    [[nodiscard]] Style margin(this Style self, Length all);
    [[nodiscard]] Style margin(this Style self, Length vertical, Length horizontal);
    [[nodiscard]] Style margin(this Style self, Length top, Length right, Length bottom, Length left);

    // Layout: Flex / Grid / Position (with CSS-aligned aliases)
    [[nodiscard]] Style display(this Style self, Display mode);
    [[nodiscard]] Style direction(this Style self, FlexDirection dir);
    [[nodiscard]] Style flexDirection(this Style self, FlexDirection dir);
    [[nodiscard]] Style gap(this Style self, Length value);
    [[nodiscard]] Style rowGap(this Style self, Length value);
    [[nodiscard]] Style columnGap(this Style self, Length value);
    [[nodiscard]] Style justify(this Style self, Justify value);
    [[nodiscard]] Style justifyContent(this Style self, Justify value);
    [[nodiscard]] Style align(this Style self, Align value);
    [[nodiscard]] Style alignItems(this Style self, Align value);
    [[nodiscard]] Style alignSelf(this Style self, Align value);
    [[nodiscard]] Style grow(this Style self, double factor);
    [[nodiscard]] Style flexGrow(this Style self, double factor);
    [[nodiscard]] Style shrink(this Style self, double factor);
    [[nodiscard]] Style flexShrink(this Style self, double factor);
    [[nodiscard]] Style basis(this Style self, Length value);
    [[nodiscard]] Style flexBasis(this Style self, Length value);
    [[nodiscard]] Style wrap(this Style self, bool enabled);
    [[nodiscard]] Style flexWrap(this Style self, bool enabled);
    [[nodiscard]] Style columns(this Style self, std::initializer_list<TrackSize> tracks);
    [[nodiscard]] Style columns(this Style self, std::vector<TrackSize> tracks);
    [[nodiscard]] Style gridTemplateColumns(this Style self, std::initializer_list<TrackSize> tracks);
    [[nodiscard]] Style rows(this Style self, std::initializer_list<TrackSize> tracks);
    [[nodiscard]] Style rows(this Style self, std::vector<TrackSize> tracks);
    [[nodiscard]] Style gridTemplateRows(this Style self, std::initializer_list<TrackSize> tracks);
    [[nodiscard]] Style gridColumn(this Style self, std::int32_t oneBasedCol);
    [[nodiscard]] Style gridRow(this Style self, std::int32_t oneBasedRow);
    [[nodiscard]] Style columnSpan(this Style self, std::int32_t span);
    [[nodiscard]] Style rowSpan(this Style self, std::int32_t span);
    [[nodiscard]] Style position(this Style self, PositionMode mode);
    [[nodiscard]] Style left(this Style self, Length value);
    [[nodiscard]] Style top(this Style self, Length value);
    [[nodiscard]] Style right(this Style self, Length value);
    [[nodiscard]] Style bottom(this Style self, Length value);

    // Visual Appearance & Full Skia FX (with CSS-aligned aliases)
    [[nodiscard]] Style background(this Style self, Paint paint);
    [[nodiscard]] Style backgroundColor(this Style self, Color c);
    [[nodiscard]] Style color(this Style self, Color c);
    [[nodiscard]] Style radius(this Style self, Length all);
    [[nodiscard]] Style radius(this Style self, Length tl, Length tr, Length br, Length bl);
    [[nodiscard]] Style borderRadius(this Style self, Length all);
    [[nodiscard]] Style borderRadius(this Style self, Length tl, Length tr, Length br, Length bl);
    [[nodiscard]] Style border(this Style self, Length width, Paint paint);
    [[nodiscard]] Style borderDashed(this Style self, Length width, Paint paint, std::vector<double> dashArrayPx);
    [[nodiscard]] Style shadow(this Style self, ShadowSpec spec);
    [[nodiscard]] Style boxShadow(this Style self, ShadowSpec spec);
    [[nodiscard]] Style opacity(this Style self, double alpha01);
    [[nodiscard]] Style visibility(this Style self, bool visible);
    [[nodiscard]] Style blendMode(this Style self, stucanvas::svgx::SvgXBlendMode mode);
    [[nodiscard]] Style blur(this Style self, Length sigma);
    [[nodiscard]] Style backdropBlur(this Style self, Length sigma);
    [[nodiscard]] Style filter(this Style self, FilterSpec spec);
    [[nodiscard]] Style tint(this Style self, Color color, stucanvas::svgx::SvgXBlendMode mode = stucanvas::svgx::SvgXBlendMode::SrcIn);
    [[nodiscard]] Style glow(this Style self, GlowSpec spec);
    [[nodiscard]] Style morphology(this Style self, MorphologySpec spec);
    [[nodiscard]] Style sketchy(this Style self, SketchySpec spec);
    [[nodiscard]] Style trimPath(this Style self, TrimPathSpec spec);
    [[nodiscard]] Style imageSampling(this Style self, stucanvas::svgx::SvgXSamplingFilter filterMode);
    [[nodiscard]] Style clip(this Style self, bool enabled);
    [[nodiscard]] Style overflow(this Style self, Overflow mode);
    [[nodiscard]] Style zIndex(this Style self, std::int32_t z);

    // Transform
    [[nodiscard]] Style translate(this Style self, Length x, Length y);
    [[nodiscard]] Style translateX(this Style self, Length x);
    [[nodiscard]] Style translateY(this Style self, Length y);
    [[nodiscard]] Style scale(this Style self, double uniform);
    [[nodiscard]] Style scale(this Style self, double sx, double sy);
    [[nodiscard]] Style rotate(this Style self, Angle angle);
    [[nodiscard]] Style skew(this Style self, Angle skewX, Angle skewY);
    [[nodiscard]] Style transformOrigin(this Style self, double originXNorm, double originYNorm);

    // Typography (inherited down the tree)
    [[nodiscard]] Style fontFamily(this Style self, std::string_view family);
    [[nodiscard]] Style fontFamily(this Style self, std::initializer_list<std::string_view> families);
    [[nodiscard]] Style fontSize(this Style self, Length size);
    [[nodiscard]] Style fontWeight(this Style self, FontWeight weight);
    [[nodiscard]] Style fontSlant(this Style self, FontSlant slant);
    [[nodiscard]] Style lineHeight(this Style self, double multiplier);
    [[nodiscard]] Style letterSpacing(this Style self, Length spacing);
    [[nodiscard]] Style textAlign(this Style self, TextAlign align);
    [[nodiscard]] Style maxLines(this Style self, std::uint32_t count);
    [[nodiscard]] Style textOverflow(this Style self, TextOverflow mode);
    [[nodiscard]] Style decoration(this Style self, TextDecoration deco);
    [[nodiscard]] Style textFill(this Style self, Paint paint);
    [[nodiscard]] Style textStroke(this Style self, Length width, Paint paint);
    [[nodiscard]] Style textShadow(this Style self, ShadowSpec spec);

    // Merge another Style on top of this Style
    [[nodiscard]] Style merge(this Style self, const Style& overlay);

    [[nodiscard]] const std::shared_ptr<StyleData>& dataPtr() const noexcept { return data_; }

private:
    void ensureUnique();
    std::shared_ptr<StyleData> data_;
};

// =========================================================================
// Rich Text Span
// =========================================================================

struct TextSpanData;

class Span {
public:
    explicit Span(std::string_view text);
    Span(const Span&) = default;
    Span(Span&&) noexcept = default;
    Span& operator=(const Span&) = default;
    Span& operator=(Span&&) noexcept = default;
    ~Span() = default;

    [[nodiscard]] Span color(this Span self, Color c);
    [[nodiscard]] Span background(this Span self, Color c);
    [[nodiscard]] Span fontFamily(this Span self, std::string_view family);
    [[nodiscard]] Span fontSize(this Span self, Length size);
    [[nodiscard]] Span fontWeight(this Span self, FontWeight w);
    [[nodiscard]] Span weight(this Span self, FontWeight w);
    [[nodiscard]] Span fontSlant(this Span self, FontSlant slant);
    [[nodiscard]] Span italic(this Span self);
    [[nodiscard]] Span letterSpacing(this Span self, Length spacing);
    [[nodiscard]] Span decoration(this Span self, TextDecoration deco);

    [[nodiscard]] const std::shared_ptr<TextSpanData>& dataPtr() const noexcept { return data_; }

private:
    void ensureUnique();
    std::shared_ptr<TextSpanData> data_;
};

// =========================================================================
// Compile / Solve Configuration & Layout Result
// =========================================================================

struct CompileConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<CompileConfig> designatedInitOnly{};
    double widthPx{1280.0};
    double heightPx{720.0};
    double rootFontSizePx{16.0};
    std::string defaultFontFamily{"Sans"};
    bool includeBackgroundRect{false};
    Color canvasBackground{0, 0, 0, 0};
    double timeSeconds{0.0}; // Stateless evaluation timestamp for window-based animations
};

// =========================================================================
// Stateless Element-Level Animations (Coarse-Grained, Zero History State)
// =========================================================================

enum class Ease : std::uint8_t {
    Linear = 0,
    InQuad,
    OutQuad,
    InOutQuad,
    InCubic,
    OutCubic,
    InOutCubic,
    OutBack,
    OutElastic,
    SmoothStep
};

[[nodiscard]] double evalEase(Ease ease, double t01) noexcept;

enum class RevealDirection : std::uint8_t {
    LeftToRight = 0,
    RightToLeft,
    TopToBottom,
    BottomToTop,
    CenterOut
};

enum class EnterKind : std::uint8_t {
    Fade = 0,
    SlideUp,
    SlideDown,
    SlideLeft,
    SlideRight,
    ScalePop,
    BlurIn,
    WipeRight,
    WipeDown,
    WipeCenter,
    Write
};

struct EnterAnimDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<EnterAnimDesc> designatedInitOnly{};
    double startSeconds{0.0};
    double durationSeconds{0.6};
    EnterKind kind{EnterKind::SlideUp};
    Ease ease{Ease::OutCubic};
    double distancePx{28.0};
    double fromScale{0.88};
    double maxBlurPx{14.0};
    stucanvas::modeling::SvgXWriteAnimationConfig writeConfig{};
};

struct StaggerDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<StaggerDesc> designatedInitOnly{};
    double startSeconds{0.0};
    double stepSeconds{0.10};
    double durationSeconds{0.55};
    EnterKind kind{EnterKind::SlideUp};
    Ease ease{Ease::OutCubic};
    double distancePx{24.0};
    double fromScale{0.90};
};

struct WriteAnimWindowDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<WriteAnimWindowDesc> designatedInitOnly{};
    double startSeconds{0.0};
    double durationSeconds{1.0};
    Ease ease{Ease::InOutCubic};
    stucanvas::modeling::SvgXWriteAnimationConfig config{};
};

struct KeyframesData;

class Keyframes {
public:
    Keyframes();
    Keyframes(const Keyframes&) = default;
    Keyframes(Keyframes&&) noexcept = default;
    Keyframes& operator=(const Keyframes&) = default;
    Keyframes& operator=(Keyframes&&) noexcept = default;
    ~Keyframes() = default;

    [[nodiscard]] Keyframes at(this Keyframes self, double stop01, Style style);
    [[nodiscard]] Style sample(double progress01) const;

    [[nodiscard]] const std::shared_ptr<KeyframesData>& dataPtr() const noexcept { return data_; }

private:
    void ensureUnique();
    std::shared_ptr<KeyframesData> data_;
};

// Optional read-only telemetry for the silent internal incremental compilation cache
struct ShadowCacheStats {
    std::uint64_t subtreeHits{0};
    std::uint64_t subtreeMisses{0};
    std::size_t cachedSubtrees{0};
};

[[nodiscard]] ShadowCacheStats shadowCacheStats() noexcept;
void clearShadowCache() noexcept;

struct LayoutRect {
    double xPx{0.0};
    double yPx{0.0};
    double widthPx{0.0};
    double heightPx{0.0};

    [[nodiscard]] constexpr double rightPx() const noexcept { return xPx + widthPx; }
    [[nodiscard]] constexpr double bottomPx() const noexcept { return yPx + heightPx; }
    [[nodiscard]] constexpr double centerXPx() const noexcept { return xPx + widthPx * 0.5; }
    [[nodiscard]] constexpr double centerYPx() const noexcept { return yPx + heightPx * 0.5; }
};

struct SolvedNodeInfo {
    std::string id{};
    LayoutRect bounds{};
    LayoutRect contentBounds{};
    std::size_t childCount{0};
};

struct ShadowLayoutData;

class ShadowLayout {
public:
    ShadowLayout() = default;
    explicit ShadowLayout(std::shared_ptr<ShadowLayoutData> data);

    [[nodiscard]] double widthPx() const noexcept;
    [[nodiscard]] double heightPx() const noexcept;
    [[nodiscard]] std::size_t nodeCount() const noexcept;
    [[nodiscard]] std::optional<LayoutRect> boundsOf(std::string_view id) const noexcept;
    [[nodiscard]] std::optional<SolvedNodeInfo> findById(std::string_view id) const;
    [[nodiscard]] std::vector<SolvedNodeInfo> allNodes() const;

    // Emit directly to SVGX for GraphicsHub rendering / modeling / animation
    [[nodiscard]] stucanvas::svgx::SvgXDocument toSvgXDocument() const;
    [[nodiscard]] stucanvas::modeling::SvgX2d toSvgX2d() const;

private:
    std::shared_ptr<ShadowLayoutData> data_;
};

// Procedural C++ vector canvas callback (C++ acts directly as JS/Canvas2D)
using CanvasDrawFn = std::function<void(const LayoutRect& contentBox, stucanvas::svgx::SvgXGroup& outGroup)>;

// =========================================================================
// Element (FBIP Copy-on-Write Declarative Tree Node)
// =========================================================================

struct ElementData;

struct PointCloudViewDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<PointCloudViewDesc> designatedInitOnly{};
    std::string title{};
    double widthPx{360.0};
    double heightPx{260.0};
    double pointRadiusPx{2.5};
    std::optional<Color> color{};
    bool showGrid{true};
    bool showAxes{true};
    double glowSigmaPx{0.0};
};

class Element {
public:
    Element();
    explicit Element(std::shared_ptr<ElementData> data);
    Element(const Element&) = default;
    Element(Element&&) noexcept = default;
    Element& operator=(const Element&) = default;
    Element& operator=(Element&&) noexcept = default;
    ~Element() = default;

    // Interval-arithmetic & modeling PointCloud factories (honors PointCloud's own Art)
    [[nodiscard]] static Element fromPointCloud(const stucanvas::modeling::PointCloud2d& cloud, const PointCloudViewDesc& desc = {});
    [[nodiscard]] static Element fromPointCloud(const stucanvas::modeling::PointCloud3d& cloud, const PointCloudViewDesc& desc = {});

    // Identity
    [[nodiscard]] Element id(this Element self, std::string_view nodeId);
    [[nodiscard]] Element key(this Element self, std::string_view nodeKey);

    // Style application
    [[nodiscard]] Element style(this Element self, const Style& s);
    [[nodiscard]] Element theme(this Element self, const Theme& t);

    // Sizing
    [[nodiscard]] Element width(this Element self, Length value);
    [[nodiscard]] Element height(this Element self, Length value);
    [[nodiscard]] Element size(this Element self, Length widthAndHeight);
    [[nodiscard]] Element size(this Element self, Length w, Length h);
    [[nodiscard]] Element fill(this Element self);
    [[nodiscard]] Element minWidth(this Element self, Length value);
    [[nodiscard]] Element maxWidth(this Element self, Length value);
    [[nodiscard]] Element minHeight(this Element self, Length value);
    [[nodiscard]] Element maxHeight(this Element self, Length value);
    [[nodiscard]] Element aspectRatio(this Element self, double ratio);

    // Spacing
    [[nodiscard]] Element padding(this Element self, Length all);
    [[nodiscard]] Element padding(this Element self, Length vertical, Length horizontal);
    [[nodiscard]] Element padding(this Element self, Length top, Length right, Length bottom, Length left);
    [[nodiscard]] Element paddingX(this Element self, Length value);
    [[nodiscard]] Element paddingY(this Element self, Length value);
    [[nodiscard]] Element margin(this Element self, Length all);
    [[nodiscard]] Element margin(this Element self, Length vertical, Length horizontal);
    [[nodiscard]] Element margin(this Element self, Length top, Length right, Length bottom, Length left);

    // Layout: Flex / Grid / Position (with CSS-aligned aliases)
    [[nodiscard]] Element display(this Element self, Display mode);
    [[nodiscard]] Element direction(this Element self, FlexDirection dir);
    [[nodiscard]] Element flexDirection(this Element self, FlexDirection dir);
    [[nodiscard]] Element gap(this Element self, Length value);
    [[nodiscard]] Element rowGap(this Element self, Length value);
    [[nodiscard]] Element columnGap(this Element self, Length value);
    [[nodiscard]] Element justify(this Element self, Justify value);
    [[nodiscard]] Element justifyContent(this Element self, Justify value);
    [[nodiscard]] Element align(this Element self, Align value);
    [[nodiscard]] Element alignItems(this Element self, Align value);
    [[nodiscard]] Element alignSelf(this Element self, Align value);
    [[nodiscard]] Element grow(this Element self, double factor);
    [[nodiscard]] Element flexGrow(this Element self, double factor);
    [[nodiscard]] Element shrink(this Element self, double factor);
    [[nodiscard]] Element flexShrink(this Element self, double factor);
    [[nodiscard]] Element basis(this Element self, Length value);
    [[nodiscard]] Element flexBasis(this Element self, Length value);
    [[nodiscard]] Element wrap(this Element self, bool enabled);
    [[nodiscard]] Element flexWrap(this Element self, bool enabled);
    [[nodiscard]] Element columns(this Element self, std::initializer_list<TrackSize> tracks);
    [[nodiscard]] Element columns(this Element self, std::vector<TrackSize> tracks);
    [[nodiscard]] Element gridTemplateColumns(this Element self, std::initializer_list<TrackSize> tracks);
    [[nodiscard]] Element rows(this Element self, std::initializer_list<TrackSize> tracks);
    [[nodiscard]] Element rows(this Element self, std::vector<TrackSize> tracks);
    [[nodiscard]] Element gridTemplateRows(this Element self, std::initializer_list<TrackSize> tracks);
    [[nodiscard]] Element gridColumn(this Element self, std::int32_t oneBasedCol);
    [[nodiscard]] Element gridRow(this Element self, std::int32_t oneBasedRow);
    [[nodiscard]] Element columnSpan(this Element self, std::int32_t span);
    [[nodiscard]] Element rowSpan(this Element self, std::int32_t span);
    [[nodiscard]] Element position(this Element self, PositionMode mode);
    [[nodiscard]] Element left(this Element self, Length value);
    [[nodiscard]] Element top(this Element self, Length value);
    [[nodiscard]] Element right(this Element self, Length value);
    [[nodiscard]] Element bottom(this Element self, Length value);

    // Visual Appearance & Full Skia FX (with CSS-aligned aliases)
    [[nodiscard]] Element background(this Element self, Paint paint);
    [[nodiscard]] Element backgroundColor(this Element self, Color c);
    [[nodiscard]] Element foreground(this Element self, Paint paint);
    [[nodiscard]] Element color(this Element self, Color c);
    [[nodiscard]] Element radius(this Element self, Length all);
    [[nodiscard]] Element radius(this Element self, Length tl, Length tr, Length br, Length bl);
    [[nodiscard]] Element borderRadius(this Element self, Length all);
    [[nodiscard]] Element borderRadius(this Element self, Length tl, Length tr, Length br, Length bl);
    [[nodiscard]] Element border(this Element self, Length width, Paint paint);
    [[nodiscard]] Element borderDashed(this Element self, Length width, Paint paint, std::vector<double> dashArrayPx);
    [[nodiscard]] Element shadow(this Element self, ShadowSpec spec);
    [[nodiscard]] Element boxShadow(this Element self, ShadowSpec spec);
    [[nodiscard]] Element opacity(this Element self, double alpha01);
    [[nodiscard]] Element visibility(this Element self, bool visible);
    [[nodiscard]] Element blendMode(this Element self, stucanvas::svgx::SvgXBlendMode mode);
    [[nodiscard]] Element blur(this Element self, Length sigma);
    [[nodiscard]] Element backdropBlur(this Element self, Length sigma);
    [[nodiscard]] Element filter(this Element self, FilterSpec spec);
    [[nodiscard]] Element tint(this Element self, Color color, stucanvas::svgx::SvgXBlendMode mode = stucanvas::svgx::SvgXBlendMode::SrcIn);
    [[nodiscard]] Element glow(this Element self, GlowSpec spec);
    [[nodiscard]] Element morphology(this Element self, MorphologySpec spec);
    [[nodiscard]] Element sketchy(this Element self, SketchySpec spec);
    [[nodiscard]] Element trimPath(this Element self, TrimPathSpec spec);
    [[nodiscard]] Element imageSampling(this Element self, stucanvas::svgx::SvgXSamplingFilter filterMode);
    [[nodiscard]] Element clip(this Element self, bool enabled);
    [[nodiscard]] Element overflow(this Element self, Overflow mode);
    [[nodiscard]] Element zIndex(this Element self, std::int32_t z);

    // Transform
    [[nodiscard]] Element translate(this Element self, Length x, Length y);
    [[nodiscard]] Element translateX(this Element self, Length x);
    [[nodiscard]] Element translateY(this Element self, Length y);
    [[nodiscard]] Element scale(this Element self, double uniform);
    [[nodiscard]] Element scale(this Element self, double sx, double sy);
    [[nodiscard]] Element rotate(this Element self, Angle angle);
    [[nodiscard]] Element skew(this Element self, Angle skewX, Angle skewY);
    [[nodiscard]] Element transformOrigin(this Element self, double originXNorm, double originYNorm);

    // Typography
    [[nodiscard]] Element fontFamily(this Element self, std::string_view family);
    [[nodiscard]] Element fontFamily(this Element self, std::initializer_list<std::string_view> families);
    [[nodiscard]] Element fontSize(this Element self, Length size);
    [[nodiscard]] Element fontWeight(this Element self, FontWeight weight);
    [[nodiscard]] Element fontSlant(this Element self, FontSlant slant);
    [[nodiscard]] Element lineHeight(this Element self, double multiplier);
    [[nodiscard]] Element letterSpacing(this Element self, Length spacing);
    [[nodiscard]] Element textAlign(this Element self, TextAlign align);
    [[nodiscard]] Element maxLines(this Element self, std::uint32_t count);
    [[nodiscard]] Element textOverflow(this Element self, TextOverflow mode);
    [[nodiscard]] Element decoration(this Element self, TextDecoration deco);
    [[nodiscard]] Element textFill(this Element self, Paint paint);
    [[nodiscard]] Element textStroke(this Element self, Length width, Paint paint);
    [[nodiscard]] Element textShadow(this Element self, ShadowSpec spec);

    // Media / Fit
    [[nodiscard]] Element fit(this Element self, ImageFit mode);

    // Stateless Element-Level Animations (FBIP, coarse-grained, zero history memory)
    [[nodiscard]] Element fadeIn(this Element self, double progress01, Ease ease = Ease::OutCubic);
    [[nodiscard]] Element fadeOut(this Element self, double progress01, Ease ease = Ease::InCubic);
    [[nodiscard]] Element slideIn(this Element self, double progress01, double offsetXPx, double offsetYPx, Ease ease = Ease::OutCubic);
    [[nodiscard]] Element scaleIn(this Element self, double progress01, double fromScale = 0.85, Ease ease = Ease::OutBack);
    [[nodiscard]] Element blurIn(this Element self, double progress01, double maxBlurPx = 14.0, Ease ease = Ease::OutCubic);
    [[nodiscard]] Element clipReveal(this Element self, double progress01, RevealDirection direction = RevealDirection::LeftToRight, Ease ease = Ease::OutCubic);
    [[nodiscard]] Element pulse(this Element self, double phase01, double minScale = 0.96, double maxScale = 1.04);
    [[nodiscard]] Element floatY(this Element self, double phase01, double amplitudePx = 6.0);
    [[nodiscard]] Element write(this Element self, double progress01, stucanvas::modeling::SvgXWriteAnimationConfig config = {});
    [[nodiscard]] Element writeWindow(this Element self, const WriteAnimWindowDesc& desc);
    [[nodiscard]] Element morphTo(this Element self, Element target, double progress01, stucanvas::modeling::SvgXMorphConfig config = {});
    [[nodiscard]] Element enter(this Element self, const EnterAnimDesc& desc);
    [[nodiscard]] Element staggerChildren(this Element self, const StaggerDesc& desc);
    [[nodiscard]] Element animate(this Element self, const Keyframes& kf, double progress01, Ease ease = Ease::Linear);
    [[nodiscard]] Element animateWindow(this Element self, const Keyframes& kf, double startSeconds, double durationSeconds, Ease ease = Ease::InOutCubic);

    // Tree composition
    [[nodiscard]] Element child(this Element self, Element c);
    [[nodiscard]] Element children(this Element self, std::vector<Element> list);

    // Direct solve & compile to SVGX
    [[nodiscard]] ShadowLayout solve(const CompileConfig& config = {}) const;
    [[nodiscard]] stucanvas::svgx::SvgXDocument toSvgXDocument(const CompileConfig& config = {}) const;
    [[nodiscard]] stucanvas::modeling::SvgX2d toSvgX2d(const CompileConfig& config = {}) const;

    [[nodiscard]] const std::shared_ptr<ElementData>& dataPtr() const noexcept { return data_; }

private:
    void ensureUnique();
    std::shared_ptr<ElementData> data_;
};

// =========================================================================
// Solve & Compile Free Functions
// =========================================================================

[[nodiscard]] ShadowLayout solveLayout(const Element& root, const CompileConfig& config = {});
[[nodiscard]] stucanvas::svgx::SvgXDocument compileToSvgX(const Element& root, const CompileConfig& config = {});
[[nodiscard]] stucanvas::modeling::SvgX2d compileToSvgX2d(const Element& root, const CompileConfig& config = {});

// =========================================================================
// Core Layout Containers & HTML-Semantic Aliases
// =========================================================================

[[nodiscard]] Element Box(std::vector<Element> children = {});
[[nodiscard]] Element Row(std::vector<Element> children = {});
[[nodiscard]] Element Column(std::vector<Element> children = {});
[[nodiscard]] Element Grid(std::vector<Element> children = {});
[[nodiscard]] Element Stack(std::vector<Element> children = {});
[[nodiscard]] Element Center(Element child);
[[nodiscard]] Element Spacer(double flexGrow = 1.0);
[[nodiscard]] Element Divider(Color color = Color{63, 63, 70, 255}, Length thickness = Length::px(1.0));

// HTML-semantic container primitives
[[nodiscard]] Element Div(std::vector<Element> children = {});
[[nodiscard]] Element Section(std::vector<Element> children = {});
[[nodiscard]] Element Article(std::vector<Element> children = {});
[[nodiscard]] Element Header(std::vector<Element> children = {});
[[nodiscard]] Element Footer(std::vector<Element> children = {});
[[nodiscard]] Element Nav(std::vector<Element> children = {});
[[nodiscard]] Element Main(std::vector<Element> children = {});
[[nodiscard]] Element Aside(std::vector<Element> children = {});
[[nodiscard]] Element Figure(std::vector<Element> children = {});
[[nodiscard]] Element Figcaption(std::string_view caption);
[[nodiscard]] Element Blockquote(std::string_view quote);
[[nodiscard]] Element Hr(Color color = Color{63, 63, 70, 255}, Length thickness = Length::px(1.0));

// HTML lists
[[nodiscard]] Element Ul(std::vector<Element> items = {});
[[nodiscard]] Element Ol(std::vector<Element> items = {});
[[nodiscard]] Element Li(std::string_view text);
[[nodiscard]] Element Li(Element content);

// HTML Table primitives (auto-column aligned)
[[nodiscard]] Element Table(std::vector<Element> rows = {});
[[nodiscard]] Element Thead(std::vector<Element> rows = {});
[[nodiscard]] Element Tbody(std::vector<Element> rows = {});
[[nodiscard]] Element Tr(std::vector<Element> cells = {});
[[nodiscard]] Element Th(std::string_view label);
[[nodiscard]] Element Th(Element content);
[[nodiscard]] Element Td(std::string_view label);
[[nodiscard]] Element Td(Element content);

// Variadic container constructors
template <typename... Children>
    requires (sizeof...(Children) > 0 && (std::is_convertible_v<Children, Element> && ...))
[[nodiscard]] Element Box(Children&&... children) {
    std::vector<Element> list;
    list.reserve(sizeof...(Children));
    (list.emplace_back(std::forward<Children>(children)), ...);
    return Box(std::move(list));
}

template <typename... Children>
    requires (sizeof...(Children) > 0 && (std::is_convertible_v<Children, Element> && ...))
[[nodiscard]] Element Row(Children&&... children) {
    std::vector<Element> list;
    list.reserve(sizeof...(Children));
    (list.emplace_back(std::forward<Children>(children)), ...);
    return Row(std::move(list));
}

template <typename... Children>
    requires (sizeof...(Children) > 0 && (std::is_convertible_v<Children, Element> && ...))
[[nodiscard]] Element Column(Children&&... children) {
    std::vector<Element> list;
    list.reserve(sizeof...(Children));
    (list.emplace_back(std::forward<Children>(children)), ...);
    return Column(std::move(list));
}

template <typename... Children>
    requires (sizeof...(Children) > 0 && (std::is_convertible_v<Children, Element> && ...))
[[nodiscard]] Element Grid(Children&&... children) {
    std::vector<Element> list;
    list.reserve(sizeof...(Children));
    (list.emplace_back(std::forward<Children>(children)), ...);
    return Grid(std::move(list));
}

template <typename... Children>
    requires (sizeof...(Children) > 0 && (std::is_convertible_v<Children, Element> && ...))
[[nodiscard]] Element Stack(Children&&... children) {
    std::vector<Element> list;
    list.reserve(sizeof...(Children));
    (list.emplace_back(std::forward<Children>(children)), ...);
    return Stack(std::move(list));
}

template <typename... Children>
    requires (sizeof...(Children) > 0 && (std::is_convertible_v<Children, Element> && ...))
[[nodiscard]] Element Div(Children&&... children) { return Box(std::forward<Children>(children)...); }

template <typename... Children>
    requires (sizeof...(Children) > 0 && (std::is_convertible_v<Children, Element> && ...))
[[nodiscard]] Element Section(Children&&... children) { return Column(std::forward<Children>(children)...); }

template <typename... Children>
    requires (sizeof...(Children) > 0 && (std::is_convertible_v<Children, Element> && ...))
[[nodiscard]] Element Article(Children&&... children) { return Column(std::forward<Children>(children)...); }

template <typename... Children>
    requires (sizeof...(Children) > 0 && (std::is_convertible_v<Children, Element> && ...))
[[nodiscard]] Element Header(Children&&... children) { return Row(std::forward<Children>(children)...); }

template <typename... Children>
    requires (sizeof...(Children) > 0 && (std::is_convertible_v<Children, Element> && ...))
[[nodiscard]] Element Footer(Children&&... children) { return Row(std::forward<Children>(children)...); }

template <typename... Children>
    requires (sizeof...(Children) > 0 && (std::is_convertible_v<Children, Element> && ...))
[[nodiscard]] Element Nav(Children&&... children) { return Row(std::forward<Children>(children)...); }

template <typename... Children>
    requires (sizeof...(Children) > 0 && (std::is_convertible_v<Children, Element> && ...))
[[nodiscard]] Element Main(Children&&... children) { return Column(std::forward<Children>(children)...); }

template <typename... Children>
    requires (sizeof...(Children) > 0 && (std::is_convertible_v<Children, Element> && ...))
[[nodiscard]] Element Aside(Children&&... children) { return Column(std::forward<Children>(children)...); }

template <typename... Children>
    requires (sizeof...(Children) > 0 && (std::is_convertible_v<Children, Element> && ...))
[[nodiscard]] Element Figure(Children&&... children) { return Column(std::forward<Children>(children)...); }

template <typename... Children>
    requires (sizeof...(Children) > 0 && (std::is_convertible_v<Children, Element> && ...))
[[nodiscard]] Element Ul(Children&&... children) {
    std::vector<Element> list;
    list.reserve(sizeof...(Children));
    (list.emplace_back(std::forward<Children>(children)), ...);
    return Ul(std::move(list));
}

template <typename... Children>
    requires (sizeof...(Children) > 0 && (std::is_convertible_v<Children, Element> && ...))
[[nodiscard]] Element Ol(Children&&... children) {
    std::vector<Element> list;
    list.reserve(sizeof...(Children));
    (list.emplace_back(std::forward<Children>(children)), ...);
    return Ol(std::move(list));
}

template <typename... Children>
    requires (sizeof...(Children) > 0 && (std::is_convertible_v<Children, Element> && ...))
[[nodiscard]] Element Table(Children&&... children) {
    std::vector<Element> list;
    list.reserve(sizeof...(Children));
    (list.emplace_back(std::forward<Children>(children)), ...);
    return Table(std::move(list));
}

template <typename... Children>
    requires (sizeof...(Children) > 0 && (std::is_convertible_v<Children, Element> && ...))
[[nodiscard]] Element Tr(Children&&... children) {
    std::vector<Element> list;
    list.reserve(sizeof...(Children));
    (list.emplace_back(std::forward<Children>(children)), ...);
    return Tr(std::move(list));
}

// Typography (HTML-aligned H1..H6, P, Pre, Code)
[[nodiscard]] Element Text(std::string_view content);
[[nodiscard]] Element Heading(std::string_view content, std::uint8_t level = 1);
[[nodiscard]] Element H1(std::string_view content);
[[nodiscard]] Element H2(std::string_view content);
[[nodiscard]] Element H3(std::string_view content);
[[nodiscard]] Element H4(std::string_view content);
[[nodiscard]] Element H5(std::string_view content);
[[nodiscard]] Element H6(std::string_view content);
[[nodiscard]] Element Paragraph(std::vector<Span> spans);
[[nodiscard]] Element Paragraph(std::string_view content);
[[nodiscard]] Element P(std::string_view content);
[[nodiscard]] Element Pre(std::string_view code);
[[nodiscard]] Element Code(std::string_view inlineCode);

template <typename... Spans>
    requires (sizeof...(Spans) > 0 && (std::is_convertible_v<Spans, Span> && ...))
[[nodiscard]] Element Paragraph(Spans&&... spans) {
    std::vector<Span> list;
    list.reserve(sizeof...(Spans));
    (list.emplace_back(std::forward<Spans>(spans)), ...);
    return Paragraph(std::move(list));
}

template <typename... Spans>
    requires (sizeof...(Spans) > 0 && (std::is_convertible_v<Spans, Span> && ...))
[[nodiscard]] Element P(Spans&&... spans) {
    return Paragraph(std::forward<Spans>(spans)...);
}

[[nodiscard]] Element CodeBlock(std::string_view code, std::string_view title = {});

// UI Primitives
[[nodiscard]] Element Badge(std::string_view label);
[[nodiscard]] Element Button(std::string_view label);
[[nodiscard]] Element Progress(double value01);
[[nodiscard]] Element Card(std::vector<Element> children = {});

template <typename... Children>
    requires (sizeof...(Children) > 0 && (std::is_convertible_v<Children, Element> && ...))
[[nodiscard]] Element Card(Children&&... children) {
    std::vector<Element> list;
    list.reserve(sizeof...(Children));
    (list.emplace_back(std::forward<Children>(children)), ...);
    return Card(std::move(list));
}

// Vector / Media / Procedural Canvas / Typst Math Bridge
[[nodiscard]] Element Svg(const stucanvas::modeling::SvgX2d& svg);
[[nodiscard]] Element Svg(const stucanvas::svgx::SvgXDocument& doc);
[[nodiscard]] Element Image(std::string_view filePath);
[[nodiscard]] Element Img(std::string_view filePath);
[[nodiscard]] Element ImageBytes(std::vector<std::uint8_t> encodedBytes,
                                 stucanvas::svgx::SvgXImageKind kind = stucanvas::svgx::SvgXImageKind::Png);
[[nodiscard]] Element Canvas(CanvasDrawFn drawFn);
[[nodiscard]] Element Math(std::string_view typstMathExpr);
[[nodiscard]] Element InlineMath(std::string_view typstMathExpr);
[[nodiscard]] Element TypstBlock(std::string_view typstSource);

// Compile a Typst math formula and extract its flattened tight-bounded vector outlines (SvgXPath-only).
[[nodiscard]] stucanvas::svgx::SvgXDocument compileTypstMathOutlines(
    std::string_view typstMathExpr,
    double fontSizePx = 24.0,
    Color color = Color(255, 255, 255, 255),
    bool inlineMode = true);

// =========================================================================
// Artistic & Data-Visualization Components (Decoupled Factory Library)
// =========================================================================

enum class CalloutKind : std::uint8_t {
    Info = 0,
    Tip,
    Warning,
    Danger
};

struct SparklineDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SparklineDesc> designatedInitOnly{};
    std::vector<double> values{};
    Color strokeColor{56, 189, 248, 255};
    double strokeWidthPx{2.5};
    bool fillArea{true};
    Color areaTopColor{56, 189, 248, 96};
    Color areaBottomColor{56, 189, 248, 0};
    bool highlightLastPoint{true};
    bool smoothCurve{true};
};

struct BarChartItem {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<BarChartItem> designatedInitOnly{};
    std::string label{};
    double value{0.0};
    std::optional<Color> color{};
};

struct BarChartDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<BarChartDesc> designatedInitOnly{};
    std::vector<BarChartItem> items{};
    Color defaultBarColor{59, 130, 246, 255};
    Color labelColor{161, 161, 170, 255};
    Color valueColor{244, 244, 245, 255};
    double barRadiusPx{6.0};
    double maxValue{0.0}; // 0 = auto from items
};

struct RingGaugeDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<RingGaugeDesc> designatedInitOnly{};
    double value01{0.0};
    double diameterPx{120.0};
    double thicknessPx{12.0};
    Color trackColor{39, 39, 42, 255};
    Color arcStartColor{59, 130, 246, 255};
    Color arcEndColor{56, 189, 248, 255};
    std::string centerText{};
    std::string subText{};
    bool glowArc{true};
};

struct StatCardDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<StatCardDesc> designatedInitOnly{};
    std::string label{};
    std::string value{};
    std::string delta{};
    Color deltaColor{74, 222, 128, 255};
    Color accentColor{59, 130, 246, 255};
    std::vector<double> sparklineValues{};
};

struct DotGridDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<DotGridDesc> designatedInitOnly{};
    double spacingPx{24.0};
    double dotRadiusPx{1.2};
    Color color{255, 255, 255, 26};
};

[[nodiscard]] Element GlassCard(std::vector<Element> children = {});

template <typename... Children>
    requires (sizeof...(Children) > 0 && (std::is_convertible_v<Children, Element> && ...))
[[nodiscard]] Element GlassCard(Children&&... children) {
    std::vector<Element> list;
    list.reserve(sizeof...(Children));
    (list.emplace_back(std::forward<Children>(children)), ...);
    return GlassCard(std::move(list));
}

[[nodiscard]] Element GradientText(std::string_view content, LinearGradient gradient);
[[nodiscard]] Element NeonText(std::string_view content, Color glowColor = Color{56, 189, 248, 255});
[[nodiscard]] Element Callout(CalloutKind kind, std::string_view title, std::string_view body);
[[nodiscard]] Element StatCard(const StatCardDesc& desc);
[[nodiscard]] Element Sparkline(const SparklineDesc& desc);
[[nodiscard]] Element BarChart(const BarChartDesc& desc);
[[nodiscard]] Element RingGauge(const RingGaugeDesc& desc);
[[nodiscard]] Element RadialGlow(Color color, Length diameter = Length::px(420.0));
[[nodiscard]] Element DotGrid(const DotGridDesc& desc = {});
[[nodiscard]] Element Tag(std::string_view label, Color accentColor = Color{59, 130, 246, 255});
[[nodiscard]] Element Avatar(std::string_view initials, Color bg = Color{59, 130, 246, 255}, Length diameter = Length::px(40.0));

// =========================================================================
// Scientific, Graph Theory, Statistical & Structured List Visualizations
// =========================================================================

enum class ColorMapKind : std::uint8_t {
    Viridis = 0,
    Plasma,
    Inferno,
    CoolWarm,
    Turbo
};

[[nodiscard]] Color sampleColorMap(ColorMapKind kind, double t01) noexcept;

// 1. Scientific LinePlot (multi-series curves, grid, axes, legend)
struct LineSeriesDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<LineSeriesDesc> designatedInitOnly{};
    std::string name{};
    std::vector<double> xs{}; // if empty, uses 0, 1, 2, ...
    std::vector<double> ys{};
    Color color{56, 189, 248, 255};
    double strokeWidthPx{2.4};
    bool smooth{true};
    bool fillArea{false};
    bool showMarkers{false};
    bool dashed{false};
};

struct LinePlotDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<LinePlotDesc> designatedInitOnly{};
    std::string title{};
    std::string xLabel{};
    std::string yLabel{};
    std::vector<LineSeriesDesc> series{};
    double heightPx{220.0};
    bool showGrid{true};
    bool showLegend{true};
    std::optional<double> yMin{};
    std::optional<double> yMax{};
};

// 2. Scientific ScatterPlot (multi-series points / bubbles)
struct ScatterSeriesDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<ScatterSeriesDesc> designatedInitOnly{};
    std::string name{};
    std::vector<double> xs{};
    std::vector<double> ys{};
    std::vector<double> radiiPx{}; // optional per-point bubble radius
    Color color{56, 189, 248, 255};
    double defaultRadiusPx{4.5};
    bool showTrendLine{false};
};

struct ScatterPlotDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<ScatterPlotDesc> designatedInitOnly{};
    std::string title{};
    std::string xLabel{};
    std::string yLabel{};
    std::vector<ScatterSeriesDesc> series{};
    double heightPx{220.0};
    bool showGrid{true};
    bool showLegend{true};
};

// 3. Scientific Heatmap (2D scalar matrix + perceptually uniform colormap + colorbar)
struct HeatmapDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<HeatmapDesc> designatedInitOnly{};
    std::string title{};
    std::vector<std::vector<double>> values{}; // rows x cols
    std::vector<std::string> rowLabels{};
    std::vector<std::string> colLabels{};
    ColorMapKind colorMap{ColorMapKind::Viridis};
    bool showValues{true};
    bool showColorBar{true};
    double cellGapPx{3.0};
    double cellRadiusPx{5.0};
    double heightPx{220.0};
};

// 4. Graph Theory Network Visualizer (Force-Directed / Circular / Manual)
enum class GraphLayoutKind : std::uint8_t {
    ForceDirected = 0,
    Circular,
    Manual
};

struct GraphNodeDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<GraphNodeDesc> designatedInitOnly{};
    std::string id{};
    std::string label{};
    std::optional<double> xNorm{}; // [0, 1] when Manual
    std::optional<double> yNorm{}; // [0, 1] when Manual
    double radiusPx{20.0};
    Color color{59, 130, 246, 255};
    bool highlighted{false};
};

struct GraphEdgeDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<GraphEdgeDesc> designatedInitOnly{};
    std::string from{};
    std::string to{};
    std::string label{};
    bool directed{true};
    bool curved{false};
    bool dashed{false};
    bool highlighted{false};
    Color color{148, 163, 184, 190};
    double strokeWidthPx{2.0};
};

struct GraphViewDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<GraphViewDesc> designatedInitOnly{};
    std::string title{};
    std::vector<GraphNodeDesc> nodes{};
    std::vector<GraphEdgeDesc> edges{};
    GraphLayoutKind layout{GraphLayoutKind::ForceDirected};
    double heightPx{260.0};
    std::uint32_t seed{42};
};

// 5. Statistical Histogram (+ optional Gaussian/KDE density curve & stats summary)
struct HistogramDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<HistogramDesc> designatedInitOnly{};
    std::string title{};
    std::vector<double> samples{};
    std::uint32_t binCount{12};
    Color barColor{56, 189, 248, 255};
    Color curveColor{250, 204, 21, 255};
    bool showDensityCurve{true};
    bool showSummary{true};
    double heightPx{200.0};
};

// 6. Statistical BoxPlot (auto-computed quartiles, whiskers, median, mean, outliers)
struct BoxPlotGroupDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<BoxPlotGroupDesc> designatedInitOnly{};
    std::string label{};
    std::vector<double> samples{};
    Color color{129, 140, 248, 255};
};

struct BoxPlotDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<BoxPlotDesc> designatedInitOnly{};
    std::string title{};
    std::vector<BoxPlotGroupDesc> groups{};
    double heightPx{210.0};
    bool showOutliers{true};
};

// 7. Radar / Spider Chart
struct RadarSeriesDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<RadarSeriesDesc> designatedInitOnly{};
    std::string name{};
    std::vector<double> values01{}; // normalized [0, 1] per axis
    Color color{56, 189, 248, 255};
};

struct RadarChartDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<RadarChartDesc> designatedInitOnly{};
    std::string title{};
    std::vector<std::string> axes{};
    std::vector<RadarSeriesDesc> series{};
    double diameterPx{200.0};
    std::uint32_t rings{4};
    bool showLegend{true};
};

// 8. Donut Chart
struct DonutSliceDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<DonutSliceDesc> designatedInitOnly{};
    std::string label{};
    double value{0.0};
    Color color{59, 130, 246, 255};
};

struct DonutChartDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<DonutChartDesc> designatedInitOnly{};
    std::string title{};
    std::vector<DonutSliceDesc> slices{};
    double diameterPx{156.0};
    double thicknessPx{22.0};
    std::string centerValue{};
    std::string centerLabel{};
    bool showLegend{true};
};

// 9. Refined Structured Lists: RankedList, KeyValueList, TimelineList
struct RankedItemDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<RankedItemDesc> designatedInitOnly{};
    std::string title{};
    std::string subtitle{};
    double value{0.0};
    std::string valueText{};
    std::string delta{};
    Color deltaColor{74, 222, 128, 255};
    Color barColor{56, 189, 248, 255};
};

struct RankedListDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<RankedListDesc> designatedInitOnly{};
    std::string title{};
    std::vector<RankedItemDesc> items{};
};

struct KeyValueItemDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<KeyValueItemDesc> designatedInitOnly{};
    std::string key{};
    std::string value{};
    std::optional<Color> valueColor{};
    std::string badge{};
    Color badgeColor{56, 189, 248, 255};
    bool monospace{false};
};

struct KeyValueListDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<KeyValueListDesc> designatedInitOnly{};
    std::string title{};
    std::vector<KeyValueItemDesc> items{};
};

enum class TimelineStatus : std::uint8_t {
    Completed = 0,
    Active,
    Pending
};

struct TimelineItemDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<TimelineItemDesc> designatedInitOnly{};
    std::string time{};
    std::string title{};
    std::string description{};
    TimelineStatus status{TimelineStatus::Completed};
    std::optional<Color> accentColor{};
};

struct TimelineListDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<TimelineListDesc> designatedInitOnly{};
    std::string title{};
    std::vector<TimelineItemDesc> items{};
};

[[nodiscard]] Element LinePlot(const LinePlotDesc& desc);
[[nodiscard]] Element ScatterPlot(const ScatterPlotDesc& desc);
[[nodiscard]] Element Heatmap(const HeatmapDesc& desc);
[[nodiscard]] Element GraphView(const GraphViewDesc& desc);
[[nodiscard]] Element Histogram(const HistogramDesc& desc);
[[nodiscard]] Element BoxPlot(const BoxPlotDesc& desc);
[[nodiscard]] Element RadarChart(const RadarChartDesc& desc);
[[nodiscard]] Element DonutChart(const DonutChartDesc& desc);
[[nodiscard]] Element RankedList(const RankedListDesc& desc);
[[nodiscard]] Element KeyValueList(const KeyValueListDesc& desc);
[[nodiscard]] Element TimelineList(const TimelineListDesc& desc);
[[nodiscard]] Element PointCloudView(const stucanvas::modeling::PointCloud2d& cloud, const PointCloudViewDesc& desc = {});
[[nodiscard]] Element PointCloudView(const stucanvas::modeling::PointCloud3d& cloud, const PointCloudViewDesc& desc = {});

// =========================================================================
// Type-safe Literals
// =========================================================================

inline const Length Auto = Length::autoLength();

inline namespace literals {

[[nodiscard]] inline Length operator""_px(long double v) noexcept { return Length::px(static_cast<double>(v)); }
[[nodiscard]] inline Length operator""_px(unsigned long long v) noexcept { return Length::px(static_cast<double>(v)); }

[[nodiscard]] inline Length operator""_pct(long double v) noexcept { return Length::pct(static_cast<double>(v)); }
[[nodiscard]] inline Length operator""_pct(unsigned long long v) noexcept { return Length::pct(static_cast<double>(v)); }

[[nodiscard]] inline Length operator""_em(long double v) noexcept { return Length::em(static_cast<double>(v)); }
[[nodiscard]] inline Length operator""_em(unsigned long long v) noexcept { return Length::em(static_cast<double>(v)); }

[[nodiscard]] inline Length operator""_rem(long double v) noexcept { return Length::rem(static_cast<double>(v)); }
[[nodiscard]] inline Length operator""_rem(unsigned long long v) noexcept { return Length::rem(static_cast<double>(v)); }

[[nodiscard]] inline Length operator""_vw(long double v) noexcept { return Length::vw(static_cast<double>(v)); }
[[nodiscard]] inline Length operator""_vw(unsigned long long v) noexcept { return Length::vw(static_cast<double>(v)); }

[[nodiscard]] inline Length operator""_vh(long double v) noexcept { return Length::vh(static_cast<double>(v)); }
[[nodiscard]] inline Length operator""_vh(unsigned long long v) noexcept { return Length::vh(static_cast<double>(v)); }

[[nodiscard]] inline TrackSize operator""_fr(long double v) noexcept { return TrackSize::fraction(static_cast<double>(v)); }
[[nodiscard]] inline TrackSize operator""_fr(unsigned long long v) noexcept { return TrackSize::fraction(static_cast<double>(v)); }

[[nodiscard]] inline Angle operator""_deg(long double v) noexcept { return Angle::fromDegrees(static_cast<double>(v)); }
[[nodiscard]] inline Angle operator""_deg(unsigned long long v) noexcept { return Angle::fromDegrees(static_cast<double>(v)); }

[[nodiscard]] inline Angle operator""_rad(long double v) noexcept { return Angle::fromRadians(static_cast<double>(v)); }
[[nodiscard]] inline Angle operator""_rad(unsigned long long v) noexcept { return Angle::fromRadians(static_cast<double>(v)); }

[[nodiscard]] inline Duration operator""_ms(long double v) noexcept { return Duration::fromMilliseconds(static_cast<double>(v)); }
[[nodiscard]] inline Duration operator""_ms(unsigned long long v) noexcept { return Duration::fromMilliseconds(static_cast<double>(v)); }

[[nodiscard]] inline Duration operator""_s(long double v) noexcept { return Duration::fromSeconds(static_cast<double>(v)); }
[[nodiscard]] inline Duration operator""_s(unsigned long long v) noexcept { return Duration::fromSeconds(static_cast<double>(v)); }

} // namespace literals

} // namespace stucanvas::shadow
