#pragma once

// Note: standard library headers must be included in each translation unit's
// global module fragment (`module;`) before `module stucanvas.shadow;`.

namespace stucanvas::shadow {

enum class ElementKind : std::uint8_t {
    Container = 0,
    Text,
    Spacer,
    Progress,
    Svg,
    Image,
    Canvas,
    Math,
    TypstBlock
};

struct TextSpanData {
    std::string text{};
    std::optional<Color> color{};
    std::optional<Color> background{};
    std::optional<std::string> fontFamily{};
    std::optional<Length> fontSize{};
    std::optional<FontWeight> fontWeight{};
    std::optional<FontSlant> fontSlant{};
    std::optional<Length> letterSpacing{};
    std::optional<TextDecoration> decoration{};
};

struct StyleData {
    // Sizing
    std::optional<Length> width{};
    std::optional<Length> height{};
    std::optional<Length> minWidth{};
    std::optional<Length> maxWidth{};
    std::optional<Length> minHeight{};
    std::optional<Length> maxHeight{};
    std::optional<double> aspectRatio{};

    // Spacing
    std::optional<Length> paddingTop{};
    std::optional<Length> paddingRight{};
    std::optional<Length> paddingBottom{};
    std::optional<Length> paddingLeft{};

    std::optional<Length> marginTop{};
    std::optional<Length> marginRight{};
    std::optional<Length> marginBottom{};
    std::optional<Length> marginLeft{};

    // Layout
    std::optional<Display> display{};
    std::optional<FlexDirection> flexDirection{};
    std::optional<Length> rowGap{};
    std::optional<Length> columnGap{};
    std::optional<Justify> justify{};
    std::optional<Align> align{};
    std::optional<Align> alignSelf{};
    std::optional<double> flexGrow{};
    std::optional<double> flexShrink{};
    std::optional<Length> flexBasis{};
    std::optional<bool> flexWrap{};

    std::optional<std::vector<TrackSize>> gridColumns{};
    std::optional<std::vector<TrackSize>> gridRows{};
    std::optional<std::int32_t> gridColumn{};
    std::optional<std::int32_t> gridRow{};
    std::optional<std::int32_t> columnSpan{};
    std::optional<std::int32_t> rowSpan{};

    std::optional<PositionMode> position{};
    std::optional<Length> insetLeft{};
    std::optional<Length> insetTop{};
    std::optional<Length> insetRight{};
    std::optional<Length> insetBottom{};

    // Visual & Full Skia FX
    std::optional<Paint> background{};
    std::optional<Paint> foreground{};
    std::optional<Color> color{};
    std::optional<Length> radiusTopLeft{};
    std::optional<Length> radiusTopRight{};
    std::optional<Length> radiusBottomRight{};
    std::optional<Length> radiusBottomLeft{};
    std::optional<BorderSpec> border{};
    std::optional<ShadowSpec> shadow{};
    std::optional<double> opacity{};
    std::optional<bool> visible{};
    std::optional<stucanvas::svgx::SvgXBlendMode> blendMode{};
    std::optional<Length> blur{};
    std::optional<Length> backdropBlur{};
    std::optional<FilterSpec> filter{};
    std::optional<stucanvas::svgx::SvgXColorFilterBlend> tint{};
    std::optional<GlowSpec> glow{};
    std::optional<MorphologySpec> morphology{};
    std::optional<SketchySpec> sketchy{};
    std::optional<TrimPathSpec> trimPath{};
    std::optional<stucanvas::svgx::SvgXSamplingFilter> samplingFilter{};
    std::optional<Overflow> overflow{};
    std::optional<std::int32_t> zIndex{};

    // Transform
    std::optional<Length> translateX{};
    std::optional<Length> translateY{};
    std::optional<double> scaleX{};
    std::optional<double> scaleY{};
    std::optional<double> rotateDeg{};
    std::optional<double> skewXDeg{};
    std::optional<double> skewYDeg{};
    std::optional<double> originXNorm{};
    std::optional<double> originYNorm{};

    // Typography (inherited)
    std::optional<std::vector<std::string>> fontFamilies{};
    std::optional<Length> fontSize{};
    std::optional<FontWeight> fontWeight{};
    std::optional<FontSlant> fontSlant{};
    std::optional<double> lineHeight{};
    std::optional<Length> letterSpacing{};
    std::optional<TextAlign> textAlign{};
    std::optional<std::uint32_t> maxLines{};
    std::optional<TextOverflow> textOverflow{};
    std::optional<TextDecoration> textDecoration{};
    std::optional<Paint> textFill{};
    std::optional<TextStrokeSpec> textStroke{};
    std::optional<ShadowSpec> textShadow{};

    // Media
    std::optional<ImageFit> imageFit{};
};

namespace detail {
[[nodiscard]] std::uint64_t nextShadowElementInstanceId() noexcept;
} // namespace detail

struct ElementData {
    std::uint64_t uniqueInstanceId{detail::nextShadowElementInstanceId()};
    ElementKind kind{ElementKind::Container};
    std::string id{};
    std::string key{};
    StyleData style{};
    std::vector<Element> children{};

    // Text payload
    std::vector<TextSpanData> spans{};

    // Progress payload
    double progressValue01{0.0};

    // SVGX payload
    std::shared_ptr<stucanvas::svgx::SvgXDocument> svgDoc{};

    // Image payload
    std::string imagePath{};
    std::vector<std::uint8_t> imageBytes{};
    stucanvas::svgx::SvgXImageKind imageKind{stucanvas::svgx::SvgXImageKind::Png};

    // Procedural Canvas payload
    CanvasDrawFn canvasDrawFn{};

    // Math / Typst payload
    std::string typstSource{};
    bool mathInline{false};

    // Stateless Element-level Animation State (evaluated purely at compile time)
    struct WriteAnimState {
        bool useTimeWindow{false};
        double directProgress01{1.0};
        double startSeconds{0.0};
        double durationSeconds{1.0};
        Ease ease{Ease::InOutCubic};
        stucanvas::modeling::SvgXWriteAnimationConfig config{};
    };
    struct ClipRevealState {
        double progress01{1.0};
        RevealDirection direction{RevealDirection::LeftToRight};
    };
    struct MorphAnimState {
        Element target{};
        double progress01{0.0};
        stucanvas::modeling::SvgXMorphConfig config{};
    };
    struct KeyframesWindowState {
        Keyframes keyframes{};
        double startSeconds{0.0};
        double durationSeconds{1.0};
        Ease ease{Ease::InOutCubic};
    };

    std::optional<WriteAnimState> writeAnim{};
    std::optional<ClipRevealState> clipRevealAnim{};
    std::optional<MorphAnimState> morphAnim{};
    std::optional<EnterAnimDesc> enterAnim{};
    std::optional<KeyframesWindowState> keyframesWindow{};
};

// Resolved inherited typography + viewport context
struct ResolvedTextStyle {
    std::vector<std::string> fontFamilies{"Sans"};
    double fontSizePx{16.0};
    FontWeight fontWeight{FontWeight::Normal};
    FontSlant fontSlant{FontSlant::Upright};
    double lineHeight{1.35};
    double letterSpacingPx{0.0};
    Color color{250, 250, 250, 255};
    TextAlign textAlign{TextAlign::Left};
    std::uint32_t maxLines{0};
    TextOverflow textOverflow{TextOverflow::Clip};
    TextDecoration decoration{TextDecoration::None};
    std::optional<Paint> textFill{};
    std::optional<TextStrokeSpec> textStroke{};
    std::optional<ShadowSpec> textShadow{};
};

struct ResolvedLengthContext {
    double parentPx{0.0};
    double fontSizePx{16.0};
    double rootFontSizePx{16.0};
    double viewportWidthPx{1280.0};
    double viewportHeightPx{720.0};
};

namespace detail {
struct ImageProbeResult;
}

struct SolvedNode {
    std::shared_ptr<const ElementData> element{};
    LayoutRect bounds{};
    LayoutRect contentBounds{};
    double paddingTopPx{0.0};
    double paddingRightPx{0.0};
    double paddingBottomPx{0.0};
    double paddingLeftPx{0.0};
    double borderWidthPx{0.0};
    ResolvedTextStyle textStyle{};
    std::shared_ptr<stucanvas::svgx::SvgXDocument> resolvedSvg{};
    std::shared_ptr<detail::ImageProbeResult> resolvedImage{};
    double intrinsicWidthPx{0.0};
    double intrinsicHeightPx{0.0};
    std::vector<SolvedNode> children{};
};

struct ShadowLayoutData {
    CompileConfig config{};
    SolvedNode root{};
};

// =========================================================================
// Internal Helper Functions Across Translation Units
// =========================================================================

namespace detail {

[[nodiscard]] std::array<std::uint64_t, 2> measureStyleKey(const ResolvedTextStyle&, const ResolvedLengthContext&);
[[nodiscard]] double evalLengthPx(const Length& len, const ResolvedLengthContext& ctx) noexcept;
[[nodiscard]] std::optional<double> evalOptionalLengthPx(const std::optional<Length>& len,
                                                         const ResolvedLengthContext& ctx) noexcept;

void mergeStyleInto(StyleData& dst, const StyleData& src);

// Paint compiler shared between svgx.cpp and text.cpp (for gradient text fills & strokes!)
void compilePaintInto(const Paint& paint,
                      const LayoutRect& box,
                      stucanvas::svgx::SvgXPaint& outPaint,
                      stucanvas::svgx::SvgXSkiaAttrs& outSkia);

// Native SkParagraph text measurement & vector path extraction (stucanvas.shadow.text.cpp)
struct TextMeasureResult {
    double widthPx{0.0};
    double heightPx{0.0};
    double maxIntrinsicWidthPx{0.0};
};

[[nodiscard]] TextMeasureResult measureParagraphNative(const std::vector<TextSpanData>& spans,
                                                       const ResolvedTextStyle& baseStyle,
                                                       double maxWidthPx,
                                                       const ResolvedLengthContext& lenCtx);

[[nodiscard]] stucanvas::svgx::SvgXNode compileParagraphToSvgX(const std::vector<TextSpanData>& spans,
                                                               const ResolvedTextStyle& baseStyle,
                                                               const LayoutRect& contentBox,
                                                               const ResolvedLengthContext& lenCtx);

struct ImageProbeResult {
    double widthPx{0.0};
    double heightPx{0.0};
    std::vector<std::uint8_t> bytes{};
    stucanvas::svgx::SvgXImageKind kind{stucanvas::svgx::SvgXImageKind::Png};
    bool valid{false};
};

[[nodiscard]] ImageProbeResult probeImageFile(std::string_view filePath);
[[nodiscard]] ImageProbeResult probeImageBytes(const std::vector<std::uint8_t>& bytes,
                                               stucanvas::svgx::SvgXImageKind kind);
void clearGlyphCache() noexcept;

// Layout solver (stucanvas.shadow.layout.cpp)
[[nodiscard]] std::shared_ptr<ShadowLayoutData> solveShadowTree(const Element& root,
                                                                const CompileConfig& config);

// SVGX compiler (stucanvas.shadow.svgx.cpp)
[[nodiscard]] stucanvas::svgx::SvgXDocument compileShadowLayoutToSvgX(const ShadowLayoutData& layout);

} // namespace detail

} // namespace stucanvas::shadow
