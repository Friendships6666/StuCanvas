module;

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

export module stucanvas.svgx;

export namespace stucanvas::svgx {

struct SvgXTransform {
    double sx{1.0};
    double ky{0.0};
    double kx{0.0};
    double sy{1.0};
    double tx{0.0};
    double ty{0.0};
    bool operator==(const SvgXTransform&) const = default;
};

struct SvgXRect {
    double minX{0.0};
    double minY{0.0};
    double maxX{0.0};
    double maxY{0.0};
    bool operator==(const SvgXRect&) const = default;
};

struct SvgXColor {
    std::uint8_t r{0};
    std::uint8_t g{0};
    std::uint8_t b{0};
    std::uint8_t a{255};
    bool operator==(const SvgXColor&) const = default;
};

struct SvgXGradientStop {
    double offset{0.0};
    SvgXColor color{};
    bool operator==(const SvgXGradientStop&) const = default;
};

enum class SvgXPaintKind : std::uint8_t {
    None = 0,
    Color = 1,
    LinearGradient = 2,
    RadialGradient = 3,
    Pattern = 4
};

enum class SvgXSpreadMethod : std::uint8_t { Pad = 0, Reflect = 1, Repeat = 2 };
enum class SvgXFillRule : std::uint8_t { NonZero = 0, EvenOdd = 1 };
enum class SvgXLineCap : std::uint8_t { Butt = 0, Round = 1, Square = 2 };
enum class SvgXLineJoin : std::uint8_t { Miter = 0, MiterClip = 1, Round = 2, Bevel = 3 };
enum class SvgXPaintOrder : std::uint8_t { FillAndStroke = 0, StrokeAndFill = 1 };
enum class SvgXShapeRendering : std::uint8_t { OptimizeSpeed = 0, CrispEdges = 1, GeometricPrecision = 2 };
enum class SvgXImageKind : std::uint8_t { Png = 0, Jpeg = 1, Gif = 2, Webp = 3, Svg = 4 };
enum class SvgXMaskKind : std::uint8_t { Luminance = 0, Alpha = 1 };
enum class SvgXPathVerb : std::uint8_t { MoveTo = 0, LineTo = 1, QuadTo = 2, CubicTo = 3, Close = 4, ConicTo = 5 };
enum class SvgXNodeKind : std::uint8_t { Group = 0, Path = 1, Image = 2, Text = 3 };

// Full Skia / SVG blend modes (matches SkBlendMode ordering).
enum class SvgXBlendMode : std::uint8_t {
    Clear = 0,
    Src,
    Dst,
    SrcOver,
    DstOver,
    SrcIn,
    DstIn,
    SrcOut,
    DstOut,
    SrcATop,
    DstATop,
    Xor,
    Plus,
    Modulate,
    Screen,
    Overlay,
    Darken,
    Lighten,
    ColorDodge,
    ColorBurn,
    HardLight,
    SoftLight,
    Difference,
    Exclusion,
    Multiply,
    Hue,
    Saturation,
    Color,
    Luminosity
};

enum class SvgXTileMode : std::uint8_t { Clamp = 0, Repeat = 1, Mirror = 2, Decal = 3 };

enum class SvgXMaskBlurStyle : std::uint8_t { Normal = 0, Solid = 1, Outer = 2, Inner = 3 };
enum class SvgXSamplingFilter : std::uint8_t { Nearest = 0, Linear = 1, Mitchell = 2, CatmullRom = 3 };
enum class SvgXMipmapMode : std::uint8_t { None = 0, Nearest = 1, Linear = 2 };
enum class SvgXGradientColorSpace : std::uint8_t {
    Destination = 0,
    SRGBLinear = 1,
    Lab = 2,
    OKLab = 3,
    LCH = 4,
    OKLCH = 5,
    SRGB = 6,
    HSL = 7,
    HWB = 8,
    DisplayP3 = 9
};

struct SvgXDropShadow {
    bool enabled{false};
    bool shadowOnly{false};
    double dx{0.0};
    double dy{0.0};
    double sigmaX{0.0};
    double sigmaY{0.0};
    SvgXColor color{0, 0, 0, 128};
    bool operator==(const SvgXDropShadow&) const = default;
};

struct SvgXMaskBlur {
    bool enabled{false};
    SvgXMaskBlurStyle style{SvgXMaskBlurStyle::Normal};
    double sigma{0.0};
    bool respectCTM{true};
    bool operator==(const SvgXMaskBlur&) const = default;
};

struct SvgXMorphology {
    bool enabled{false};
    bool dilate{true};
    double radiusX{0.0};
    double radiusY{0.0};
    bool operator==(const SvgXMorphology&) const = default;
};

struct SvgXMagnifier {
    bool enabled{false};
    SvgXRect lensBounds{};
    double zoomAmount{1.0};
    double inset{0.0};
    bool operator==(const SvgXMagnifier&) const = default;
};

struct SvgXConvolveMatrix {
    bool enabled{false};
    std::int32_t kernelWidth{0};
    std::int32_t kernelHeight{0};
    std::vector<float> kernel{};
    float gain{1.0f};
    float bias{0.0f};
    std::int32_t targetX{0};
    std::int32_t targetY{0};
    SvgXTileMode tileMode{SvgXTileMode::Clamp};
    bool convolveAlpha{true};
    bool operator==(const SvgXConvolveMatrix&) const = default;
};

struct SvgXColorFilterBlend {
    bool enabled{false};
    SvgXColor color{};
    SvgXBlendMode mode{SvgXBlendMode::SrcIn};
    bool operator==(const SvgXColorFilterBlend&) const = default;
};

struct SvgXHighContrast {
    bool enabled{false};
    bool grayscale{false};
    std::uint8_t invertStyle{0}; // 0=NoInvert, 1=InvertBrightness, 2=InvertLightness
    double contrast{0.0};
    bool operator==(const SvgXHighContrast&) const = default;
};

struct SvgXLightingColorFilter {
    bool enabled{false};
    SvgXColor mul{255, 255, 255, 255};
    SvgXColor add{0, 0, 0, 255};
    bool operator==(const SvgXLightingColorFilter&) const = default;
};

struct SvgXDiscretePathEffect {
    bool enabled{false};
    double segLength{0.0};
    double deviation{0.0};
    std::uint32_t seedAssist{0};
    bool operator==(const SvgXDiscretePathEffect&) const = default;
};

struct SvgXTrimPathEffect {
    bool enabled{false};
    double startT{0.0};
    double stopT{1.0};
    bool inverted{false};
    bool strokeOnly{false};
    bool operator==(const SvgXTrimPathEffect&) const = default;
};

struct SvgXPerlinNoise {
    bool enabled{false};
    bool fractal{true};
    double baseFreqX{0.0};
    double baseFreqY{0.0};
    std::int32_t numOctaves{1};
    double seed{0.0};
    std::int32_t tileWidth{0};
    std::int32_t tileHeight{0};
    bool operator==(const SvgXPerlinNoise&) const = default;
};

struct SvgXSweepGradient {
    bool enabled{false};
    double cx{0.0};
    double cy{0.0};
    double startAngle{0.0};
    double endAngle{360.0};
    SvgXTileMode tileMode{SvgXTileMode::Clamp};
    std::vector<SvgXGradientStop> stops{};
    SvgXTransform transform{};
    bool operator==(const SvgXSweepGradient&) const = default;
};

struct SvgXClipRRect {
    bool enabled{false};
    SvgXRect rect{};
    double rx{0.0};
    double ry{0.0};
    bool antiAlias{true};
    bool operator==(const SvgXClipRRect&) const = default;
};

// Skia-specific rendering attributes attached directly as plain data (no OOP).
struct SvgXSkiaAttrs {
    bool antiAlias{true};
    bool dither{false};
    bool saveLayer{false};
    std::int32_t zIndex{0};
    double alpha{1.0};
    SvgXBlendMode blendMode{SvgXBlendMode::SrcOver};

    // ImageFilters & Backdrop
    double blurSigmaX{0.0};
    double blurSigmaY{0.0};
    SvgXTileMode blurTileMode{SvgXTileMode::Clamp};
    double backdropBlurSigmaX{0.0};
    double backdropBlurSigmaY{0.0};
    double offsetDx{0.0};
    double offsetDy{0.0};
    SvgXDropShadow dropShadow{};
    SvgXMorphology morphology{};
    SvgXMagnifier magnifier{};
    SvgXConvolveMatrix convolveMatrix{};
    std::optional<SvgXRect> imageFilterCrop{};

    // MaskFilter
    SvgXMaskBlur maskBlur{};

    // ColorFilters
    std::optional<std::array<float, 20>> colorMatrix{};
    SvgXColorFilterBlend colorBlend{};
    SvgXHighContrast highContrast{};
    SvgXLightingColorFilter lightingColorFilter{};
    bool lumaToAlpha{false};
    bool srgbToLinearGamma{false};
    bool linearToSrgbGamma{false};

    // PathEffects
    double cornerRadius{0.0};
    SvgXDiscretePathEffect discretePath{};
    SvgXTrimPathEffect trimPath{};

    // Shaders & Gradients (mutually exclusive custom shader payload)
    struct SvgXSkSLShader {
        std::string source{};
        std::vector<float> uniforms{};
        bool operator==(const SvgXSkSLShader&) const = default;
    };
    using SvgXCustomShader = std::variant<std::monostate, SvgXSweepGradient, SvgXPerlinNoise, SvgXSkSLShader>;
    SvgXCustomShader customShader{};
    SvgXGradientColorSpace gradientColorSpace{SvgXGradientColorSpace::Destination};
    bool gradientInPremul{false};

    // Sampling & Clipping
    SvgXSamplingFilter samplingFilter{SvgXSamplingFilter::Linear};
    SvgXMipmapMode mipmapMode{SvgXMipmapMode::None};
    std::int32_t maxAniso{0};
    SvgXClipRRect clipRRect{};
    bool operator==(const SvgXSkiaAttrs&) const = default;
};

struct SvgXNode;
struct SvgXGroup;
struct SvgXDocument;

struct SvgXPaint {
    SvgXPaintKind kind{SvgXPaintKind::None};
    SvgXColor color{};
    double opacity{1.0};
    std::string id{};
    double x1{0.0};
    double y1{0.0};
    double x2{0.0};
    double y2{0.0};
    double cx{0.0};
    double cy{0.0};
    double r{0.0};
    double fx{0.0};
    double fy{0.0};
    double fr{0.0};
    SvgXRect patternRect{};
    std::vector<SvgXGroup> patternRoot;
    SvgXSpreadMethod spread{SvgXSpreadMethod::Pad};
    SvgXTransform transform{};
    std::vector<SvgXGradientStop> stops{};

    SvgXPaint();
    ~SvgXPaint();
    SvgXPaint(const SvgXPaint&);
    SvgXPaint& operator=(const SvgXPaint&);
    SvgXPaint(SvgXPaint&&) noexcept;
    SvgXPaint& operator=(SvgXPaint&&) noexcept;
    bool operator==(const SvgXPaint&) const;
};

struct SvgXFill {
    bool present{false};
    SvgXPaint paint{};
    double opacity{1.0};
    SvgXFillRule rule{SvgXFillRule::NonZero};
    bool operator==(const SvgXFill&) const = default;
};

struct SvgXStroke {
    bool present{false};
    SvgXPaint paint{};
    double width{1.0};
    double miterLimit{4.0};
    SvgXLineCap lineCap{SvgXLineCap::Butt};
    SvgXLineJoin lineJoin{SvgXLineJoin::Miter};
    double opacity{1.0};
    double dashOffset{0.0};
    std::vector<double> dasharray{};
    bool operator==(const SvgXStroke&) const = default;
};

struct SvgXPathSegment {
    SvgXPathVerb verb{SvgXPathVerb::MoveTo};
    double x0{0.0};
    double y0{0.0};
    double x1{0.0};
    double y1{0.0};
    double x2{0.0};
    double y2{0.0};
    double weight{1.0}; // rational weight for ConicTo
    bool operator==(const SvgXPathSegment&) const = default;
};

struct SvgXPath {
    std::vector<SvgXPathSegment> segments{};
    SvgXFill fill{};
    SvgXStroke stroke{};
    bool visible{true};
    SvgXPaintOrder paintOrder{SvgXPaintOrder::FillAndStroke};
    SvgXShapeRendering renderingMode{SvgXShapeRendering::GeometricPrecision};
    SvgXRect boundingBox{};
    SvgXRect absBoundingBox{};
    SvgXRect strokeBoundingBox{};
    SvgXRect absStrokeBoundingBox{};
    bool operator==(const SvgXPath&) const = default;
};

struct SvgXImage {
    SvgXImageKind kind{SvgXImageKind::Png};
    std::uint8_t renderingMode{0};
    bool visible{true};
    double width{0.0};
    double height{0.0};
    std::vector<std::uint8_t> bytes{};
    std::vector<SvgXDocument> subSvg;
    SvgXRect boundingBox{};
    SvgXRect absBoundingBox{};

    SvgXImage();
    ~SvgXImage();
    SvgXImage(const SvgXImage&);
    SvgXImage& operator=(const SvgXImage&);
    SvgXImage(SvgXImage&&) noexcept;
    SvgXImage& operator=(SvgXImage&&) noexcept;
    bool operator==(const SvgXImage&) const;
};

// =========================================================================
// SVG Filter Primitives (full usvg::filter coverage)
// =========================================================================

enum class SvgXFilterInputKind : std::uint8_t { SourceGraphic = 0, SourceAlpha = 1, Reference = 2 };

struct SvgXFilterInput {
    SvgXFilterInputKind kind{SvgXFilterInputKind::SourceGraphic};
    std::string reference{};
    bool operator==(const SvgXFilterInput&) const = default;
};

enum class SvgXFilterKind : std::uint8_t {
    Blend = 0,
    ColorMatrix = 1,
    ComponentTransfer = 2,
    Composite = 3,
    ConvolveMatrix = 4,
    DisplacementMap = 5,
    DropShadow = 6,
    Flood = 7,
    GaussianBlur = 8,
    Image = 9,
    DiffuseLighting = 10,
    SpecularLighting = 11,
    Merge = 12,
    Morphology = 13,
    Offset = 14,
    Tile = 15,
    Turbulence = 16
};

struct SvgXTransferFunction {
    std::uint8_t kind{0}; // 0=Identity, 1=Table, 2=Discrete, 3=Linear, 4=Gamma
    std::vector<double> values{};
    double slope{1.0};
    double intercept{0.0};
    double amplitude{1.0};
    double exponent{1.0};
    double offset{0.0};
    bool operator==(const SvgXTransferFunction&) const = default;
};

struct SvgXLightSource {
    std::uint8_t kind{0}; // 0=Distant, 1=Point, 2=Spot
    double azimuth{0.0};
    double elevation{0.0};
    double x{0.0};
    double y{0.0};
    double z{0.0};
    double pointsAtX{0.0};
    double pointsAtY{0.0};
    double pointsAtZ{0.0};
    double specularExponent{1.0};
    bool hasLimitingConeAngle{false};
    double limitingConeAngle{0.0};
    bool operator==(const SvgXLightSource&) const = default;
};

struct SvgXFilterPrimitive {
    SvgXRect rect{};
    std::uint8_t colorInterpolation{0}; // 0=SRGB, 1=LinearRGB
    std::string result{};
    SvgXFilterKind kind{SvgXFilterKind::GaussianBlur};

    SvgXFilterInput input1{};
    SvgXFilterInput input2{};
    std::vector<SvgXFilterInput> mergeInputs{};

    std::uint8_t modeOrOp{0};
    std::uint8_t edgeMode{0};
    std::uint8_t xChannel{0};
    std::uint8_t yChannel{0};
    bool flag0{false};

    double f0{0.0};
    double f1{0.0};
    double f2{0.0};
    double f3{0.0};
    std::int32_t i0{0};
    std::int32_t i1{0};
    std::uint32_t u0{0};
    std::uint32_t u1{0};

    SvgXColor color{};
    double opacity{1.0};
    std::vector<double> matrixValues{};

    SvgXTransferFunction funcR{};
    SvgXTransferFunction funcG{};
    SvgXTransferFunction funcB{};
    SvgXTransferFunction funcA{};

    SvgXLightSource lightSource{};
    std::vector<SvgXGroup> filterImageRoot;

    SvgXFilterPrimitive();
    ~SvgXFilterPrimitive();
    SvgXFilterPrimitive(const SvgXFilterPrimitive&);
    SvgXFilterPrimitive& operator=(const SvgXFilterPrimitive&);
    SvgXFilterPrimitive(SvgXFilterPrimitive&&) noexcept;
    SvgXFilterPrimitive& operator=(SvgXFilterPrimitive&&) noexcept;
    bool operator==(const SvgXFilterPrimitive&) const;
};

struct SvgXFilter {
    std::string id{};
    SvgXRect rect{};
    std::vector<SvgXFilterPrimitive> primitives{};
    bool operator==(const SvgXFilter&) const = default;
};

// =========================================================================
// SVG Text (full usvg::text coverage)
// =========================================================================

struct SvgXFontVariation {
    std::array<std::uint8_t, 4> tag{};
    double value{0.0};
    bool operator==(const SvgXFontVariation&) const = default;
};

struct SvgXFont {
    std::vector<std::string> families{};
    std::uint8_t style{0};
    std::uint8_t stretch{4};
    std::uint16_t weight{400};
    std::vector<SvgXFontVariation> variations{};
    bool operator==(const SvgXFont&) const = default;
};

struct SvgXTextDecorationStyle {
    bool present{false};
    SvgXFill fill{};
    SvgXStroke stroke{};
    bool operator==(const SvgXTextDecorationStyle&) const = default;
};

struct SvgXTextDecoration {
    SvgXTextDecorationStyle underline{};
    SvgXTextDecorationStyle overline{};
    SvgXTextDecorationStyle lineThrough{};
    bool operator==(const SvgXTextDecoration&) const = default;
};

struct SvgXBaselineShift {
    std::uint8_t kind{0}; // 0=Baseline, 1=Subscript, 2=Superscript, 3=Number
    double value{0.0};
    bool operator==(const SvgXBaselineShift&) const = default;
};

struct SvgXTextSpan {
    std::uint32_t start{0};
    std::uint32_t end{0};
    SvgXFill fill{};
    SvgXStroke stroke{};
    SvgXPaintOrder paintOrder{SvgXPaintOrder::FillAndStroke};
    SvgXFont font{};
    double fontSize{12.0};
    bool smallCaps{false};
    bool applyKerning{true};
    std::uint8_t opticalSizing{0};
    SvgXTextDecoration decoration{};
    std::uint8_t dominantBaseline{0};
    std::uint8_t alignmentBaseline{0};
    std::vector<SvgXBaselineShift> baselineShifts{};
    bool visible{true};
    double letterSpacing{0.0};
    double wordSpacing{0.0};
    bool hasTextLength{false};
    double textLength{0.0};
    std::uint8_t lengthAdjust{0};
    bool operator==(const SvgXTextSpan&) const = default;
};

struct SvgXTextPath {
    std::string id{};
    double startOffset{0.0};
    std::vector<SvgXPathSegment> segments{};
    bool operator==(const SvgXTextPath&) const = default;
};

struct SvgXTextChunk {
    bool hasX{false};
    bool hasY{false};
    double x{0.0};
    double y{0.0};
    std::uint8_t anchor{0};   // 0=Start, 1=Middle, 2=End
    std::uint8_t flowKind{0}; // 0=Linear, 1=Path
    SvgXTextPath textPath{};
    std::string text{};
    std::vector<SvgXTextSpan> spans{};
    bool operator==(const SvgXTextChunk&) const = default;
};

// =========================================================================
// ClipPath, Mask, Group, Text, Node, Document
// =========================================================================

struct SvgXClipPath {
    bool present{false};
    std::string id{};
    SvgXTransform transform{};
    std::vector<SvgXClipPath> nestedClipPath;
    std::vector<SvgXGroup> root;

    SvgXClipPath();
    ~SvgXClipPath();
    SvgXClipPath(const SvgXClipPath&);
    SvgXClipPath& operator=(const SvgXClipPath&);
    SvgXClipPath(SvgXClipPath&&) noexcept;
    SvgXClipPath& operator=(SvgXClipPath&&) noexcept;
    bool operator==(const SvgXClipPath&) const;
};

struct SvgXMask {
    bool present{false};
    std::string id{};
    SvgXMaskKind kind{SvgXMaskKind::Luminance};
    SvgXRect rect{};
    std::vector<SvgXMask> nestedMask;
    std::vector<SvgXGroup> root;

    SvgXMask();
    ~SvgXMask();
    SvgXMask(const SvgXMask&);
    SvgXMask& operator=(const SvgXMask&);
    SvgXMask(SvgXMask&&) noexcept;
    SvgXMask& operator=(SvgXMask&&) noexcept;
    bool operator==(const SvgXMask&) const;
};

struct SvgXGroup {
    SvgXTransform transform{};
    double opacity{1.0};
    SvgXBlendMode blendMode{SvgXBlendMode::SrcOver};
    bool isolate{false};
    bool shouldIsolate{false};
    SvgXClipPath clipPath{};
    SvgXMask mask{};
    std::vector<SvgXFilter> filters{};
    SvgXRect boundingBox{};
    SvgXRect absBoundingBox{};
    SvgXRect strokeBoundingBox{};
    SvgXRect absStrokeBoundingBox{};
    SvgXRect layerBoundingBox{};
    SvgXRect absLayerBoundingBox{};
    std::vector<SvgXNode> children;

    SvgXGroup();
    ~SvgXGroup();
    SvgXGroup(const SvgXGroup&);
    SvgXGroup& operator=(const SvgXGroup&);
    SvgXGroup(SvgXGroup&&) noexcept;
    SvgXGroup& operator=(SvgXGroup&&) noexcept;
    bool operator==(const SvgXGroup&) const;
};

struct SvgXText {
    std::uint8_t renderingMode{1};
    std::uint8_t writingMode{0};
    std::vector<double> dx{};
    std::vector<double> dy{};
    std::vector<double> rotate{};
    std::vector<SvgXTextChunk> chunks{};
    SvgXRect boundingBox{};
    SvgXRect absBoundingBox{};
    SvgXRect strokeBoundingBox{};
    SvgXRect absStrokeBoundingBox{};
    SvgXGroup flattened;
    bool operator==(const SvgXText&) const = default;
};

using SvgXNodePayload = std::variant<SvgXGroup, SvgXPath, SvgXImage, SvgXText>;

struct SvgXNode {
    std::string id{};
    SvgXTransform absTransform{};
    SvgXSkiaAttrs skia{};
    SvgXNodePayload payload{SvgXGroup{}};

    [[nodiscard]] SvgXNodeKind kind() const noexcept {
        return static_cast<SvgXNodeKind>(payload.index());
    }
    [[nodiscard]] bool isGroup() const noexcept { return std::holds_alternative<SvgXGroup>(payload); }
    [[nodiscard]] bool isPath() const noexcept { return std::holds_alternative<SvgXPath>(payload); }
    [[nodiscard]] bool isImage() const noexcept { return std::holds_alternative<SvgXImage>(payload); }
    [[nodiscard]] bool isText() const noexcept { return std::holds_alternative<SvgXText>(payload); }
    [[nodiscard]] SvgXGroup& asGroup() { return std::get<SvgXGroup>(payload); }
    [[nodiscard]] const SvgXGroup& asGroup() const { return std::get<SvgXGroup>(payload); }
    [[nodiscard]] SvgXPath& asPath() { return std::get<SvgXPath>(payload); }
    [[nodiscard]] const SvgXPath& asPath() const { return std::get<SvgXPath>(payload); }
    [[nodiscard]] SvgXImage& asImage() { return std::get<SvgXImage>(payload); }
    [[nodiscard]] const SvgXImage& asImage() const { return std::get<SvgXImage>(payload); }
    [[nodiscard]] SvgXText& asText() { return std::get<SvgXText>(payload); }
    [[nodiscard]] const SvgXText& asText() const { return std::get<SvgXText>(payload); }
    [[nodiscard]] SvgXGroup* tryGroup() noexcept { return std::get_if<SvgXGroup>(&payload); }
    [[nodiscard]] const SvgXGroup* tryGroup() const noexcept { return std::get_if<SvgXGroup>(&payload); }
    [[nodiscard]] SvgXPath* tryPath() noexcept { return std::get_if<SvgXPath>(&payload); }
    [[nodiscard]] const SvgXPath* tryPath() const noexcept { return std::get_if<SvgXPath>(&payload); }
    [[nodiscard]] SvgXImage* tryImage() noexcept { return std::get_if<SvgXImage>(&payload); }
    [[nodiscard]] const SvgXImage* tryImage() const noexcept { return std::get_if<SvgXImage>(&payload); }
    [[nodiscard]] SvgXText* tryText() noexcept { return std::get_if<SvgXText>(&payload); }
    [[nodiscard]] const SvgXText* tryText() const noexcept { return std::get_if<SvgXText>(&payload); }

    // Querying
    [[nodiscard]] std::size_t nodeCount() const noexcept;
    [[nodiscard]] std::size_t childCount() const noexcept;
    [[nodiscard]] bool hasId(std::string_view targetId) const noexcept {
        return !targetId.empty() && id == targetId;
    }
    [[nodiscard]] SvgXNode* findById(std::string_view targetId) noexcept;
    [[nodiscard]] const SvgXNode* findById(std::string_view targetId) const noexcept;
    [[nodiscard]] bool containsId(std::string_view targetId) const noexcept {
        return findById(targetId) != nullptr;
    }
    [[nodiscard]] std::vector<SvgXNode*> findAllByKind(SvgXNodeKind targetKind);
    [[nodiscard]] std::vector<const SvgXNode*> findAllByKind(SvgXNodeKind targetKind) const;
    [[nodiscard]] std::vector<SvgXNode*> findByIdPrefix(std::string_view prefix);
    [[nodiscard]] std::vector<const SvgXNode*> findByIdPrefix(std::string_view prefix) const;
    [[nodiscard]] std::optional<SvgXRect> boundingBox() const noexcept;
    [[nodiscard]] std::optional<SvgXRect> absBoundingBox() const noexcept;
    [[nodiscard]] double opacity() const noexcept;
    [[nodiscard]] bool isVisible() const noexcept;
    [[nodiscard]] const SvgXTransform& transform() const noexcept;
    [[nodiscard]] const SvgXPaint* fillPaint() const noexcept;
    [[nodiscard]] const SvgXStroke* stroke() const noexcept;
    void forEach(const std::function<void(SvgXNode&)>& visitor);
    void forEach(const std::function<void(const SvgXNode&)>& visitor) const;

    // Mutating (fluent chainable)
    SvgXNode& setId(std::string newId) {
        id = std::move(newId);
        return *this;
    }
    SvgXNode& setTransform(const SvgXTransform& t) noexcept;
    SvgXNode& translate(double dx, double dy) noexcept;
    SvgXNode& scale(double sx, double sy) noexcept;
    SvgXNode& setOpacity(double value) noexcept;
    SvgXNode& setAlpha(double alpha) noexcept;
    SvgXNode& setVisible(bool visible) noexcept;
    SvgXNode& setBlendMode(SvgXBlendMode mode) noexcept {
        skia.blendMode = mode;
        return *this;
    }
    SvgXNode& setZIndex(std::int32_t z) noexcept {
        skia.zIndex = z;
        return *this;
    }
    SvgXNode& setBlur(double sigmaX, double sigmaY) noexcept {
        skia.blurSigmaX = sigmaX;
        skia.blurSigmaY = sigmaY;
        return *this;
    }
    SvgXNode& setDropShadow(const SvgXDropShadow& shadow) noexcept {
        skia.dropShadow = shadow;
        return *this;
    }
    SvgXNode& setCornerRadius(double radius) noexcept {
        skia.cornerRadius = radius;
        return *this;
    }
    SvgXNode& setTrimPath(double startT, double stopT, bool inverted = false) noexcept;
    SvgXNode& clearTrimPath() noexcept;
    SvgXNode& setFillColor(SvgXColor color) noexcept;
    SvgXNode& setFillOpacity(double value) noexcept;
    SvgXNode& setStrokeColor(SvgXColor color) noexcept;
    SvgXNode& setStrokeWidth(double width) noexcept;
    SvgXNode& setStrokeOpacity(double value) noexcept;
    SvgXNode& setDashArray(std::vector<double> dashes, double dashOffset = 0.0);
    SvgXNode& appendChild(SvgXNode child);
    bool removeChildById(std::string_view targetId) noexcept;

    bool operator==(const SvgXNode&) const = default;
};

struct SvgXDocument {
    double width{0.0};
    double height{0.0};
    SvgXNode root{};

    // Querying
    [[nodiscard]] std::size_t nodeCount() const noexcept { return root.nodeCount(); }
    [[nodiscard]] SvgXNode* findById(std::string_view id) noexcept { return root.findById(id); }
    [[nodiscard]] const SvgXNode* findById(std::string_view id) const noexcept { return root.findById(id); }
    [[nodiscard]] SvgXNode& requireById(std::string_view id);
    [[nodiscard]] const SvgXNode& requireById(std::string_view id) const;
    [[nodiscard]] bool containsId(std::string_view id) const noexcept { return root.containsId(id); }
    [[nodiscard]] std::vector<SvgXNode*> findAllByKind(SvgXNodeKind kind) { return root.findAllByKind(kind); }
    [[nodiscard]] std::vector<const SvgXNode*> findAllByKind(SvgXNodeKind kind) const { return root.findAllByKind(kind); }
    [[nodiscard]] std::vector<SvgXNode*> findByIdPrefix(std::string_view prefix) { return root.findByIdPrefix(prefix); }
    [[nodiscard]] std::vector<const SvgXNode*> findByIdPrefix(std::string_view prefix) const { return root.findByIdPrefix(prefix); }
    [[nodiscard]] std::vector<std::string> allIds() const;
    void forEach(const std::function<void(SvgXNode&)>& visitor) { root.forEach(visitor); }
    void forEach(const std::function<void(const SvgXNode&)>& visitor) const { root.forEach(visitor); }

    // Mutating
    SvgXDocument& setSize(double w, double h) noexcept {
        width = w;
        height = h;
        return *this;
    }
    bool setNodeTransform(std::string_view id, const SvgXTransform& t) noexcept;
    bool translateNode(std::string_view id, double dx, double dy) noexcept;
    bool scaleNode(std::string_view id, double sx, double sy) noexcept;
    bool setNodeOpacity(std::string_view id, double opacity) noexcept;
    bool setNodeAlpha(std::string_view id, double alpha) noexcept;
    bool setNodeVisible(std::string_view id, bool visible) noexcept;
    bool setNodeTrimPath(std::string_view id, double startT, double stopT, bool inverted = false) noexcept;
    bool setNodeFillColor(std::string_view id, SvgXColor color) noexcept;
    bool setNodeStrokeColor(std::string_view id, SvgXColor color) noexcept;
    bool setNodeStrokeWidth(std::string_view id, double strokeWidth) noexcept;
    SvgXNode& appendToRoot(SvgXNode child) { return root.appendChild(std::move(child)); }
    bool appendToGroup(std::string_view groupId, SvgXNode child);
    bool removeById(std::string_view id) noexcept { return root.removeChildById(id); }

    bool operator==(const SvgXDocument&) const = default;
};

[[nodiscard]] std::uint32_t usvgBackendVersion() noexcept;
[[nodiscard]] SvgXDocument parseSvgX(std::string_view svgUtf8);
[[nodiscard]] std::string compileTypstToSvgString(std::string_view typstSourceOrPath, int pageIndex = 0);
[[nodiscard]] SvgXDocument createSVGXFromTypst(std::string_view typstSourceOrPath,
                                               const SvgXRect& targetCanvasRect,
                                               int pageIndex = 0);
[[nodiscard]] SvgXDocument createSVGXFromTypstString(std::string_view typstUtf8,
                                                     const SvgXRect& targetCanvasRect,
                                                     std::string_view rootDir = {},
                                                     int pageIndex = 0);
[[nodiscard]] SvgXDocument createSVGXFromTypstFile(std::string_view filePath,
                                                   const SvgXRect& targetCanvasRect,
                                                   int pageIndex = 0);
[[nodiscard]] std::size_t countSvgXNodes(const SvgXNode& node) noexcept;
[[nodiscard]] SvgXNode* findSvgXNodeById(SvgXNode& node, std::string_view id) noexcept;
[[nodiscard]] const SvgXNode* findSvgXNodeById(const SvgXNode& node, std::string_view id) noexcept;
void setSvgXNodeTransform(SvgXNode& node, const SvgXTransform& transform) noexcept;
void setSvgXNodeOpacity(SvgXNode& node, double opacity) noexcept;
void setSvgXNodeTrimPath(SvgXNode& node, double startT, double stopT, bool inverted = false) noexcept;

enum class SvgXWriteEasing : std::uint8_t {
    Linear = 0,
    SmoothStep = 1,
    EaseInOutCubic = 2,
    EaseOutCubic = 3,
    EaseInOutQuad = 4
};

enum class SvgXWriteOrder : std::uint8_t {
    Sequential = 0,
    Staggered = 1,
    Simultaneous = 2
};

struct SvgXWriteAnimationConfig {
    double strokeRatio{0.68};
    double fillStartRatio{0.68}; // >= strokeRatio -> strict stroke-then-fill; < strokeRatio -> smooth overlap
    SvgXWriteOrder order{SvgXWriteOrder::Staggered};
    double lagRatio{0.25};       // 0.0 = simultaneous, 1.0 = strict sequential
    SvgXWriteEasing strokeEasing{SvgXWriteEasing::EaseInOutCubic};
    SvgXWriteEasing fillEasing{SvgXWriteEasing::SmoothStep};

    // Synthesize a temporary outline stroke for fill-only paths (e.g. Typst formulas / text glyphs)
    bool synthesizeStrokeIfMissing{true};
    bool inheritFillColorForSynthesizedStroke{true};
    SvgXColor synthesizedStrokeColor{255, 255, 255, 255};
    double synthesizedStrokeWidth{1.8};
    bool fadeOutSynthesizedStrokeAfterFill{true};

    // Optional stroke style overrides
    std::optional<SvgXColor> overrideStrokeColor{};
    std::optional<double> overrideStrokeWidth{};
    SvgXLineCap strokeCap{SvgXLineCap::Round};
    SvgXLineJoin strokeJoin{SvgXLineJoin::Round};

    // Optional writing glow around active stroke
    bool enableStrokeGlow{false};
    double strokeGlowSigma{2.5};
    SvgXColor strokeGlowColor{80, 220, 255, 220};

    bool reverse{false};
};

[[nodiscard]] SvgXDocument applySvgXWriteAnimation(const SvgXDocument& sourceDoc,
                                                   double progress,
                                                   const SvgXWriteAnimationConfig& config = {});

enum class SvgXWarpKind : std::uint8_t {
    Wave = 0,
    Twist = 1,
    Bulge = 2,
    Bend = 3,
    Ripple = 4,
    Custom = 5
};

struct SvgXWarpConfig {
    SvgXWarpKind kind{SvgXWarpKind::Wave};
    std::uint32_t subdivisions{16U};
    double progress{1.0};
    double amplitude{12.0};
    double frequency{0.05};
    double phase{0.0};
    double centerX{0.0};
    double centerY{0.0};
    bool autoCenter{true};
    double radius{0.0};
    std::function<std::array<double, 2>(double x, double y, double progress)> customFunc{};
};

[[nodiscard]] SvgXDocument applySvgXWarp(const SvgXDocument& sourceDoc,
                                         const SvgXWarpConfig& config = {});

enum class SvgXLocalWarpKind : std::uint8_t {
    Pull = 0,
    Bulge = 1,
    Pinch = 2,
    Twist = 3,
    Wave = 4,
    Custom = 5
};

struct SvgXLocalWarpConfig {
    SvgXLocalWarpKind kind{SvgXLocalWarpKind::Bulge};
    double centerX{0.0};
    double centerY{0.0};
    double radius{60.0};
    std::uint32_t subdivisions{16U};
    double progress{1.0};
    double strength{1.0};
    double dx{0.0};
    double dy{0.0};
    double twistRadians{1.5707963267948966};
    double frequency{0.1};
    double phase{0.0};
    std::function<std::array<double, 2>(double x, double y, double falloff, double progress)> customFunc{};
};

[[nodiscard]] SvgXDocument applySvgXLocalWarp(const SvgXDocument& sourceDoc,
                                              const SvgXLocalWarpConfig& config = {});

enum class SvgXBooleanOp : std::uint8_t {
    Union = 0,
    Difference = 1,
    Intersection = 2,
    Xor = 3,
    ReverseDifference = 4
};

[[nodiscard]] SvgXDocument applySvgXBoolean(const SvgXDocument& docA,
                                            const SvgXDocument& docB,
                                            SvgXBooleanOp op);

enum class SvgXCutSide : std::uint8_t {
    Left = 0,
    Right = 1,
    Both = 2
};

struct SvgXCutConfig {
    double x0{0.0};
    double y0{0.0};
    double x1{100.0};
    double y1{100.0};
    SvgXCutSide side{SvgXCutSide::Both};
    double cutHalfExtent{100000.0};
};

[[nodiscard]] SvgXDocument applySvgXCut(const SvgXDocument& sourceDoc,
                                        const SvgXCutConfig& config = {});
[[nodiscard]] SvgXDocument applySvgXCutByDocument(const SvgXDocument& sourceDoc,
                                                  const SvgXDocument& cutterDoc,
                                                  SvgXCutSide side = SvgXCutSide::Both);

struct SvgXFlattenedContours {
    double width{0.0};
    double height{0.0};
    std::vector<std::vector<std::array<double, 2>>> contours{};
    std::vector<bool> closed{};
    std::vector<std::uint32_t> pathRingCounts{};
    std::vector<std::uint8_t> pathFillRules{}; // 0 = NonZero, 1 = EvenOdd
    bool operator==(const SvgXFlattenedContours&) const = default;
};

[[nodiscard]] SvgXFlattenedContours extractSvgXContours(const SvgXDocument& doc,
                                                        std::uint32_t curveSubdivisions = 16U,
                                                        bool expandStrokes = false);
[[nodiscard]] SvgXDocument createSvgXFromContours(const SvgXFlattenedContours& contours);

struct SvgXMorphConfig {
    double progress{0.0};
    std::uint32_t samplesPerPath{48U};
    bool interpolateStyle{true};
};

[[nodiscard]] SvgXDocument applySvgXMorph(const SvgXDocument& sourceDoc,
                                          const SvgXDocument& targetDoc,
                                          const SvgXMorphConfig& config = {});

struct SvgXFeatureMorphConfig {
    double progress{0.0};
    std::uint32_t samplesPerShape{48U};
    double matchThreshold{0.35};
    bool preserveMatchedShape{true};
    bool interpolateStyle{true};
};

[[nodiscard]] SvgXDocument applySvgXFeatureMorph(const SvgXDocument& sourceDoc,
                                                 const SvgXDocument& targetDoc,
                                                 const SvgXFeatureMorphConfig& config = {});

} // namespace stucanvas::svgx
