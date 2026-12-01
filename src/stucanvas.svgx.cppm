module;

#include <array>
#include <cstddef>
#include <cstdint>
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
};

struct SvgXRect {
    double minX{0.0};
    double minY{0.0};
    double maxX{0.0};
    double maxY{0.0};
};

struct SvgXColor {
    std::uint8_t r{0};
    std::uint8_t g{0};
    std::uint8_t b{0};
    std::uint8_t a{255};
};

struct SvgXGradientStop {
    double offset{0.0};
    SvgXColor color{};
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
};

struct SvgXMaskBlur {
    bool enabled{false};
    SvgXMaskBlurStyle style{SvgXMaskBlurStyle::Normal};
    double sigma{0.0};
    bool respectCTM{true};
};

struct SvgXMorphology {
    bool enabled{false};
    bool dilate{true};
    double radiusX{0.0};
    double radiusY{0.0};
};

struct SvgXMagnifier {
    bool enabled{false};
    SvgXRect lensBounds{};
    double zoomAmount{1.0};
    double inset{0.0};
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
};

struct SvgXColorFilterBlend {
    bool enabled{false};
    SvgXColor color{};
    SvgXBlendMode mode{SvgXBlendMode::SrcIn};
};

struct SvgXHighContrast {
    bool enabled{false};
    bool grayscale{false};
    std::uint8_t invertStyle{0}; // 0=NoInvert, 1=InvertBrightness, 2=InvertLightness
    double contrast{0.0};
};

struct SvgXLightingColorFilter {
    bool enabled{false};
    SvgXColor mul{255, 255, 255, 255};
    SvgXColor add{0, 0, 0, 255};
};

struct SvgXDiscretePathEffect {
    bool enabled{false};
    double segLength{0.0};
    double deviation{0.0};
    std::uint32_t seedAssist{0};
};

struct SvgXTrimPathEffect {
    bool enabled{false};
    double startT{0.0};
    double stopT{1.0};
    bool inverted{false};
    bool strokeOnly{false};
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
};

struct SvgXClipRRect {
    bool enabled{false};
    SvgXRect rect{};
    double rx{0.0};
    double ry{0.0};
    bool antiAlias{true};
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
};

struct SvgXFill {
    bool present{false};
    SvgXPaint paint{};
    double opacity{1.0};
    SvgXFillRule rule{SvgXFillRule::NonZero};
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
};

// =========================================================================
// SVG Filter Primitives (full usvg::filter coverage)
// =========================================================================

enum class SvgXFilterInputKind : std::uint8_t { SourceGraphic = 0, SourceAlpha = 1, Reference = 2 };

struct SvgXFilterInput {
    SvgXFilterInputKind kind{SvgXFilterInputKind::SourceGraphic};
    std::string reference{};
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
};

struct SvgXFilter {
    std::string id{};
    SvgXRect rect{};
    std::vector<SvgXFilterPrimitive> primitives{};
};

// =========================================================================
// SVG Text (full usvg::text coverage)
// =========================================================================

struct SvgXFontVariation {
    std::array<std::uint8_t, 4> tag{};
    double value{0.0};
};

struct SvgXFont {
    std::vector<std::string> families{};
    std::uint8_t style{0};
    std::uint8_t stretch{4};
    std::uint16_t weight{400};
    std::vector<SvgXFontVariation> variations{};
};

struct SvgXTextDecorationStyle {
    bool present{false};
    SvgXFill fill{};
    SvgXStroke stroke{};
};

struct SvgXTextDecoration {
    SvgXTextDecorationStyle underline{};
    SvgXTextDecorationStyle overline{};
    SvgXTextDecorationStyle lineThrough{};
};

struct SvgXBaselineShift {
    std::uint8_t kind{0}; // 0=Baseline, 1=Subscript, 2=Superscript, 3=Number
    double value{0.0};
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
};

struct SvgXTextPath {
    std::string id{};
    double startOffset{0.0};
    std::vector<SvgXPathSegment> segments{};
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
};

struct SvgXDocument {
    double width{0.0};
    double height{0.0};
    SvgXNode root{};
};

[[nodiscard]] std::uint32_t usvgBackendVersion() noexcept;
[[nodiscard]] SvgXDocument parseSvgX(std::string_view svgUtf8);
[[nodiscard]] std::string compileTypstToSvgString(std::string_view typstSourceOrPath, int pageIndex = 0);
[[nodiscard]] SvgXDocument createSVGXFromTypst(std::string_view typstSourceOrPath, int pageIndex = 0);
[[nodiscard]] SvgXDocument createSVGXFromTypstString(std::string_view typstUtf8,
                                                     std::string_view rootDir = {},
                                                     int pageIndex = 0);
[[nodiscard]] SvgXDocument createSVGXFromTypstFile(std::string_view filePath, int pageIndex = 0);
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

class SvgXWriteAnimationFactory {
public:
    explicit SvgXWriteAnimationFactory(SvgXDocument sourceDoc, SvgXWriteAnimationConfig config = {});

    [[nodiscard]] std::size_t pathCount() const noexcept { return pathCount_; }
    [[nodiscard]] const SvgXWriteAnimationConfig& config() const noexcept { return config_; }
    void setConfig(SvgXWriteAnimationConfig config) noexcept { config_ = std::move(config); }

    [[nodiscard]] SvgXDocument sampleAt(double progress) const;

private:
    SvgXDocument sourceDoc_{};
    SvgXWriteAnimationConfig config_{};
    std::size_t pathCount_{0};
};

[[nodiscard]] SvgXDocument applySvgXWriteAnimation(const SvgXDocument& sourceDoc,
                                                   double progress,
                                                   const SvgXWriteAnimationConfig& config = {});

} // namespace stucanvas::svgx
