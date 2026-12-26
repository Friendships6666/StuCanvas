module;

#include "designated_init_only.h"

#include <stuplot/utils/interval.hpp>

#include <algorithm>
#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

export module stucanvas.modeling;

export import stucanvas.svgx;
export import stucanvas.art;

export namespace stucanvas::modeling::interval {
using ::StuPlot::Constant;
using ::StuPlot::Interval;
using ::StuPlot::IntervalSet;
using ::StuPlot::operator+;
using ::StuPlot::operator-;
using ::StuPlot::operator*;
using ::StuPlot::operator/;
using ::StuPlot::abs;
using ::StuPlot::acos;
using ::StuPlot::asin;
using ::StuPlot::atan;
using ::StuPlot::ceil;
using ::StuPlot::cos;
using ::StuPlot::cosh;
using ::StuPlot::exp;
using ::StuPlot::floor;
using ::StuPlot::log;
using ::StuPlot::log10;
using ::StuPlot::pow;
using ::StuPlot::sin;
using ::StuPlot::sinh;
using ::StuPlot::sqrt;
using ::StuPlot::tan;
using ::StuPlot::tanh;
} // namespace stucanvas::modeling::interval

export namespace stucanvas::modeling {

// ============================================================================
// Core Analytic Primitives & Transform
// ============================================================================

using PlotInterval = interval::IntervalSet<double>;
using interval::operator+;
using interval::operator-;
using interval::operator*;
using interval::operator/;
using ImplicitPlot2DFunc = std::function<PlotInterval(const PlotInterval&, const PlotInterval&)>;
using ImplicitPlot3DFunc = std::function<PlotInterval(const PlotInterval&, const PlotInterval&, const PlotInterval&)>;
using ParametricPlot2DFunc = std::function<std::array<PlotInterval, 2>(const PlotInterval&)>;
using ParametricPlot3DFunc = std::function<std::array<PlotInterval, 3>(const PlotInterval&, const PlotInterval&)>;
using ScalarImplicit2DFunc = std::function<double(double, double)>;
using ScalarImplicit3DFunc = std::function<double(double, double, double)>;
using ScalarParametric2DFunc = std::function<std::array<double, 2>(double)>;
using ScalarParametric3DCurveFunc = std::function<std::array<double, 3>(double)>;
using ScalarParametric3DFunc = std::function<std::array<double, 3>(double, double)>;

struct Point2d { double x{}; double y{}; };
struct Point3d { double x{}; double y{}; double z{}; };
struct Segment2d { Point2d a{}; Point2d b{}; };
struct Segment3d { Point3d a{}; Point3d b{}; };
struct Triangle2d { Point2d a{}; Point2d b{}; Point2d c{}; };
struct Triangle3d { Point3d a{}; Point3d b{}; Point3d c{}; };
struct Circle2d { Point2d center{}; double radius{}; };
struct Rectangle2d { Point2d minimum{}; Point2d maximum{}; };
struct Line2d { Point2d origin{}; Point2d direction{}; };
struct Ray2d { Point2d origin{}; Point2d direction{}; };
struct Arc2d {
    Point2d center{};
    double radius{};
    double startAngleRad{};
    double endAngleRad{};
    bool counterClockwise{true};
};
struct Line3d { Point3d origin{}; Point3d direction{}; };
struct Ray3d { Point3d origin{}; Point3d direction{}; };
struct Circle3d { Point3d center{}; Point3d normal{}; double radius{}; };
struct Arc3d {
    Point3d center{};
    Point3d normal{};
    Point3d uAxis{};
    double radius{};
    double startAngleRad{};
    double endAngleRad{};
};
struct Plane3d { Point3d origin{}; Point3d normal{}; };
struct Patch3d { Point3d p0{}; Point3d p1{}; Point3d p2{}; Point3d p3{}; };

struct Mat4d {
    std::array<double, 16> m{
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0
    };

    [[nodiscard]] static constexpr Mat4d identity() noexcept { return {}; }
    [[nodiscard]] bool isIdentity() const noexcept;
    [[nodiscard]] Point3d transformPoint(Point3d p) const noexcept;
    [[nodiscard]] Point3d transformVector(Point3d v) const noexcept;
    [[nodiscard]] Mat4d operator*(const Mat4d& rhs) const noexcept;
    bool operator==(const Mat4d&) const = default;
};

// ============================================================================
// Shared Enums, Attributes, Regions & Metrics
// ============================================================================

enum class SolveMode : std::uint8_t { Auto = 0, Analytic = 1, Discrete = 2, Iterative = 3 };
enum class PlatonicKind : std::uint8_t {
    Tetrahedron = 0,
    Hexahedron = 1,
    Octahedron = 2,
    Dodecahedron = 3,
    Icosahedron = 4
};
enum class VolumeFieldKind : std::uint8_t { Fog = 0, LevelSet = 1 };
enum class SvgXAlign : std::uint8_t {
    Center = 0,
    TopLeft = 1,
    TopCenter = 2,
    TopRight = 3,
    CenterLeft = 4,
    CenterRight = 5,
    BottomLeft = 6,
    BottomCenter = 7,
    BottomRight = 8
};
enum class BooleanOperation : std::uint8_t { Union, Difference, Intersection };
enum class MeshBooleanMode : std::uint8_t { FastManifold, RobustCGAL };
enum class GeometryExportFormat : std::uint8_t { Obj = 0, Stl = 1, Ply = 2, Step = 3, Brep = 4 };

enum class MeshAttributeKind : std::uint8_t {
    Float = 0,
    Float3 = 1,
    ColorRgba = 2
};

struct MeshNamedAttribute {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<MeshNamedAttribute> designatedInitOnly{};
    std::string name{};
    MeshAttributeKind kind{MeshAttributeKind::Float};
    std::vector<float> data{};
    bool operator==(const MeshNamedAttribute&) const = default;
};

// ============================================================================
// Unified Lambda Region Selectors (Mesh / Brep / Volume / SvgX)
// ============================================================================
// Accepts any user lambda taking `const Sample&` and returning `bool` (hard)
// or `double`/`float` in [0, 1] (soft falloff). Default-constructed = all (1.0).

template <typename Sample>
class LambdaSelector {
public:
    LambdaSelector() = default;

    template <typename Fn>
        requires (!std::same_as<std::decay_t<Fn>, LambdaSelector>) &&
                 std::invocable<Fn&, const Sample&> &&
                 (std::convertible_to<std::invoke_result_t<Fn&, const Sample&>, bool> ||
                  std::convertible_to<std::invoke_result_t<Fn&, const Sample&>, double>)
    LambdaSelector(Fn fn)
        : fn_([f = std::move(fn)](const Sample& s) -> double {
              using R = std::decay_t<std::invoke_result_t<Fn&, const Sample&>>;
              if constexpr (std::is_same_v<R, bool>) {
                  return f(s) ? 1.0 : 0.0;
              } else {
                  return std::clamp(static_cast<double>(f(s)), 0.0, 1.0);
              }
          }) {}

    explicit operator bool() const noexcept { return static_cast<bool>(fn_); }
    [[nodiscard]] double eval(const Sample& s) const { return fn_ ? fn_(s) : 1.0; }
    [[nodiscard]] bool test(const Sample& s) const { return eval(s) > 0.5; }

private:
    std::function<double(const Sample&)> fn_{};
};

struct MeshVertexSample {
    std::uint32_t index{};
    Point3d position{};
    Point3d normal{};
};

struct MeshFaceSample {
    std::uint32_t index{};
    Point3d center{};
    Point3d normal{};
    double area{};
};

struct MeshEdgeSample {
    std::uint32_t v0{};
    std::uint32_t v1{};
    Point3d p0{};
    Point3d p1{};
    Point3d midpoint{};
    double length{};
};

struct BrepEdgeSample {
    std::uint32_t index{};
    Point3d start{};
    Point3d midpoint{};
    Point3d end{};
    double length{};
};

struct BrepFaceSample {
    std::uint32_t index{};
    Point3d center{};
    Point3d normal{};
    double area{};
};

struct VolumeVoxelSample {
    std::uint32_t ix{};
    std::uint32_t iy{};
    std::uint32_t iz{};
    Point3d worldPos{};
    float density{};
    float temperature{};
    float flame{};
};

struct SvgXPointSample {
    std::size_t contourIndex{};
    std::size_t pointIndex{};
    Point2d position{};
};

using MeshVertexSelector = LambdaSelector<MeshVertexSample>;
using MeshFaceSelector = LambdaSelector<MeshFaceSample>;
using MeshEdgeSelector = LambdaSelector<MeshEdgeSample>;
using BrepEdgeSelector = LambdaSelector<BrepEdgeSample>;
using BrepFaceSelector = LambdaSelector<BrepFaceSample>;
using VolumeRegionSelector = LambdaSelector<VolumeVoxelSample>;
using SvgXRegionSelector = LambdaSelector<SvgXPointSample>;

struct ArtBinding {
    std::uint32_t geometryId{0};
    std::uint32_t materialId{0};
    std::uint32_t vectorArtId{0};
    std::uint32_t customShaderArtId{0};
    std::optional<stucanvas::art::VectorArtNode> inlineVectorArt{};
    std::optional<stucanvas::art::OpenPbrMaterialNode> inlineOpenPbr{};
    std::optional<stucanvas::art::AnimeMaterialNode> inlineAnime{};
    std::optional<stucanvas::art::VolumeMaterialNode> inlineVolume{};
    bool operator==(const ArtBinding&) const = default;
};

struct BrepShapeStats {
    std::uint32_t solids{};
    std::uint32_t shells{};
    std::uint32_t faces{};
    std::uint32_t edges{};
};
struct MeshValidation3d { bool valid{}; bool closed{}; bool selfIntersecting{}; };
struct GeometryMetrics3d { double volume{}; double surfaceArea{}; };

// ============================================================================
// Axis-aligned bounds in model coordinates, including pending transforms.
struct Bounds3d {
    Point3d minimum{};
    Point3d maximum{};
    [[nodiscard]] Point3d center() const noexcept;
    [[nodiscard]] Point3d size() const noexcept;
};

struct MeshInspection3d {
    Bounds3d bounds{};
    std::size_t vertices{};
    std::size_t triangles{};
    MeshValidation3d validation{};
    // Only closed, non-self-intersecting solids have volume metrics.
    std::optional<GeometryMetrics3d> metrics{};
};

struct BrepInspection3d {
    Bounds3d bounds{};
    BrepShapeStats topology{};
    GeometryMetrics3d metrics{};
};

struct SvgXInspection2d {
    Rectangle2d bounds{};
    std::size_t contours{};
    std::size_t closedContours{};
    std::size_t points{};
};

// ============================================================================
// VectorPath / Vector / SvgX Configs
// ============================================================================

enum class VectorPathVerb : std::uint8_t { MoveTo, LineTo, QuadTo, CubicTo, ConicTo, Close };

struct VectorPathSegment {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorPathSegment> designatedInitOnly{};
    VectorPathVerb verb{VectorPathVerb::MoveTo};
    Point3d p0{};
    Point3d p1{};
    Point3d p2{};
    double weight{1.0};
};

struct VectorPathStyle {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorPathStyle> designatedInitOnly{};
    std::optional<stucanvas::svgx::SvgXColor> fill{};
    std::optional<stucanvas::svgx::SvgXColor> stroke{};
    double strokeWidth{1.0};
    stucanvas::svgx::SvgXFillRule fillRule{stucanvas::svgx::SvgXFillRule::NonZero};
    stucanvas::svgx::SvgXLineCap strokeCap{stucanvas::svgx::SvgXLineCap::Round};
    stucanvas::svgx::SvgXLineJoin strokeJoin{stucanvas::svgx::SvgXLineJoin::Round};
};

struct VectorPath3dDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorPath3dDesc> designatedInitOnly{};
    std::vector<VectorPathSegment> segments{};
    VectorPathStyle style{};
    double coplanarTolerance{1e-7};
};

struct SvgXToVectorDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SvgXToVectorDesc> designatedInitOnly{};
    std::uint32_t svgxNodeId{0};
};

struct VectorPathDraw {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorPathDraw> designatedInitOnly{};
    VectorPathStyle style{};
    std::vector<VectorPathSegment> segments{};
    Point3d planeOrigin{};
    Point3d planeU{1.0, 0.0, 0.0};
    Point3d planeV{0.0, 1.0, 0.0};
    std::array<double, 4> planeBounds{};
    double strokeProgress{1.0};
    double importedStrokeScale{1.0};
    double inheritedOpacity{1.0};
    bool continuesWritePath{false};
    bool hasSeparateStroke{false};
};

struct VectorPointCloud {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorPointCloud> designatedInitOnly{};
    std::vector<Point3d> points{};
    stucanvas::art::VectorArtNode style{};
};

struct VectorMesh {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorMesh> designatedInitOnly{};
    std::vector<Point3d> positions{};
    std::vector<std::uint32_t> indices{};
    std::vector<float> vertexColors{};
    stucanvas::art::VectorArtNode style{};
};

struct VectorArrowDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorArrowDesc> designatedInitOnly{};
    Point3d startMeters{0.0, 0.0, 0.0};
    Point3d endMeters{1.0, 0.0, 0.0};
    double shaftRadiusMeters{0.025};
    double headRadiusMeters{0.075};
    double headLengthMeters{0.22};
    std::uint32_t radialSegments{16U};
    stucanvas::art::VectorArtNode style{};
};

struct VectorField3dDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorField3dDesc> designatedInitOnly{};
    std::function<Point3d(Point3d)> field{};
    Point3d minMeters{-1.0, -1.0, -1.0};
    Point3d maxMeters{1.0, 1.0, 1.0};
    std::uint32_t nx{5U};
    std::uint32_t ny{5U};
    std::uint32_t nz{5U};
    double arrowScale{0.35};
    double maxArrowLengthMeters{0.45};
    double shaftRadiusMeters{0.015};
    double headRadiusMeters{0.042};
    double headLengthRatio{0.32};
    std::uint32_t radialSegments{10U};
    bool colorByMagnitude{true};
    stucanvas::art::VectorArtNode style{};
};

struct VectorStreamlineDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorStreamlineDesc> designatedInitOnly{};
    std::function<Point3d(Point3d)> field{};
    std::vector<Point3d> seedsMeters{};
    std::uint32_t steps{64U};
    double stepSizeMeters{0.08};
    bool bidirectional{false};
    stucanvas::art::VectorArtNode style{};
};

struct VectorAxesDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorAxesDesc> designatedInitOnly{};
    Point3d originMeters{0.0, 0.0, 0.0};
    double lengthMeters{1.5};
    double shaftRadiusMeters{0.02};
    double headRadiusMeters{0.06};
    double headLengthMeters{0.18};
    std::uint32_t radialSegments{14U};
};

struct VectorGrid3dDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorGrid3dDesc> designatedInitOnly{};
    Point3d centerMeters{0.0, 0.0, 0.0};
    double sizeXMeters{4.0};
    double sizeZMeters{4.0};
    std::uint32_t divisionsX{8U};
    std::uint32_t divisionsZ{8U};
    double strokeWidthPx{1.5};
    stucanvas::svgx::SvgXColor color{90, 130, 180, 140};
    stucanvas::svgx::SvgXColor majorColor{140, 190, 240, 210};
    std::uint32_t majorEvery{4U};
};

enum class VectorColormap : std::uint8_t {
    Custom = 0,
    Viridis = 1,
    Plasma = 2,
    Turbo = 3,
    Coolwarm = 4,
};

struct VectorBarChart3dDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorBarChart3dDesc> designatedInitOnly{};
    std::vector<std::vector<double>> values{}; // [row][col] heights
    Point3d originMeters{0.0, 0.0, 0.0};
    double barWidthMeters{0.28};
    double barDepthMeters{0.28};
    double gapMeters{0.10};
    double heightScaleMeters{1.0};
    VectorColormap colormap{VectorColormap::Plasma};
    bool showBaseGrid{true};
    stucanvas::art::VectorArtNode style{};
};

struct VectorSurfacePlot3dDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorSurfacePlot3dDesc> designatedInitOnly{};
    std::function<double(double x, double z)> heightFn{};
    double minXMeters{-2.0};
    double maxXMeters{2.0};
    double minZMeters{-2.0};
    double maxZMeters{2.0};
    std::uint32_t nx{48U};
    std::uint32_t nz{48U};
    double heightScaleMeters{1.0};
    VectorColormap colormap{VectorColormap::Turbo};
    bool showWireframe{false};
    bool showContours{true};
    float contourSpacingMeters{0.22f};
    stucanvas::art::VectorArtNode style{};
};

struct VectorParametricSurfaceDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorParametricSurfaceDesc> designatedInitOnly{};
    std::function<Point3d(double u, double v)> surfaceFn{};
    double uMin{0.0};
    double uMax{6.28318530717958647692};
    double vMin{0.0};
    double vMax{3.14159265358979323846};
    std::uint32_t uSamples{48U};
    std::uint32_t vSamples{32U};
    VectorColormap colormap{VectorColormap::Viridis};
    stucanvas::art::VectorArtNode style{};
};

struct VectorScatterPlot3dDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorScatterPlot3dDesc> designatedInitOnly{};
    std::vector<Point3d> pointsMeters{};
    std::vector<double> values{};
    double sphereRadiusMeters{0.055};
    std::uint32_t sphereSegments{10U};
    bool useSpheres{true};
    bool showDropLines{true};
    double basePlaneYMeters{0.0};
    VectorColormap colormap{VectorColormap::Turbo};
    stucanvas::art::VectorArtNode style{};
};

struct VectorLineSeries3d {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorLineSeries3d> designatedInitOnly{};
    std::vector<Point3d> pointsMeters{};
    std::array<float, 4> color{0.25f, 0.85f, 1.0f, 1.0f};
    float strokeWidthPx{2.8f};
    bool showMarkers{false};
    double markerRadiusMeters{0.04};
};

struct VectorLinePlot3dDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorLinePlot3dDesc> designatedInitOnly{};
    std::vector<VectorLineSeries3d> series{};
    bool showCoordinateBox{false};
    stucanvas::art::VectorArtNode style{};
};

struct VectorPieSlice3d {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorPieSlice3d> designatedInitOnly{};
    double value{1.0};
    std::array<float, 4> color{0.25f, 0.72f, 0.98f, 1.0f};
    double explodeOffsetMeters{0.0};
};

struct VectorPieChart3dDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorPieChart3dDesc> designatedInitOnly{};
    std::vector<VectorPieSlice3d> slices{};
    Point3d centerMeters{0.0, 0.0, 0.0};
    double outerRadiusMeters{1.0};
    double innerRadiusMeters{0.35}; // 0 -> solid pie, >0 -> 3D donut
    double thicknessMeters{0.28};
    std::uint32_t totalArcSegments{72U};
    stucanvas::art::VectorArtNode style{};
};

struct VectorRibbonPlot3dDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorRibbonPlot3dDesc> designatedInitOnly{};
    std::vector<std::vector<double>> series{}; // [seriesIdx][xIdx]
    Point3d originMeters{0.0, 0.0, 0.0};
    double widthXMeters{2.4};
    double seriesSpacingZMeters{0.34};
    double ribbonThicknessZMeters{0.10};
    double heightScaleMeters{1.0};
    VectorColormap colormap{VectorColormap::Viridis};
    bool showBaseGrid{true};
    stucanvas::art::VectorArtNode style{};
};

struct VectorGraphNode3d {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorGraphNode3d> designatedInitOnly{};
    std::optional<Point3d> positionMeters{};
    double value{0.5};
    double radiusMeters{0.08};
};

struct VectorGraphEdge3d {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorGraphEdge3d> designatedInitOnly{};
    std::uint32_t from{0U};
    std::uint32_t to{0U};
    bool directed{false};
};

struct VectorGraph3dDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorGraph3dDesc> designatedInitOnly{};
    std::vector<VectorGraphNode3d> nodes{};
    std::vector<VectorGraphEdge3d> edges{};
    Point3d centerMeters{0.0, 0.0, 0.0};
    double layoutRadiusMeters{1.15};
    std::uint32_t layoutIterations{60U};
    double edgeStrokeWidthPx{2.0};
    stucanvas::svgx::SvgXColor edgeColor{110, 210, 255, 190};
    VectorColormap colormap{VectorColormap::Plasma};
    stucanvas::art::VectorArtNode style{};
};

struct VectorBoundingBoxDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorBoundingBoxDesc> designatedInitOnly{};
    Bounds3d bounds{};
    double strokeWidthPx{2.0};
    stucanvas::svgx::SvgXColor color{90, 220, 255, 220};
    bool showCornerNodes{true};
    double cornerRadiusMeters{0.035};
};

struct VectorCoordinateBox3dDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorCoordinateBox3dDesc> designatedInitOnly{};
    Bounds3d bounds{{-1.5, 0.0, -1.5}, {1.5, 1.5, 1.5}};
    std::uint32_t divisionsX{6U};
    std::uint32_t divisionsY{4U};
    std::uint32_t divisionsZ{6U};
    double strokeWidthPx{1.25};
    stucanvas::svgx::SvgXColor gridColor{85, 125, 175, 130};
    stucanvas::svgx::SvgXColor frameColor{140, 190, 245, 210};
    bool showAxes{true};
};

struct VectorDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorDesc> designatedInitOnly{};
    std::vector<VectorPath3dDesc> paths{};
    std::vector<VectorPointCloud> pointClouds{};
    std::vector<VectorMesh> meshes{};
};

struct VectorAsset {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorAsset> designatedInitOnly{};
    std::vector<VectorPathDraw> draws{};
    std::vector<VectorPointCloud> pointClouds{};
    std::vector<VectorMesh> meshes{};
};

enum class SvgXWriteEasing : std::uint8_t {
    Linear = 0, SmoothStep = 1, EaseInOutCubic = 2, EaseOutCubic = 3, EaseInOutQuad = 4
};
enum class SvgXWriteOrder : std::uint8_t { Sequential = 0, Staggered = 1, Simultaneous = 2 };

struct SvgXWriteAnimationConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SvgXWriteAnimationConfig> designatedInitOnly{};
    double strokeRatio{0.68};
    double fillStartRatio{0.68};
    SvgXWriteOrder order{SvgXWriteOrder::Staggered};
    double lagRatio{0.25};
    SvgXWriteEasing strokeEasing{SvgXWriteEasing::EaseInOutCubic};
    SvgXWriteEasing fillEasing{SvgXWriteEasing::SmoothStep};
    bool synthesizeStrokeIfMissing{true};
    bool inheritFillColorForSynthesizedStroke{true};
    stucanvas::svgx::SvgXColor synthesizedStrokeColor{255, 255, 255, 255};
    double synthesizedStrokeWidth{1.8};
    bool fadeOutSynthesizedStrokeAfterFill{true};
    std::optional<stucanvas::svgx::SvgXColor> overrideStrokeColor{};
    std::optional<double> overrideStrokeWidth{};
    stucanvas::svgx::SvgXLineCap strokeCap{stucanvas::svgx::SvgXLineCap::Round};
    stucanvas::svgx::SvgXLineJoin strokeJoin{stucanvas::svgx::SvgXLineJoin::Round};
    bool enableStrokeGlow{false};
    double strokeGlowSigma{2.5};
    stucanvas::svgx::SvgXColor strokeGlowColor{80, 220, 255, 220};
    bool reverse{false};
};

enum class SvgXWarpKind : std::uint8_t { Wave = 0, Twist = 1, Bulge = 2, Bend = 3, Ripple = 4, Custom = 5 };
struct SvgXWarpConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SvgXWarpConfig> designatedInitOnly{};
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

enum class SvgXLocalWarpKind : std::uint8_t { Pull = 0, Bulge = 1, Pinch = 2, Twist = 3, Wave = 4, Custom = 5 };
struct SvgXLocalWarpConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SvgXLocalWarpConfig> designatedInitOnly{};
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

enum class SvgXBooleanOp : std::uint8_t { Union = 0, Difference = 1, Intersection = 2, Xor = 3, ReverseDifference = 4 };
enum class SvgXCutSide : std::uint8_t { Left = 0, Right = 1, Both = 2 };

struct SvgXCutConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SvgXCutConfig> designatedInitOnly{};
    double x0{0.0};
    double y0{0.0};
    double x1{100.0};
    double y1{100.0};
    SvgXCutSide side{SvgXCutSide::Both};
    double cutHalfExtent{100000.0};
};

struct SvgXFlattenedContours {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SvgXFlattenedContours> designatedInitOnly{};
    double width{0.0};
    double height{0.0};
    std::vector<std::vector<std::array<double, 2>>> contours{};
    std::vector<bool> closed{};
    std::vector<std::uint32_t> pathRingCounts{};
    std::vector<std::uint8_t> pathFillRules{};
    bool operator==(const SvgXFlattenedContours&) const = default;
};

struct SvgXMorphConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SvgXMorphConfig> designatedInitOnly{};
    double progress{0.0};
    std::uint32_t samplesPerPath{48U};
    bool interpolateStyle{true};
};

struct SvgXFeatureMorphConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SvgXFeatureMorphConfig> designatedInitOnly{};
    double progress{0.0};
    std::uint32_t samplesPerShape{48U};
    double matchThreshold{0.35};
    bool preserveMatchedShape{true};
    bool interpolateStyle{true};
};

// Forward declarations for cross-type conversions
class Mesh3d;
class Brep3d;
class Volume3d;
class SvgX2d;
class Vector;
class RenderObject;

// ============================================================================
// Discrete & Plotting FBIP Value Types (C++23 deducing-this)
// ============================================================================

class PointCloud2d {
public:
    PointCloud2d() = default;

    // --- Factories ---
    [[nodiscard]] static PointCloud2d fromPoints(std::vector<Point2d> points);
    [[nodiscard]] static PointCloud2d fromPoints(std::span<const Point2d> points);
    [[nodiscard]] static PointCloud2d fromImplicit(const ImplicitPlot2DFunc& fn, Rectangle2d domain, int resolution = 64);
    [[nodiscard]] static PointCloud2d fromParametric(const ParametricPlot2DFunc& fn, double tMin, double tMax, int samples = 128);
    [[nodiscard]] static PointCloud2d merge(std::span<const PointCloud2d> items);

    // --- FBIP Chained Operators ---
    [[nodiscard]] PointCloud2d translate(this PointCloud2d self, Point2d delta);
    [[nodiscard]] PointCloud2d rotate(this PointCloud2d self, double angleDeg);
    [[nodiscard]] PointCloud2d rotateAround(this PointCloud2d self, Point2d pivot, double angleDeg);
    [[nodiscard]] PointCloud2d scale(this PointCloud2d self, double uniform);
    [[nodiscard]] PointCloud2d scale(this PointCloud2d self, Point2d factors);
    [[nodiscard]] PointCloud2d withGeometryId(this PointCloud2d self, std::uint32_t id);
    [[nodiscard]] PointCloud2d bindVectorArt(this PointCloud2d self, stucanvas::art::ArtStore& store, std::uint32_t vectorArtId);
    [[nodiscard]] PointCloud2d withVectorArt(this PointCloud2d self, std::uint32_t vectorArtId);
    [[nodiscard]] PointCloud2d withVectorArt(this PointCloud2d self, const stucanvas::art::VectorArtNode& style);
    [[nodiscard]] PointCloud2d withPointColor(this PointCloud2d self, std::array<float, 4> rgba);
    [[nodiscard]] PointCloud2d withPointSize(this PointCloud2d self, float px);
    [[nodiscard]] PointCloud2d withPointShape(this PointCloud2d self, stucanvas::art::VectorPointShape shape);
    [[nodiscard]] PointCloud2d withGlow(this PointCloud2d self, float intensity);
    [[nodiscard]] std::uint32_t geometryId() const noexcept { return art_.geometryId; }

    // --- Queries & Conversions ---
    [[nodiscard]] bool empty() const noexcept { return points_.empty(); }
    [[nodiscard]] std::size_t size() const noexcept { return points_.size(); }
    [[nodiscard]] const std::vector<Point2d>& points() const noexcept { return points_; }
    [[nodiscard]] const ArtBinding& art() const noexcept { return art_; }
    [[nodiscard]] Rectangle2d bounds() const noexcept;
    [[nodiscard]] SvgX2d toSvgX(double pointRadius = 2.0, stucanvas::svgx::SvgXColor fill = {255, 255, 255, 255}) const;
    [[nodiscard]] Vector toVector(double zMeters = 0.0, const stucanvas::art::VectorArtNode& style = {}) const;

private:
    void applyTranslateImpl(Point2d delta);
    void applyRotateAroundImpl(Point2d pivot, double angleDeg);
    void applyScaleImpl(Point2d factors);

    std::vector<Point2d> points_{};
    ArtBinding art_{};
};

class LineSegments2d {
public:
    LineSegments2d() = default;

    // --- Factories ---
    [[nodiscard]] static LineSegments2d fromSegments(std::vector<Segment2d> segments);
    [[nodiscard]] static LineSegments2d fromSegments(std::span<const Segment2d> segments);
    [[nodiscard]] static LineSegments2d fromImplicitContour(const ScalarImplicit2DFunc& fn, Rectangle2d domain, int resolution = 64);
    [[nodiscard]] static LineSegments2d fromParametricCurve(const ScalarParametric2DFunc& fn, double tMin, double tMax, int samples = 128);
    [[nodiscard]] static LineSegments2d merge(std::span<const LineSegments2d> items);

    // --- FBIP Chained Operators ---
    [[nodiscard]] LineSegments2d translate(this LineSegments2d self, Point2d delta);
    [[nodiscard]] LineSegments2d rotate(this LineSegments2d self, double angleDeg);
    [[nodiscard]] LineSegments2d rotateAround(this LineSegments2d self, Point2d pivot, double angleDeg);
    [[nodiscard]] LineSegments2d scale(this LineSegments2d self, double uniform);
    [[nodiscard]] LineSegments2d scale(this LineSegments2d self, Point2d factors);
    [[nodiscard]] LineSegments2d withVectorArt(this LineSegments2d self, std::uint32_t vectorArtId);

    // --- Queries & Conversions ---
    [[nodiscard]] bool empty() const noexcept { return segments_.empty(); }
    [[nodiscard]] std::size_t size() const noexcept { return segments_.size(); }
    [[nodiscard]] const std::vector<Segment2d>& segments() const noexcept { return segments_; }
    [[nodiscard]] const ArtBinding& art() const noexcept { return art_; }
    [[nodiscard]] Rectangle2d bounds() const noexcept;
    [[nodiscard]] SvgX2d toSvgX(stucanvas::svgx::SvgXColor stroke = {255, 255, 255, 255}, double strokeWidth = 2.0) const;
    [[nodiscard]] PointCloud2d toPointCloud() const;

private:
    void applyTranslateImpl(Point2d delta);
    void applyRotateAroundImpl(Point2d pivot, double angleDeg);
    void applyScaleImpl(Point2d factors);

    std::vector<Segment2d> segments_{};
    ArtBinding art_{};
};

class PointCloud3d {
public:
    PointCloud3d() = default;

    // --- Factories ---
    [[nodiscard]] static PointCloud3d fromPoints(std::vector<Point3d> points);
    [[nodiscard]] static PointCloud3d fromPoints(std::span<const Point3d> points);
    [[nodiscard]] static PointCloud3d fromImplicit(const ImplicitPlot3DFunc& fn, Point3d boundsMin, Point3d boundsMax, int resolution = 24);
    [[nodiscard]] static PointCloud3d fromParametric(const ParametricPlot3DFunc& fn, double uMin, double uMax, double vMin, double vMax, int uSamples = 32, int vSamples = 32);
    [[nodiscard]] static PointCloud3d merge(std::span<const PointCloud3d> items);

    // --- FBIP Chained Operators ---
    [[nodiscard]] PointCloud3d translate(this PointCloud3d self, Point3d delta);
    [[nodiscard]] PointCloud3d rotate(this PointCloud3d self, Point3d eulerDeg);
    [[nodiscard]] PointCloud3d scale(this PointCloud3d self, double uniform);
    [[nodiscard]] PointCloud3d scale(this PointCloud3d self, Point3d factors);
    [[nodiscard]] PointCloud3d transform(this PointCloud3d self, const Mat4d& m);
    [[nodiscard]] PointCloud3d withGeometryId(this PointCloud3d self, std::uint32_t id);
    [[nodiscard]] PointCloud3d bindVectorArt(this PointCloud3d self, stucanvas::art::ArtStore& store, std::uint32_t vectorArtId);
    [[nodiscard]] PointCloud3d withVectorArt(this PointCloud3d self, std::uint32_t vectorArtId);
    [[nodiscard]] PointCloud3d withVectorArt(this PointCloud3d self, const stucanvas::art::VectorArtNode& style);
    [[nodiscard]] PointCloud3d withPointColor(this PointCloud3d self, std::array<float, 4> rgba);
    [[nodiscard]] PointCloud3d withPointSize(this PointCloud3d self, float px);
    [[nodiscard]] PointCloud3d withPointShape(this PointCloud3d self, stucanvas::art::VectorPointShape shape);
    [[nodiscard]] PointCloud3d withGlow(this PointCloud3d self, float intensity);
    [[nodiscard]] std::uint32_t geometryId() const noexcept { return art_.geometryId; }

    // --- Queries & Conversions ---
    [[nodiscard]] bool empty() const noexcept { return points_.empty(); }
    [[nodiscard]] std::size_t size() const noexcept { return points_.size(); }
    [[nodiscard]] const std::vector<Point3d>& points() const noexcept { return points_; }
    [[nodiscard]] const ArtBinding& art() const noexcept { return art_; }
    [[nodiscard]] Mesh3d toMesh(double relativeAlpha = 20.0, double relativeOffset = 600.0) const;
    [[nodiscard]] Mesh3d toAdvancingFrontMesh(double radiusRatioBound = 5.0, double beta = 0.52) const;
    [[nodiscard]] Vector toVector(const stucanvas::art::VectorArtNode& style = {}) const;
    [[nodiscard]] RenderObject toRenderObject() const;

private:
    void applyTranslateImpl(Point3d delta);
    void applyRotateImpl(Point3d eulerDeg);
    void applyScaleImpl(Point3d factors);
    void applyTransformImpl(const Mat4d& m);

    std::vector<Point3d> points_{};
    ArtBinding art_{};
};

class Polyline3d {
public:
    Polyline3d() = default;

    // --- Factories ---
    [[nodiscard]] static Polyline3d fromPoints(std::vector<Point3d> points);
    [[nodiscard]] static Polyline3d fromPoints(std::span<const Point3d> points);
    [[nodiscard]] static Polyline3d fromParametricCurve(const ScalarParametric3DCurveFunc& fn, double tMin, double tMax, int samples = 128);

    // --- FBIP Chained Operators ---
    [[nodiscard]] Polyline3d translate(this Polyline3d self, Point3d delta);
    [[nodiscard]] Polyline3d rotate(this Polyline3d self, Point3d eulerDeg);
    [[nodiscard]] Polyline3d scale(this Polyline3d self, double uniform);
    [[nodiscard]] Polyline3d scale(this Polyline3d self, Point3d factors);
    [[nodiscard]] Polyline3d transform(this Polyline3d self, const Mat4d& m);
    [[nodiscard]] Polyline3d withGeometryId(this Polyline3d self, std::uint32_t id);
    [[nodiscard]] Polyline3d bindVectorArt(this Polyline3d self, stucanvas::art::ArtStore& store, std::uint32_t vectorArtId);
    [[nodiscard]] Polyline3d withVectorArt(this Polyline3d self, std::uint32_t vectorArtId);
    [[nodiscard]] Polyline3d withVectorArt(this Polyline3d self, const stucanvas::art::VectorArtNode& style);
    [[nodiscard]] std::uint32_t geometryId() const noexcept { return art_.geometryId; }

    // --- Queries & Conversions ---
    [[nodiscard]] bool empty() const noexcept { return points_.empty(); }
    [[nodiscard]] std::size_t size() const noexcept { return points_.size(); }
    [[nodiscard]] const std::vector<Point3d>& points() const noexcept { return points_; }
    [[nodiscard]] const ArtBinding& art() const noexcept { return art_; }
    [[nodiscard]] Mesh3d toPipe(double radius, int segments = 16) const;
    [[nodiscard]] Vector toVector(const stucanvas::art::VectorArtNode& style = {}) const;
    [[nodiscard]] RenderObject toRenderObject() const;

private:
    void applyTranslateImpl(Point3d delta);
    void applyRotateImpl(Point3d eulerDeg);
    void applyScaleImpl(Point3d factors);
    void applyTransformImpl(const Mat4d& m);

    std::vector<Point3d> points_{};
    ArtBinding art_{};
};

class Mesh2d {
public:
    Mesh2d() = default;

    // --- Factories ---
    [[nodiscard]] static Mesh2d fromRaw(std::vector<Point2d> positions, std::vector<std::uint32_t> indices);

    // --- FBIP Chained Operators ---
    [[nodiscard]] Mesh2d translate(this Mesh2d self, Point2d delta);
    [[nodiscard]] Mesh2d rotate(this Mesh2d self, double angleDeg);
    [[nodiscard]] Mesh2d rotateAround(this Mesh2d self, Point2d pivot, double angleDeg);
    [[nodiscard]] Mesh2d scale(this Mesh2d self, double uniform);
    [[nodiscard]] Mesh2d scale(this Mesh2d self, Point2d factors);
    [[nodiscard]] Mesh2d withVectorArt(this Mesh2d self, std::uint32_t vectorArtId);

    // --- Queries ---
    [[nodiscard]] bool empty() const noexcept { return positions_.empty() || indices_.empty(); }
    [[nodiscard]] std::size_t vertexCount() const noexcept { return positions_.size(); }
    [[nodiscard]] std::size_t triangleCount() const noexcept { return indices_.size() / 3U; }
    [[nodiscard]] const std::vector<Point2d>& positions() const noexcept { return positions_; }
    [[nodiscard]] const std::vector<std::uint32_t>& indices() const noexcept { return indices_; }
    [[nodiscard]] const ArtBinding& art() const noexcept { return art_; }

private:
    void applyTranslateImpl(Point2d delta);
    void applyRotateAroundImpl(Point2d pivot, double angleDeg);
    void applyScaleImpl(Point2d factors);

    std::vector<Point2d> positions_{};
    std::vector<std::uint32_t> indices_{};
    ArtBinding art_{};
};

// ============================================================================
// Mesh3d: C++23 deducing-this FBIP Value-Semantic 3D Mesh
// ============================================================================

class Mesh3d {
public:
    Mesh3d() = default;

    // --- Factories ---
    [[nodiscard]] static Mesh3d box(Point3d size = {1.0, 1.0, 1.0}, bool centered = true);
    [[nodiscard]] static Mesh3d roundedBox(Point3d size, double radius, bool centered = true, double angularToleranceRadians = 0.35);
    [[nodiscard]] Bounds3d bounds() const;
    [[nodiscard]] Point3d center() const { return bounds().center(); }
    [[nodiscard]] Point3d size() const { return bounds().size(); }
    [[nodiscard]] Mesh3d placeAt(this Mesh3d self, Point3d target = {});
    [[nodiscard]] MeshInspection3d inspect() const;
    [[nodiscard]] static Mesh3d boxBounds(Point3d minPt, Point3d maxPt);
    [[nodiscard]] static Mesh3d sphere(double radius = 0.5, int segments = 32);
    [[nodiscard]] static Mesh3d cylinder(double radius = 0.5, double height = 1.0, int segments = 32, bool centered = true);
    [[nodiscard]] static Mesh3d cone(double radiusA = 0.5, double radiusB = 0.0, double height = 1.0, int segments = 32, bool centered = true);
    [[nodiscard]] static Mesh3d torus(double majorRadius = 1.0, double minorRadius = 0.25, int segments = 32);
    [[nodiscard]] static Mesh3d wedge(Point3d size = {1.0, 1.0, 1.0}, double ltx = 0.0);
    [[nodiscard]] static Mesh3d screw(double length = 1.0, double majorRadius = 0.2, double minorRadius = 0.15, double pitch = 0.2, int segments = 24, bool centered = true);
    [[nodiscard]] static Mesh3d icosphere(double radius = 1.0, int subdivisions = 2);
    [[nodiscard]] static Mesh3d grid(double sizeX = 2.0, double sizeY = 2.0, int segX = 8, int segY = 8);
    [[nodiscard]] static Mesh3d capsule(double radius = 0.3, double height = 1.0, int segments = 24);
    [[nodiscard]] static Mesh3d platonic(PlatonicKind kind, double radius = 1.0);
    [[nodiscard]] static Mesh3d patch(const Patch3d& p, int uSeg = 8, int vSeg = 8);
    [[nodiscard]] static Mesh3d fromRaw(std::vector<double> positionsXyz, std::vector<std::uint32_t> triangleIndices);
    [[nodiscard]] static Mesh3d fromRaw(std::span<const Point3d> positions, std::span<const std::uint32_t> triangleIndices);
    [[nodiscard]] static Mesh3d fromPointCloud(std::span<const Point3d> points, double relativeAlpha = 20.0, double relativeOffset = 600.0);
    [[nodiscard]] static Mesh3d fromAdvancingFront(std::span<const Point3d> points, double radiusRatioBound = 5.0, double beta = 0.52);
    [[nodiscard]] static Mesh3d fromImplicit(const ScalarImplicit3DFunc& fn, Point3d boundsMin, Point3d boundsMax, int resolution = 32);
    [[nodiscard]] static Mesh3d fromImplicit(const ImplicitPlot3DFunc& fn, Point3d boundsMin, Point3d boundsMax, int resolution = 32);
    [[nodiscard]] static Mesh3d fromParametric(const ScalarParametric3DFunc& fn, double uMin, double uMax, double vMin, double vMax, int uSeg = 32, int vSeg = 32);
    [[nodiscard]] static Mesh3d fromParametric(const ParametricPlot3DFunc& fn, double uMin, double uMax, double vMin, double vMax, int uSeg = 32, int vSeg = 32);
    [[nodiscard]] static Mesh3d extrudeCircle(double radius, double height, int segments = 32);
    [[nodiscard]] static Mesh3d extrudeRectangle(double sizeX, double sizeY, double height, bool centered = true);
    [[nodiscard]] static Mesh3d extrudePolygon(std::span<const Point2d> polygon, double height, bool centered = true);
    // Simple closed profile in (radius, height), revolved from +X about +Z. Closure is implicit.
    [[nodiscard]] static Mesh3d revolvePolygon(std::span<const Point2d> profile, double angleDeg = 360.0, int segments = 64);
    [[nodiscard]] static Mesh3d revolveCircle(Point2d center, double radius, double angleDeg = 360.0, int segments = 32);
    [[nodiscard]] static Mesh3d revolveRectangle(Rectangle2d rect, double angleDeg = 360.0, int segments = 32);
    [[nodiscard]] static Mesh3d loftCircles(Point3d c0, double r0, Point3d c1, double r1, int segments = 32);
    [[nodiscard]] static Mesh3d loftRectangles(Rectangle2d r0, double z0, Rectangle2d r1, double z1);
    [[nodiscard]] static Mesh3d loftProfiles(std::span<const std::vector<Point3d>> rings, bool closed = true);
    [[nodiscard]] static Mesh3d beam(Point3d startMeters, Point3d endMeters, double radiusMeters, int segments = 12, bool squareSection = false);
    [[nodiscard]] static Mesh3d sweepCircle(Point3d p0, Point3d p1, double radius, int segments = 24);
    [[nodiscard]] static Mesh3d pipe(std::span<const Point3d> spine, double radius, int segments = 16);
    [[nodiscard]] static Mesh3d triangulate2d(std::span<const std::vector<Point2d>> rings);
    [[nodiscard]] static Mesh3d triangulate3d(std::span<const Point3d> polygon);
    [[nodiscard]] static Mesh3d merge(std::span<const Mesh3d> meshes);

    // --- FBIP Chained Transforms (O(1) pendingTransform_ accumulation) ---
    [[nodiscard]] Mesh3d translate(this Mesh3d self, Point3d delta);

    [[nodiscard]] Mesh3d rotate(this Mesh3d self, Point3d eulerDeg);

    [[nodiscard]] Mesh3d rotateAround(this Mesh3d self, const Line3d& axis, double angleDeg);

    [[nodiscard]] Mesh3d scale(this Mesh3d self, Point3d factors);

    [[nodiscard]] Mesh3d scale(this Mesh3d self, double uniform);

    [[nodiscard]] Mesh3d transform(this Mesh3d self, const Mat4d& matrix);

    [[nodiscard]] Mesh3d mirror(this Mesh3d self, const Plane3d& plane);

    // --- FBIP Chained Processing, Booleans, Subdivision & Artistic Deforms ---
    [[nodiscard]] Mesh3d trim(this Mesh3d self, Plane3d plane);
    [[nodiscard]] Mesh3d slice(this Mesh3d self, Plane3d plane);
    [[nodiscard]] Mesh3d clip(this Mesh3d self, Plane3d plane, bool closeClip = true);
    [[nodiscard]] Mesh3d corefineClip(this Mesh3d self, const Mesh3d& clipper, bool closeClip = true);
    [[nodiscard]] Mesh3d hull(this Mesh3d self);
    [[nodiscard]] Mesh3d alphaWrap(this Mesh3d self, double relativeAlpha = 20.0, double relativeOffset = 600.0);
    [[nodiscard]] Mesh3d optimalBoundingBox(this Mesh3d self);
    [[nodiscard]] Mesh3d tangentialRelax(this Mesh3d self, int iterations = 2);
    [[nodiscard]] Mesh3d geodesicDistanceAttribute(this Mesh3d self, Point3d sourcePoint, std::string attrName = "geodesic_distance");
    [[nodiscard]] Mesh3d sdfSegmentation(this Mesh3d self, std::uint32_t clusters = 5U, double smoothingLambda = 0.26, std::string attrName = "segment_id");
    [[nodiscard]] Mesh3d offset(this Mesh3d self, double dist, double voxelEdge = 0.0);
    [[nodiscard]] Mesh3d shell(this Mesh3d self, double thickness, double voxelEdge = 0.0);
    [[nodiscard]] Mesh3d solidify(this Mesh3d self, double thickness);
    [[nodiscard]] Mesh3d refine(this Mesh3d self, double maxEdgeLength);
    [[nodiscard]] Mesh3d smoothRefine(this Mesh3d self, double minSharpDeg = 60.0, double minSmoothness = 0.0, int subdivisions = 2);
    [[nodiscard]] Mesh3d remesh(this Mesh3d self, double targetEdgeLength, int iters = 1);
    [[nodiscard]] Mesh3d smooth(this Mesh3d self, int iters = 1, double timeStep = 0.01, MeshVertexSelector sel = {});
    [[nodiscard]] Mesh3d repair(this Mesh3d self);
    [[nodiscard]] Mesh3d simplify(this Mesh3d self, double targetEdgeRatio = 0.5);
    [[nodiscard]] Mesh3d fillHoles(this Mesh3d self);
    [[nodiscard]] Mesh3d keepLargest(this Mesh3d self);
    [[nodiscard]] Mesh3d subdivideLoop(this Mesh3d self, int iters = 1);
    [[nodiscard]] Mesh3d subdivideCatmullClark(this Mesh3d self, int iters = 1);
    [[nodiscard]] Mesh3d subdivideDooSabin(this Mesh3d self, int iters = 1);
    [[nodiscard]] Mesh3d subdivideSqrt3(this Mesh3d self, int iters = 1);
    [[nodiscard]] Mesh3d dual(this Mesh3d self);
    [[nodiscard]] Mesh3d pokeFaces(this Mesh3d self, double offsetMeters = 0.05);
    [[nodiscard]] Mesh3d bevelEdges(this Mesh3d self, double width = 0.05, int segments = 1, MeshEdgeSelector sel = {});
    [[nodiscard]] Mesh3d extrudeFaces(this Mesh3d self, double distance = 0.1, MeshFaceSelector sel = {});
    [[nodiscard]] Mesh3d insetFaces(this Mesh3d self, double thickness = 0.05, double depth = 0.0, MeshFaceSelector sel = {});
    [[nodiscard]] Mesh3d shrinkwrap(this Mesh3d self, const Mesh3d& target);
    [[nodiscard]] Mesh3d fair(this Mesh3d self);
    [[nodiscard]] Mesh3d voxelizeRemesh(this Mesh3d self, double voxelSize = 0.05);
    [[nodiscard]] Mesh3d flipNormals(this Mesh3d self);
    [[nodiscard]] Mesh3d weldVertices(this Mesh3d self, double eps = 1e-6);
    [[nodiscard]] Mesh3d symmetrize(this Mesh3d self, const Plane3d& plane);
    [[nodiscard]] Mesh3d splitEdges(this Mesh3d self);
    [[nodiscard]] Mesh3d triangulateSpike(this Mesh3d self, double offsetMeters = 0.05);

    [[nodiscard]] Mesh3d bend(this Mesh3d self, const Line3d& axis, double angleDeg);
    [[nodiscard]] Mesh3d twist(this Mesh3d self, const Line3d& axis, double angleDeg);
    [[nodiscard]] Mesh3d taper(this Mesh3d self, const Line3d& axis, double factor);
    [[nodiscard]] Mesh3d shear(this Mesh3d self, const Line3d& axis, double fx, double fy);
    [[nodiscard]] Mesh3d waveDeform(this Mesh3d self, double amp, double wavelength, double phase = 0.0, bool radial = false);
    [[nodiscard]] Mesh3d displaceNoise(this Mesh3d self, double amp, double freq = 1.0, int octaves = 3, std::uint32_t seed = 0, MeshVertexSelector sel = {});
    [[nodiscard]] Mesh3d displaceSinusoidal(this Mesh3d self, double amp, double fx, double fy, double fz, double phase = 0.0);
    [[nodiscard]] Mesh3d warpTwistRadial(this Mesh3d self, double twistRate, double radialAmp);
    [[nodiscard]] Mesh3d spherify(this Mesh3d self, double radius, double factor = 1.0, Point3d center = {});
    [[nodiscard]] Mesh3d latticeDeform(this Mesh3d self, Point3d bulge, double bendFactor = 0.0);
    [[nodiscard]] Mesh3d sculptGrab(this Mesh3d self, Point3d center, double radius, Point3d delta);
    [[nodiscard]] Mesh3d sculptPinch(this Mesh3d self, Point3d center, double radius, double strength);
    [[nodiscard]] Mesh3d flattenRegion(this Mesh3d self, MeshVertexSelector sel, Plane3d plane, double strength = 1.0);
    [[nodiscard]] Mesh3d inflate(this Mesh3d self, double distance, MeshVertexSelector sel = {});
    [[nodiscard]] Mesh3d deformRegion(this Mesh3d self, MeshVertexSelector sel, std::function<Point3d(const MeshVertexSample&)> fn);

    [[nodiscard]] Mesh3d arrayLinear(this Mesh3d self, std::uint32_t count, Point3d step, double stepScale = 1.0);
    [[nodiscard]] Mesh3d arrayX(this Mesh3d self, std::uint32_t count, double stepMeters);
    [[nodiscard]] Mesh3d arrayY(this Mesh3d self, std::uint32_t count, double stepMeters);
    [[nodiscard]] Mesh3d arrayZ(this Mesh3d self, std::uint32_t count, double stepMeters);
    [[nodiscard]] Mesh3d arrayGrid(this Mesh3d self, std::uint32_t nx, std::uint32_t ny, std::uint32_t nz, Point3d stepMeters);
    [[nodiscard]] Mesh3d arrayRadial(this Mesh3d self, std::uint32_t count, const Line3d& axis, double totalAngleDeg = 360.0);
    [[nodiscard]] Mesh3d arrayCurveSpiral(this Mesh3d self, std::uint32_t count, const Line3d& axis, double radius, double pitch, double turns);
    [[nodiscard]] Mesh3d scatterOn(this Mesh3d self, const Mesh3d& target, std::uint32_t count, std::uint32_t seed = 0, double scale = 1.0);
    [[nodiscard]] Mesh3d wireframe(this Mesh3d self, double radius = 0.02, int segments = 8);

    [[nodiscard]] Mesh3d boolean(this Mesh3d self, const Mesh3d& other, BooleanOperation op, MeshBooleanMode mode = MeshBooleanMode::FastManifold);
    [[nodiscard]] Mesh3d unite(this Mesh3d self, const Mesh3d& other, MeshBooleanMode mode = MeshBooleanMode::FastManifold);
    [[nodiscard]] Mesh3d subtract(this Mesh3d self, const Mesh3d& other, MeshBooleanMode mode = MeshBooleanMode::FastManifold);
    [[nodiscard]] Mesh3d intersect(this Mesh3d self, const Mesh3d& other, MeshBooleanMode mode = MeshBooleanMode::FastManifold);

    [[nodiscard]] Mesh3d morphTo(this Mesh3d self, const Mesh3d& target, double t, double voxelEdge = 0.05);

    // --- FBIP Chained Art, Color & Attribute Mounting ---
    [[nodiscard]] Mesh3d withGeometryId(this Mesh3d self, std::uint32_t id);
    [[nodiscard]] Mesh3d bindMaterial(this Mesh3d self, stucanvas::art::ArtStore& store, std::uint32_t materialId);
    [[nodiscard]] Mesh3d bindVectorArt(this Mesh3d self, stucanvas::art::ArtStore& store, std::uint32_t vectorArtId);
    [[nodiscard]] Mesh3d withMaterial(this Mesh3d self, std::uint32_t materialId);
    [[nodiscard]] Mesh3d withOpenPbr(this Mesh3d self, const stucanvas::art::OpenPbrMaterialNode& material);
    [[nodiscard]] Mesh3d withAnimeMaterial(this Mesh3d self, const stucanvas::art::AnimeMaterialNode& material);
    [[nodiscard]] Mesh3d withVectorArt(this Mesh3d self, std::uint32_t vectorArtId);
    [[nodiscard]] Mesh3d withVectorArt(this Mesh3d self, const stucanvas::art::VectorArtNode& style);
    [[nodiscard]] Mesh3d withCustomShader(this Mesh3d self, std::uint32_t customShaderId);
    [[nodiscard]] std::uint32_t geometryId() const noexcept { return art_.geometryId; }
    [[nodiscard]] Mesh3d withVertexColors(this Mesh3d self, std::vector<float> rgba);
    [[nodiscard]] Mesh3d withUvs(this Mesh3d self, std::vector<float> uvs);
    [[nodiscard]] Mesh3d withPlanarUV(this Mesh3d self, double scaleU = 1.0, double scaleV = 1.0);
    [[nodiscard]] Mesh3d withBoxUV(this Mesh3d self, double scale = 1.0);
    [[nodiscard]] Mesh3d withSphericalUV(this Mesh3d self);
    [[nodiscard]] Mesh3d withCylindricalUV(this Mesh3d self, double heightScale = 1.0);
    [[nodiscard]] Mesh3d flatShaded(this Mesh3d self);
    [[nodiscard]] Mesh3d withAttribute(this Mesh3d self, MeshNamedAttribute attr);
    [[nodiscard]] Mesh3d paintRegion(this Mesh3d self, MeshVertexSelector sel, std::array<float, 4> rgba, bool blend = true);

    // --- Queries & Conversions ---
    [[nodiscard]] std::vector<double> positions() const;
    [[nodiscard]] const std::vector<double>& rawPositions() const noexcept { return readData().positions; }
    [[nodiscard]] const std::vector<std::uint32_t>& indices() const noexcept { return readData().indices; }
    [[nodiscard]] std::size_t vertexCount() const noexcept { return readData().positions.size() / 3U; }
    [[nodiscard]] std::size_t triangleCount() const noexcept { return readData().indices.size() / 3U; }
    [[nodiscard]] bool empty() const noexcept { const auto& d = readData(); return d.positions.empty() || d.indices.empty(); }
    [[nodiscard]] const Mat4d& pendingTransform() const noexcept { return pendingTransform_; }
    [[nodiscard]] const ArtBinding& art() const noexcept { return art_; }
    [[nodiscard]] const std::vector<float>& vertexColors() const noexcept { return readData().vertexColors; }
    [[nodiscard]] const std::vector<float>& uvs() const noexcept { return readData().uvs; }
    [[nodiscard]] const std::vector<MeshNamedAttribute>& attributes() const noexcept { return readData().attributes; }

    [[nodiscard]] MeshValidation3d validate() const;
    [[nodiscard]] GeometryMetrics3d measure() const;
    [[nodiscard]] double volume() const { return measure().volume; }
    [[nodiscard]] double surfaceArea() const { return measure().surfaceArea; }
    [[nodiscard]] bool isManifold() const { const auto v = validate(); return v.valid && v.closed && !v.selfIntersecting; }
    [[nodiscard]] bool contains(Point3d pt) const;
    [[nodiscard]] double signedDistance(Point3d pt) const;
    [[nodiscard]] double hausdorffDistance(const Mesh3d& other) const;
    [[nodiscard]] std::vector<Mesh3d> extractComponents() const;
    [[nodiscard]] std::vector<Polyline3d> extractSkeleton() const;

    [[nodiscard]] Brep3d toBrep(double tolerance = 1e-4) const;
    [[nodiscard]] Volume3d toVolume(double voxelSize = 0.05, VolumeFieldKind kind = VolumeFieldKind::LevelSet, double exteriorBand = 3.0, double interiorBand = 3.0) const;
    [[nodiscard]] Vector toVector(const stucanvas::art::VectorArtNode& style = {}) const;
    [[nodiscard]] RenderObject toRenderObject() const;
    void exportTo(std::string_view filePath, GeometryExportFormat fmt = GeometryExportFormat::Obj) const;

private:
    void flushTransform();
    void applyTranslateImpl(Point3d delta);
    void applyRotateImpl(Point3d eulerDeg);
    void applyRotateAroundImpl(const Line3d& axis, double angleDeg);
    void applyScaleImpl(Point3d factors);
    void applyMirrorImpl(const Plane3d& plane);
    void applyTrimImpl(Plane3d plane);
    void applySliceImpl(Plane3d plane);
    void applyClipImpl(Plane3d plane, bool closeClip);
    void applyCorefineClipImpl(const Mesh3d& clipper, bool closeClip);
    void applyHullImpl();
    void applyAlphaWrapImpl(double relativeAlpha, double relativeOffset);
    void applyOptimalBoundingBoxImpl();
    void applyTangentialRelaxImpl(int iterations);
    void applyGeodesicDistanceAttributeImpl(Point3d sourcePoint, std::string attrName);
    void applySdfSegmentationImpl(std::uint32_t clusters, double smoothingLambda, std::string attrName);
    void applyOffsetImpl(double dist, double voxelEdge);
    void applyShellImpl(double thickness, double voxelEdge);
    void applySolidifyImpl(double thickness);
    void applyRefineImpl(double maxEdgeLength);
    void applySmoothRefineImpl(double minSharpDeg, double minSmoothness, int subdivisions);
    void applyRemeshImpl(double targetEdgeLength, int iters);
    void applySmoothImpl(int iters, double timeStep, MeshVertexSelector sel);
    void applyRepairImpl();
    void applySimplifyImpl(double targetEdgeRatio);
    void applyFillHolesImpl();
    void applyKeepLargestImpl();
    void applySubdivideLoopImpl(int iters);
    void applySubdivideCatmullClarkImpl(int iters);
    void applySubdivideDooSabinImpl(int iters);
    void applySubdivideSqrt3Impl(int iters);
    void applyDualImpl();
    void applyPokeFacesImpl(double offsetMeters);
    void applyBevelEdgesImpl(double width, int segments, MeshEdgeSelector sel);
    void applyExtrudeFacesImpl(double distance, MeshFaceSelector sel);
    void applyInsetFacesImpl(double thickness, double depth, MeshFaceSelector sel);
    void applyShrinkwrapImpl(const Mesh3d& target);
    void applyFairImpl();
    void applyVoxelizeRemeshImpl(double voxelSize);
    void applyFlipNormalsImpl();
    void applyWeldVerticesImpl(double eps);
    void applySymmetrizeImpl(const Plane3d& plane);
    void applySplitEdgesImpl();
    void applyTriangulateSpikeImpl(double offsetMeters);
    void applyBendImpl(const Line3d& axis, double angleDeg);
    void applyTwistImpl(const Line3d& axis, double angleDeg);
    void applyTaperImpl(const Line3d& axis, double factor);
    void applyShearImpl(const Line3d& axis, double fx, double fy);
    void applyWaveDeformImpl(double amp, double wavelength, double phase, bool radial);
    void applyDisplaceNoiseImpl(double amp, double freq, int octaves, std::uint32_t seed, MeshVertexSelector sel);
    void applyDisplaceSinusoidalImpl(double amp, double fx, double fy, double fz, double phase);
    void applyWarpTwistRadialImpl(double twistRate, double radialAmp);
    void applySpherifyImpl(double radius, double factor, Point3d center);
    void applyLatticeDeformImpl(Point3d bulge, double bendFactor);
    void applySculptGrabImpl(Point3d center, double radius, Point3d delta);
    void applySculptPinchImpl(Point3d center, double radius, double strength);
    void applyFlattenRegionImpl(MeshVertexSelector sel, Plane3d plane, double strength);
    void applyInflateImpl(double distance, MeshVertexSelector sel);
    void applyDeformRegionImpl(MeshVertexSelector sel, std::function<Point3d(const MeshVertexSample&)> fn);
    void applyArrayLinearImpl(std::uint32_t count, Point3d step, double stepScale);
    void applyArrayRadialImpl(std::uint32_t count, const Line3d& axis, double totalAngleDeg);
    void applyArrayCurveSpiralImpl(std::uint32_t count, const Line3d& axis, double radius, double pitch, double turns);
    void applyScatterOnImpl(const Mesh3d& target, std::uint32_t count, std::uint32_t seed, double scale);
    void applyWireframeImpl(double radius, int segments);
    void applyBooleanImpl(const Mesh3d& other, BooleanOperation op, MeshBooleanMode mode);
    void applyMorphImpl(const Mesh3d& target, double t, double voxelEdge);
    void setAttributeImpl(MeshNamedAttribute attr);
    void applyPaintRegionImpl(MeshVertexSelector sel, std::array<float, 4> rgba, bool blend);

    struct MeshPayload {
        std::vector<double> positions{};
        std::vector<std::uint32_t> indices{};
        std::vector<float> vertexColors{};
        std::vector<float> uvs{};
        std::vector<MeshNamedAttribute> attributes{};
    };
    [[nodiscard]] static const MeshPayload& emptyPayload() noexcept {
        static const MeshPayload kEmpty{};
        return kEmpty;
    }
    [[nodiscard]] const MeshPayload& readData() const noexcept { return data_ ? *data_ : emptyPayload(); }
    [[nodiscard]] MeshPayload& mutableData() {
        if (!data_) {
            data_ = std::make_shared<MeshPayload>();
        } else if (data_.use_count() > 1) {
            data_ = std::make_shared<MeshPayload>(*data_);
        }
        return *data_;
    }

    std::shared_ptr<MeshPayload> data_{};
    Mat4d pendingTransform_{Mat4d::identity()};
    ArtBinding art_{};
};

// ============================================================================
// Brep3d: C++23 deducing-this FBIP Value-Semantic OCCT B-Rep
// ============================================================================

namespace detail { struct OcctShapeHolder; }

class Brep3d {
public:
    Brep3d() = default;

    // --- Factories ---
    [[nodiscard]] static Brep3d box(Point3d size = {1.0, 1.0, 1.0}, bool centered = true);
    [[nodiscard]] static Brep3d roundedBox(Point3d size, double radius, bool centered = true);
    [[nodiscard]] Bounds3d bounds() const;
    [[nodiscard]] Point3d center() const { return bounds().center(); }
    [[nodiscard]] Point3d size() const { return bounds().size(); }
    [[nodiscard]] Brep3d placeAt(this Brep3d self, Point3d target = {});
    [[nodiscard]] BrepInspection3d inspect() const;
    [[nodiscard]] static Brep3d boxBounds(Point3d minPt, Point3d maxPt);
    [[nodiscard]] static Brep3d sphere(double radius = 0.5);
    [[nodiscard]] static Brep3d cylinder(double radius = 0.5, double height = 1.0, bool centered = true);
    [[nodiscard]] static Brep3d cone(double radiusA = 0.5, double radiusB = 0.0, double height = 1.0, bool centered = true);
    [[nodiscard]] static Brep3d torus(double majorRadius = 1.0, double minorRadius = 0.25);
    [[nodiscard]] static Brep3d wedge(Point3d size = {1.0, 1.0, 1.0}, double ltx = 0.0);
    [[nodiscard]] static Brep3d screw(double length = 1.0, double majorRadius = 0.2, double minorRadius = 0.15, double pitch = 0.2, bool centered = true);
    [[nodiscard]] static Brep3d platonic(PlatonicKind kind, double radius = 1.0);
    [[nodiscard]] static Brep3d patch(const Patch3d& p);
    [[nodiscard]] static Brep3d extrudeCircle(double radius, double height);
    [[nodiscard]] static Brep3d extrudeRectangle(Rectangle2d rect, double height);
    [[nodiscard]] static Brep3d extrudePolygon(std::span<const Point2d> polygon, double height, bool centered = true);
    // Simple closed profile in (radius, height), revolved from +X about +Z. Closure is implicit.
    [[nodiscard]] static Brep3d revolvePolygon(std::span<const Point2d> profile, double angleDeg = 360.0);
    [[nodiscard]] static Brep3d revolveCircle(Point2d center, double radius, double angleDeg = 360.0);
    [[nodiscard]] static Brep3d revolveRectangle(Rectangle2d rect, double angleDeg = 360.0);
    [[nodiscard]] static Brep3d loftCircles(Point3d c0, double r0, Point3d c1, double r1);
    [[nodiscard]] static Brep3d loftRectangles(Rectangle2d r0, double z0, Rectangle2d r1, double z1);
    [[nodiscard]] static Brep3d sweepCircle(Point3d p0, Point3d p1, double radius);
    [[nodiscard]] static Brep3d pipe(std::span<const Point3d> spine, double radius);
    [[nodiscard]] static Brep3d helicalSweep(const Line3d& axis, std::span<const Point2d> profileRz, double pitch, double length);
    [[nodiscard]] static Brep3d compound(std::span<const Brep3d> parts);
    [[nodiscard]] static Brep3d hull(std::span<const Point3d> points);
    [[nodiscard]] static Brep3d fromMesh(const Mesh3d& mesh, double tolerance = 1e-4);
    [[nodiscard]] static Brep3d fromStep(std::string_view filePath);
    [[nodiscard]] static Brep3d fromBrep(std::string_view filePath);
    [[nodiscard]] static Brep3d importFrom(std::string_view filePath);

    // --- FBIP Chained Operators ---
    [[nodiscard]] Brep3d translate(this Brep3d self, Point3d delta);
    [[nodiscard]] Brep3d rotate(this Brep3d self, Point3d eulerDeg);
    [[nodiscard]] Brep3d rotateAround(this Brep3d self, const Line3d& axis, double angleDeg);
    [[nodiscard]] Brep3d scale(this Brep3d self, double uniform);
    [[nodiscard]] Brep3d mirror(this Brep3d self, const Plane3d& plane);
    [[nodiscard]] Brep3d fillet(this Brep3d self, double radius, BrepEdgeSelector sel = {});
    [[nodiscard]] Brep3d chamfer(this Brep3d self, double distance, BrepEdgeSelector sel = {});
    [[nodiscard]] Brep3d draft(this Brep3d self, BrepFaceSelector sel, const Line3d& pullAxis, double angleDeg);
    [[nodiscard]] Brep3d shell(this Brep3d self, BrepFaceSelector sel, double thickness);
    [[nodiscard]] Brep3d offset(this Brep3d self, double offsetDist);
    [[nodiscard]] Brep3d slice(this Brep3d self, Plane3d plane);
    [[nodiscard]] Brep3d boolean(this Brep3d self, const Brep3d& other, BooleanOperation op, double fuzzyTol = 1e-5);
    [[nodiscard]] Brep3d unite(this Brep3d self, const Brep3d& other, double fuzzyTol = 1e-5);
    [[nodiscard]] Brep3d unite(this Brep3d self, std::span<const Brep3d> others, double fuzzyTol = 1e-5);
    [[nodiscard]] Brep3d subtract(this Brep3d self, const Brep3d& other, double fuzzyTol = 1e-5);
    [[nodiscard]] Brep3d subtract(this Brep3d self, std::span<const Brep3d> others, double fuzzyTol = 1e-5);
    [[nodiscard]] Brep3d intersect(this Brep3d self, const Brep3d& other, double fuzzyTol = 1e-5);
    [[nodiscard]] Brep3d arrayLinear(this Brep3d self, std::uint32_t count, Point3d step);
    [[nodiscard]] Brep3d arrayRadial(this Brep3d self, std::uint32_t count, const Line3d& axis, double totalAngleDeg = 360.0);

    [[nodiscard]] Brep3d withGeometryId(this Brep3d self, std::uint32_t id);
    [[nodiscard]] Brep3d bindMaterial(this Brep3d self, stucanvas::art::ArtStore& store, std::uint32_t materialId);
    [[nodiscard]] Brep3d bindVectorArt(this Brep3d self, stucanvas::art::ArtStore& store, std::uint32_t vectorArtId);
    [[nodiscard]] Brep3d withMaterial(this Brep3d self, std::uint32_t materialId);
    [[nodiscard]] Brep3d withOpenPbr(this Brep3d self, const stucanvas::art::OpenPbrMaterialNode& material);
    [[nodiscard]] Brep3d withAnimeMaterial(this Brep3d self, const stucanvas::art::AnimeMaterialNode& material);
    [[nodiscard]] Brep3d withVectorArt(this Brep3d self, std::uint32_t vectorArtId);
    [[nodiscard]] Brep3d withVectorArt(this Brep3d self, const stucanvas::art::VectorArtNode& style);
    [[nodiscard]] Brep3d withCustomShader(this Brep3d self, std::uint32_t customShaderId);
    [[nodiscard]] std::uint32_t geometryId() const noexcept { return art_.geometryId; }

    // --- Queries & Conversions ---
    [[nodiscard]] bool empty() const noexcept { return !shape_; }
    [[nodiscard]] std::uint32_t backendShapeId() const noexcept;
    [[nodiscard]] const ArtBinding& art() const noexcept { return art_; }
    [[nodiscard]] Mesh3d tessellate(double linearTolerance = 0.01, double angularTolerance = 0.5) const;
    [[nodiscard]] Volume3d toVolume(double voxelSize = 0.05, VolumeFieldKind kind = VolumeFieldKind::LevelSet, double exteriorBand = 3.0, double interiorBand = 3.0) const;
    [[nodiscard]] Vector toVector(const stucanvas::art::VectorArtNode& style = {}) const;
    [[nodiscard]] RenderObject toRenderObject() const;
    [[nodiscard]] BrepShapeStats stats() const;
    [[nodiscard]] GeometryMetrics3d measure() const;
    [[nodiscard]] Plane3d tangentPlaneAt(Point3d pt) const;
    void exportStep(std::string_view filePath) const;
    void exportBrep(std::string_view filePath) const;
    void exportTo(std::string_view filePath) const;
    void exportTo(std::string_view filePath, GeometryExportFormat fmt) const;

private:
    explicit Brep3d(std::shared_ptr<const detail::OcctShapeHolder> holder) : shape_(std::move(holder)) {}
    void applyTransformImpl(Point3d delta, Point3d eulerDeg, double uniformScale);
    void applyRotateAroundImpl(const Line3d& axis, double angleDeg);
    void applyMirrorImpl(Point3d origin, Point3d normal);
    void applyFilletImpl(double radius, BrepEdgeSelector sel);
    void applyChamferImpl(double distance, BrepEdgeSelector sel);
    void applyDraftImpl(BrepFaceSelector sel, const Line3d& pullAxis, double angleDeg);
    void applyShellImpl(BrepFaceSelector sel, double thickness);
    void applyOffsetImpl(double offsetDist);
    void applySliceImpl(Plane3d plane);
    void applyBooleanImpl(const Brep3d& other, BooleanOperation op, double fuzzyTol);
    void applyArrayLinearImpl(std::uint32_t count, Point3d step);
    void applyArrayRadialImpl(std::uint32_t count, const Line3d& axis, double totalAngleDeg);

    std::shared_ptr<const detail::OcctShapeHolder> shape_{};
    ArtBinding art_{};
};

// ============================================================================
// Volume3d: C++23 deducing-this FBIP Value-Semantic OpenVDB Volume
// ============================================================================

class Volume3d {
public:
    Volume3d() = default;

    // --- Factories ---
    [[nodiscard]] static Volume3d sphere(Point3d center = {}, double radius = 0.5, double voxelSize = 0.05, double halfWidth = 3.0);
    [[nodiscard]] static Volume3d box(Point3d minPt = {-0.5, -0.5, -0.5}, Point3d maxPt = {0.5, 0.5, 0.5}, double voxelSize = 0.05, double halfWidth = 3.0);
    [[nodiscard]] static Volume3d grid(std::uint32_t w, std::uint32_t h, std::uint32_t d, Point3d minPt, Point3d maxPt, VolumeFieldKind kind, std::vector<float> density, std::vector<float> temperature = {}, std::vector<float> flame = {});
    [[nodiscard]] static Volume3d fromField(std::uint32_t nx, std::uint32_t ny, std::uint32_t nz, Point3d minMeters, Point3d maxMeters, std::function<float(Point3d)> densityFn, VolumeFieldKind kind = VolumeFieldKind::Fog);
    [[nodiscard]] static Volume3d fromMesh(const Mesh3d& mesh, double voxelSize = 0.05, VolumeFieldKind kind = VolumeFieldKind::LevelSet, double exteriorBand = 3.0, double interiorBand = 3.0);
    [[nodiscard]] static Volume3d fromBrep(const Brep3d& brep, double voxelSize = 0.05, VolumeFieldKind kind = VolumeFieldKind::LevelSet, double exteriorBand = 3.0, double interiorBand = 3.0);

    // --- FBIP Chained Operators ---
    [[nodiscard]] Volume3d offset(this Volume3d self, double offsetWorld, VolumeRegionSelector sel = {});
    [[nodiscard]] Volume3d smooth(this Volume3d self, int iterations = 1, int filterWidth = 1, VolumeRegionSelector sel = {});
    [[nodiscard]] Volume3d sculptField(this Volume3d self, VolumeRegionSelector sel, std::function<float(const VolumeVoxelSample&)> fn);
    [[nodiscard]] Volume3d resample(this Volume3d self, double newVoxelSize);
    [[nodiscard]] Volume3d sdfToFog(this Volume3d self, double cutoffDistance = 0.0);
    [[nodiscard]] Volume3d boolean(this Volume3d self, const Volume3d& other, BooleanOperation op);
    [[nodiscard]] Volume3d unite(this Volume3d self, const Volume3d& other);
    [[nodiscard]] Volume3d subtract(this Volume3d self, const Volume3d& other);
    [[nodiscard]] Volume3d intersect(this Volume3d self, const Volume3d& other);

    [[nodiscard]] Volume3d withGeometryId(this Volume3d self, std::uint32_t id);
    [[nodiscard]] Volume3d bindMaterial(this Volume3d self, stucanvas::art::ArtStore& store, std::uint32_t materialId);
    [[nodiscard]] Volume3d bindVectorArt(this Volume3d self, stucanvas::art::ArtStore& store, std::uint32_t vectorArtId);
    [[nodiscard]] Volume3d withMaterial(this Volume3d self, std::uint32_t materialId);
    [[nodiscard]] Volume3d withVolumeMaterial(this Volume3d self, const stucanvas::art::VolumeMaterialNode& material);
    [[nodiscard]] Volume3d withVectorArt(this Volume3d self, std::uint32_t vectorArtId);
    [[nodiscard]] Volume3d withVectorArt(this Volume3d self, const stucanvas::art::VectorArtNode& style);
    [[nodiscard]] Volume3d withCustomShader(this Volume3d self, std::uint32_t customShaderId);
    [[nodiscard]] std::uint32_t geometryId() const noexcept { return art_.geometryId; }

    // --- Queries & Conversions ---
    [[nodiscard]] bool empty() const noexcept { const auto& d = readData(); return d.width == 0 || d.height == 0 || d.depth == 0 || d.density.empty(); }
    [[nodiscard]] std::uint32_t width() const noexcept { return readData().width; }
    [[nodiscard]] std::uint32_t height() const noexcept { return readData().height; }
    [[nodiscard]] std::uint32_t depth() const noexcept { return readData().depth; }
    [[nodiscard]] Point3d boundsMin() const noexcept { return readData().boundsMin; }
    [[nodiscard]] Point3d boundsMax() const noexcept { return readData().boundsMax; }
    [[nodiscard]] double voxelSize() const noexcept { return readData().voxelSize; }
    [[nodiscard]] VolumeFieldKind fieldKind() const noexcept { return readData().fieldKind; }
    [[nodiscard]] const std::vector<float>& density() const noexcept { return readData().density; }
    [[nodiscard]] const std::vector<float>& temperature() const noexcept { return readData().temperature; }
    [[nodiscard]] const std::vector<float>& flame() const noexcept { return readData().flame; }
    [[nodiscard]] const ArtBinding& art() const noexcept { return art_; }

    [[nodiscard]] Mesh3d toMesh(double isovalue = 0.0, double adaptivity = 0.0) const;
    [[nodiscard]] Brep3d toBrep(double tolerance = 1e-4) const { return toMesh().toBrep(tolerance); }
    [[nodiscard]] Vector toVector(double isovalue = 0.0, const stucanvas::art::VectorArtNode& style = {}) const;
    [[nodiscard]] RenderObject toRenderObject() const;

private:
    void applyOffsetImpl(double offsetWorld, VolumeRegionSelector sel);
    void applySmoothImpl(int iterations, int filterWidth, VolumeRegionSelector sel);
    void applySculptFieldImpl(VolumeRegionSelector sel, std::function<float(const VolumeVoxelSample&)> fn);
    void applyResampleImpl(double newVoxelSize);
    void applySdfToFogImpl(double cutoffDistance);
    void applyBooleanImpl(const Volume3d& other, BooleanOperation op);

    struct VolumePayload {
        std::uint32_t width{0};
        std::uint32_t height{0};
        std::uint32_t depth{0};
        Point3d boundsMin{};
        Point3d boundsMax{};
        double voxelSize{0.05};
        VolumeFieldKind fieldKind{VolumeFieldKind::Fog};
        std::vector<float> density{};
        std::vector<float> temperature{};
        std::vector<float> flame{};
    };
    [[nodiscard]] static const VolumePayload& emptyPayload() noexcept {
        static const VolumePayload kEmpty{};
        return kEmpty;
    }
    [[nodiscard]] const VolumePayload& readData() const noexcept { return data_ ? *data_ : emptyPayload(); }
    [[nodiscard]] VolumePayload& mutableData() {
        if (!data_) {
            data_ = std::make_shared<VolumePayload>();
        } else if (data_.use_count() > 1) {
            data_ = std::make_shared<VolumePayload>(*data_);
        }
        return *data_;
    }

    std::shared_ptr<VolumePayload> data_{};
    ArtBinding art_{};
};

// ============================================================================
// SvgX2d & Vector: C++23 deducing-this FBIP Vector Value Types
// ============================================================================

class Vector {
public:
    Vector() = default;
    explicit Vector(VectorAsset asset)
        : asset_(std::make_shared<VectorAsset>(std::move(asset))) {}

    // --- Factories ---
    [[nodiscard]] static Vector fromVectorPath(const VectorPath3dDesc& desc);
    [[nodiscard]] static Vector fromSvgX(const SvgX2d& svgx, const SvgXToVectorDesc& desc = {});
    [[nodiscard]] static Vector fromMesh(const Mesh3d& mesh, const stucanvas::art::VectorArtNode& style = {});
    [[nodiscard]] static Vector fromBrep(const Brep3d& brep, const stucanvas::art::VectorArtNode& style = {});
    [[nodiscard]] static Vector fromVolume(const Volume3d& volume, double isovalue = 0.0, const stucanvas::art::VectorArtNode& style = {});
    [[nodiscard]] static Vector fromPointCloud(const PointCloud3d& cloud, const stucanvas::art::VectorArtNode& style = {});
    [[nodiscard]] static Vector fromPointCloud(const PointCloud2d& cloud, double zMeters = 0.0, const stucanvas::art::VectorArtNode& style = {});
    [[nodiscard]] static Vector fromPolyline(const Polyline3d& poly, const stucanvas::art::VectorArtNode& style = {});
    [[nodiscard]] static Vector arrow(const VectorArrowDesc& desc);
    [[nodiscard]] static Vector vectorField(const VectorField3dDesc& desc);
    [[nodiscard]] static Vector streamlines(const VectorStreamlineDesc& desc);
    [[nodiscard]] static Vector axes(const VectorAxesDesc& desc = {});
    [[nodiscard]] static Vector grid3d(const VectorGrid3dDesc& desc = {});
    [[nodiscard]] static Vector parametricCurve(const ScalarParametric3DCurveFunc& fn, double tMin, double tMax, std::uint32_t samples = 128U, const stucanvas::art::VectorArtNode& style = {});
    [[nodiscard]] static Vector barChart3d(const VectorBarChart3dDesc& desc);
    [[nodiscard]] static Vector surfacePlot3d(const VectorSurfacePlot3dDesc& desc);
    [[nodiscard]] static Vector parametricSurface(const VectorParametricSurfaceDesc& desc);
    [[nodiscard]] static Vector scatterPlot3d(const VectorScatterPlot3dDesc& desc);
    [[nodiscard]] static Vector linePlot3d(const VectorLinePlot3dDesc& desc);
    [[nodiscard]] static Vector pieChart3d(const VectorPieChart3dDesc& desc);
    [[nodiscard]] static Vector ribbonPlot3d(const VectorRibbonPlot3dDesc& desc);
    [[nodiscard]] static Vector graph3d(const VectorGraph3dDesc& desc);
    [[nodiscard]] static Vector boundingBox(const VectorBoundingBoxDesc& desc);
    [[nodiscard]] static Vector coordinateBox3d(const VectorCoordinateBox3dDesc& desc = {});
    [[nodiscard]] static Vector merge(std::span<const Vector> items);

    // --- FBIP Spatial Transforms & Composition ---
    [[nodiscard]] Vector translate(this Vector self, Point3d delta);
    [[nodiscard]] Vector scale(this Vector self, double uniform);
    [[nodiscard]] Vector scale(this Vector self, Point3d factors);
    [[nodiscard]] Vector rotate(this Vector self, Point3d eulerDeg);
    [[nodiscard]] Vector rotateAround(this Vector self, Point3d pivot, Point3d axis, double angleDeg);
    [[nodiscard]] Vector transform(this Vector self, const Mat4d& m);
    [[nodiscard]] Vector placeAt(this Vector self, Point3d target = {});
    [[nodiscard]] Vector mergeWith(this Vector self, const Vector& other);

    // --- FBIP Bidirectional Art Binding & Style Modifiers ---
    [[nodiscard]] Vector withGeometryId(this Vector self, std::uint32_t id);
    [[nodiscard]] Vector bindVectorArt(this Vector self, stucanvas::art::ArtStore& store, std::uint32_t artId);
    [[nodiscard]] Vector withVectorArt(this Vector self, std::uint32_t id);
    [[nodiscard]] Vector withVectorArt(this Vector self, const stucanvas::art::VectorArtNode& style);
    [[nodiscard]] Vector withCustomShader(this Vector self, std::uint32_t id);
    [[nodiscard]] Vector withPrimaryColor(this Vector self, std::array<float, 4> rgba);
    [[nodiscard]] Vector withSecondaryColor(this Vector self, std::array<float, 4> rgba);
    [[nodiscard]] Vector withAccentColor(this Vector self, std::array<float, 4> rgba);
    [[nodiscard]] Vector withShading(this Vector self, stucanvas::art::VectorShadingMode mode);
    [[nodiscard]] Vector withColorMode(this Vector self, stucanvas::art::VectorColorMode mode);
    [[nodiscard]] Vector withStrokeWidth(this Vector self, float px);
    [[nodiscard]] Vector withGlow(this Vector self, float intensity);
    [[nodiscard]] Vector withOpacity(this Vector self, float alpha);
    [[nodiscard]] Vector withWireframe(this Vector self, bool enabled, float gridScale = 8.0f);
    [[nodiscard]] Vector withContours(this Vector self, bool enabled, float spacingMeters = 0.25f, float widthPx = 1.2f);
    [[nodiscard]] Vector withDash(this Vector self, float periodPx, float duty = 0.55f, float phase = 0.0f);
    [[nodiscard]] Vector withPulse(this Vector self, float phase, float width = 0.18f, float intensity = 1.5f);

    // --- FBIP Stateless Geometry & Art Animations ---
    [[nodiscard]] Vector write(this Vector self, double progress, const SvgXWriteAnimationConfig& config = {});
    [[nodiscard]] Vector morphTo(this Vector self, const Vector& target, double progress);
    [[nodiscard]] Vector animateTransform(this Vector self, double progress, Point3d deltaPos, Point3d deltaEulerDeg = {}, Point3d scaleFactor = {1.0, 1.0, 1.0});
    [[nodiscard]] Vector fadeIn(this Vector self, double progress);
    [[nodiscard]] Vector fadeOut(this Vector self, double progress);
    [[nodiscard]] Vector growFromCenter(this Vector self, double progress);
    [[nodiscard]] Vector pulseGlow(this Vector self, double progress, float minGlow = 0.0f, float maxGlow = 1.5f);
    [[nodiscard]] Vector flowDash(this Vector self, double progress, float cycles = 1.0f);
    [[nodiscard]] Vector travelPulse(this Vector self, double progress, float width = 0.18f, float intensity = 1.8f);
    [[nodiscard]] Vector animateArtTo(this Vector self, const stucanvas::art::VectorArtNode& target, double progress);
    [[nodiscard]] Vector warpWave(this Vector self, double progress, double amplitude = 0.15, double frequency = 3.0);

    // --- Queries ---
    [[nodiscard]] bool empty() const noexcept {
        const auto& a = readAsset();
        return a.draws.empty() && a.pointClouds.empty() && a.meshes.empty();
    }
    [[nodiscard]] Bounds3d bounds() const noexcept;
    [[nodiscard]] Point3d center() const noexcept { return bounds().center(); }
    [[nodiscard]] Point3d size() const noexcept { return bounds().size(); }
    [[nodiscard]] std::uint32_t geometryId() const noexcept { return art_.geometryId; }
    [[nodiscard]] const VectorAsset& asset() const noexcept { return readAsset(); }
    [[nodiscard]] const ArtBinding& art() const noexcept { return art_; }
    [[nodiscard]] RenderObject toRenderObject() const;

private:
    void applyTransformImpl(const Mat4d& m);
    void applyWriteImpl(double progress, const SvgXWriteAnimationConfig& config);
    void applyMorphImpl(const Vector& target, double progress);
    void applyWarpWaveImpl(double progress, double amplitude, double frequency);
    [[nodiscard]] stucanvas::art::VectorArtNode& ensureInlineArt();
    [[nodiscard]] static const VectorAsset& emptyAsset() noexcept {
        static const VectorAsset kEmpty{};
        return kEmpty;
    }
    [[nodiscard]] const VectorAsset& readAsset() const noexcept { return asset_ ? *asset_ : emptyAsset(); }
    [[nodiscard]] VectorAsset& mutableAsset() {
        if (!asset_) {
            asset_ = std::make_shared<VectorAsset>();
        } else if (asset_.use_count() > 1) {
            asset_ = std::make_shared<VectorAsset>(*asset_);
        }
        return *asset_;
    }

    std::shared_ptr<VectorAsset> asset_{};
    ArtBinding art_{};
};

class SvgX2d {
public:
    SvgX2d() = default;
    explicit SvgX2d(stucanvas::svgx::SvgXDocument doc)
        : doc_(std::make_shared<stucanvas::svgx::SvgXDocument>(std::move(doc))) {}

    [[nodiscard]] static SvgX2d fromSvg(std::string_view svgXml);
    [[nodiscard]] static SvgX2d fromContours(const SvgXFlattenedContours& contours);
    [[nodiscard]] static SvgX2d fromCircle(const Circle2d& c, stucanvas::svgx::SvgXColor stroke = {255, 255, 255, 255}, double strokeWidth = 2.0);
    [[nodiscard]] static SvgX2d fromRectangle(const Rectangle2d& r, stucanvas::svgx::SvgXColor stroke = {255, 255, 255, 255}, double strokeWidth = 2.0);
    [[nodiscard]] static SvgX2d fromSegment(const Segment2d& s, stucanvas::svgx::SvgXColor stroke = {255, 255, 255, 255}, double strokeWidth = 2.0);
    [[nodiscard]] static SvgX2d fromLineSegments(const LineSegments2d& segs, stucanvas::svgx::SvgXColor stroke = {255, 255, 255, 255}, double strokeWidth = 2.0);
    [[nodiscard]] static SvgX2d fromPointCloud(const PointCloud2d& cloud, double pointRadius = 2.0, stucanvas::svgx::SvgXColor fill = {255, 255, 255, 255});
    [[nodiscard]] static SvgX2d fromPointCloud(const PointCloud3d& cloud, double pointRadius = 2.0, stucanvas::svgx::SvgXColor fill = {255, 255, 255, 255});
    [[nodiscard]] static SvgX2d fromImplicitContour(const ScalarImplicit2DFunc& fn, Rectangle2d domain, int resolution = 64, stucanvas::svgx::SvgXColor stroke = {255, 255, 255, 255}, double strokeWidth = 2.0);
    [[nodiscard]] static SvgX2d fromParametricCurve(const ScalarParametric2DFunc& fn, double tMin, double tMax, int samples = 128, stucanvas::svgx::SvgXColor stroke = {255, 255, 255, 255}, double strokeWidth = 2.0);
    [[nodiscard]] static SvgX2d merge(std::span<const SvgX2d> items);
    [[nodiscard]] static SvgX2d layoutRow(std::span<const SvgX2d> items, double gap = 0.0, SvgXAlign verticalAlign = SvgXAlign::Center);
    [[nodiscard]] static SvgX2d layoutColumn(std::span<const SvgX2d> items, double gap = 0.0, SvgXAlign horizontalAlign = SvgXAlign::Center);

    [[nodiscard]] SvgX2d transform(this SvgX2d self, const stucanvas::svgx::SvgXTransform& tx, std::string_view targetId = {}, bool replaceExisting = false);
    [[nodiscard]] SvgX2d translate(this SvgX2d self, Point2d delta);
    [[nodiscard]] SvgX2d scale(this SvgX2d self, double uniform);
    [[nodiscard]] SvgX2d scale(this SvgX2d self, Point2d factors);
    [[nodiscard]] SvgX2d rotate(this SvgX2d self, double angleDeg);
    [[nodiscard]] SvgX2d rotateAround(this SvgX2d self, Point2d pivot, double angleDeg);
    [[nodiscard]] SvgX2d placeAt(this SvgX2d self, Point2d target = {}, SvgXAlign anchor = SvgXAlign::Center);
    [[nodiscard]] SvgX2d fitInto(this SvgX2d self, const Rectangle2d& rect, SvgXAlign align = SvgXAlign::Center, bool preserveAspect = true);
    [[nodiscard]] SvgX2d alignIn(this SvgX2d self, const Rectangle2d& container, SvgXAlign align = SvgXAlign::Center, Point2d offset = {});
    [[nodiscard]] SvgX2d alignTo(this SvgX2d self, const SvgX2d& other, SvgXAlign selfAnchor, SvgXAlign otherAnchor, Point2d offset = {});
    [[nodiscard]] SvgX2d write(this SvgX2d self, double progress, const SvgXWriteAnimationConfig& cfg = {});
    [[nodiscard]] SvgX2d warp(this SvgX2d self, const SvgXWarpConfig& cfg);
    [[nodiscard]] SvgX2d localWarp(this SvgX2d self, const SvgXLocalWarpConfig& cfg);
    [[nodiscard]] SvgX2d warpRegion(this SvgX2d self, SvgXRegionSelector sel, std::function<Point2d(const SvgXPointSample&)> fn);
    [[nodiscard]] SvgXInspection2d inspect() const;
    [[nodiscard]] SvgX2d unite(this SvgX2d self, const SvgX2d& other);
    [[nodiscard]] SvgX2d subtract(this SvgX2d self, const SvgX2d& other);
    [[nodiscard]] SvgX2d intersect(this SvgX2d self, const SvgX2d& other);
    [[nodiscard]] SvgX2d boolean(this SvgX2d self, const SvgX2d& other, SvgXBooleanOp op);
    [[nodiscard]] SvgX2d cut(this SvgX2d self, const SvgXCutConfig& cfg);
    [[nodiscard]] SvgX2d cutBy(this SvgX2d self, const SvgX2d& cutter, SvgXCutSide side = SvgXCutSide::Both);
    [[nodiscard]] SvgX2d morphTo(this SvgX2d self, const SvgX2d& target, const SvgXMorphConfig& cfg);
    [[nodiscard]] SvgX2d featureMorphTo(this SvgX2d self, const SvgX2d& target, const SvgXFeatureMorphConfig& cfg);
    [[nodiscard]] SvgX2d withVectorArt(this SvgX2d self, std::uint32_t id);

    [[nodiscard]] Rectangle2d bounds() const;
    [[nodiscard]] Point2d size() const;
    [[nodiscard]] Point2d center() const;
    [[nodiscard]] Point2d anchorPoint(SvgXAlign align) const;

    [[nodiscard]] SvgXFlattenedContours flatten(std::uint32_t curveSubdivisions = 16U, bool expandStrokes = false) const;
    [[nodiscard]] LineSegments2d toLineSegments(std::uint32_t curveSubdivisions = 16U) const;
    [[nodiscard]] PointCloud2d toPointCloud(std::uint32_t curveSubdivisions = 16U) const;
    [[nodiscard]] Mesh2d toMesh2d(std::uint32_t curveSubdivisions = 16U) const;
    [[nodiscard]] Mesh3d toMesh3d(double height = 0.2, std::uint32_t curveSubdivisions = 16U) const;
    [[nodiscard]] Vector toVector(const SvgXToVectorDesc& desc = {}) const;

    [[nodiscard]] const stucanvas::svgx::SvgXDocument& document() const noexcept { return readDoc(); }
    [[nodiscard]] const ArtBinding& art() const noexcept { return art_; }

private:
    void applyTransformImpl(const stucanvas::svgx::SvgXTransform& tx, std::string_view targetId, bool replaceExisting);
    void applyRotateAroundImpl(Point2d pivot, double angleDeg);
    void applyPlaceAtImpl(Point2d target, SvgXAlign anchor);
    void applyFitIntoImpl(const Rectangle2d& rect, SvgXAlign align, bool preserveAspect);
    void applyAlignInImpl(const Rectangle2d& container, SvgXAlign align, Point2d offset);
    void applyAlignToImpl(const SvgX2d& other, SvgXAlign selfAnchor, SvgXAlign otherAnchor, Point2d offset);
    void applyWriteImpl(double progress, const SvgXWriteAnimationConfig& cfg);
    void applyWarpImpl(const SvgXWarpConfig& cfg);
    void applyLocalWarpImpl(const SvgXLocalWarpConfig& cfg);
    void applyWarpRegionImpl(SvgXRegionSelector sel, std::function<Point2d(const SvgXPointSample&)> fn);
    void applyBooleanImpl(const SvgX2d& other, SvgXBooleanOp op);
    void applyCutImpl(const SvgXCutConfig& cfg);
    void applyCutByImpl(const SvgX2d& cutter, SvgXCutSide side);
    void applyMorphImpl(const SvgX2d& target, const SvgXMorphConfig& cfg);
    void applyFeatureMorphImpl(const SvgX2d& target, const SvgXFeatureMorphConfig& cfg);

    [[nodiscard]] static const stucanvas::svgx::SvgXDocument& emptyDoc() noexcept {
        static const stucanvas::svgx::SvgXDocument kEmpty{};
        return kEmpty;
    }
    [[nodiscard]] const stucanvas::svgx::SvgXDocument& readDoc() const noexcept { return doc_ ? *doc_ : emptyDoc(); }
    [[nodiscard]] stucanvas::svgx::SvgXDocument& mutableDoc() {
        if (!doc_) {
            doc_ = std::make_shared<stucanvas::svgx::SvgXDocument>();
        } else if (doc_.use_count() > 1) {
            doc_ = std::make_shared<stucanvas::svgx::SvgXDocument>(*doc_);
        }
        return *doc_;
    }

    std::shared_ptr<stucanvas::svgx::SvgXDocument> doc_{};
    ArtBinding art_{};
};

// ============================================================================
// RenderObject: Stateless FBIP Resource-Art-Binding Renderable Unit
// (All non-SvgX formats lower into Resource + Art + Binding for cmdDraw)
// ============================================================================

using GeometryResource = std::variant<
    std::monostate,
    Mesh3d,
    Brep3d,
    Volume3d,
    PointCloud3d,
    Polyline3d,
    Vector
>;

class RenderObject {
public:
    RenderObject() = default;

    // --- Factories ---
    [[nodiscard]] static RenderObject from(Mesh3d mesh);
    [[nodiscard]] static RenderObject from(Brep3d brep);
    [[nodiscard]] static RenderObject from(Volume3d volume);
    [[nodiscard]] static RenderObject from(PointCloud3d cloud);
    [[nodiscard]] static RenderObject from(Polyline3d polyline);
    [[nodiscard]] static RenderObject from(Vector vector);
    [[nodiscard]] static RenderObject make(GeometryResource resource,
                                           stucanvas::art::ArtPayload art,
                                           Mat4d modelMatrix = Mat4d::identity());

    // --- FBIP Resource / Art / Binding Modifiers ---
    [[nodiscard]] RenderObject withResource(this RenderObject self, GeometryResource resource);
    [[nodiscard]] RenderObject withArt(this RenderObject self, stucanvas::art::ArtPayload art);
    [[nodiscard]] RenderObject withArtId(this RenderObject self, std::uint32_t artId);
    [[nodiscard]] RenderObject withGeometryId(this RenderObject self, std::uint32_t id);
    [[nodiscard]] RenderObject bindArt(this RenderObject self, stucanvas::art::ArtStore& store, std::uint32_t artId);

    // --- FBIP Spatial Transforms ---
    [[nodiscard]] RenderObject translate(this RenderObject self, Point3d delta);
    [[nodiscard]] RenderObject scale(this RenderObject self, double uniform);
    [[nodiscard]] RenderObject scale(this RenderObject self, Point3d factors);
    [[nodiscard]] RenderObject rotate(this RenderObject self, Point3d eulerDeg);
    [[nodiscard]] RenderObject transform(this RenderObject self, const Mat4d& m);

    // --- FBIP Stateless Animations & Deformations (returns new Resource-Art-Binding) ---
    [[nodiscard]] RenderObject animateTransform(this RenderObject self, double progress,
                                                Point3d deltaPos,
                                                Point3d deltaEulerDeg = {},
                                                Point3d scaleFactor = {1.0, 1.0, 1.0});
    [[nodiscard]] RenderObject animateArtTo(this RenderObject self, const stucanvas::art::ArtPayload& target, double progress);
    [[nodiscard]] RenderObject fadeIn(this RenderObject self, double progress);
    [[nodiscard]] RenderObject fadeOut(this RenderObject self, double progress);
    [[nodiscard]] RenderObject growFromCenter(this RenderObject self, double progress);
    [[nodiscard]] RenderObject pulseEmissive(this RenderObject self, double progress, float minIntensity = 0.0f, float maxIntensity = 2.0f);
    [[nodiscard]] RenderObject morphTo(this RenderObject self, const RenderObject& target, double progress);
    [[nodiscard]] RenderObject deformWave(this RenderObject self, double progress, double amplitude = 0.15, double frequency = 3.0);

    // --- Queries ---
    [[nodiscard]] bool empty() const noexcept { return std::holds_alternative<std::monostate>(resource_); }
    [[nodiscard]] const GeometryResource& resource() const noexcept { return resource_; }
    [[nodiscard]] const std::optional<stucanvas::art::ArtPayload>& art() const noexcept { return art_; }
    [[nodiscard]] const ArtBinding& binding() const noexcept { return binding_; }
    [[nodiscard]] const Mat4d& modelMatrix() const noexcept { return modelMatrix_; }
    [[nodiscard]] std::uint32_t geometryId() const noexcept { return binding_.geometryId; }

private:
    GeometryResource resource_{};
    std::optional<stucanvas::art::ArtPayload> art_{};
    ArtBinding binding_{};
    Mat4d modelMatrix_{Mat4d::identity()};
};

// ============================================================================
// Analytic 2D/3D GeoGebra Constructions (Pure Value Functions)
// ============================================================================

[[nodiscard]] double distance(Point2d a, Point2d b) noexcept;
[[nodiscard]] double distance(Point3d a, Point3d b) noexcept;
[[nodiscard]] Line2d perpendicularLine(const Line2d& line, Point2d through);
[[nodiscard]] Line2d parallelLine(const Line2d& line, Point2d through);
[[nodiscard]] std::vector<Line2d> tangentLines(const Circle2d& circle, Point2d through);
[[nodiscard]] std::vector<Line2d> commonTangentLines(const Circle2d& c1, const Circle2d& c2);
[[nodiscard]] std::vector<Point2d> intersectPoints(const Line2d& a, const Line2d& b);
[[nodiscard]] std::vector<Point2d> intersectPoints(const Line2d& line, const Circle2d& circle);
[[nodiscard]] std::vector<Point2d> intersectPoints(const Circle2d& a, const Circle2d& b);
[[nodiscard]] Point2d projectPoint(const Line2d& line, Point2d pt);
[[nodiscard]] Point2d projectPoint(const Circle2d& circle, Point2d pt);
[[nodiscard]] Point3d projectPoint(const Plane3d& plane, Point3d pt);
[[nodiscard]] Point2d pointOnObject(const Circle2d& circle, double tRad);
[[nodiscard]] Point2d pointOnObject(const Segment2d& seg, double t);

// ============================================================================
// Generic Procedural MeshBuilder & 3D Noise Helpers
// ============================================================================

class MeshBuilder {
public:
    MeshBuilder() = default;

    std::uint32_t addVertex(Point3d pos, Point2d uv = {}, std::array<float, 4> rgba = {1.0f, 1.0f, 1.0f, 1.0f});
    void addTriangle(std::uint32_t a, std::uint32_t b, std::uint32_t c);
    void addQuad(std::uint32_t a, std::uint32_t b, std::uint32_t c, std::uint32_t d);
    void addBox(Point3d minMeters, Point3d maxMeters, std::array<float, 4> rgba = {1.0f, 1.0f, 1.0f, 1.0f});
    void addBeam(Point3d startMeters, Point3d endMeters, double radiusMeters, int segments = 8, std::array<float, 4> rgba = {1.0f, 1.0f, 1.0f, 1.0f});

    [[nodiscard]] std::size_t vertexCount() const noexcept { return positions_.size() / 3U; }
    [[nodiscard]] std::size_t triangleCount() const noexcept { return indices_.size() / 3U; }
    [[nodiscard]] Mesh3d build() const;

private:
    std::vector<double> positions_{};
    std::vector<std::uint32_t> indices_{};
    std::vector<float> uvs_{};
    std::vector<float> colors_{};
    bool hasCustomColors_{false};
};

[[nodiscard]] double valueNoise3d(Point3d p) noexcept;
[[nodiscard]] double fbm3d(Point3d p, int octaves = 4, double lacunarity = 2.0, double gain = 0.5) noexcept;

} // namespace stucanvas::modeling
