module;

#include "utils/flex_vector.hpp"
#include <stuplot/utils/interval.hpp>
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string_view>
#include <vector>

export module stucanvas.geometry;

export namespace stucanvas::geometry {

using PlotInterval = ::StuPlot::IntervalSet<double>;
using ImplicitPlot2DFunc = std::function<PlotInterval(const PlotInterval&, const PlotInterval&)>;
using ImplicitPlot3DFunc = std::function<PlotInterval(const PlotInterval&, const PlotInterval&, const PlotInterval&)>;
using ParametricPlot2DFunc = std::function<PlotInterval(const PlotInterval&)>;
using ParametricPlot3DFunc = std::function<PlotInterval(const PlotInterval&, const PlotInterval&)>;

using ScalarImplicit2DFunc = std::function<double(double, double)>;
using ScalarImplicit3DFunc = std::function<double(double, double, double)>;
using ScalarParametric2DFunc = std::function<double(double)>;
using ScalarParametric3DFunc = std::function<double(double, double)>;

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

enum class SolveMode : std::uint8_t { Auto = 0, Analytic = 1, Discrete = 2, Iterative = 3 };
enum class PlatonicKind : std::uint8_t {
    Tetrahedron = 0,
    Hexahedron = 1,
    Octahedron = 2,
    Dodecahedron = 3,
    Icosahedron = 4
};

struct AssetId {
    std::uint32_t slot{};
    friend bool operator==(AssetId lhs, AssetId rhs) noexcept { return lhs.slot == rhs.slot; }
};

enum class AssetKind : std::uint8_t {
    Empty, Scalar, Point2d, Point3d, Segment2d, Segment3d, Triangle2d, Triangle3d,
    Circle2d, Rectangle2d, Line2d, Ray2d, Arc2d, Line3d, Ray3d, Circle3d, Arc3d,
    Plane3d, Patch3d, PointCloud2d, PointCloud3d, LineSegments2d, Polyline3d, Mesh2d, Mesh3d, Brep3d, Volume3d,
    MeshValidation3d, GeometryMetrics3d
};
enum class Representation : std::uint8_t { None, Analytic2d, Analytic3d, Discrete2d, Discrete3d, Brep, Volume };
enum class GeometryNodeKind : std::uint16_t {
    Scalar, DistanceScalar,
    Point2, Point3, Segment2, Segment3, Triangle2, Triangle3, Circle2, Rectangle2,
    Line2, Ray2, Arc2, PerpendicularLine2, ParallelLine2, TangentLine2, CommonTangentLine2,
    PointOnObject2, ProjectPointOnObject2, IntersectPoint2,
    Line3, Ray3, Circle3, Arc3, Plane3, Patch3, TangentPlane3,
    PointOnObject3, ProjectPointOnObject3, IntersectPoint3,
    PlatonicMesh3, PlatonicBrep3, PatchMesh3, PatchBrep3,
    ImplicitPlot2, ImplicitPlot3, ParametricPlot2, ParametricPlot3,
    ImplicitContour2, ImplicitSurfaceMesh3, ParametricCurve2, ParametricSurfaceMesh3,
    Triangulate2, Triangulate3, RawMesh3, BoxBrep3, SphereBrep3, CylinderBrep3, ConeBrep3, TorusBrep3, WedgeBrep3,
    BooleanBrep3, ExtrudeBrep3, RevolveBrep3, LoftBrep3, SweepBrep3, DraftBrep3, ChamferBrep3, FilletBrep3,
    ShellBrep3, TransformBrep3, MirrorBrep3, PipePathBrep3, OffsetBrep3, SliceBrepPlane3, MeasureBrep3,
    ScrewBrep3, ExtrudePolygon2Brep3, MorphPolygon2Brep3, HullBrep3, MeshToBrep3,
    TessellateBrep3, BoxMesh3, SphereMesh3, CylinderMesh3, ConeMesh3, TorusMesh3, WedgeMesh3, ScrewMesh3,
    ExtrudeMesh3, RevolveMesh3, LoftMesh3, SweepMesh3, PipePathMesh3, OffsetMesh3, ShellMesh3, SliceMeshPlane3,
    TransformMesh3, MirrorMesh3, TrimMesh3, HullMesh3, RefineMesh3, SmoothRefineMesh3,
    Remesh3, SmoothMesh3, RepairMesh3, SimplifyMesh3, FillHolesMesh3, KeepLargestMesh3,
    SubdivideLoopMesh3, ExtrudePolygon2Mesh3, MorphPolygon2Mesh3, MorphMesh3,
    BooleanMesh3, ValidateMesh3, MeasureMesh3,
    DiscretizeCurve3, DiscretizeSurface3,
    VolumeGrid3, VolumeSphere3, VolumeBox3, VolumeBoolean3,
    VolumeOffset3, VolumeSmooth3, VolumeResample3, VolumeSdfToFog3,
    MeshToVolume3, VolumeToMesh3, BrepToVolume3, VolumeToBrep3
};
enum class VolumeFieldKind : std::uint8_t { Fog = 0, LevelSet = 1 };
enum class BooleanOperation : std::uint8_t { Union, Difference, Intersection };
enum class MeshBooleanMode : std::uint8_t { FastManifold, RobustCGAL };

struct Mesh2dRecord {
    std::uint32_t positionOffset{};
    std::uint32_t positionCount{};
    std::uint32_t indexOffset{};
    std::uint32_t triangleCount{};
};
struct Mesh3dRecord {
    std::uint32_t positionOffset{};
    std::uint32_t positionCount{};
    std::uint32_t indexOffset{};
    std::uint32_t triangleCount{};
    std::uint32_t ownerNode{};
};
struct PointCloud2dRecord { std::uint32_t offset{}; std::uint32_t count{}; std::uint32_t ownerNode{}; };
struct PointCloud3dRecord { std::uint32_t offset{}; std::uint32_t count{}; std::uint32_t ownerNode{}; };
struct LineSegments2dRecord { std::uint32_t offset{}; std::uint32_t count{}; std::uint32_t ownerNode{}; };
struct Polyline3dRecord { std::uint32_t offset{}; std::uint32_t count{}; std::uint32_t ownerNode{}; };
struct Brep3dRecord { std::uint32_t backendShape{}; double tolerance{}; };
struct Volume3dRecord {
    std::uint32_t width{0};
    std::uint32_t height{0};
    std::uint32_t depth{0};
    Point3d boundsMin{};
    Point3d boundsMax{};
    double voxelSize{0.05};
    VolumeFieldKind fieldKind{VolumeFieldKind::Fog};
    std::uint32_t densityOffset{0};
    std::uint32_t temperatureOffset{0};
    std::uint32_t flameOffset{0};
    std::uint32_t voxelCount{0};
    std::uint32_t ownerNode{0};
    bool hasTemperature{false};
    bool hasFlame{false};
    std::uint64_t contentHash{0};
};
struct BrepShapeStats {
    std::uint32_t solids{};
    std::uint32_t shells{};
    std::uint32_t faces{};
    std::uint32_t edges{};
};
struct MeshValidation3d { bool valid{}; bool closed{}; bool selfIntersecting{}; };
struct GeometryMetrics3d { double volume{}; double surfaceArea{}; };
struct AssetRecord {
    AssetKind kind{AssetKind::Empty};
    Representation representation{Representation::None};
    std::uint32_t payloadIndex{};
    std::uint32_t sourceNode{};
    std::uint32_t flags{};
};

class AssetStore {
public:
    AssetStore();
    AssetStore(const AssetStore&) = delete;
    AssetStore& operator=(const AssetStore&) = delete;
    ~AssetStore();
    void reserve(std::size_t assetCount);

    [[nodiscard]] AssetId addScalar(double value, std::uint32_t node);
    [[nodiscard]] AssetId addPoint2(Point2d value, std::uint32_t node);
    [[nodiscard]] AssetId addCircle2(Circle2d value, std::uint32_t node);
    [[nodiscard]] AssetId addRectangle2(Rectangle2d value, std::uint32_t node);
    [[nodiscard]] AssetId addLine2(Line2d value, std::uint32_t node);
    [[nodiscard]] AssetId addRay2(Ray2d value, std::uint32_t node);
    [[nodiscard]] AssetId addArc2(Arc2d value, std::uint32_t node);
    [[nodiscard]] AssetId addPoint3(Point3d value, std::uint32_t node);
    [[nodiscard]] AssetId addLine3(Line3d value, std::uint32_t node);
    [[nodiscard]] AssetId addRay3(Ray3d value, std::uint32_t node);
    [[nodiscard]] AssetId addCircle3(Circle3d value, std::uint32_t node);
    [[nodiscard]] AssetId addArc3(Arc3d value, std::uint32_t node);
    [[nodiscard]] AssetId addPlane3(Plane3d value, std::uint32_t node);
    [[nodiscard]] AssetId addPatch3(Patch3d value, std::uint32_t node);
    [[nodiscard]] AssetId addSegment2(Segment2d value, std::uint32_t node);
    [[nodiscard]] AssetId addSegment3(Segment3d value, std::uint32_t node);
    [[nodiscard]] AssetId addTriangle2(Triangle2d value, std::uint32_t node);
    [[nodiscard]] AssetId addTriangle3(Triangle3d value, std::uint32_t node);
    [[nodiscard]] AssetId addMesh2Triangle(Triangle2d value, std::uint32_t node);
    [[nodiscard]] AssetId addBrep3(std::uint32_t backendShape, std::uint32_t node, double tolerance);
    [[nodiscard]] AssetId addValidation3(MeshValidation3d value, std::uint32_t node);
    [[nodiscard]] AssetId addMetrics3(GeometryMetrics3d value, Representation rep, std::uint32_t node);
    [[nodiscard]] AssetId addMesh3(const double* xyz, std::uint64_t vertexCount,
                                   const std::uint32_t* indices, std::uint64_t triangleCount,
                                   std::uint32_t node);
    [[nodiscard]] AssetId addVolume3(std::uint32_t width, std::uint32_t height, std::uint32_t depth,
                                     Point3d boundsMin, Point3d boundsMax, double voxelSize,
                                     VolumeFieldKind fieldKind,
                                     const float* density, const float* temperature, const float* flame,
                                     std::uint32_t node);
    [[nodiscard]] AssetId addPointCloud2(const Point2d* points, std::uint64_t count, std::uint32_t node);
    [[nodiscard]] AssetId addPointCloud3(const Point3d* points, std::uint64_t count, std::uint32_t node);
    [[nodiscard]] AssetId addLineSegments2(const Segment2d* segments, std::uint64_t count, std::uint32_t node);
    [[nodiscard]] AssetId addPolyline3(const Point3d* points, std::uint64_t count, std::uint32_t node);

    [[nodiscard]] const AssetRecord& record(AssetId id) const;
    [[nodiscard]] double scalar(AssetId id) const;
    [[nodiscard]] const Point2d& point2(AssetId id) const;
    [[nodiscard]] const Circle2d& circle2(AssetId id) const;
    [[nodiscard]] const Rectangle2d& rectangle2(AssetId id) const;
    [[nodiscard]] const Line2d& line2(AssetId id) const;
    [[nodiscard]] const Ray2d& ray2(AssetId id) const;
    [[nodiscard]] const Arc2d& arc2(AssetId id) const;
    [[nodiscard]] const Point3d& point3(AssetId id) const;
    [[nodiscard]] const Line3d& line3(AssetId id) const;
    [[nodiscard]] const Ray3d& ray3(AssetId id) const;
    [[nodiscard]] const Circle3d& circle3(AssetId id) const;
    [[nodiscard]] const Arc3d& arc3(AssetId id) const;
    [[nodiscard]] const Plane3d& plane3(AssetId id) const;
    [[nodiscard]] const Patch3d& patch3(AssetId id) const;
    [[nodiscard]] const Segment2d& segment2(AssetId id) const;
    [[nodiscard]] const Segment3d& segment3(AssetId id) const;
    [[nodiscard]] const Triangle2d& triangle2(AssetId id) const;
    [[nodiscard]] const Triangle3d& triangle3(AssetId id) const;
    [[nodiscard]] const Mesh3dRecord& mesh3(AssetId id) const;
    [[nodiscard]] const PointCloud2dRecord& pointCloud2(AssetId id) const;
    [[nodiscard]] const PointCloud3dRecord& pointCloud3(AssetId id) const;
    [[nodiscard]] const LineSegments2dRecord& lineSegments2(AssetId id) const;
    [[nodiscard]] const Polyline3dRecord& polyline3(AssetId id) const;
    [[nodiscard]] const Point2d* pointCloud2Points(const PointCloud2dRecord& cloud) const noexcept;
    [[nodiscard]] const Point3d* pointCloud3Points(const PointCloud3dRecord& cloud) const noexcept;
    [[nodiscard]] const Segment2d* lineSegments2Data(const LineSegments2dRecord& segs) const noexcept;
    [[nodiscard]] const Point3d* polyline3Points(const Polyline3dRecord& poly) const noexcept;
    [[nodiscard]] const Brep3dRecord& brep3(AssetId id) const;
    [[nodiscard]] const Volume3dRecord& volume3(AssetId id) const;
    [[nodiscard]] const MeshValidation3d& validation3(AssetId id) const;
    [[nodiscard]] const GeometryMetrics3d& metrics3(AssetId id) const;
    [[nodiscard]] const double* mesh3Positions(const Mesh3dRecord& mesh) const noexcept;
    [[nodiscard]] const std::uint32_t* mesh3Indices(const Mesh3dRecord& mesh) const noexcept;
    [[nodiscard]] const float* volume3Density(const Volume3dRecord& vol) const noexcept;
    [[nodiscard]] const float* volume3Temperature(const Volume3dRecord& vol) const noexcept;
    [[nodiscard]] const float* volume3Flame(const Volume3dRecord& vol) const noexcept;
    [[nodiscard]] std::size_t size() const noexcept { return records_.size() - 1; }

private:
    struct Mesh3dStorage {
        Mesh3dRecord record{};
        StuCanvas::utils::DynamicBuffer<double> positions{};
        StuCanvas::utils::DynamicBuffer<std::uint32_t> indices{};
    };
    struct Volume3dStorage {
        Volume3dRecord record{};
        StuCanvas::utils::DynamicBuffer<float> density{};
        StuCanvas::utils::DynamicBuffer<float> temperature{};
        StuCanvas::utils::DynamicBuffer<float> flame{};
        std::shared_ptr<const void> sparseVdbGrid{};
    };
    struct PointCloud2dStorage {
        PointCloud2dRecord record{};
        StuCanvas::utils::DynamicBuffer<Point2d> points{};
    };
    struct PointCloud3dStorage {
        PointCloud3dRecord record{};
        StuCanvas::utils::DynamicBuffer<Point3d> points{};
    };
    struct LineSegments2dStorage {
        LineSegments2dRecord record{};
        StuCanvas::utils::DynamicBuffer<Segment2d> segments{};
    };
    struct Polyline3dStorage {
        Polyline3dRecord record{};
        StuCanvas::utils::DynamicBuffer<Point3d> points{};
    };

    [[nodiscard]] static std::uint32_t checkedSize(std::size_t value);
    void ensureNodeSlot(std::uint32_t node);
    [[nodiscard]] AssetId setRecord(AssetKind kind, Representation representation, std::uint32_t node);
    void validate(AssetId id) const;
    template <class T>
    [[nodiscard]] const T& payload(AssetId id, AssetKind expected) const;

    std::vector<AssetRecord> records_;
    std::vector<StuCanvas::utils::FlexVector<>> nodeSlots_;
    std::vector<Mesh2dRecord> meshes2_;
    std::vector<Point2d> positions2_;
    std::vector<std::uint32_t> indices2_;
};

struct GeometryNode {
    std::uint32_t id{};
    GeometryNodeKind kind{};
    AssetKind outputTag{AssetKind::Empty};
    std::uint8_t inputCount{};
    std::array<std::uint32_t, 4> inputs{};
    AssetId output{};
    Point2d point2{};
    Point3d point3{};
    Point3d boxMaximum{};
    double scalar{};
    double scalar2{};
    double scalar3{};
    std::uint32_t integerParameter{};
    std::uint32_t artMaterialId{0};
    std::uint32_t vectorArtId{0};
    std::uint32_t customShaderArtId{0};
    BooleanOperation booleanOperation{BooleanOperation::Union};
    MeshBooleanMode meshBooleanMode{MeshBooleanMode::FastManifold};
    SolveMode solveMode{SolveMode::Auto};
    PlatonicKind platonicKind{PlatonicKind::Tetrahedron};
    struct PlotDomain {
        double xMin{-10.0}, xMax{10.0}, yMin{-10.0}, yMax{10.0}, zMin{-10.0}, zMax{10.0};
        double uMin{0.0}, uMax{6.283185307179586}, vMin{0.0}, vMax{6.283185307179586};
        double isoLevel{0.0};
        std::uint32_t uSamples{48};
        std::uint32_t vSamples{48};
    } plotDomain{};
    ImplicitPlot2DFunc implicit2Func{};
    ImplicitPlot3DFunc implicit3Func{};
    ParametricPlot2DFunc param2XFunc{}, param2YFunc{};
    ParametricPlot3DFunc param3XFunc{}, param3YFunc{}, param3ZFunc{};
    ScalarImplicit2DFunc scalarImplicit2Func{};
    ScalarImplicit3DFunc scalarImplicit3Func{};
    ScalarParametric2DFunc scalarParam2XFunc{}, scalarParam2YFunc{};
    ScalarParametric3DFunc scalarParam3XFunc{}, scalarParam3YFunc{}, scalarParam3ZFunc{};
    std::vector<Point2d> polygonA{};
    std::vector<Point2d> polygonB{};
    std::vector<Point3d> spinePoints{};
    VolumeFieldKind volumeFieldKind{VolumeFieldKind::Fog};
    std::array<std::uint32_t, 3> volumeDims{0, 0, 0};
    Point3d volumeBoundsMin{0.0, 0.0, 0.0};
    Point3d volumeBoundsMax{0.0, 0.0, 0.0};
    std::vector<float> volumeDensityData{};
    std::vector<float> volumeTemperatureData{};
    std::vector<float> volumeFlameData{};
    bool dirty{true};
};

struct DistanceScalarDesc {
    std::uint32_t pointA{0};
    std::uint32_t pointB{0};
};

struct Circle2CenterRadiusDesc {
    std::uint32_t centerPointId{0};
    double radius{0.0};
};

struct Circle2ThreePointsDesc {
    std::uint32_t p0Id{0};
    std::uint32_t p1Id{0};
    std::uint32_t p2Id{0};
};

struct Circle2FromScalarDesc {
    std::uint32_t centerPointId{0};
    std::uint32_t radiusScalarId{0};
};

struct Line2Desc {
    std::uint32_t pointA{0};
    std::uint32_t pointB{0};
};

struct PerpendicularLine2Desc {
    std::uint32_t pointId{0};
    std::uint32_t lineOrRayOrSegId{0};
};

struct ParallelLine2Desc {
    std::uint32_t pointId{0};
    std::uint32_t lineOrRayOrSegId{0};
};

struct Ray2Desc {
    std::uint32_t originPointId{0};
    std::uint32_t throughPointId{0};
};

struct Arc2ByThreePointsDesc {
    std::uint32_t pStartId{0};
    std::uint32_t pMidId{0};
    std::uint32_t pEndId{0};
};

struct Arc2ByCenterAndPointsDesc {
    std::uint32_t centerPointId{0};
    std::uint32_t startPointId{0};
    std::uint32_t endPointId{0};
    bool counterClockwise{true};
};

struct PointOnObject2Desc {
    std::uint32_t targetId{0};
    double parameterT{0.0};
    SolveMode mode{SolveMode::Auto};
};

struct ProjectPointOnObject2Desc {
    std::uint32_t pointId{0};
    std::uint32_t targetId{0};
    SolveMode mode{SolveMode::Auto};
};

struct IntersectPoint2Desc {
    std::uint32_t objA{0};
    std::uint32_t objB{0};
    std::uint32_t rootIndex{0};
    SolveMode mode{SolveMode::Auto};
};

struct TangentLine2Desc {
    std::uint32_t pointId{0};
    std::uint32_t circleOrArcId{0};
    std::uint32_t branchIndex{0};
    SolveMode mode{SolveMode::Auto};
};

struct CommonTangentLine2Desc {
    std::uint32_t circleA{0};
    std::uint32_t circleB{0};
    std::uint32_t branchIndex{0};
    SolveMode mode{SolveMode::Auto};
};

struct Line3Desc {
    std::uint32_t pointA{0};
    std::uint32_t pointB{0};
};

struct Ray3Desc {
    std::uint32_t originPointId{0};
    std::uint32_t throughPointId{0};
};

struct Circle3CenterRadiusDesc {
    std::uint32_t centerPointId{0};
    double radius{0.0};
    Point3d normal{0.0, 0.0, 1.0};
};

struct Circle3ThreePointsDesc {
    std::uint32_t p0Id{0};
    std::uint32_t p1Id{0};
    std::uint32_t p2Id{0};
};

struct Arc3ByThreePointsDesc {
    std::uint32_t pStartId{0};
    std::uint32_t pMidId{0};
    std::uint32_t pEndId{0};
};

struct Plane3Desc {
    std::uint32_t p0Id{0};
    std::uint32_t p1Id{0};
    std::uint32_t p2Id{0};
};

struct Plane3PointNormalDesc {
    std::uint32_t pointId{0};
    Point3d normal{};
};

struct Patch3Desc {
    std::uint32_t p0Id{0};
    std::uint32_t p1Id{0};
    std::uint32_t p2Id{0};
    std::uint32_t p3Id{0};
};

struct PointOnObject3Desc {
    std::uint32_t targetId{0};
    double u{0.0};
    double v{0.0};
    SolveMode mode{SolveMode::Auto};
};

struct ProjectPointOnObject3Desc {
    std::uint32_t pointId{0};
    std::uint32_t targetId{0};
    SolveMode mode{SolveMode::Auto};
};

struct IntersectPoint3Desc {
    std::uint32_t objA{0};
    std::uint32_t objB{0};
    std::uint32_t rootIndex{0};
    SolveMode mode{SolveMode::Auto};
};

struct TangentPlane3Desc {
    std::uint32_t pointId{0};
    std::uint32_t targetSurfaceId{0};
    SolveMode mode{SolveMode::Auto};
};

struct PlatonicMesh3FromNodesDesc {
    PlatonicKind kind{};
    std::uint32_t centerPointId{0};
    std::uint32_t radiusScalarId{0};
};

struct PlatonicMesh3FromFaceCountDesc {
    std::uint32_t faceCountScalarId{0};
    std::uint32_t centerPointId{0};
    std::uint32_t radiusScalarId{0};
};

struct PlatonicMesh3Desc {
    PlatonicKind kind{};
    double radius{1.0};
    Point3d center{0.0, 0.0, 0.0};
};

struct PlatonicBrep3FromNodesDesc {
    PlatonicKind kind{};
    std::uint32_t centerPointId{0};
    std::uint32_t radiusScalarId{0};
};

struct PlatonicBrep3FromFaceCountDesc {
    std::uint32_t faceCountScalarId{0};
    std::uint32_t centerPointId{0};
    std::uint32_t radiusScalarId{0};
};

struct PlatonicBrep3Desc {
    PlatonicKind kind{};
    double radius{1.0};
    Point3d center{0.0, 0.0, 0.0};
};

struct PatchBrep3Desc {
    std::uint32_t patchNodeId{0};
    double thickness{0.02};
};

struct ImplicitPlot2Desc {
    ImplicitPlot2DFunc func{};
    double xMin{-10.0};
    double xMax{10.0};
    double yMin{-10.0};
    double yMax{10.0};
    double samplingThreshold{0.02};
    std::uint64_t maxDepth{200};
};

struct ImplicitPlot3Desc {
    ImplicitPlot3DFunc func{};
    double xMin{-4.0};
    double xMax{4.0};
    double yMin{-4.0};
    double yMax{4.0};
    double zMin{-4.0};
    double zMax{4.0};
    double samplingThreshold{0.1};
    std::uint64_t maxDepth{24};
};

struct ParametricPlot2Desc {
    ParametricPlot2DFunc xFunc{};
    ParametricPlot2DFunc yFunc{};
    double tMin{0.0};
    double tMax{6.283185307179586};
    double xMin{-10.0};
    double xMax{10.0};
    double yMin{-10.0};
    double yMax{10.0};
    double pointSpacing{0.05};
    std::uint64_t maxDepth{20};
};

struct ParametricPlot3Desc {
    ParametricPlot3DFunc xFunc{};
    ParametricPlot3DFunc yFunc{};
    ParametricPlot3DFunc zFunc{};
    double uMin{0.0};
    double uMax{6.283185307179586};
    double vMin{0.0};
    double vMax{6.283185307179586};
    double xMin{-10.0};
    double xMax{10.0};
    double yMin{-10.0};
    double yMax{10.0};
    double zMin{-10.0};
    double zMax{10.0};
    double pointSpacing{0.1};
    std::uint64_t maxDepth{10};
};

struct ImplicitContour2Desc {
    ScalarImplicit2DFunc func{};
    double xMin{-10.0};
    double xMax{10.0};
    double yMin{-10.0};
    double yMax{10.0};
    double edgeLength{0.05};
    double isoLevel{0.0};
};

struct ImplicitSurfaceMesh3Desc {
    ScalarImplicit3DFunc func{};
    double xMin{-4.0};
    double xMax{4.0};
    double yMin{-4.0};
    double yMax{4.0};
    double zMin{-4.0};
    double zMax{4.0};
    double edgeLength{0.1};
    double isoLevel{0.0};
    double tolerance{-1.0};
};

struct ParametricCurve2Desc {
    ScalarParametric2DFunc xFunc{};
    ScalarParametric2DFunc yFunc{};
    double tMin{0.0};
    double tMax{6.283185307179586};
    std::uint32_t sampleCount{128};
    double deflection{0.01};
};

struct ParametricSurfaceMesh3Desc {
    ScalarParametric3DFunc xFunc{};
    ScalarParametric3DFunc yFunc{};
    ScalarParametric3DFunc zFunc{};
    double uMin{0.0};
    double uMax{6.283185307179586};
    double vMin{0.0};
    double vMax{6.283185307179586};
    std::uint32_t uSamples{36};
    std::uint32_t vSamples{36};
    double deflection{0.05};
};

struct ModifyImplicitContour2Desc {
    std::uint32_t nodeId{0};
    ScalarImplicit2DFunc func{};
    double xMin{-10.0};
    double xMax{10.0};
    double yMin{-10.0};
    double yMax{10.0};
    double edgeLength{0.05};
    double isoLevel{0.0};
};

struct ModifyImplicitSurfaceMesh3Desc {
    std::uint32_t nodeId{0};
    ScalarImplicit3DFunc func{};
    double xMin{-4.0};
    double xMax{4.0};
    double yMin{-4.0};
    double yMax{4.0};
    double zMin{-4.0};
    double zMax{4.0};
    double edgeLength{0.1};
    double isoLevel{0.0};
    double tolerance{-1.0};
};

struct ModifyParametricCurve2Desc {
    std::uint32_t nodeId{0};
    ScalarParametric2DFunc xFunc{};
    ScalarParametric2DFunc yFunc{};
    double tMin{0.0};
    double tMax{6.283185307179586};
    std::uint32_t sampleCount{128};
    double deflection{0.01};
};

struct ModifyParametricSurfaceMesh3Desc {
    std::uint32_t nodeId{0};
    ScalarParametric3DFunc xFunc{};
    ScalarParametric3DFunc yFunc{};
    ScalarParametric3DFunc zFunc{};
    double uMin{0.0};
    double uMax{6.283185307179586};
    double vMin{0.0};
    double vMax{6.283185307179586};
    std::uint32_t uSamples{36};
    std::uint32_t vSamples{36};
    double deflection{0.05};
};

struct Rectangle2Desc {
    Point2d minimum{};
    Point2d maximum{};
};

struct Square2Desc {
    Point2d center{};
    double side{0.0};
};

struct BrepPrimitiveDesc {
    GeometryNodeKind kind{};
    Point3d origin{};
    double a{0.0};
    double b{0.0};
    double c{0.0};
};

struct ExtrudeCircleBrep3Desc {
    std::uint32_t circle{0};
    double height{0.0};
};

struct ExtrudeRectangleBrep3Desc {
    std::uint32_t rectangle{0};
    double height{0.0};
};

struct SweepCircleBrep3Desc {
    std::uint32_t circle{0};
    Point3d start{};
    Point3d end{};
};

struct BrepEdgeFeatureDesc {
    std::uint32_t brep{0};
    GeometryNodeKind kind{};
    double amount{0.0};
};

struct DraftBrep3Desc {
    std::uint32_t brep{0};
    std::uint32_t faceIndex{0};
    double angleRadians{0.0};
    double neutralZ{0.0};
};

struct TorusBrep3Desc {
    Point3d origin{};
    double majorRadius{0.0};
    double minorRadius{0.0};
};

struct RevolveCircleBrep3Desc {
    std::uint32_t circle{0};
    double angleRadians{0.0};
};

struct RevolveRectangleBrep3Desc {
    std::uint32_t rectangle{0};
    double angleRadians{0.0};
};

struct ShellBrep3Desc {
    std::uint32_t brep{0};
    std::uint32_t faceIndex{0};
    double thickness{0.0};
};

struct TransformBrep3Desc {
    std::uint32_t brep{0};
    Point3d translation{};
    Point3d rotationDegrees{0.0, 0.0, 0.0};
    double uniformScale{1.0};
};

struct MirrorBrep3Desc {
    std::uint32_t brep{0};
    Point3d planePoint{};
    Point3d planeNormal{};
};

struct WedgeBrep3Desc {
    double dx{0.0};
    double dy{0.0};
    double dz{0.0};
    double ltx{0.0};
};

struct LoftCirclesBrep3Desc {
    std::uint32_t circle0{0};
    double z0{0.0};
    std::uint32_t circle1{0};
    double z1{0.0};
};

struct LoftRectanglesBrep3Desc {
    std::uint32_t rect0{0};
    double z0{0.0};
    std::uint32_t rect1{0};
    double z1{0.0};
};

struct Mesh3Desc {
    const double* positions{nullptr};
    std::uint64_t vertexCount{0};
    const std::uint32_t* indices{nullptr};
    std::uint64_t triangleCount{0};
};

struct Segment2Desc {
    std::uint32_t a{0};
    std::uint32_t b{0};
};

struct Segment3Desc {
    std::uint32_t a{0};
    std::uint32_t b{0};
};

struct Triangle2Desc {
    std::uint32_t a{0};
    std::uint32_t b{0};
    std::uint32_t c{0};
};

struct Triangle3Desc {
    std::uint32_t a{0};
    std::uint32_t b{0};
    std::uint32_t c{0};
};

struct BoxBrep3Desc {
    Point3d minimum{};
    Point3d maximum{};
    double tolerance{1e-6};
};

struct BrepBoolean3Desc {
    std::uint32_t a{0};
    std::uint32_t b{0};
    BooleanOperation operation{};
    double fuzzyTolerance{0.0};
};

struct TessellateBrep3Desc {
    std::uint32_t brep{0};
    double linearTolerance{0.0};
    double angularTolerance{0.5};
};

struct BoxMesh3Desc {
    Point3d size{};
    bool centered{false};
};

struct SphereMesh3Desc {
    double radius{0.0};
    std::int32_t circularSegments{0};
};

struct CylinderMesh3Desc {
    double height{0.0};
    double radiusLow{0.0};
    double radiusHigh{0.0};
    std::int32_t circularSegments{0};
    bool centered{false};
};

struct ExtrudeCircleMesh3Desc {
    std::uint32_t circle{0};
    double height{0.0};
    std::int32_t circularSegments{0};
};

struct ExtrudeRectangleMesh3Desc {
    std::uint32_t rectangle{0};
    double height{0.0};
};

struct RevolveCircleMesh3Desc {
    std::uint32_t circle{0};
    double revolveDegrees{360.0};
    std::int32_t circularSegments{0};
};

struct TransformMesh3Desc {
    std::uint32_t meshNode{0};
    Point3d translation{};
    Point3d rotationDegrees{0.0, 0.0, 0.0};
    Point3d scale{1.0, 1.0, 1.0};
};

struct MirrorMesh3Desc {
    std::uint32_t meshNode{0};
    Point3d normal{};
};

struct TrimMesh3Desc {
    std::uint32_t meshNode{0};
    Point3d normal{};
    double originOffset{0.0};
};

struct RefineMesh3Desc {
    std::uint32_t meshNode{0};
    double maxEdgeLength{0.0};
};

struct Remesh3Desc {
    std::uint32_t meshNode{0};
    double targetEdgeLength{0.0};
    std::uint32_t iterations{1};
};

struct SmoothMesh3Desc {
    std::uint32_t meshNode{0};
    double timeStep{0.0};
    std::uint32_t iterations{1};
};

struct TorusMesh3Desc {
    double majorRadius{0.0};
    double minorRadius{0.0};
    std::int32_t circularSegments{0};
};

struct ScrewMesh3Desc {
    double length{0.0};
    double majorRadius{0.0};
    double minorRadius{0.0};
    double pitch{0.0};
    std::int32_t circularSegments{0};
    bool centered{false};
};

struct SimplifyMesh3Desc {
    std::uint32_t meshNode{0};
    double targetRatio{0.0};
};

struct SmoothRefineMesh3Desc {
    std::uint32_t meshNode{0};
    double minSharpAngleDeg{60.0};
    double minSmoothness{0.0};
    std::int32_t subdivisions{2};
};

struct MeshBoolean3Desc {
    std::uint32_t a{0};
    std::uint32_t b{0};
    BooleanOperation operation{};
    MeshBooleanMode mode{MeshBooleanMode::FastManifold};
};

struct PipePathBrep3Desc {
    std::vector<Point3d> spinePoints{};
    double radius{0.0};
};

struct OffsetBrep3Desc {
    std::uint32_t brep{0};
    double offset{0.0};
};

struct SliceBrepPlane3Desc {
    std::uint32_t brep{0};
    Point3d planePoint{};
    Point3d planeNormal{};
};

struct SubdivideLoopMesh3Desc {
    std::uint32_t meshNode{0};
    std::uint32_t iterations{1};
};

struct ExtrudePolygon2Mesh3Desc {
    std::vector<Point2d> polygon{};
    double height{0.0};
    bool centered{false};
};

struct MorphPolygon2Mesh3Desc {
    std::vector<Point2d> polyA{};
    std::vector<Point2d> polyB{};
    double t{0.0};
    double extrudeHeight{0.2};
    std::uint32_t resampleCount{128};
    bool centered{true};
};

struct MorphMesh3Desc {
    std::uint32_t meshA{0};
    std::uint32_t meshB{0};
    double t{0.0};
    double voxelEdgeLength{0.0};
};

struct Morph3Desc {
    std::uint32_t nodeA{0};
    std::uint32_t nodeB{0};
    double t{0.0};
    double voxelEdgeLength{0.0};
    double brepTolerance{0.02};
};

struct MorphBrep3Desc {
    std::uint32_t brepA{0};
    std::uint32_t brepB{0};
    double t{0.0};
    double voxelEdgeLength{0.0};
    double brepTolerance{0.02};
};

struct ScrewBrep3Desc {
    double length{0.0};
    double majorRadius{0.0};
    double minorRadius{0.0};
    double pitch{0.0};
    bool centered{false};
};

struct ExtrudePolygon2Brep3Desc {
    std::vector<Point2d> polygon{};
    double height{0.0};
    bool centered{false};
};

struct MorphPolygon2Brep3Desc {
    std::vector<Point2d> polyA{};
    std::vector<Point2d> polyB{};
    double t{0.0};
    double extrudeHeight{0.2};
    std::uint32_t resampleCount{128};
    bool centered{true};
};

struct MeshToBrep3Desc {
    std::uint32_t meshNode{0};
    double tolerance{1e-4};
};

struct ConeMesh3Desc {
    double radiusLow{0.0};
    double radiusHigh{0.0};
    double height{0.0};
    std::int32_t circularSegments{0};
    bool centered{false};
};

struct WedgeMesh3Desc {
    double dx{0.0};
    double dy{0.0};
    double dz{0.0};
    double ltx{0.0};
};

struct RevolveRectangleMesh3Desc {
    std::uint32_t rectangle{0};
    double revolveDegrees{360.0};
    std::int32_t circularSegments{0};
};

struct LoftCirclesMesh3Desc {
    std::uint32_t circle0{0};
    double z0{0.0};
    std::uint32_t circle1{0};
    double z1{0.0};
};

struct LoftRectanglesMesh3Desc {
    std::uint32_t rect0{0};
    double z0{0.0};
    std::uint32_t rect1{0};
    double z1{0.0};
};

struct SweepCircleMesh3Desc {
    std::uint32_t circle{0};
    Point3d start{};
    Point3d end{};
};

struct PipePathMesh3Desc {
    std::vector<Point3d> spinePoints{};
    double radius{0.0};
};

struct OffsetMesh3Desc {
    std::uint32_t meshNode{0};
    double offset{0.0};
    double voxelEdgeLength{0.0};
};

struct ShellMesh3Desc {
    std::uint32_t meshNode{0};
    double thickness{0.0};
    double voxelEdgeLength{0.0};
};

struct SliceMeshPlane3Desc {
    std::uint32_t meshNode{0};
    Point3d planePoint{};
    Point3d planeNormal{};
};

struct ModifyMorphProgressDesc {
    std::uint32_t morphNodeId{0};
    double t{0.0};
};

struct ModifyTransformMesh3Desc {
    std::uint32_t nodeId{0};
    Point3d translation{};
    Point3d rotationDegrees{0.0, 0.0, 0.0};
    Point3d scale{1.0, 1.0, 1.0};
};

struct DiscretizeCurve3Desc {
    std::uint32_t curveNodeId{0};
    std::uint32_t segments{64};
    double extent{10.0};
};

struct DiscretizeSurface3Desc {
    std::uint32_t surfaceNodeId{0};
    double tolerance{0.02};
    std::uint32_t gridSubdiv{16};
};

// ============================================================================
// Volume / Field Nodes (orthogonal to Mesh3d & Brep3d, backed by OpenVDB)
// ============================================================================

struct VolumeGrid3Desc {
    std::uint32_t width{16};
    std::uint32_t height{16};
    std::uint32_t depth{16};
    Point3d boundsMin{-1.0, -1.0, -1.0};
    Point3d boundsMax{1.0, 1.0, 1.0};
    VolumeFieldKind fieldKind{VolumeFieldKind::Fog};
    std::vector<float> density{};
    std::vector<float> temperature{};
    std::vector<float> flame{};
};

struct ModifyVolumeGrid3Desc {
    std::uint32_t volumeNodeId{0};
    std::uint32_t width{16};
    std::uint32_t height{16};
    std::uint32_t depth{16};
    Point3d boundsMin{-1.0, -1.0, -1.0};
    Point3d boundsMax{1.0, 1.0, 1.0};
    VolumeFieldKind fieldKind{VolumeFieldKind::Fog};
    std::vector<float> density{};
    std::vector<float> temperature{};
    std::vector<float> flame{};
};

struct VolumeSphere3Desc {
    Point3d center{0.0, 0.0, 0.0};
    double radius{1.0};
    double voxelSize{0.05};
    double halfWidth{3.0};
};

struct VolumeBox3Desc {
    Point3d boundsMin{-0.5, -0.5, -0.5};
    Point3d boundsMax{0.5, 0.5, 0.5};
    double voxelSize{0.05};
    double halfWidth{3.0};
};

struct VolumeBoolean3Desc {
    std::uint32_t volumeA{0};
    std::uint32_t volumeB{0};
    BooleanOperation operation{BooleanOperation::Union};
};

struct VolumeOffset3Desc {
    std::uint32_t volumeNode{0};
    double offset{0.05};
};

struct VolumeSmooth3Desc {
    std::uint32_t volumeNode{0};
    std::uint32_t iterations{1};
    std::uint32_t filterWidth{1};
};

struct VolumeResample3Desc {
    std::uint32_t volumeNode{0};
    double voxelSize{0.05};
};

struct VolumeSdfToFog3Desc {
    std::uint32_t volumeNode{0};
    double cutoffDistance{0.0};
};

struct MeshToVolume3Desc {
    std::uint32_t meshNode{0};
    double voxelSize{0.05};
    VolumeFieldKind fieldKind{VolumeFieldKind::LevelSet};
    double exteriorBandWidth{3.0};
    double interiorBandWidth{3.0};
};

struct VolumeToMesh3Desc {
    std::uint32_t volumeNode{0};
    double isovalue{0.0};
    double adaptivity{0.0};
};

struct BrepToVolume3Desc {
    std::uint32_t brepNode{0};
    double voxelSize{0.05};
    VolumeFieldKind fieldKind{VolumeFieldKind::LevelSet};
    double tessellationTolerance{0.02};
};

struct VolumeToBrep3Desc {
    std::uint32_t volumeNode{0};
    double isovalue{0.0};
    double adaptivity{0.0};
    double sewTolerance{1e-4};
};

class GeometryGraph {
public:
    explicit GeometryGraph(std::size_t expectedNodes = 0);
    GeometryGraph(const GeometryGraph&) = delete;
    GeometryGraph& operator=(const GeometryGraph&) = delete;

    [[nodiscard]] const GeometryNode& node(std::uint32_t id) const;
    [[nodiscard]] std::size_t nodeCount() const noexcept { return nodes_.size() - 1; }
    [[nodiscard]] const AssetStore& assets() const noexcept { return assets_; }
    [[nodiscard]] BrepShapeStats brepStats(AssetId id) const;

    // GeoGebra-style Parametric DAG primitives & constraints
    std::uint32_t createScalar(double value);
    void modifyScalar(std::uint32_t scalarNodeId, double value);
    std::uint32_t createDistanceScalar(const DistanceScalarDesc& desc);

    std::uint32_t createPoint2(Point2d value);
    void modifyPoint2(std::uint32_t pointNodeId, Point2d value);
    std::uint32_t createCircle2(const Circle2CenterRadiusDesc& desc);
    std::uint32_t createCircle2(const Circle2ThreePointsDesc& desc);
    std::uint32_t createCircle2FromScalar(const Circle2FromScalarDesc& desc);
    std::uint32_t createLine2(const Line2Desc& desc);
    std::uint32_t createPerpendicularLine2(const PerpendicularLine2Desc& desc);
    std::uint32_t createParallelLine2(const ParallelLine2Desc& desc);
    std::uint32_t createRay2(const Ray2Desc& desc);
    std::uint32_t createArc2ByThreePoints(const Arc2ByThreePointsDesc& desc);
    std::uint32_t createArc2ByCenterAndPoints(const Arc2ByCenterAndPointsDesc& desc);
    std::uint32_t createPointOnObject2(const PointOnObject2Desc& desc);
    std::uint32_t createProjectPointOnObject2(const ProjectPointOnObject2Desc& desc);
    std::uint32_t createIntersectPoint2(const IntersectPoint2Desc& desc);
    std::uint32_t createTangentLine2(const TangentLine2Desc& desc);
    std::uint32_t createCommonTangentLine2(const CommonTangentLine2Desc& desc);

    void modifyPoint3(std::uint32_t pointNodeId, Point3d value);
    std::uint32_t createLine3(const Line3Desc& desc);
    std::uint32_t createRay3(const Ray3Desc& desc);
    std::uint32_t createCircle3(const Circle3CenterRadiusDesc& desc);
    std::uint32_t createCircle3(const Circle3ThreePointsDesc& desc);
    std::uint32_t createArc3ByThreePoints(const Arc3ByThreePointsDesc& desc);
    std::uint32_t createPlane3(const Plane3Desc& desc);
    std::uint32_t createPlane3PointNormal(const Plane3PointNormalDesc& desc);
    std::uint32_t createPatch3(const Patch3Desc& desc);
    std::uint32_t createPointOnObject3(const PointOnObject3Desc& desc);
    std::uint32_t createProjectPointOnObject3(const ProjectPointOnObject3Desc& desc);
    std::uint32_t createIntersectPoint3(const IntersectPoint3Desc& desc);
    std::uint32_t createTangentPlane3(const TangentPlane3Desc& desc);

    std::uint32_t createPlatonicMesh3(const PlatonicMesh3FromNodesDesc& desc);
    std::uint32_t createPlatonicMesh3FromFaceCount(const PlatonicMesh3FromFaceCountDesc& desc);
    std::uint32_t createPlatonicMesh3(const PlatonicMesh3Desc& desc);
    std::uint32_t createPlatonicBrep3(const PlatonicBrep3FromNodesDesc& desc);
    std::uint32_t createPlatonicBrep3FromFaceCount(const PlatonicBrep3FromFaceCountDesc& desc);
    std::uint32_t createPlatonicBrep3(const PlatonicBrep3Desc& desc);
    std::uint32_t createPatchMesh3(std::uint32_t patchNodeId);
    std::uint32_t createPatchBrep3(const PatchBrep3Desc& desc);

    // StuPlot TBB Interval-Arithmetic Point-Cloud Plotting Nodes
    std::uint32_t createImplicitPlot2(const ImplicitPlot2Desc& desc);
    std::uint32_t createImplicitPlot3(const ImplicitPlot3Desc& desc);
    std::uint32_t createParametricPlot2(const ParametricPlot2Desc& desc);
    std::uint32_t createParametricPlot3(const ParametricPlot3Desc& desc);

    // Topological Function Plotting Nodes (Manifold LevelSet/Slice + OCCT BSpline/Tessellation)
    std::uint32_t createImplicitContour2(const ImplicitContour2Desc& desc);
    std::uint32_t createImplicitSurfaceMesh3(const ImplicitSurfaceMesh3Desc& desc);
    std::uint32_t createParametricCurve2(const ParametricCurve2Desc& desc);
    std::uint32_t createParametricSurfaceMesh3(const ParametricSurfaceMesh3Desc& desc);

    void modifyImplicitContour2(const ModifyImplicitContour2Desc& desc);
    void modifyImplicitSurfaceMesh3(const ModifyImplicitSurfaceMesh3Desc& desc);
    void modifyParametricCurve2(const ModifyParametricCurve2Desc& desc);
    void modifyParametricSurfaceMesh3(const ModifyParametricSurfaceMesh3Desc& desc);

    std::uint32_t createRectangle2(const Rectangle2Desc& desc);
    std::uint32_t createSquare2(const Square2Desc& desc);
    std::uint32_t createBrepPrimitive(const BrepPrimitiveDesc& desc);
    std::uint32_t createExtrudeCircleBrep3(const ExtrudeCircleBrep3Desc& desc);
    std::uint32_t createExtrudeRectangleBrep3(const ExtrudeRectangleBrep3Desc& desc);
    std::uint32_t createSweepCircleBrep3(const SweepCircleBrep3Desc& desc);
    std::uint32_t createBrepEdgeFeature(const BrepEdgeFeatureDesc& desc);
    std::uint32_t createDraftBrep3(const DraftBrep3Desc& desc);
    std::uint32_t createTorusBrep3(const TorusBrep3Desc& desc);
    std::uint32_t createRevolveCircleBrep3(const RevolveCircleBrep3Desc& desc);
    std::uint32_t createRevolveRectangleBrep3(const RevolveRectangleBrep3Desc& desc);
    std::uint32_t createShellBrep3(const ShellBrep3Desc& desc);
    std::uint32_t createTransformBrep3(const TransformBrep3Desc& desc);
    std::uint32_t createMirrorBrep3(const MirrorBrep3Desc& desc);
    std::uint32_t createWedgeBrep3(const WedgeBrep3Desc& desc);
    std::uint32_t createLoftCirclesBrep3(const LoftCirclesBrep3Desc& desc);
    std::uint32_t createLoftRectanglesBrep3(const LoftRectanglesBrep3Desc& desc);
    std::uint32_t createMeasureBrep3(std::uint32_t brep);
    std::uint32_t createPoint3(Point3d value);
    std::uint32_t createMesh3(const Mesh3Desc& desc);
    std::uint32_t createSegment2(const Segment2Desc& desc);
    std::uint32_t createSegment3(const Segment3Desc& desc);
    std::uint32_t createTriangle2(const Triangle2Desc& desc);
    std::uint32_t createTriangle3(const Triangle3Desc& desc);
    std::uint32_t createTriangulate2(std::uint32_t triangle);
    std::uint32_t createTriangulate3(std::uint32_t triangle);
    std::uint32_t createBoxBrep3(const BoxBrep3Desc& desc);
    std::uint32_t createBrepBoolean3(const BrepBoolean3Desc& desc);
    std::uint32_t createTessellateBrep3(const TessellateBrep3Desc& desc);
    std::uint32_t createBoxMesh3(const BoxMesh3Desc& desc);
    std::uint32_t createSphereMesh3(const SphereMesh3Desc& desc);
    std::uint32_t createCylinderMesh3(const CylinderMesh3Desc& desc);
    std::uint32_t createExtrudeCircleMesh3(const ExtrudeCircleMesh3Desc& desc);
    std::uint32_t createExtrudeRectangleMesh3(const ExtrudeRectangleMesh3Desc& desc);
    std::uint32_t createRevolveCircleMesh3(const RevolveCircleMesh3Desc& desc);
    std::uint32_t createTransformMesh3(const TransformMesh3Desc& desc);
    std::uint32_t createMirrorMesh3(const MirrorMesh3Desc& desc);
    std::uint32_t createTrimMesh3(const TrimMesh3Desc& desc);
    std::uint32_t createHullMesh3(std::uint32_t meshNode);
    std::uint32_t createRefineMesh3(const RefineMesh3Desc& desc);
    std::uint32_t createRemesh3(const Remesh3Desc& desc);
    std::uint32_t createSmoothMesh3(const SmoothMesh3Desc& desc);
    std::uint32_t createRepairMesh3(std::uint32_t meshNode);
    std::uint32_t createTorusMesh3(const TorusMesh3Desc& desc);
    std::uint32_t createScrewMesh3(const ScrewMesh3Desc& desc);
    std::uint32_t createSimplifyMesh3(const SimplifyMesh3Desc& desc);
    std::uint32_t createSmoothRefineMesh3(const SmoothRefineMesh3Desc& desc);
    std::uint32_t createFillHolesMesh3(std::uint32_t meshNode);
    std::uint32_t createKeepLargestMesh3(std::uint32_t meshNode);
    std::uint32_t createMeasureMesh3(std::uint32_t meshNode);
    std::uint32_t createMeshBoolean3(const MeshBoolean3Desc& desc);
    std::uint32_t createValidateMesh3(std::uint32_t meshNode);

    // Extended B-Rep, discrete mesh, and 2D/3D morphing nodes
    std::uint32_t createPipePathBrep3(const PipePathBrep3Desc& desc);
    std::uint32_t createOffsetBrep3(const OffsetBrep3Desc& desc);
    std::uint32_t createSliceBrepPlane3(const SliceBrepPlane3Desc& desc);
    std::uint32_t createSubdivideLoopMesh3(const SubdivideLoopMesh3Desc& desc);
    std::uint32_t createExtrudePolygon2Mesh3(const ExtrudePolygon2Mesh3Desc& desc);
    std::uint32_t createMorphPolygon2Mesh3(const MorphPolygon2Mesh3Desc& desc);
    std::uint32_t createMorphMesh3(const MorphMesh3Desc& desc);
    // Unified morph for any combination of Mesh3d (open/closed/soup) and Brep3d.
    std::uint32_t createMorph3(const Morph3Desc& desc);
    std::uint32_t createMorphBrep3(const MorphBrep3Desc& desc);

    // Symmetric B-Rep <-> Mesh counterpart nodes
    std::uint32_t createScrewBrep3(const ScrewBrep3Desc& desc);
    std::uint32_t createExtrudePolygon2Brep3(const ExtrudePolygon2Brep3Desc& desc);
    std::uint32_t createMorphPolygon2Brep3(const MorphPolygon2Brep3Desc& desc);
    std::uint32_t createHullBrep3(std::uint32_t brep);
    std::uint32_t createMeshToBrep3(const MeshToBrep3Desc& desc);

    std::uint32_t createConeMesh3(const ConeMesh3Desc& desc);
    std::uint32_t createWedgeMesh3(const WedgeMesh3Desc& desc);
    std::uint32_t createRevolveRectangleMesh3(const RevolveRectangleMesh3Desc& desc);
    std::uint32_t createLoftCirclesMesh3(const LoftCirclesMesh3Desc& desc);
    std::uint32_t createLoftRectanglesMesh3(const LoftRectanglesMesh3Desc& desc);
    std::uint32_t createSweepCircleMesh3(const SweepCircleMesh3Desc& desc);
    std::uint32_t createPipePathMesh3(const PipePathMesh3Desc& desc);
    std::uint32_t createOffsetMesh3(const OffsetMesh3Desc& desc);
    std::uint32_t createShellMesh3(const ShellMesh3Desc& desc);
    std::uint32_t createSliceMeshPlane3(const SliceMeshPlane3Desc& desc);
    void modifyMorphProgress(const ModifyMorphProgressDesc& desc);

    void modifyTransformMesh3(const ModifyTransformMesh3Desc& desc);
    std::uint32_t createDiscretizeCurve3(const DiscretizeCurve3Desc& desc);
    std::uint32_t createDiscretizeSurface3(const DiscretizeSurface3Desc& desc);

    // Volume3d (Field) nodes & cross-format conversions (OpenVDB)
    std::uint32_t createVolumeGrid3(const VolumeGrid3Desc& desc);
    void modifyVolumeGrid3(const ModifyVolumeGrid3Desc& desc);
    std::uint32_t createVolumeSphere3(const VolumeSphere3Desc& desc);
    std::uint32_t createVolumeBox3(const VolumeBox3Desc& desc);
    std::uint32_t createVolumeBoolean3(const VolumeBoolean3Desc& desc);
    std::uint32_t createVolumeOffset3(const VolumeOffset3Desc& desc);
    std::uint32_t createVolumeSmooth3(const VolumeSmooth3Desc& desc);
    std::uint32_t createVolumeResample3(const VolumeResample3Desc& desc);
    std::uint32_t createVolumeSdfToFog3(const VolumeSdfToFog3Desc& desc);
    std::uint32_t createMeshToVolume3(const MeshToVolume3Desc& desc);
    std::uint32_t createVolumeToMesh3(const VolumeToMesh3Desc& desc);
    std::uint32_t createBrepToVolume3(const BrepToVolume3Desc& desc);
    std::uint32_t createVolumeToBrep3(const VolumeToBrep3Desc& desc);

    void modifyMaterial(std::uint32_t nodeId, std::uint32_t materialId);
    void modifyVectorArt(std::uint32_t nodeId, std::uint32_t vectorArtId);
    void modifyCustomShaderArt(std::uint32_t nodeId, std::uint32_t customShaderArtId);
    void modifyArt(std::uint32_t nodeId, std::uint32_t artId);
    void modifyParents(std::uint32_t nodeId, std::vector<std::uint32_t> newParents);

    void evaluate() const;
    void evaluate(std::uint32_t targetId) const;
    void evaluate(const std::vector<std::uint32_t>& targets) const;

private:
    void markDirty(std::uint32_t nodeId);
    void evaluateNode(std::uint32_t id) const;
    static void requireFinite(double value, const char* message);
    static void requirePositive(double value, const char* message);
    static void requireNonNegative(double value, const char* message);
    static void requireFinite(Point2d p);
    static void requireFinite(Point3d p);
    static void validateMeshInput(const double* xyz, std::uint64_t vertices,
                                  const std::uint32_t* indices, std::uint64_t triangles);
    void publishBrep(GeometryNode& current, std::uint32_t shape, double tolerance) const;
    [[nodiscard]] GeometryNode makeNode(GeometryNodeKind kind) const;
    std::uint32_t append(GeometryNode item);
    std::uint32_t createBinary(GeometryNodeKind kind, std::uint32_t a, std::uint32_t b);
    std::uint32_t createTernary(GeometryNodeKind kind, std::uint32_t a, std::uint32_t b, std::uint32_t c);
    [[nodiscard]] GeometryNode& mutableNode(std::uint32_t id) const;
    [[nodiscard]] const GeometryNode& requireNode(std::uint32_t id) const;
    [[nodiscard]] AssetId outputOf(std::uint32_t id) const;
    [[nodiscard]] AssetKind outputKind(GeometryNodeKind kind) const noexcept;
    void requireInput(std::uint32_t id, AssetKind expected) const;

    struct EvalScratch {
        std::vector<std::uint8_t> inSubgraph;
        std::vector<std::uint32_t> inDegree;
        std::vector<std::vector<std::uint32_t>> dependents;
        std::vector<std::uint32_t> stack;
        std::vector<std::uint32_t> wavefront;
        std::vector<std::uint32_t> nextWavefront;
    };

    mutable std::vector<GeometryNode> nodes_;
    mutable AssetStore assets_;
    mutable EvalScratch scratch_;
};

enum class GeometryExportFormat : std::uint8_t { Auto, Off, Stl, Obj, Ply, Brep };

void exportGeometryAsset(const GeometryGraph& graph, std::uint32_t nodeId,
                         std::string_view filePath,
                         GeometryExportFormat format = GeometryExportFormat::Auto);

} // namespace stucanvas::geometry
