module;

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

export module stucanvas.geometry;

export namespace stucanvas::geometry {

struct Point2d { double x{}; double y{}; };
struct Point3d { double x{}; double y{}; double z{}; };
struct Segment2d { Point2d a{}; Point2d b{}; };
struct Segment3d { Point3d a{}; Point3d b{}; };
struct Triangle2d { Point2d a{}; Point2d b{}; Point2d c{}; };
struct Triangle3d { Point3d a{}; Point3d b{}; Point3d c{}; };
struct Circle2d { Point2d center{}; double radius{}; };
struct Rectangle2d { Point2d minimum{}; Point2d maximum{}; };

struct AssetId {
    std::uint32_t slot{};
    friend bool operator==(AssetId lhs, AssetId rhs) noexcept { return lhs.slot == rhs.slot; }
};

enum class AssetKind : std::uint8_t {
    Empty, Point2d, Point3d, Segment2d, Segment3d, Triangle2d, Triangle3d,
    Circle2d, Rectangle2d, Mesh2d, Mesh3d, Brep3d, MeshValidation3d, GeometryMetrics3d
};
enum class Representation : std::uint8_t { None, Analytic2d, Analytic3d, Discrete2d, Discrete3d, Brep };
enum class GeometryNodeKind : std::uint16_t {
    Point2, Point3, Segment2, Segment3, Triangle2, Triangle3, Circle2, Rectangle2,
    Triangulate2, Triangulate3, RawMesh3, BoxBrep3, SphereBrep3, CylinderBrep3, ConeBrep3, TorusBrep3, WedgeBrep3,
    BooleanBrep3, ExtrudeBrep3, RevolveBrep3, LoftBrep3, SweepBrep3, DraftBrep3, ChamferBrep3, FilletBrep3,
    ShellBrep3, TransformBrep3, MirrorBrep3, MeasureBrep3,
    TessellateBrep3, BoxMesh3, SphereMesh3, CylinderMesh3, TorusMesh3, ScrewMesh3, ExtrudeMesh3, RevolveMesh3,
    TransformMesh3, MirrorMesh3, TrimMesh3, HullMesh3, RefineMesh3, SmoothRefineMesh3,
    Remesh3, SmoothMesh3, RepairMesh3, SimplifyMesh3, FillHolesMesh3, KeepLargestMesh3,
    BooleanMesh3, ValidateMesh3, MeasureMesh3
};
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
};
struct Brep3dRecord { std::uint32_t backendShape{}; double tolerance{}; };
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

    [[nodiscard]] AssetId addPoint2(Point2d value, std::uint32_t node);
    [[nodiscard]] AssetId addCircle2(Circle2d value, std::uint32_t node);
    [[nodiscard]] AssetId addRectangle2(Rectangle2d value, std::uint32_t node);
    [[nodiscard]] AssetId addPoint3(Point3d value, std::uint32_t node);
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

    [[nodiscard]] const AssetRecord& record(AssetId id) const;
    [[nodiscard]] const Point2d& point2(AssetId id) const;
    [[nodiscard]] const Circle2d& circle2(AssetId id) const;
    [[nodiscard]] const Rectangle2d& rectangle2(AssetId id) const;
    [[nodiscard]] const Point3d& point3(AssetId id) const;
    [[nodiscard]] const Segment2d& segment2(AssetId id) const;
    [[nodiscard]] const Segment3d& segment3(AssetId id) const;
    [[nodiscard]] const Triangle2d& triangle2(AssetId id) const;
    [[nodiscard]] const Triangle3d& triangle3(AssetId id) const;
    [[nodiscard]] const Mesh3dRecord& mesh3(AssetId id) const;
    [[nodiscard]] const Brep3dRecord& brep3(AssetId id) const;
    [[nodiscard]] const MeshValidation3d& validation3(AssetId id) const;
    [[nodiscard]] const GeometryMetrics3d& metrics3(AssetId id) const;
    [[nodiscard]] const double* mesh3Positions(const Mesh3dRecord& mesh) const noexcept;
    [[nodiscard]] const std::uint32_t* mesh3Indices(const Mesh3dRecord& mesh) const noexcept;
    [[nodiscard]] std::size_t size() const noexcept { return records_.size() - 1; }

    struct Checkpoint {
        std::size_t records{1};
        std::size_t points2{0}, circles2{0}, rectangles2{0}, points3{0};
        std::size_t segments2{0}, segments3{0}, triangles2{0}, triangles3{0};
        std::size_t meshes2{0}, positions2{0}, indices2{0};
        std::size_t meshes3{0}, positions3{0}, indices3{0};
        std::size_t breps3{0}, validations3{0}, metrics3{0};
    };
    [[nodiscard]] Checkpoint checkpoint() const noexcept;
    void rollbackTo(const Checkpoint& cp) noexcept;

private:
    template <class T>
    [[nodiscard]] static std::uint32_t append(std::vector<T>& pool, const T& value);
    [[nodiscard]] static std::uint32_t checkedSize(std::size_t value);
    [[nodiscard]] AssetId add(AssetKind kind, Representation representation,
                              std::uint32_t payloadIndex, std::uint32_t node);
    void validate(AssetId id) const;
    template <class T>
    [[nodiscard]] const T& payload(const std::vector<T>& pool, AssetId id, AssetKind expected) const;

    std::vector<AssetRecord> records_;
    std::vector<Point2d> points2_;
    std::vector<Circle2d> circles2_;
    std::vector<Rectangle2d> rectangles2_;
    std::vector<Point3d> points3_;
    std::vector<Segment2d> segments2_;
    std::vector<Segment3d> segments3_;
    std::vector<Triangle2d> triangles2_;
    std::vector<Triangle3d> triangles3_;
    std::vector<Mesh2dRecord> meshes2_;
    std::vector<Point2d> positions2_;
    std::vector<std::uint32_t> indices2_;
    std::vector<Mesh3dRecord> meshes3_;
    std::vector<double> positions3_;
    std::vector<std::uint32_t> indices3_;
    std::vector<Brep3dRecord> breps3_;
    std::vector<MeshValidation3d> validations3_;
    std::vector<GeometryMetrics3d> metrics3_;
};

struct GeometryNode {
    std::uint32_t id{};
    GeometryNodeKind kind{};
    std::uint8_t inputCount{};
    std::array<std::uint32_t, 3> inputs{};
    AssetId output{};
    Point2d point2{};
    Point3d point3{};
    Point3d boxMaximum{};
    double scalar{};
    double scalar2{};
    double scalar3{};
    std::uint32_t integerParameter{};
    std::uint32_t artMaterialId{0};
    BooleanOperation booleanOperation{BooleanOperation::Union};
    MeshBooleanMode meshBooleanMode{MeshBooleanMode::FastManifold};
    bool dirty{true};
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

    std::uint32_t createPoint2(Point2d value);
    std::uint32_t createCircle2(Point2d center, double radius);
    std::uint32_t createRectangle2(Point2d minimum, Point2d maximum);
    std::uint32_t createSquare2(Point2d center, double side);
    std::uint32_t createBrepPrimitive(GeometryNodeKind kind, Point3d origin,
                                      double a, double b = 0.0, double c = 0.0);
    std::uint32_t createExtrudeCircleBrep3(std::uint32_t circle, double height);
    std::uint32_t createExtrudeRectangleBrep3(std::uint32_t rectangle, double height);
    std::uint32_t createSweepCircleBrep3(std::uint32_t circle, Point3d start, Point3d end);
    std::uint32_t createBrepEdgeFeature(std::uint32_t brep, GeometryNodeKind kind, double amount);
    std::uint32_t createDraftBrep3(std::uint32_t brep, std::uint32_t faceIndex,
                                   double angleRadians, double neutralZ);
    std::uint32_t createTorusBrep3(Point3d origin, double majorRadius, double minorRadius);
    std::uint32_t createRevolveCircleBrep3(std::uint32_t circle, double angleRadians);
    std::uint32_t createRevolveRectangleBrep3(std::uint32_t rectangle, double angleRadians);
    std::uint32_t createShellBrep3(std::uint32_t brep, std::uint32_t faceIndex, double thickness);
    std::uint32_t createTransformBrep3(std::uint32_t brep, Point3d translation,
                                       Point3d rotationDegrees = Point3d{0.0, 0.0, 0.0},
                                       double uniformScale = 1.0);
    std::uint32_t createMirrorBrep3(std::uint32_t brep, Point3d planePoint, Point3d planeNormal);
    std::uint32_t createWedgeBrep3(double dx, double dy, double dz, double ltx);
    std::uint32_t createLoftCirclesBrep3(std::uint32_t circle0, double z0, std::uint32_t circle1, double z1);
    std::uint32_t createLoftRectanglesBrep3(std::uint32_t rect0, double z0, std::uint32_t rect1, double z1);
    std::uint32_t createMeasureBrep3(std::uint32_t brep);
    std::uint32_t createPoint3(Point3d value);
    std::uint32_t createMesh3(const double* positions, std::uint64_t vertexCount,
                              const std::uint32_t* indices, std::uint64_t triangleCount);
    std::uint32_t createSegment2(std::uint32_t a, std::uint32_t b);
    std::uint32_t createSegment3(std::uint32_t a, std::uint32_t b);
    std::uint32_t createTriangle2(std::uint32_t a, std::uint32_t b, std::uint32_t c);
    std::uint32_t createTriangle3(std::uint32_t a, std::uint32_t b, std::uint32_t c);
    std::uint32_t createTriangulate2(std::uint32_t triangle);
    std::uint32_t createTriangulate3(std::uint32_t triangle);
    std::uint32_t createBoxBrep3(Point3d minimum, Point3d maximum, double tolerance = 1e-6);
    std::uint32_t createBrepBoolean3(std::uint32_t a, std::uint32_t b, BooleanOperation operation,
                                     double fuzzyTolerance = 0.0);
    std::uint32_t createTessellateBrep3(std::uint32_t brep, double linearTolerance,
                                        double angularTolerance = 0.5);
    std::uint32_t createBoxMesh3(Point3d size, bool centered = false);
    std::uint32_t createSphereMesh3(double radius, std::int32_t circularSegments = 0);
    std::uint32_t createCylinderMesh3(double height, double radiusLow, double radiusHigh,
                                      std::int32_t circularSegments = 0, bool centered = false);
    std::uint32_t createExtrudeCircleMesh3(std::uint32_t circle, double height,
                                           std::int32_t circularSegments = 0);
    std::uint32_t createExtrudeRectangleMesh3(std::uint32_t rectangle, double height);
    std::uint32_t createRevolveCircleMesh3(std::uint32_t circle, double revolveDegrees = 360.0,
                                           std::int32_t circularSegments = 0);
    std::uint32_t createTransformMesh3(std::uint32_t meshNode, Point3d translation,
                                       Point3d rotationDegrees = Point3d{0.0, 0.0, 0.0},
                                       Point3d scale = Point3d{1.0, 1.0, 1.0});
    std::uint32_t createMirrorMesh3(std::uint32_t meshNode, Point3d normal);
    std::uint32_t createTrimMesh3(std::uint32_t meshNode, Point3d normal, double originOffset = 0.0);
    std::uint32_t createHullMesh3(std::uint32_t meshNode);
    std::uint32_t createRefineMesh3(std::uint32_t meshNode, double maxEdgeLength);
    std::uint32_t createRemesh3(std::uint32_t meshNode, double targetEdgeLength,
                                std::uint32_t iterations = 1);
    std::uint32_t createSmoothMesh3(std::uint32_t meshNode, double timeStep,
                                    std::uint32_t iterations = 1);
    std::uint32_t createRepairMesh3(std::uint32_t meshNode);
    std::uint32_t createTorusMesh3(double majorRadius, double minorRadius,
                                   std::int32_t circularSegments = 0);
    std::uint32_t createScrewMesh3(double length, double majorRadius, double minorRadius,
                                   double pitch, std::int32_t circularSegments = 0,
                                   bool centered = false);
    std::uint32_t createSimplifyMesh3(std::uint32_t meshNode, double targetRatio);
    std::uint32_t createSmoothRefineMesh3(std::uint32_t meshNode, double minSharpAngleDeg = 60.0,
                                          double minSmoothness = 0.0, std::int32_t subdivisions = 2);
    std::uint32_t createFillHolesMesh3(std::uint32_t meshNode);
    std::uint32_t createKeepLargestMesh3(std::uint32_t meshNode);
    std::uint32_t createMeasureMesh3(std::uint32_t meshNode);
    std::uint32_t createMeshBoolean3(std::uint32_t a, std::uint32_t b, BooleanOperation operation,
                                     MeshBooleanMode mode = MeshBooleanMode::FastManifold);
    std::uint32_t createValidateMesh3(std::uint32_t meshNode);

    void setTransformMesh3(std::uint32_t nodeId, Point3d translation,
                           Point3d rotationDegrees = Point3d{0.0, 0.0, 0.0},
                           Point3d scale = Point3d{1.0, 1.0, 1.0});
    void setMaterial(std::uint32_t nodeId, std::uint32_t materialId);
    void markDirty(std::uint32_t nodeId);
    void evaluateNode(std::uint32_t id);

    void commitStaticCheckpoint() noexcept;
    void resetTransientFrame() noexcept;

private:
    static void requireFinite(double value, const char* message);
    static void requirePositive(double value, const char* message);
    static void requireNonNegative(double value, const char* message);
    static void requireFinite(Point2d p);
    static void requireFinite(Point3d p);
    static void validateMeshInput(const double* xyz, std::uint64_t vertices,
                                  const std::uint32_t* indices, std::uint64_t triangles);
    void publishBrep(GeometryNode& current, std::uint32_t shape, double tolerance);
    [[nodiscard]] GeometryNode makeNode(GeometryNodeKind kind) const;
    std::uint32_t append(GeometryNode item);
    std::uint32_t createBinary(GeometryNodeKind kind, std::uint32_t a, std::uint32_t b);
    std::uint32_t createTernary(GeometryNodeKind kind, std::uint32_t a, std::uint32_t b, std::uint32_t c);
    [[nodiscard]] GeometryNode& mutableNode(std::uint32_t id);
    [[nodiscard]] const GeometryNode& requireNode(std::uint32_t id) const;
    [[nodiscard]] AssetId outputOf(std::uint32_t id) const;
    [[nodiscard]] AssetKind outputKind(GeometryNodeKind kind) const noexcept;
    void requireInput(std::uint32_t id, AssetKind expected) const;

    std::vector<GeometryNode> nodes_;
    AssetStore assets_;
    bool hasStaticCheckpoint_{false};
    AssetStore::Checkpoint staticCheckpoint_{};
    std::size_t staticNodeCount_{1};
};

enum class GeometryExportFormat : std::uint8_t { Auto, Off, Stl, Obj, Ply, Brep };

void exportGeometryAsset(const GeometryGraph& graph, std::uint32_t nodeId,
                         std::string_view filePath,
                         GeometryExportFormat format = GeometryExportFormat::Auto);

} // namespace stucanvas::geometry
