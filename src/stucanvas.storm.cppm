module;

#include "designated_init_only.h"

#include <array>
#include <cstdint>
#include <optional>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

export module stucanvas.storm;

export namespace stucanvas::storm {

enum class BodyMotionType : std::uint8_t {
    Static = 0,
    Dynamic = 1,
    Kinematic = 2
};

// ============================================================================
// 3D Rigid-Body Simulation (backed by Jolt Physics)
// ============================================================================

enum class Shape3DKind : std::uint8_t {
    Box = 0,
    Sphere = 1,
    Capsule = 2,
    Cylinder = 3,
    ConvexHull = 4,
    TriangleMesh = 5
};

struct Shape3DDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<Shape3DDesc> designatedInitOnly{};
    Shape3DKind kind{Shape3DKind::Box};
    std::array<double, 3> halfExtents{0.5, 0.5, 0.5}; // Box
    double radius{0.5};                              // Sphere, Capsule, Cylinder
    double halfHeight{0.5};                          // Capsule, Cylinder
    std::vector<double> meshPositions{};             // ConvexHull, TriangleMesh (x,y,z...)
    std::vector<std::uint32_t> meshIndices{};        // TriangleMesh (i0,i1,i2...)
    double convexRadius{0.02};                       // ConvexHull
    std::array<double, 3> meshScale{1.0, 1.0, 1.0};  // ConvexHull, TriangleMesh
};

struct RigidBody3DDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<RigidBody3DDesc> designatedInitOnly{};
    BodyMotionType motionType{BodyMotionType::Dynamic};
    Shape3DDesc shape{};
    std::array<double, 3> position{0.0, 0.0, 0.0};
    std::array<double, 4> rotationQuat{0.0, 0.0, 0.0, 1.0}; // x, y, z, w
    std::array<double, 3> linearVelocity{0.0, 0.0, 0.0};
    std::array<double, 3> angularVelocity{0.0, 0.0, 0.0};
    double massKg{1.0};
    double friction{0.5};
    double restitution{0.2};
    double linearDamping{0.05};
    double angularDamping{0.05};
    double gravityFactor{1.0};
};

struct BodyState3D {
    std::uint32_t id{0};
    std::array<double, 3> position{0.0, 0.0, 0.0};
    std::array<double, 4> rotationQuat{0.0, 0.0, 0.0, 1.0}; // x, y, z, w
    std::array<double, 16> matrixCols{
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0};
    std::array<double, 3> linearVelocity{0.0, 0.0, 0.0};
    std::array<double, 3> angularVelocity{0.0, 0.0, 0.0};
    bool sleeping{false};
};

// The optional IPC stage resolves normal self- and inter-cloth contact after
// Jolt predicts elastic motion. Rigid contacts remain with Jolt in both modes.
enum class SoftBodyContact : std::uint8_t { Jolt, JoltIPC };

struct SoftBodyContactConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SoftBodyContactConfig> designatedInitOnly{};
    SoftBodyContact backend{SoftBodyContact::Jolt};
    double activationDistanceMeters{0.005}; // IPC barrier range beyond the minimum gap
    double minimumGapMeters{0.0005};
    double barrierStiffness{1e7};
    std::uint32_t maxIterations{8};
};

struct ClothAerodynamics {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<ClothAerodynamics> designatedInitOnly{};
    double surfaceDensityKgPerM2{0.14}; // reference mass for aerodynamic acceleration
    double airDensityKgPerM3{1.225};
    double normalDrag{1.2};
    double tangentialDrag{0.025};
};

struct SoftBody3DDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SoftBody3DDesc> designatedInitOnly{};
    std::vector<double> meshPositions{};      // x,y,z per vertex
    std::vector<std::uint32_t> meshIndices{}; // i0,i1,i2 per triangle
    std::vector<double> vertexInvMasses{};    // optional per-vertex invMass (0 = pinned); empty => 1.0
    std::array<double, 3> position{0.0, 0.0, 0.0};
    std::array<double, 4> rotationQuat{0.0, 0.0, 0.0, 1.0}; // x, y, z, w
    double compliance{1e-4};
    double bendCompliance{1e-3};
    double pressure{0.0};
    double friction{0.3};
    double restitution{0.1};
    double linearDamping{0.1};
    double gravityFactor{1.0};
    double vertexRadius{0.01};
    std::uint32_t numIterations{5};
    bool facesDoubleSided{false};
    ClothAerodynamics aerodynamics{};
    // Jolt quad diagonals. Omitted values inherit stretch compliance.
    std::optional<double> shearCompliance{};
};

enum class ClothMaterialPreset : std::uint8_t {
    Silk = 0,
    Cotton = 1,
    Denim = 2,
    Chiffon = 3,
    Rubber = 4,
    Leather = 5
};

[[nodiscard]] SoftBody3DDesc applyClothPreset(SoftBody3DDesc desc, ClothMaterialPreset preset);
[[nodiscard]] SoftBody3DDesc pinVerticesByHeight(SoftBody3DDesc desc, double minYMeters, double maxYMeters);
[[nodiscard]] SoftBody3DDesc pinVerticesInBox(SoftBody3DDesc desc,
                                              std::array<double, 3> minMeters,
                                              std::array<double, 3> maxMeters);

enum class Joint3DKind : std::uint8_t {
    Fixed = 0,
    Point = 1,
    Hinge = 2,
    Slider = 3,
    Distance = 4,
    Cone = 5,
    SwingTwist = 6,
    Pulley = 7,
    Gear = 8,
    RackAndPinion = 9
};

struct Joint3DDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<Joint3DDesc> designatedInitOnly{};
    Joint3DKind kind{Joint3DKind::Hinge};
    std::array<double, 3> anchorAMeters{0.0, 0.0, 0.0};
    std::array<double, 3> anchorBMeters{0.0, 0.0, 0.0};
    std::array<double, 3> axis{0.0, 1.0, 0.0};
    std::array<double, 3> axisB{0.0, 1.0, 0.0};
    std::array<double, 3> fixedPointAMeters{0.0, 0.0, 0.0};
    std::array<double, 3> fixedPointBMeters{0.0, 0.0, 0.0};
    double ratio{1.0};
    double swingHalfConeRad{0.7853981633974483};
    bool enableLimits{false};
    double limitMin{0.0};
    double limitMax{0.0};
    double springFrequencyHz{0.0};
    double springDampingRatio{0.5};
    bool enableMotor{false};
    double motorTargetVelocity{0.0};
    double motorMaxForceOrTorque{100.0};
    // Per-constraint solver overrides, 0 uses the Jolt system defaults.
    std::uint32_t velocityIterations{0};
    std::uint32_t positionIterations{0};
};

enum class ForceField3DKind : std::uint8_t {
    Wind = 0,
    Vortex = 1,
    Radial = 2,
    Turbulence = 3,
    Drag = 4,
    Airflow = 5 // strength in m/s, applied to soft triangles only; Wind stays in m/s²
};

struct ForceField3DDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<ForceField3DDesc> designatedInitOnly{};
    ForceField3DKind kind{ForceField3DKind::Wind};
    std::array<double, 3> originMeters{0.0, 0.0, 0.0};
    std::array<double, 3> direction{1.0, 0.0, 0.0};
    double strength{1.0};
    double radiusMeters{0.0};
    double falloffPower{1.0};
    double turbulenceFrequency{1.5};
    double gustFrequencyHz{0.5};
    double gustAmplitude{0.0};
    bool affectRigidBodies{true};
    bool affectSoftBodies{true};
};

struct RaycastHit3D {
    bool hit{false};
    std::uint32_t bodyId{0};
    double fraction{1.0};
    std::array<double, 3> positionMeters{0.0, 0.0, 0.0};
    std::array<double, 3> normal{0.0, 1.0, 0.0};
};

struct SoftBodyState3D {
    std::uint32_t id{0};
    std::array<double, 3> position{0.0, 0.0, 0.0};
    std::vector<double> vertexPositions{};    // world-space x,y,z per vertex
    std::vector<std::uint32_t> indices{};     // triangle indices
    bool sleeping{false};
};

struct PhysicsWorld3DConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<PhysicsWorld3DConfig> designatedInitOnly{};
    std::array<double, 3> gravityMps2{0.0, -9.81, 0.0};
    double fixedTimeStepSeconds{1.0 / 60.0};
    std::uint32_t collisionSteps{1};
    std::uint32_t maxBodies{16384};
    std::uint32_t workerThreads{0}; // 0 = auto
    bool enableCache{true};
    std::string cacheDirectory{};
    SoftBodyContactConfig softBodyContact{};
};

class PhysicsWorld3D {
public:
    explicit PhysicsWorld3D(const PhysicsWorld3DConfig& config = {});
    ~PhysicsWorld3D();

    PhysicsWorld3D(const PhysicsWorld3D&) = delete;
    PhysicsWorld3D& operator=(const PhysicsWorld3D&) = delete;
    PhysicsWorld3D(PhysicsWorld3D&&) noexcept;
    PhysicsWorld3D& operator=(PhysicsWorld3D&&) noexcept;

    std::uint32_t addBody(const RigidBody3DDesc& desc);
    std::uint32_t addSoftBody(const SoftBody3DDesc& desc);
    std::uint32_t addJoint(std::uint32_t bodyAId, std::uint32_t bodyBId, const Joint3DDesc& desc);
    std::uint32_t addForceField(const ForceField3DDesc& desc);
    void setVelocity(std::uint32_t bodyId,
                     std::array<double, 3> linear,
                     std::array<double, 3> angular = {0.0, 0.0, 0.0});
    void applyImpulse(std::uint32_t bodyId, std::array<double, 3> impulse);
    void applyForce(std::uint32_t bodyId, std::array<double, 3> forceN);
    void applyTorque(std::uint32_t bodyId, std::array<double, 3> torqueNm);
    void setKinematicTarget(std::uint32_t bodyId,
                            std::array<double, 3> position,
                            std::array<double, 4> rotationQuat = {0.0, 0.0, 0.0, 1.0});
    [[nodiscard]] RaycastHit3D raycast(std::array<double, 3> originMeters,
                                       std::array<double, 3> direction,
                                       double maxDistanceMeters = 100.0) const;

    // Advance physics by `iterations` steps (dt <= 0 uses config.fixedTimeStepSeconds)
    // and return the contiguous array of all body states. If a backend step
    // or replay throws, only the last published snapshot remains readable.
    // Recreate the world to continue. Rejected input before dispatch is safe.
    std::span<const BodyState3D> step(std::uint32_t iterations = 1, double dt = -1.0);

    // Run `iterations` steps and return per-iteration state arrays [iteration][bodyIdx].
    [[nodiscard]] std::vector<std::vector<BodyState3D>> simulateTrajectory(std::uint32_t iterations,
                                                                           double dt = -1.0);

    [[nodiscard]] std::span<const BodyState3D> states() const noexcept;
    [[nodiscard]] std::uint32_t bodyCount() const noexcept;
    [[nodiscard]] std::span<const SoftBodyState3D> softBodyStates() const noexcept;
    [[nodiscard]] std::uint32_t softBodyCount() const noexcept;
    [[nodiscard]] std::uint64_t stepCount() const noexcept;
    [[nodiscard]] std::string_view cacheDir() const noexcept;
    [[nodiscard]] std::uint64_t cacheHits() const noexcept;
    [[nodiscard]] std::uint64_t cacheMisses() const noexcept;

private:
    struct Impl;
    Impl* impl_{nullptr};
};

// ============================================================================
// 2D Rigid-Body Simulation (backed by Box2D v3)
// ============================================================================

enum class Shape2DKind : std::uint8_t {
    Box = 0,
    Circle = 1,
    Capsule = 2,
    Segment = 3
};

struct Shape2DDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<Shape2DDesc> designatedInitOnly{};
    Shape2DKind kind{Shape2DKind::Box};
    double halfWidth{0.5};                     // Box
    double halfHeight{0.5};                    // Box
    double radius{0.5};                        // Circle, Capsule
    std::array<double, 2> pointA{-0.5, 0.0};   // Capsule, Segment
    std::array<double, 2> pointB{0.5, 0.0};    // Capsule, Segment
};

struct RigidBody2DDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<RigidBody2DDesc> designatedInitOnly{};
    BodyMotionType motionType{BodyMotionType::Dynamic};
    Shape2DDesc shape{};
    std::array<double, 2> position{0.0, 0.0};
    double angleRad{0.0};
    std::array<double, 2> linearVelocity{0.0, 0.0};
    double angularVelocity{0.0};
    double density{1.0};
    double friction{0.5};
    double restitution{0.2};
    double linearDamping{0.02};
    double angularDamping{0.02};
    double gravityScale{1.0};
};

struct BodyState2D {
    std::uint32_t id{0};
    std::array<double, 2> position{0.0, 0.0};
    double angleRad{0.0};
    double cosAngle{1.0};
    double sinAngle{0.0};
    std::array<double, 2> linearVelocity{0.0, 0.0};
    double angularVelocity{0.0};
    bool awake{true};
};

struct PhysicsWorld2DConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<PhysicsWorld2DConfig> designatedInitOnly{};
    std::array<double, 2> gravityMps2{0.0, -9.81};
    double fixedTimeStepSeconds{1.0 / 60.0};
    std::uint32_t subStepCount{4};
    bool enableCache{true};
    std::string cacheDirectory{};
};

enum class Joint2DKind : std::uint8_t {
    Revolute = 0,
    Distance = 1,
    Prismatic = 2,
    Weld = 3
};

struct Joint2DDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<Joint2DDesc> designatedInitOnly{};
    Joint2DKind kind{Joint2DKind::Revolute};
    std::array<double, 2> anchorAMeters{0.0, 0.0};
    std::array<double, 2> anchorBMeters{0.0, 0.0};
    std::array<double, 2> axis{1.0, 0.0};
    bool enableLimits{false};
    double limitMin{0.0};
    double limitMax{0.0};
    double springFrequencyHz{0.0};
    double springDampingRatio{0.5};
    bool enableMotor{false};
    double motorSpeed{0.0};
    double motorMaxForceOrTorque{50.0};
};

class PhysicsWorld2D {
public:
    explicit PhysicsWorld2D(const PhysicsWorld2DConfig& config = {});
    ~PhysicsWorld2D();

    PhysicsWorld2D(const PhysicsWorld2D&) = delete;
    PhysicsWorld2D& operator=(const PhysicsWorld2D&) = delete;
    PhysicsWorld2D(PhysicsWorld2D&&) noexcept;
    PhysicsWorld2D& operator=(PhysicsWorld2D&&) noexcept;

    std::uint32_t addBody(const RigidBody2DDesc& desc);
    std::uint32_t addJoint(std::uint32_t bodyAId, std::uint32_t bodyBId, const Joint2DDesc& desc);
    void setVelocity(std::uint32_t bodyId,
                     std::array<double, 2> linear,
                     double angular = 0.0);
    void applyImpulse(std::uint32_t bodyId, std::array<double, 2> impulse);
    void setTransform(std::uint32_t bodyId,
                      std::array<double, 2> position,
                      double angleRad = 0.0);

    // Advance physics by `iterations` steps (dt <= 0 uses config.fixedTimeStepSeconds)
    // and return the contiguous array of all body states. If a backend step
    // or replay throws, only the last published snapshot remains readable.
    // Recreate the world to continue. Rejected input before dispatch is safe.
    std::span<const BodyState2D> step(std::uint32_t iterations = 1, double dt = -1.0);

    // Run `iterations` steps and return per-iteration state arrays [iteration][bodyIdx].
    [[nodiscard]] std::vector<std::vector<BodyState2D>> simulateTrajectory(std::uint32_t iterations,
                                                                           double dt = -1.0);

    [[nodiscard]] std::span<const BodyState2D> states() const noexcept;
    [[nodiscard]] std::uint32_t bodyCount() const noexcept;
    [[nodiscard]] std::uint64_t stepCount() const noexcept;
    [[nodiscard]] std::string_view cacheDir() const noexcept;
    [[nodiscard]] std::uint64_t cacheHits() const noexcept;
    [[nodiscard]] std::uint64_t cacheMisses() const noexcept;

private:
    struct Impl;
    Impl* impl_{nullptr};
};

// Exact Continuous Collision Detection via IPC Toolkit (non-interpenetration check)
[[nodiscard]] bool checkStepCollisionFreeIPC(std::span<const double> verticesT0,
                                             std::span<const double> verticesT1,
                                             std::span<const std::uint32_t> triangleIndices,
                                             double minDistance = 0.0);

// ============================================================================
// 3D Sparse-Voxel Fluid / Gas / Smoke / Fire Simulation (backed by NVIDIA Flow 2)
// ============================================================================

struct FluidWorld3DConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<FluidWorld3DConfig> designatedInitOnly{};
    double cellSizeMeters{0.05};
    std::uint32_t maxBlocks{1024};
    bool preferGpu{true}; // This Flow build requires Vulkan. CPU dispatch is unavailable.
    std::array<double, 3> gravityMps2{0.0, -9.81, 0.0};
    double buoyancyPerTemp{1.5};
    double buoyancyPerSmoke{-0.1};
    double coolingRate{1.5};
    double vorticityStrength{1.2};
    double ignitionTemp{0.1};
    double burnPerTemp{2.0};
    double fuelPerBurn{0.5};
    double tempPerBurn{4.0};
    double smokePerBurn{1.5};
    double divergencePerBurn{0.5};
    bool combustionEnabled{true};
    bool readbackVelocity{false};
};

struct FluidSphereEmitterDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<FluidSphereEmitterDesc> designatedInitOnly{};
    std::array<double, 3> position{0.0, 0.0, 0.0};
    double radius{0.35};
    std::array<double, 3> velocity{0.0, 1.5, 0.0};
    double temperature{0.8};
    double fuel{0.9};
    double smoke{0.6};
    double coupleRateVelocity{2.0};
    double coupleRateTemperature{4.0};
    double coupleRateFuel{4.0};
    double coupleRateSmoke{3.0};
    bool enabled{true};
};

struct FluidBoxEmitterDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<FluidBoxEmitterDesc> designatedInitOnly{};
    std::array<double, 3> position{0.0, 0.0, 0.0};
    std::array<double, 3> halfSize{0.35, 0.35, 0.35};
    std::array<double, 3> velocity{0.0, 1.0, 0.0};
    double temperature{0.0};
    double fuel{0.0};
    double smoke{0.8};
    double coupleRateVelocity{2.0};
    double coupleRateTemperature{2.0};
    double coupleRateFuel{2.0};
    double coupleRateSmoke{3.0};
    bool enabled{true};
};

struct FluidVoxelGrid {
    std::uint32_t width{0};
    std::uint32_t height{0};
    std::uint32_t depth{0};
    std::array<double, 3> boundsMin{0.0, 0.0, 0.0};
    std::array<double, 3> boundsMax{0.0, 0.0, 0.0};
    double cellSizeMeters{0.05};
    std::vector<float> smoke{};
    std::vector<float> temperature{};
    std::vector<float> burn{};
    std::vector<float> fuel{};
    std::uint32_t activeBlockCount{0};
};

class FluidWorld3D {
public:
    explicit FluidWorld3D(const FluidWorld3DConfig& config = {});
    ~FluidWorld3D();

    FluidWorld3D(const FluidWorld3D&) = delete;
    FluidWorld3D& operator=(const FluidWorld3D&) = delete;
    FluidWorld3D(FluidWorld3D&&) noexcept;
    FluidWorld3D& operator=(FluidWorld3D&&) noexcept;

    std::uint32_t addSphereEmitter(const FluidSphereEmitterDesc& desc);
    std::uint32_t addBoxEmitter(const FluidBoxEmitterDesc& desc);
    void updateSphereEmitter(std::uint32_t emitterId, const FluidSphereEmitterDesc& desc);
    void updateBoxEmitter(std::uint32_t emitterId, const FluidBoxEmitterDesc& desc);

    // Flow accepts [0.0001, 0.1] seconds and readback maxDim in [8, 512].
    // A failed backend step invalidates the world and its readback buffers.
    void step(double dt = 1.0 / 60.0);
    [[nodiscard]] FluidVoxelGrid readbackVoxelGrid(std::uint32_t maxDim = 96) const;
    // Nearest active voxel of the last Flow snapshot, or nullopt when unavailable.
    [[nodiscard]] std::optional<std::array<double, 3>> sampleVelocityMps(std::array<double, 3> positionMeters) const;
    [[nodiscard]] std::uint32_t activeBlockCount() const noexcept;
    [[nodiscard]] bool usingGpuBackend() const noexcept;

private:
    struct Impl;
    Impl* impl_{nullptr};
};

// ============================================================================
// Cross-Process Persistent Disk Cache (~/.StuCanvas/cache/physics/)
// ============================================================================

struct PhysicsCachePolicy {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<PhysicsCachePolicy> designatedInitOnly{};
    bool enabled{true};
    std::string cacheDirectory{}; // empty => ~/.StuCanvas/cache/physics
    std::uint64_t maxCacheBytes{2ULL * 1024ULL * 1024ULL * 1024ULL}; // 2 GiB
    std::uint32_t maxAgeDays{14U};
    int zstdCompressionLevel{3};
    bool autoPruneOnWrite{true};
};

struct PhysicsCacheStats {
    std::string cacheDirectory{};
    std::uint64_t entryCount{0};
    std::uint64_t totalBytes{0};
    std::uint64_t rigid3dEntries{0};
    std::uint64_t rigid2dEntries{0};
    std::uint64_t fluid3dEntries{0};
    std::uint64_t chrono3dEntries{0};
    std::uint64_t lbm2dEntries{0};
    std::uint64_t foam2dEntries{0};
};

[[nodiscard]] std::string defaultPhysicsCacheDir();
[[nodiscard]] PhysicsCacheStats inspectPhysicsCache(std::string_view cacheDirectory = {});
[[nodiscard]] std::uint64_t prunePhysicsCache(const PhysicsCachePolicy& policy = {});
void clearPhysicsCache(std::string_view cacheDirectory = {});

// ============================================================================
// Decoupled Geometry View (Zero dependency on stucanvas.modeling)
// ============================================================================

struct ColliderMeshView {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<ColliderMeshView> designatedInitOnly{};
    std::span<const double> positions{};
    std::span<const std::uint32_t> indices{};
    std::array<double, 3> scale{1.0, 1.0, 1.0};
    double convexRadiusMeters{0.02};
};

// ============================================================================
// FBIP Value-Semantic Physics Scenes (CoW + Content-Addressed Disk Cache)
// ============================================================================

enum class PhysicsEvent3DKind : std::uint8_t {
    SetVelocity = 0,
    ApplyImpulse = 1,
    SetKinematicTarget = 2,
    ApplyForce = 3,
    ApplyTorque = 4
};

struct PhysicsEvent3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<PhysicsEvent3D> designatedInitOnly{};
    std::uint32_t stepIndex{0};
    std::string bodyName{};
    PhysicsEvent3DKind kind{PhysicsEvent3DKind::ApplyImpulse};
    std::array<double, 3> vectorA{0.0, 0.0, 0.0};
    std::array<double, 4> vectorB{0.0, 0.0, 0.0, 1.0};
};

struct PhysicsFrame3D {
    std::uint32_t stepIndex{0};
    double timeSeconds{0.0};
    std::vector<BodyState3D> bodies{};
    std::vector<SoftBodyState3D> softBodies{};
};

struct PhysicsTrajectory3D {
    std::vector<std::string> bodyNames{};
    std::vector<std::string> softBodyNames{};
    std::vector<PhysicsFrame3D> frames{};
    bool fromDiskCache{false};
    std::string cacheFilePath{};

    [[nodiscard]] bool empty() const noexcept { return frames.empty(); }
    [[nodiscard]] std::size_t frameCount() const noexcept { return frames.size(); }
    [[nodiscard]] const PhysicsFrame3D& frame(std::size_t index) const;
    [[nodiscard]] const PhysicsFrame3D& finalFrame() const;
    [[nodiscard]] const BodyState3D* findBody(std::size_t frameIndex, std::string_view name) const noexcept;
    [[nodiscard]] const SoftBodyState3D* findSoftBody(std::size_t frameIndex, std::string_view name) const noexcept;
};

class PhysicsScene3D {
public:
    PhysicsScene3D();

    [[nodiscard]] PhysicsScene3D withGravity(this PhysicsScene3D self, std::array<double, 3> gravityMps2);
    [[nodiscard]] PhysicsScene3D withFixedTimeStep(this PhysicsScene3D self, double fixedTimeStepSeconds);
    [[nodiscard]] PhysicsScene3D withCollisionSteps(this PhysicsScene3D self, std::uint32_t collisionSteps);
    [[nodiscard]] PhysicsScene3D withWorkerThreads(this PhysicsScene3D self, std::uint32_t workerThreads);
    [[nodiscard]] PhysicsScene3D withCache(this PhysicsScene3D self, PhysicsCachePolicy policy);

    [[nodiscard]] PhysicsScene3D addBody(this PhysicsScene3D self, std::string name, RigidBody3DDesc desc);
    [[nodiscard]] PhysicsScene3D addStaticMesh(this PhysicsScene3D self,
                                               std::string name,
                                               ColliderMeshView mesh,
                                               std::array<double, 3> positionMeters = {0.0, 0.0, 0.0},
                                               double friction = 0.5,
                                               double restitution = 0.2);
    [[nodiscard]] PhysicsScene3D addDynamicConvex(this PhysicsScene3D self,
                                                  std::string name,
                                                  ColliderMeshView mesh,
                                                  std::array<double, 3> positionMeters = {0.0, 0.0, 0.0},
                                                  double massKg = 1.0,
                                                  double friction = 0.5,
                                                  double restitution = 0.2);
    [[nodiscard]] PhysicsScene3D addSoftBody(this PhysicsScene3D self, std::string name, SoftBody3DDesc desc);
    [[nodiscard]] PhysicsScene3D addJoint(this PhysicsScene3D self,
                                          std::string bodyAName,
                                          std::string bodyBName,
                                          Joint3DDesc desc);
    [[nodiscard]] PhysicsScene3D addForceField(this PhysicsScene3D self, ForceField3DDesc desc);
    [[nodiscard]] PhysicsScene3D withSoftBodyContact(this PhysicsScene3D self, SoftBodyContactConfig config);
    [[nodiscard]] PhysicsScene3D withAirflow(this PhysicsScene3D self, std::array<double, 3> direction,
                                            double speedMps, double gustAmplitude = 0.0,
                                            double gustFrequencyHz = 0.6);
    [[nodiscard]] PhysicsScene3D withWind(this PhysicsScene3D self,
                                          std::array<double, 3> direction,
                                          double strengthMps2,
                                          double gustAmplitude = 0.25,
                                          double gustFrequencyHz = 0.6);
    [[nodiscard]] PhysicsScene3D withVortexField(this PhysicsScene3D self,
                                                 std::array<double, 3> originMeters,
                                                 std::array<double, 3> axis,
                                                 double strength,
                                                 double radiusMeters = 0.0);
    [[nodiscard]] PhysicsScene3D withTurbulenceField(this PhysicsScene3D self,
                                                     double strength,
                                                     double frequency = 1.8);

    [[nodiscard]] PhysicsScene3D setVelocityAt(this PhysicsScene3D self,
                                               std::uint32_t stepIndex,
                                               std::string bodyName,
                                               std::array<double, 3> linearMps,
                                               std::array<double, 3> angularRadPerSec = {0.0, 0.0, 0.0});
    [[nodiscard]] PhysicsScene3D applyImpulseAt(this PhysicsScene3D self,
                                                std::uint32_t stepIndex,
                                                std::string bodyName,
                                                std::array<double, 3> impulseNs);
    [[nodiscard]] PhysicsScene3D applyForceAt(this PhysicsScene3D self,
                                              std::uint32_t stepIndex,
                                              std::string bodyName,
                                              std::array<double, 3> forceN);
    [[nodiscard]] PhysicsScene3D applyTorqueAt(this PhysicsScene3D self,
                                               std::uint32_t stepIndex,
                                               std::string bodyName,
                                               std::array<double, 3> torqueNm);
    [[nodiscard]] PhysicsScene3D setKinematicTargetAt(this PhysicsScene3D self,
                                                      std::uint32_t stepIndex,
                                                      std::string bodyName,
                                                      std::array<double, 3> positionMeters,
                                                      std::array<double, 4> rotationQuat = {0.0, 0.0, 0.0, 1.0});
    [[nodiscard]] PhysicsScene3D addEvent(this PhysicsScene3D self, PhysicsEvent3D event);

    [[nodiscard]] std::uint32_t bodyCount() const noexcept;
    [[nodiscard]] std::uint32_t softBodyCount() const noexcept;
    [[nodiscard]] std::string contentHashHex(std::uint32_t iterations, double dtSeconds = -1.0) const;
    [[nodiscard]] PhysicsTrajectory3D simulate(std::uint32_t iterations, double dtSeconds = -1.0) const;

private:
    struct Data;
    std::shared_ptr<const Data> data_{};
    Data& ensureUnique();
};

enum class PhysicsEvent2DKind : std::uint8_t {
    SetVelocity = 0,
    ApplyImpulse = 1,
    SetTransform = 2
};

struct PhysicsEvent2D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<PhysicsEvent2D> designatedInitOnly{};
    std::uint32_t stepIndex{0};
    std::string bodyName{};
    PhysicsEvent2DKind kind{PhysicsEvent2DKind::ApplyImpulse};
    std::array<double, 2> vectorA{0.0, 0.0};
    double scalarB{0.0};
};

struct PhysicsFrame2D {
    std::uint32_t stepIndex{0};
    double timeSeconds{0.0};
    std::vector<BodyState2D> bodies{};
};

struct PhysicsTrajectory2D {
    std::vector<std::string> bodyNames{};
    std::vector<PhysicsFrame2D> frames{};
    bool fromDiskCache{false};
    std::string cacheFilePath{};

    [[nodiscard]] bool empty() const noexcept { return frames.empty(); }
    [[nodiscard]] std::size_t frameCount() const noexcept { return frames.size(); }
    [[nodiscard]] const PhysicsFrame2D& frame(std::size_t index) const;
    [[nodiscard]] const PhysicsFrame2D& finalFrame() const;
    [[nodiscard]] const BodyState2D* findBody(std::size_t frameIndex, std::string_view name) const noexcept;
};

class PhysicsScene2D {
public:
    PhysicsScene2D();

    [[nodiscard]] PhysicsScene2D withGravity(this PhysicsScene2D self, std::array<double, 2> gravityMps2);
    [[nodiscard]] PhysicsScene2D withFixedTimeStep(this PhysicsScene2D self, double fixedTimeStepSeconds);
    [[nodiscard]] PhysicsScene2D withSubSteps(this PhysicsScene2D self, std::uint32_t subStepCount);
    [[nodiscard]] PhysicsScene2D withCache(this PhysicsScene2D self, PhysicsCachePolicy policy);

    [[nodiscard]] PhysicsScene2D addBody(this PhysicsScene2D self, std::string name, RigidBody2DDesc desc);
    [[nodiscard]] PhysicsScene2D addJoint(this PhysicsScene2D self,
                                          std::string bodyAName,
                                          std::string bodyBName,
                                          Joint2DDesc desc);
    [[nodiscard]] PhysicsScene2D setVelocityAt(this PhysicsScene2D self,
                                               std::uint32_t stepIndex,
                                               std::string bodyName,
                                               std::array<double, 2> linearMps,
                                               double angularRadPerSec = 0.0);
    [[nodiscard]] PhysicsScene2D applyImpulseAt(this PhysicsScene2D self,
                                                std::uint32_t stepIndex,
                                                std::string bodyName,
                                                std::array<double, 2> impulseNs);
    [[nodiscard]] PhysicsScene2D setTransformAt(this PhysicsScene2D self,
                                                std::uint32_t stepIndex,
                                                std::string bodyName,
                                                std::array<double, 2> positionMeters,
                                                double angleRad = 0.0);
    [[nodiscard]] PhysicsScene2D addEvent(this PhysicsScene2D self, PhysicsEvent2D event);

    [[nodiscard]] std::uint32_t bodyCount() const noexcept;
    [[nodiscard]] std::string contentHashHex(std::uint32_t iterations, double dtSeconds = -1.0) const;
    [[nodiscard]] PhysicsTrajectory2D simulate(std::uint32_t iterations, double dtSeconds = -1.0) const;

private:
    struct Data;
    std::shared_ptr<const Data> data_{};
    Data& ensureUnique();
};

struct FluidFrame3D {
    std::uint32_t stepIndex{0};
    double timeSeconds{0.0};
    FluidVoxelGrid grid{};
    std::optional<std::array<double, 3>> originVelocityMps{};
};

struct FluidTrajectory3D {
    std::vector<FluidFrame3D> frames{};
    bool fromDiskCache{false};
    std::string cacheFilePath{};

    [[nodiscard]] bool empty() const noexcept { return frames.empty(); }
    [[nodiscard]] std::size_t frameCount() const noexcept { return frames.size(); }
    [[nodiscard]] const FluidFrame3D& frame(std::size_t index) const;
    [[nodiscard]] const FluidFrame3D& finalFrame() const;
};

class FluidScene3D {
public:
    FluidScene3D();

    [[nodiscard]] static FluidScene3D firePlume(std::array<double, 3> originMeters = {0.0, 0.0, 0.0},
                                                double radiusMeters = 0.28,
                                                double intensity = 1.0);
    [[nodiscard]] static FluidScene3D smokeColumn(std::array<double, 3> originMeters = {0.0, 0.0, 0.0},
                                                  double radiusMeters = 0.30,
                                                  double riseVelocityMps = 1.4);
    [[nodiscard]] static FluidScene3D explosionBurst(std::array<double, 3> originMeters = {0.0, 0.0, 0.0},
                                                     double radiusMeters = 0.40,
                                                     std::uint32_t cutoffStep = 10U);
    [[nodiscard]] static FluidScene3D turbulentJet(std::array<double, 3> originMeters = {0.0, 0.0, 0.0},
                                                   std::array<double, 3> direction = {1.0, 0.0, 0.0},
                                                   double speedMps = 4.0,
                                                   double radiusMeters = 0.20,
                                                   double vorticityStrength = 2.6);
    [[nodiscard]] static FluidScene3D thermalConvection(std::array<double, 3> originMeters = {0.0, 0.0, 0.0},
                                                        double radiusMeters = 0.30,
                                                        double temperature = 1.6);
    [[nodiscard]] static FluidScene3D shockwaveBlast(std::array<double, 3> originMeters = {0.0, 0.25, 0.0},
                                                     double radiusMeters = 0.32,
                                                     double blastSpeedMps = 7.5,
                                                     std::uint32_t cutoffStep = 6U);

    [[nodiscard]] FluidScene3D withConfig(this FluidScene3D self, FluidWorld3DConfig config);
    [[nodiscard]] FluidScene3D withCellSize(this FluidScene3D self, double cellSizeMeters);
    [[nodiscard]] FluidScene3D withGravity(this FluidScene3D self, std::array<double, 3> gravityMps2);
    [[nodiscard]] FluidScene3D withCombustion(this FluidScene3D self, bool enabled);
    [[nodiscard]] FluidScene3D withBuoyancy(this FluidScene3D self, double perTemp, double perSmoke = -0.1);
    [[nodiscard]] FluidScene3D withVorticity(this FluidScene3D self, double vorticityStrength);
    [[nodiscard]] FluidScene3D withCoolingRate(this FluidScene3D self, double coolingRate);
    [[nodiscard]] FluidScene3D withReadbackVelocity(this FluidScene3D self, bool enabled);
    [[nodiscard]] FluidScene3D withCache(this FluidScene3D self, PhysicsCachePolicy policy);

    [[nodiscard]] FluidScene3D addSphereEmitter(this FluidScene3D self, std::string name, FluidSphereEmitterDesc desc);
    [[nodiscard]] FluidScene3D addBoxEmitter(this FluidScene3D self, std::string name, FluidBoxEmitterDesc desc);
    [[nodiscard]] FluidScene3D updateSphereEmitterAt(this FluidScene3D self,
                                                     std::uint32_t stepIndex,
                                                     std::string name,
                                                     FluidSphereEmitterDesc desc);

    [[nodiscard]] std::uint32_t emitterCount() const noexcept;
    [[nodiscard]] std::string contentHashHex(std::uint32_t iterations,
                                             double dtSeconds = 1.0 / 60.0,
                                             std::uint32_t maxDim = 96U,
                                             std::uint32_t sampleEveryNSteps = 1U) const;
    [[nodiscard]] FluidTrajectory3D simulate(std::uint32_t iterations,
                                             double dtSeconds = 1.0 / 60.0,
                                             std::uint32_t maxDim = 96U,
                                             std::uint32_t sampleEveryNSteps = 1U) const;

private:
    struct Data;
    std::shared_ptr<const Data> data_{};
    Data& ensureUnique();
};

// ============================================================================
// Unified 2D Velocity Field Exchange (OpenFOAM / OpenLB / Analytical / Flow)
// ============================================================================

struct VelocityField2D {
    std::uint32_t nx{0};
    std::uint32_t ny{0};
    double dxMeters{0.01};
    std::vector<double> uxMps{};
    std::vector<double> uyMps{};
    // SonicBlast uses absolute Pa. OpenLB uses gauge Pa at rho_ref = 1 kg/m³.
    // Incompressible OpenFOAM returns kinematic pressure (equivalent Pa at rho_ref = 1).
    std::vector<double> pressurePa{};
    // Absolute pressure = pressurePa + pressureDatumPa at unit reference density.
    // Untagged user fields are assumed to use the destination solver's convention.
    std::optional<double> pressureDatumPa{};
    std::vector<double> vorticityPerSec{};
    std::vector<double> temperatureK{};
    std::vector<std::uint8_t> solidMask{};
    bool fromDiskCache{false};
    std::string cacheFilePath{};

    [[nodiscard]] bool empty() const noexcept { return nx == 0U || ny == 0U || uxMps.empty(); }
    [[nodiscard]] std::size_t cellCount() const noexcept { return static_cast<std::size_t>(nx) * ny; }
    [[nodiscard]] std::array<double, 2> at(std::uint32_t x, std::uint32_t y) const noexcept;
    [[nodiscard]] std::array<double, 2> sampleMps(double xMeters, double yMeters) const noexcept;
    [[nodiscard]] double peakSpeedMps() const noexcept;
    [[nodiscard]] double peakVorticityPerSec() const noexcept;
    [[nodiscard]] double peakTemperatureK() const noexcept;
    [[nodiscard]] double minTemperatureK() const noexcept;
    [[nodiscard]] double relativeL2ErrorAgainst(const VelocityField2D& reference) const noexcept;
    void computeVorticity();
};

// ============================================================================
// Project Chrono 3D Multibody Dynamics (FBIP + RTLD_LOCAL Plugin + Zstd Cache)
// ============================================================================

[[nodiscard]] bool chronoBackendAvailable() noexcept;

struct ChronoBody3DDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<ChronoBody3DDesc> designatedInitOnly{};
    double massKg{1.0};
    std::array<double, 3> positionMeters{0.0, 0.0, 0.0};
    std::array<double, 3> velocityMps{0.0, 0.0, 0.0};
    std::array<double, 3> inertiaDiagKgM2{0.1, 0.1, 0.1};
    bool fixed{false};
};

struct ChronoBodyState3D {
    std::array<double, 3> positionMeters{0.0, 0.0, 0.0};
    std::array<double, 4> rotationQuat{0.0, 0.0, 0.0, 1.0}; // x, y, z, w
    std::array<double, 3> velocityMps{0.0, 0.0, 0.0};
    std::array<double, 3> angularVelocityRadPerSec{0.0, 0.0, 0.0};
};

struct ChronoFrame3D {
    std::uint32_t stepIndex{0};
    double timeSeconds{0.0};
    std::vector<ChronoBodyState3D> bodies{};
};

struct ChronoTrajectory3D {
    std::vector<std::string> bodyNames{};
    std::vector<ChronoFrame3D> frames{};
    bool fromDiskCache{false};
    std::string cacheFilePath{};

    [[nodiscard]] bool empty() const noexcept { return frames.empty(); }
    [[nodiscard]] std::size_t frameCount() const noexcept { return frames.size(); }
    [[nodiscard]] const ChronoFrame3D& frame(std::size_t index) const;
    [[nodiscard]] const ChronoFrame3D& finalFrame() const;
    [[nodiscard]] const ChronoBodyState3D* findBody(std::size_t frameIndex, std::string_view name) const noexcept;
};

class ChronoScene3D {
public:
    ChronoScene3D();

    [[nodiscard]] static ChronoScene3D crankSliderMechanism(double crankRadiusMeters = 0.25,
                                                            double rodLengthMeters = 0.70,
                                                            double crankOmegaRadPerSec = 6.283185307179586);
    [[nodiscard]] static ChronoScene3D gearTrainMechanism(double gearRatio = 2.0,
                                                          double inputOmegaRadPerSec = 5.0);
    [[nodiscard]] static ChronoScene3D fourBarLinkage(double crankRadiusMeters = 0.25,
                                                      double couplerLengthMeters = 0.65,
                                                      double rockerLengthMeters = 0.45,
                                                      double groundSpanMeters = 0.75,
                                                      double crankOmegaRadPerSec = 4.0);
    [[nodiscard]] static ChronoScene3D universalJointDriveshaft(double inputOmegaRadPerSec = 8.0);

    [[nodiscard]] ChronoScene3D withGravity(this ChronoScene3D self, std::array<double, 3> gravityMps2);
    [[nodiscard]] ChronoScene3D withTimeStep(this ChronoScene3D self, double timeStepSeconds);
    [[nodiscard]] ChronoScene3D withSmoothContact(this ChronoScene3D self, bool enabled);
    [[nodiscard]] ChronoScene3D withCache(this ChronoScene3D self, PhysicsCachePolicy policy);

    [[nodiscard]] ChronoScene3D addBody(this ChronoScene3D self, std::string name, ChronoBody3DDesc desc);
    [[nodiscard]] ChronoScene3D addRevoluteJoint(this ChronoScene3D self,
                                                 std::string bodyAName,
                                                 std::string bodyBName,
                                                 std::array<double, 3> anchorMeters,
                                                 std::array<double, 3> axis = {0.0, 0.0, 1.0});
    [[nodiscard]] ChronoScene3D addSphericalJoint(this ChronoScene3D self,
                                                  std::string bodyAName,
                                                  std::string bodyBName,
                                                  std::array<double, 3> anchorMeters);
    [[nodiscard]] ChronoScene3D addPrismaticJoint(this ChronoScene3D self,
                                                  std::string bodyAName,
                                                  std::string bodyBName,
                                                  std::array<double, 3> anchorMeters,
                                                  std::array<double, 3> axis = {0.0, 1.0, 0.0});
    [[nodiscard]] ChronoScene3D addSpringDamper(this ChronoScene3D self,
                                                std::string bodyAName,
                                                std::string bodyBName,
                                                std::array<double, 3> anchorAMeters,
                                                std::array<double, 3> anchorBMeters,
                                                double stiffnessNpm,
                                                double dampingNsPm,
                                                double restLengthMeters = -1.0);
    [[nodiscard]] ChronoScene3D addUniversalJoint(this ChronoScene3D self,
                                                  std::string bodyAName,
                                                  std::string bodyBName,
                                                  std::array<double, 3> anchorMeters,
                                                  std::array<double, 3> axis = {1.0, 0.0, 0.0});
    [[nodiscard]] ChronoScene3D addCylindricalJoint(this ChronoScene3D self,
                                                    std::string bodyAName,
                                                    std::string bodyBName,
                                                    std::array<double, 3> anchorMeters,
                                                    std::array<double, 3> axis = {0.0, 1.0, 0.0});
    [[nodiscard]] ChronoScene3D addPlanarJoint(this ChronoScene3D self,
                                               std::string bodyAName,
                                               std::string bodyBName,
                                               std::array<double, 3> anchorMeters,
                                               std::array<double, 3> normalAxis = {0.0, 0.0, 1.0});
    [[nodiscard]] ChronoScene3D addFixedLock(this ChronoScene3D self,
                                             std::string bodyAName,
                                             std::string bodyBName,
                                             std::array<double, 3> anchorMeters);
    [[nodiscard]] ChronoScene3D addDistanceRod(this ChronoScene3D self,
                                               std::string bodyAName,
                                               std::string bodyBName,
                                               std::array<double, 3> anchorAMeters,
                                               std::array<double, 3> anchorBMeters);
    [[nodiscard]] ChronoScene3D addGearTransmission(this ChronoScene3D self,
                                                    std::string bodyAName,
                                                    std::string bodyBName,
                                                    std::array<double, 3> anchorAMeters,
                                                    std::array<double, 3> anchorBMeters,
                                                    double gearRatio = 2.0,
                                                    std::array<double, 3> axisA = {0.0, 0.0, 1.0},
                                                    std::array<double, 3> axisB = {0.0, 0.0, 1.0});
    [[nodiscard]] ChronoScene3D addScrewJoint(this ChronoScene3D self,
                                              std::string bodyAName,
                                              std::string bodyBName,
                                              std::array<double, 3> anchorMeters,
                                              double pitchMetersPerRad = 0.02,
                                              std::array<double, 3> axis = {0.0, 1.0, 0.0});
    [[nodiscard]] ChronoScene3D addRotaryMotorSpeed(this ChronoScene3D self,
                                                    std::string bodyAName,
                                                    std::string bodyBName,
                                                    std::array<double, 3> anchorMeters,
                                                    double angularSpeedRadPerSec,
                                                    std::array<double, 3> axis = {0.0, 0.0, 1.0});
    [[nodiscard]] ChronoScene3D addRotaryMotorAngle(this ChronoScene3D self,
                                                    std::string bodyAName,
                                                    std::string bodyBName,
                                                    std::array<double, 3> anchorMeters,
                                                    double targetAngleOrAmpRad,
                                                    double sineFrequencyHz = 0.0,
                                                    std::array<double, 3> axis = {0.0, 0.0, 1.0});
    [[nodiscard]] ChronoScene3D addLinearMotorSpeed(this ChronoScene3D self,
                                                    std::string bodyAName,
                                                    std::string bodyBName,
                                                    std::array<double, 3> anchorMeters,
                                                    double speedMps,
                                                    std::array<double, 3> axis = {1.0, 0.0, 0.0});
    [[nodiscard]] ChronoScene3D addRotationalSpringDamper(this ChronoScene3D self,
                                                          std::string bodyAName,
                                                          std::string bodyBName,
                                                          std::array<double, 3> anchorMeters,
                                                          double stiffnessNmPerRad,
                                                          double dampingNmsPerRad,
                                                          double restAngleRad = 0.0,
                                                          std::array<double, 3> axis = {0.0, 0.0, 1.0});

    [[nodiscard]] std::uint32_t bodyCount() const noexcept;
    [[nodiscard]] std::string contentHashHex(std::uint32_t iterations) const;
    [[nodiscard]] ChronoTrajectory3D simulate(std::uint32_t iterations) const;

private:
    struct Data;
    std::shared_ptr<const Data> data_{};
    Data& ensureUnique();
};

// ============================================================================
// OpenLB 2D Lattice-Boltzmann CFD (FBIP + RTLD_LOCAL Plugin + Zstd Cache)
// ============================================================================

enum class LbmBoundaryMode : std::uint8_t {
    Periodic = 0,
    WindTunnel = 1,
    LidDrivenCavity = 2,
    ClosedBox = 3
};

enum class LbmTurbulenceModel : std::uint8_t {
    Laminar = 0,
    SmagorinskyLES = 1
};

[[nodiscard]] bool openLbBackendAvailable() noexcept;

class LatticeBoltzmann2D {
public:
    LatticeBoltzmann2D();

    [[nodiscard]] static LatticeBoltzmann2D karmanVortexStreet(std::uint32_t nx = 140U,
                                                               std::uint32_t ny = 56U,
                                                               double dxMeters = 0.01,
                                                               double inletVelocityMps = 1.2,
                                                               double reynoldsNumber = 120.0);
    [[nodiscard]] static LatticeBoltzmann2D thermalPlume(std::uint32_t nx = 96U,
                                                         std::uint32_t ny = 128U,
                                                         double dxMeters = 0.01,
                                                         double heatTempK = 900.0,
                                                         double ambientTempK = 300.0);
    [[nodiscard]] static LatticeBoltzmann2D blastWave2D(std::uint32_t nx = 128U,
                                                        std::uint32_t ny = 128U,
                                                        double dxMeters = 0.01,
                                                        double radialSpeedMps = 8.0,
                                                        double peakTempK = 2200.0);

    [[nodiscard]] LatticeBoltzmann2D withGrid(this LatticeBoltzmann2D self,
                                              std::uint32_t nx,
                                              std::uint32_t ny,
                                              double dxMeters);
    [[nodiscard]] LatticeBoltzmann2D withTimeStep(this LatticeBoltzmann2D self, double dtSeconds);
    [[nodiscard]] LatticeBoltzmann2D withViscosity(this LatticeBoltzmann2D self, double kinematicViscosityM2ps);
    [[nodiscard]] LatticeBoltzmann2D withPeriodicity(this LatticeBoltzmann2D self, bool periodicX, bool periodicY);
    [[nodiscard]] LatticeBoltzmann2D withBoundaryMode(this LatticeBoltzmann2D self, LbmBoundaryMode mode);
    [[nodiscard]] LatticeBoltzmann2D withInletVelocity(this LatticeBoltzmann2D self, double inletVelocityMps);
    [[nodiscard]] LatticeBoltzmann2D withTurbulence(this LatticeBoltzmann2D self,
                                                    LbmTurbulenceModel model,
                                                    double smagorinskyConstant = 0.14);
    [[nodiscard]] LatticeBoltzmann2D withThermalBuoyancy(this LatticeBoltzmann2D self,
                                                         double ambientTempK = 300.0,
                                                         double thermalDiffusivityM2ps = 0.0015,
                                                         double thermalExpansionPerK = 3.3e-3,
                                                         double gravityMps2 = 9.81);
    // Prescribed temperature during advection and diffusion. For free cooling,
    // set temperatureK in withInitialField instead. Overlaps use the last source.
    [[nodiscard]] LatticeBoltzmann2D addHeatSource(this LatticeBoltzmann2D self,
                                                   double centerXMeters,
                                                   double centerYMeters,
                                                   double radiusMeters,
                                                   double temperatureK);
    [[nodiscard]] LatticeBoltzmann2D addBlastImpulse(this LatticeBoltzmann2D self,
                                                     std::uint32_t stepIndex,
                                                     double centerXMeters,
                                                     double centerYMeters,
                                                     double radiusMeters,
                                                     double radialSpeedMps,
                                                     double peakTemperatureK = 2000.0,
                                                     double densityJump = 0.15);
    [[nodiscard]] LatticeBoltzmann2D addCylinderObstacle(this LatticeBoltzmann2D self,
                                                         double centerXMeters,
                                                         double centerYMeters,
                                                         double radiusMeters);
    [[nodiscard]] LatticeBoltzmann2D addBoxObstacle(this LatticeBoltzmann2D self,
                                                    double minXMeters,
                                                    double minYMeters,
                                                    double maxXMeters,
                                                    double maxYMeters);
    [[nodiscard]] LatticeBoltzmann2D withInitialVelocity(this LatticeBoltzmann2D self,
                                                         std::vector<double> uxMps,
                                                         std::vector<double> uyMps = {});
    // Imports velocity, gauge pressure, temperature and solids. Temperature enables thermal transport.
    [[nodiscard]] LatticeBoltzmann2D withInitialField(this LatticeBoltzmann2D self, const VelocityField2D& field);
    [[nodiscard]] LatticeBoltzmann2D withCache(this LatticeBoltzmann2D self, PhysicsCachePolicy policy);

    [[nodiscard]] std::string contentHashHex(std::uint32_t iterations) const;
    [[nodiscard]] VelocityField2D simulate(std::uint32_t iterations) const;

private:
    struct Data;
    std::shared_ptr<const Data> data_{};
    Data& ensureUnique();
};

// ============================================================================
// OpenFOAM 2D FVM CFD (FBIP + Isolated Subprocess + Zstd Cache)
// ============================================================================

enum class FoamBoundaryMode : std::uint8_t {
    PeriodicShear = 0,
    LidDrivenCavity = 1,
    ClosedBox = 2
};

enum class FoamSolverKind : std::uint8_t {
    IcoFoam = 0,             // Laminar incompressible FVM (icoFoam)
    PimpleFoam = 1,          // Transient turbulent incompressible FVM (pimpleFoam)
    BuoyantBoussinesq = 2,   // Thermal buoyancy convection (buoyantBoussinesqPimpleFoam)
    SonicBlast = 3           // Compressible supersonic shockwave/blast (rhoCentralFoam)
};

// Non-laminar models require PimpleFoam. k-epsilon seeds use 5% intensity
// and a mixing length of 7% of the smaller in-plane domain extent.
enum class FoamTurbulenceModel : std::uint8_t {
    Laminar = 0,
    KEpsilon = 1,
    SmagorinskyLES = 2
};

[[nodiscard]] bool openFoamBackendAvailable() noexcept;

class OpenFoamScene2D {
public:
    OpenFoamScene2D();

    [[nodiscard]] static OpenFoamScene2D thermalConvectionCavity(std::uint32_t nx = 24U,
                                                                 std::uint32_t ny = 24U,
                                                                 double dxMeters = 0.01,
                                                                 double hotWallTempK = 350.0,
                                                                 double coldWallTempK = 290.0);
    [[nodiscard]] static OpenFoamScene2D compressibleBlastWave(std::uint32_t nx = 32U,
                                                               std::uint32_t ny = 32U,
                                                               double dxMeters = 0.02,
                                                               double peakPressurePa = 3.5e5,
                                                               double peakTempK = 1200.0);

    [[nodiscard]] OpenFoamScene2D withGrid(this OpenFoamScene2D self,
                                           std::uint32_t nx,
                                           std::uint32_t ny,
                                           double dxMeters);
    [[nodiscard]] OpenFoamScene2D withTimeStep(this OpenFoamScene2D self, double dtSeconds);
    [[nodiscard]] OpenFoamScene2D withViscosity(this OpenFoamScene2D self, double kinematicViscosityM2ps);
    [[nodiscard]] OpenFoamScene2D withBoundaryMode(this OpenFoamScene2D self, FoamBoundaryMode mode);
    [[nodiscard]] OpenFoamScene2D withSolver(this OpenFoamScene2D self, FoamSolverKind solver);
    [[nodiscard]] OpenFoamScene2D withTurbulence(this OpenFoamScene2D self, FoamTurbulenceModel model);
    [[nodiscard]] OpenFoamScene2D withLidVelocity(this OpenFoamScene2D self, double lidVelocityMps);
    [[nodiscard]] OpenFoamScene2D withThermalWalls(this OpenFoamScene2D self,
                                                   double hotTempK,
                                                   double coldTempK,
                                                   double ambientTempK = 300.0);
    [[nodiscard]] OpenFoamScene2D withBlastRegion(this OpenFoamScene2D self,
                                                  double centerXMeters,
                                                  double centerYMeters,
                                                  double radiusMeters,
                                                  double peakPressurePa,
                                                  double peakTempK);
    [[nodiscard]] OpenFoamScene2D withInitialVelocity(this OpenFoamScene2D self,
                                                      std::vector<double> uxMps,
                                                      std::vector<double> uyMps = {});
    // Rectangular fluid domain only. Isothermal solvers preserve uniform temperature only.
    [[nodiscard]] OpenFoamScene2D withInitialField(this OpenFoamScene2D self, const VelocityField2D& field);
    [[nodiscard]] OpenFoamScene2D withCache(this OpenFoamScene2D self, PhysicsCachePolicy policy);

    [[nodiscard]] std::string contentHashHex(std::uint32_t iterations) const;
    [[nodiscard]] VelocityField2D simulate(std::uint32_t iterations) const;

private:
    struct Data;
    std::shared_ptr<const Data> data_{};
    Data& ensureUnique();
};

// ============================================================================
// Storm 3D Free-Surface Liquid WCSPH (Water / Oil / Honey / Lava / Thermal / Turbulence / Blast)
// Pure C++23 O(N) Spatial-Hash SPH + Thermal Conduction + Zstd Cross-Process Cache
// ============================================================================

enum class LiquidMaterialPreset : std::uint8_t {
    Water = 0,
    Oil = 1,
    Honey = 2,
    Mercury = 3,
    Lava = 4,
    LiquidNitrogen = 5
};

struct LiquidFrame3D {
    std::uint32_t stepIndex{0};
    double timeSeconds{0.0};
    std::vector<double> positionsXyz{};     // 3 * N (meters)
    std::vector<double> velocitiesXyz{};    // 3 * N (m/s)
    std::vector<double> densitiesKgPerM3{}; // N (kg/m^3)
    std::vector<double> temperaturesK{};    // N (Kelvin)
    std::vector<double> vorticityMag{};     // N (1/s)
    // Full 3D OpenFOAM interFoam VOF volume fraction grid (nx * ny * nz, x fastest, then y, then z)
    std::uint32_t gridNx{0};
    std::uint32_t gridNy{0};
    std::uint32_t gridNz{0};
    std::array<double, 3> domainMinMeters{0.0, 0.0, 0.0};
    std::array<double, 3> domainMaxMeters{0.0, 0.0, 0.0};
    std::vector<float> alphaWaterGrid{};

    [[nodiscard]] std::size_t particleCount() const noexcept { return positionsXyz.size() / 3U; }
    [[nodiscard]] double peakSpeedMps() const noexcept;
    [[nodiscard]] double minTemperatureK() const noexcept;
    [[nodiscard]] double maxTemperatureK() const noexcept;
};

struct LiquidTrajectory3D {
    std::vector<LiquidFrame3D> frames{};
    bool fromDiskCache{false};
    std::string cacheFilePath{};

    [[nodiscard]] bool empty() const noexcept { return frames.empty(); }
    [[nodiscard]] std::size_t frameCount() const noexcept { return frames.size(); }
    [[nodiscard]] const LiquidFrame3D& frame(std::size_t index) const;
    [[nodiscard]] const LiquidFrame3D& finalFrame() const;
};

enum class LiquidBoundaryFace : std::uint8_t {
    MinX = 0,
    MaxX = 1,
    MinY = 2,
    MaxY = 3,
    MinZ = 4,
    MaxZ = 5
};

struct LiquidVelocityBoundary {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<LiquidVelocityBoundary> designatedInitOnly{};
    LiquidBoundaryFace face{LiquidBoundaryFace::MinY};
    std::array<double, 3> velocityMps{0.0, 0.0, 0.0}; // Constant velocity or peak amplitude when frequencyHz > 0
    double frequencyHz{0.0};                          // 0 = constant; >0 = sinusoidal v(t) = velocityMps * sin(2*pi*f*t)
    double spanMinU{0.0};                             // Normalized patch span [0, 1] along primary tangential axis
    double spanMaxU{1.0};
    double alphaWater{1.0};                           // VOF phase fraction on boundary (1 = liquid, 0 = air)
};

class LiquidScene3D {
public:
    LiquidScene3D();

    [[nodiscard]] static LiquidScene3D damBreak(double spacingMeters = 0.055,
                                                LiquidMaterialPreset preset = LiquidMaterialPreset::Water);
    [[nodiscard]] static LiquidScene3D thermalMixingTank(double spacingMeters = 0.055,
                                                         double hotTempK = 365.0,
                                                         double coldTempK = 280.0);
    [[nodiscard]] static LiquidScene3D liquidBlastSplash(double spacingMeters = 0.055,
                                                         double blastSpeedMps = 8.5,
                                                         double heatDeltaK = 650.0);

    [[nodiscard]] LiquidScene3D withDomainBounds(this LiquidScene3D self,
                                                 std::array<double, 3> minMeters,
                                                 std::array<double, 3> maxMeters);
    [[nodiscard]] LiquidScene3D withGravity(this LiquidScene3D self, std::array<double, 3> gravityMps2);
    // Rounded cell counts must fit X [8,96], Y [8,72], Z [4,48].
    [[nodiscard]] LiquidScene3D withParticleSpacing(this LiquidScene3D self, double spacingMeters);
    [[nodiscard]] LiquidScene3D withTimeStep(this LiquidScene3D self, double dtSeconds);
    [[nodiscard]] LiquidScene3D withMaterialPreset(this LiquidScene3D self, LiquidMaterialPreset preset);
    [[nodiscard]] LiquidScene3D withDensityViscosity(this LiquidScene3D self,
                                                     double restDensityKgPerM3,
                                                     double viscosity,
                                                     double surfaceTension = 0.05);
    // Approximate water at 293 K. Diffusivity [m²/s] = conductivity / (rho * Cp).
    // Set both coefficients explicitly for other fluids or accelerated thermal effects.
    [[nodiscard]] LiquidScene3D withThermal(this LiquidScene3D self,
                                            double ambientTempK = 293.15,
                                            double thermalDiffusivity = 0.6 / (1000.0 * 4184.0),
                                            double buoyancyPerK = 2.1e-4);
    // Positive strength enables Smagorinsky LES. Seed each velocity component
    // once with amplitude strengthMps2 * dt and spatial frequency in cycles/m.
    [[nodiscard]] LiquidScene3D withTurbulence(this LiquidScene3D self,
                                               double strengthMps2,
                                               double frequencyPerMeter = 2.5);
    [[nodiscard]] LiquidScene3D addLiquidBox(this LiquidScene3D self,
                                             std::array<double, 3> minMeters,
                                             std::array<double, 3> maxMeters,
                                             double initialTempK = 293.15,
                                             std::array<double, 3> initialVelocityMps = {0.0, 0.0, 0.0});
    [[nodiscard]] LiquidScene3D addLiquidSphere(this LiquidScene3D self,
                                                std::array<double, 3> centerMeters,
                                                double radiusMeters,
                                                double initialTempK = 293.15,
                                                std::array<double, 3> initialVelocityMps = {0.0, 0.0, 0.0});
    [[nodiscard]] LiquidScene3D addBoxObstacle(this LiquidScene3D self,
                                               std::array<double, 3> minMeters,
                                               std::array<double, 3> maxMeters);
    [[nodiscard]] LiquidScene3D addSphereObstacle(this LiquidScene3D self,
                                                  std::array<double, 3> centerMeters,
                                                  double radiusMeters);
    [[nodiscard]] LiquidScene3D withVelocityBoundary(this LiquidScene3D self,
                                                     LiquidVelocityBoundary boundary);
    // Inject after sampling stepIndex and before integrating the next step.
    [[nodiscard]] LiquidScene3D addBlastImpulse(this LiquidScene3D self,
                                                std::uint32_t stepIndex,
                                                std::array<double, 3> originMeters,
                                                double radiusMeters,
                                                double peakSpeedMps,
                                                double heatDeltaK = 500.0);
    [[nodiscard]] LiquidScene3D withCache(this LiquidScene3D self, PhysicsCachePolicy policy);

    [[nodiscard]] std::string contentHashHex(std::uint32_t iterations,
                                             std::uint32_t sampleEveryNSteps = 1U) const;
    [[nodiscard]] LiquidTrajectory3D simulate(std::uint32_t iterations,
                                              std::uint32_t sampleEveryNSteps = 1U) const;

private:
    struct Data;
    std::shared_ptr<const Data> data_{};
    Data& ensureUnique();
};

// ============================================================================
// Storm Humanoid Character Physics: Skeleton Ragdoll + Native Skinning + Cosserat Rod Hair + IPC Contact
// 100% powered by Jolt Physics (Skeleton/Ragdoll/SkinVertices/Cosserat Rods) + IPC Toolkit (Barrier + Friction + CCD)
// ============================================================================

struct BoneDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<BoneDesc> designatedInitOnly{};
    std::string name{};
    std::int32_t parentIndex{-1};
    std::array<double, 3> positionMeters{0.0, 0.0, 0.0};
    std::array<double, 4> rotationQuat{0.0, 0.0, 0.0, 1.0}; // x, y, z, w
    double halfHeightMeters{0.12};
    double radiusMeters{0.05};
    double massKg{3.0};
    double twistMinDeg{-35.0};
    double twistMaxDeg{35.0};
    double swingHalfConeDeg{45.0};
};

struct SkinVertexWeight {
    std::array<std::uint32_t, 4> boneIndices{0U, 0U, 0U, 0U};
    std::array<float, 4> weights{1.0f, 0.0f, 0.0f, 0.0f};
    float maxDistanceMeters{0.0f}; // 0.0 = hard skinned to skeleton, >0 = soft flesh jiggle
};

struct SkinnedMeshDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SkinnedMeshDesc> designatedInitOnly{};
    std::vector<double> bindPositionsXyz{};
    std::vector<std::uint32_t> triangleIndices{};
    std::vector<SkinVertexWeight> vertexWeights{};
    double compliance{2e-4};
    double bendCompliance{2e-3};
    double backStopDistanceMeters{0.015};
};

struct HairStrandDesc {
    std::uint32_t rootBoneIndex{0U};
    std::vector<double> positionsXyz{}; // 3 * numPoints
};

struct HairSystemDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<HairSystemDesc> designatedInitOnly{};
    std::vector<HairStrandDesc> strands{};
    double stretchCompliance{1e-5};
    double bendTwistCompliance{3e-3};
    double linearDamping{0.35};
    bool enableLRA{true};
};

struct CharacterFrame3D {
    std::uint32_t stepIndex{0U};
    double timeSeconds{0.0};
    std::vector<double> bonePositionsXyz{};
    std::vector<double> boneRotationsQuat{};
    std::vector<double> skinnedPositionsXyz{};
    std::vector<std::uint32_t> skinnedTriIndices{};
    std::vector<double> hairPositionsXyz{};
    std::vector<std::uint32_t> hairEdgeIndices{};
    bool ipcCollisionFree{true};
    double minHairBodyDistanceMeters{1.0};

    [[nodiscard]] std::size_t boneCount() const noexcept { return bonePositionsXyz.size() / 3U; }
    [[nodiscard]] std::size_t skinnedVertexCount() const noexcept { return skinnedPositionsXyz.size() / 3U; }
    [[nodiscard]] std::size_t hairVertexCount() const noexcept { return hairPositionsXyz.size() / 3U; }
};

struct CharacterTrajectory3D {
    std::vector<std::string> boneNames{};
    std::vector<std::int32_t> boneParents{};
    std::vector<CharacterFrame3D> frames{};
    bool fromDiskCache{false};
    std::string cacheFilePath{};

    [[nodiscard]] bool empty() const noexcept { return frames.empty(); }
    [[nodiscard]] std::size_t frameCount() const noexcept { return frames.size(); }
    [[nodiscard]] const CharacterFrame3D& frame(std::size_t index) const;
    [[nodiscard]] const CharacterFrame3D& finalFrame() const;
};

class CharacterScene3D {
public:
    CharacterScene3D();

    [[nodiscard]] static CharacterScene3D humanoidWithHair(std::uint32_t hairStrandCount = 24U,
                                                           std::uint32_t pointsPerStrand = 7U);

    [[nodiscard]] CharacterScene3D withGravity(this CharacterScene3D self, std::array<double, 3> gravityMps2);
    [[nodiscard]] CharacterScene3D withTimeStep(this CharacterScene3D self, double dtSeconds);
    [[nodiscard]] CharacterScene3D withWind(this CharacterScene3D self, std::array<double, 3> windVelocityMps);
    [[nodiscard]] CharacterScene3D withFloor(this CharacterScene3D self, bool enabled, double yMeters = 0.0);
    [[nodiscard]] CharacterScene3D withPinRootBone(this CharacterScene3D self, bool pinned);
    [[nodiscard]] CharacterScene3D withActiveRagdollMotors(this CharacterScene3D self,
                                                           bool enabled,
                                                           double frequencyHz = 6.0,
                                                           double damping = 0.85);
    [[nodiscard]] CharacterScene3D withIpcContact(this CharacterScene3D self,
                                                  bool enabled,
                                                  double activationDistanceMeters = 0.008,
                                                  double minimumGapMeters = 0.0015,
                                                  double frictionCoeff = 0.25);
    [[nodiscard]] CharacterScene3D addBone(this CharacterScene3D self, BoneDesc desc);
    [[nodiscard]] CharacterScene3D withSkinnedMesh(this CharacterScene3D self, SkinnedMeshDesc desc);
    [[nodiscard]] CharacterScene3D withHair(this CharacterScene3D self, HairSystemDesc desc);
    [[nodiscard]] CharacterScene3D withTargetPoseAt(this CharacterScene3D self,
                                                    std::uint32_t stepIndex,
                                                    std::uint32_t boneIndex,
                                                    std::array<double, 4> targetQuat);
    [[nodiscard]] CharacterScene3D withCache(this CharacterScene3D self, PhysicsCachePolicy policy);

    [[nodiscard]] std::uint32_t boneCount() const noexcept;
    [[nodiscard]] std::string contentHashHex(std::uint32_t iterations,
                                             std::uint32_t sampleEveryNSteps = 1U) const;
    [[nodiscard]] CharacterTrajectory3D simulate(std::uint32_t iterations,
                                                 std::uint32_t sampleEveryNSteps = 1U) const;

private:
    struct Data;
    std::shared_ptr<const Data> data_{};
    Data& ensureUnique();
};

// ============================================================================
// Storm 3D Wheeled Vehicle Dynamics (100% Jolt Physics Native VehicleConstraint)
// Suspension, Engine Torque Curve, Auto Transmission, 4WD/RWD Differentials, Anti-Roll Bars
// ============================================================================

struct VehicleWheelState3D {
    std::array<double, 3> positionMeters{0.0, 0.0, 0.0};
    std::array<double, 4> rotationQuat{0.0, 0.0, 0.0, 1.0};
    double steerAngleRad{0.0};
    double suspensionLengthMeters{0.0};
    bool hasContact{false};
};

struct VehicleFrame3D {
    std::uint32_t stepIndex{0U};
    double timeSeconds{0.0};
    std::array<double, 3> chassisPositionMeters{0.0, 0.0, 0.0};
    std::array<double, 4> chassisRotationQuat{0.0, 0.0, 0.0, 1.0};
    std::array<double, 3> chassisVelocityMps{0.0, 0.0, 0.0};
    double engineRpm{0.0};
    std::int32_t currentGear{1};
    std::vector<VehicleWheelState3D> wheels{};

    [[nodiscard]] double speedMps() const noexcept;
};

struct VehicleTrajectory3D {
    std::vector<VehicleFrame3D> frames{};
    bool fromDiskCache{false};
    std::string cacheFilePath{};

    [[nodiscard]] bool empty() const noexcept { return frames.empty(); }
    [[nodiscard]] std::size_t frameCount() const noexcept { return frames.size(); }
    [[nodiscard]] const VehicleFrame3D& frame(std::size_t index) const;
    [[nodiscard]] const VehicleFrame3D& finalFrame() const;
};

class VehicleScene3D {
public:
    VehicleScene3D();

    [[nodiscard]] static VehicleScene3D sportsCar(std::array<double, 3> startPositionMeters = {0.0, 0.85, 0.0});
    [[nodiscard]] static VehicleScene3D offroadSuv(std::array<double, 3> startPositionMeters = {0.0, 1.05, 0.0});

    [[nodiscard]] VehicleScene3D withGravity(this VehicleScene3D self, std::array<double, 3> gravityMps2);
    [[nodiscard]] VehicleScene3D withTimeStep(this VehicleScene3D self, double dtSeconds);
    [[nodiscard]] VehicleScene3D withChassis(this VehicleScene3D self,
                                             std::array<double, 3> halfExtentsMeters,
                                             double massKg);
    [[nodiscard]] VehicleScene3D withPowertrain(this VehicleScene3D self,
                                                double maxTorqueNm,
                                                double maxRpm,
                                                bool fourWheelDrive = true);
    [[nodiscard]] VehicleScene3D withSuspension(this VehicleScene3D self,
                                                double wheelRadiusMeters,
                                                double minLengthMeters,
                                                double maxLengthMeters,
                                                double frequencyHz = 1.8,
                                                double damping = 0.55);
    [[nodiscard]] VehicleScene3D withControlAt(this VehicleScene3D self,
                                               std::uint32_t stepIndex,
                                               double forward,
                                               double right = 0.0,
                                               double brake = 0.0,
                                               double handBrake = 0.0);
    [[nodiscard]] VehicleScene3D withCache(this VehicleScene3D self, PhysicsCachePolicy policy);

    [[nodiscard]] std::string contentHashHex(std::uint32_t iterations,
                                             std::uint32_t sampleEveryNSteps = 1U) const;
    [[nodiscard]] VehicleTrajectory3D simulate(std::uint32_t iterations,
                                               std::uint32_t sampleEveryNSteps = 1U) const;

private:
    struct Data;
    std::shared_ptr<const Data> data_{};
    Data& ensureUnique();
};


// ============================================================================
// Storm Industrial Finite Element Analysis (CalculiX 2.23 + CGAL TetMesh)
// Supports Linear/Nonlinear Static, J2 Elastoplasticity, Hyperelastic Rubber,
// Modal Eigenfrequencies, Buckling, and Cross-Process Zstd Caching.
// ============================================================================

[[nodiscard]] bool calculixBackendAvailable() noexcept;

struct TetMesh3D {
    std::vector<double> nodePositionsXyz{};       // 3 * nodeCount (meters)
    std::vector<std::uint32_t> tetIndices{};      // 4 * tetCount (0-based, positive volume C3D4)
    std::vector<std::uint32_t> surfaceTriIndices{}; // 3 * surfaceTriCount (0-based, outward-facing)

    [[nodiscard]] bool empty() const noexcept { return nodePositionsXyz.empty() || tetIndices.empty(); }
    [[nodiscard]] std::size_t nodeCount() const noexcept { return nodePositionsXyz.size() / 3U; }
    [[nodiscard]] std::size_t tetCount() const noexcept { return tetIndices.size() / 4U; }
    [[nodiscard]] std::size_t surfaceTriCount() const noexcept { return surfaceTriIndices.size() / 3U; }

    // Structured C3D4 tetrahedral box grid (each hexahedral cell split into 5 positive-volume tets).
    [[nodiscard]] static TetMesh3D boxGrid(std::uint32_t nx,
                                           std::uint32_t ny,
                                           std::uint32_t nz,
                                           std::array<double, 3> minMeters,
                                           std::array<double, 3> maxMeters);
};

enum class FeaMaterialKind : std::uint8_t {
    LinearElastic = 0,
    ElastoplasticJ2 = 1,
    HyperelasticNeoHookean = 2,
    HyperelasticMooneyRivlin = 3,
    HyperelasticArrudaBoyce = 4,
    OrthotropicComposite = 5,
    ViscoplasticCreep = 6
};

enum class FeaMaterialPreset : std::uint8_t {
    SteelA36 = 0,
    Aluminum6061 = 1,
    TitaniumTi6Al4V = 2,
    ConcreteC30 = 3,
    AbsPlastic = 4,
    SiliconeRubber = 5,
    CarbonFiberComposite = 6
};

struct FeaMaterialDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<FeaMaterialDesc> designatedInitOnly{};
    FeaMaterialKind kind{FeaMaterialKind::LinearElastic};
    double youngsModulusPa{200.0e9};       // Steel default: 200 GPa
    double poissonsRatio{0.30};
    double densityKgPerM3{7850.0};
    double yieldStressPa{250.0e6};         // 250 MPa (used for J2 plasticity & safety factor)
    double hardeningModulusPa{2.0e9};      // d(yield stress)/d(equivalent plastic strain)
    double mooneyC10Pa{0.5e6};             // Hyperelastic C10 / Arruda-Boyce mu (Pa)
    double mooneyC01Pa{0.1e6};             // Hyperelastic C01 (Pa)
    double mooneyD1PerPa{1.0e-7};          // Compressibility D1 (1/Pa)
    double arrudaLambdaM{7.0};             // Arruda-Boyce locking stretch lambda_m
    double thermalExpansionPerK{12.0e-6};  // Coefficient of thermal expansion (1/K)
    double thermalConductivityWmK{50.0};   // Thermal conductivity k (W/(m*K))
    double specificHeatJPerKgK{460.0};     // Specific heat c_p (J/(kg*K))
    // Orthotropic composite constants (*ELASTIC, TYPE=ORTHOTROPIC / ENGINEERING CONSTANTS)
    std::array<double, 3> orthoYoungsPa{140.0e9, 10.0e9, 10.0e9};
    std::array<double, 3> orthoPoissons{0.30, 0.30, 0.42}; // nu12, nu13, nu23
    std::array<double, 3> orthoShearPa{5.0e9, 5.0e9, 3.5e9}; // G12, G13, G23
    // Norton power-law creep (*CREEP, LAW=NORTON): eps_dot = A * sigma^n * t^m
    double creepA{1.0e-28};
    double creepN{3.0};
    double creepM{0.0};
};

[[nodiscard]] FeaMaterialDesc makeFeaMaterial(FeaMaterialPreset preset);

enum class FeaAnalysisKind : std::uint8_t {
    StaticLinear = 0,
    StaticNonlinear = 1,
    ModalFrequencies = 2,
    Buckling = 3,
    ThermalMechanical = 4,
    HeatTransfer = 5,
    DynamicTransient = 6,
    SteadyStateDynamics = 7
};

enum class FeaElementKind : std::uint8_t {
    TetC3D4 = 0,
    TetC3D10 = 1,
    HexC3D8 = 2,
    HexC3D20R = 3,
    ShellS8R = 4,
    BeamB32 = 5,
    HexC3D20 = 6 // full integration for quadratic hex buckling
};

struct FeaDynamicFrame3D {
    double timeSeconds{0.0};
    std::vector<double> displacementsMeters{}; // 3 * nodeCount
    std::vector<double> vonMisesPa{};          // 1 * nodeCount
    std::vector<double> temperaturesK{};       // optional 1 * nodeCount
};

struct FeaResult3D {
    // Near-incompressible solids (K/G >= 100) use quadratic elements.
    FeaElementKind solvedElementKind{FeaElementKind::TetC3D10};
    // Final CCX face-to-face contact maxima over all reported integration points.
    double maxContactPressurePa{};
    double maxContactShearPa{};
    double maxContactShearRatio{}; // max ||shear|| / pressure at the same compressed contact point
    double maxContactOverclosureMeters{};
    double maxContactTangentialDisplacementMeters{};
    std::vector<double> restPositionsXyz{};        // 3 * nodeCount
    std::vector<double> displacementsMeters{};     // 3 * nodeCount (ux, uy, uz)
    std::vector<double> vonMisesPa{};              // 1 * nodeCount
    std::vector<double> stressTensorPa{};          // 6 * nodeCount (Sxx, Syy, Szz, Sxy, Syz, Sxz)
    std::vector<double> temperaturesK{};           // 1 * nodeCount (populated for HeatTransfer / ThermalMechanical)
    std::vector<double> plasticStrainPeeq{};       // 1 * nodeCount (populated for ElastoplasticJ2 / Creep)
    std::vector<std::uint32_t> surfaceTriIndices{};
    std::vector<std::uint32_t> tetIndices{};
    std::vector<double> eigenFrequenciesHz{};      // populated for ModalFrequencies / SteadyStateDynamics
    std::vector<double> bucklingLoadFactors{};     // populated for Buckling
    std::vector<FeaDynamicFrame3D> dynamicFrames{}; // populated for DynamicTransient
    double maxDisplacementMeters{0.0};
    double maxVonMisesPa{0.0};
    double minTemperatureK{0.0};
    double maxTemperatureK{0.0};
    double maxPlasticStrain{0.0};
    double minSafetyFactor{0.0};
    bool fromDiskCache{false};
    std::string cacheFilePath{};

    [[nodiscard]] bool empty() const noexcept { return restPositionsXyz.empty(); }
    [[nodiscard]] std::size_t nodeCount() const noexcept { return restPositionsXyz.size() / 3U; }
    [[nodiscard]] std::vector<double> deformedPositionsXyz(double deformationScale = 1.0) const;
};

class FeaScene3D {
public:
    FeaScene3D();

    // --- Geometry & Industrial Element Types (C3D4/C3D10, C3D8/C3D20R, S8R Shell, B32 Beam, Multi-Part Assembly) ---
    [[nodiscard]] FeaScene3D withTetMesh(this FeaScene3D self, TetMesh3D mesh);
    [[nodiscard]] FeaScene3D withBoxMesh(this FeaScene3D self,
                                         std::uint32_t nx,
                                         std::uint32_t ny,
                                         std::uint32_t nz,
                                         std::array<double, 3> minMeters,
                                         std::array<double, 3> maxMeters);
    [[nodiscard]] FeaScene3D withHexBoxMesh(this FeaScene3D self,
                                            std::uint32_t nx,
                                            std::uint32_t ny,
                                            std::uint32_t nz,
                                            std::array<double, 3> minMeters,
                                            std::array<double, 3> maxMeters,
                                            bool quadraticC3D20R = true);
    [[nodiscard]] FeaScene3D withShellGridMesh(this FeaScene3D self,
                                               std::uint32_t nx,
                                               std::uint32_t ny,
                                               std::array<double, 2> minXyMeters,
                                               std::array<double, 2> maxXyMeters,
                                               double zMeters,
                                               double thicknessMeters);
    [[nodiscard]] FeaScene3D withBeamChain(this FeaScene3D self,
                                           std::vector<std::array<double, 3>> pointsXyzMeters,
                                           double sectionWidthMeters,
                                           double sectionHeightMeters);
    [[nodiscard]] FeaScene3D addPart(this FeaScene3D self,
                                     std::string partName,
                                     TetMesh3D mesh,
                                     FeaMaterialDesc material);

    // --- Material & Analysis Configuration ---
    [[nodiscard]] FeaScene3D withMaterial(this FeaScene3D self, FeaMaterialDesc material);
    [[nodiscard]] FeaScene3D withMaterialPreset(this FeaScene3D self, FeaMaterialPreset preset);
    [[nodiscard]] FeaScene3D withAnalysis(this FeaScene3D self, FeaAnalysisKind kind);
    [[nodiscard]] FeaScene3D withQuadraticElements(this FeaScene3D self, bool enabled);
    [[nodiscard]] FeaScene3D withModalCount(this FeaScene3D self, std::uint32_t numModes);
    // Also controls the maximum increment and duration of Norton creep (*VISCO).
    [[nodiscard]] FeaScene3D withDynamicTime(this FeaScene3D self, double timeStepSeconds, double totalTimeSeconds);
    [[nodiscard]] FeaScene3D withRayleighDamping(this FeaScene3D self, double alpha, double beta);
    [[nodiscard]] FeaScene3D withHarmonicSweep(this FeaScene3D self,
                                               double minFreqHz,
                                               double maxFreqHz,
                                               std::uint32_t numPoints = 10U);

    // --- Structural Boundary Conditions, MPC & Rigid Body Constraints ---
    [[nodiscard]] FeaScene3D withGravity(this FeaScene3D self, std::array<double, 3> gravityMps2);
    [[nodiscard]] FeaScene3D withCentrifugalLoad(this FeaScene3D self,
                                                 std::array<double, 3> axisPointMeters,
                                                 std::array<double, 3> axisDirection,
                                                 double omegaRadPerSec);
    [[nodiscard]] FeaScene3D withFixedBox(this FeaScene3D self,
                                          std::array<double, 3> minMeters,
                                          std::array<double, 3> maxMeters);
    [[nodiscard]] FeaScene3D withSymmetryPlane(this FeaScene3D self,
                                               std::uint8_t normalAxis012,
                                               double coordinateMeters,
                                               double toleranceMeters = 1e-4);
    [[nodiscard]] FeaScene3D withForceBox(this FeaScene3D self,
                                          std::array<double, 3> minMeters,
                                          std::array<double, 3> maxMeters,
                                          std::array<double, 3> totalForceN);
    [[nodiscard]] FeaScene3D withPressureBox(this FeaScene3D self,
                                             std::array<double, 3> minMeters,
                                             std::array<double, 3> maxMeters,
                                             std::array<double, 3> outwardNormalHint,
                                             double pressurePa);
    [[nodiscard]] FeaScene3D withDisplacementBox(this FeaScene3D self,
                                                 std::array<double, 3> minMeters,
                                                 std::array<double, 3> maxMeters,
                                                 std::array<double, 3> displacementMeters);
    [[nodiscard]] FeaScene3D withRigidBodyBox(this FeaScene3D self,
                                              std::array<double, 3> minMeters,
                                              std::array<double, 3> maxMeters,
                                              std::array<double, 3> refNodeMeters,
                                              std::array<double, 3> appliedForceN = {0.0, 0.0, 0.0},
                                              std::array<double, 3> appliedMomentNm = {0.0, 0.0, 0.0});
    [[nodiscard]] FeaScene3D withMpcEquation(this FeaScene3D self,
                                             std::array<double, 3> boxAMin,
                                             std::array<double, 3> boxAMax,
                                             std::uint8_t dofA123,
                                             double coeffA,
                                             std::array<double, 3> boxBMin,
                                             std::array<double, 3> boxBMax,
                                             std::uint8_t dofB123,
                                             double coeffB);

    // --- Thermal & Coupled Thermo-Mechanical Loads ---
    [[nodiscard]] FeaScene3D withTemperatureDelta(this FeaScene3D self, double deltaTKelvin);
    [[nodiscard]] FeaScene3D withInitialTemperature(this FeaScene3D self, double tempKelvin);
    [[nodiscard]] FeaScene3D withTemperatureBox(this FeaScene3D self,
                                                std::array<double, 3> minMeters,
                                                std::array<double, 3> maxMeters,
                                                double tempKelvin);
    [[nodiscard]] FeaScene3D withConvectionFilmBox(this FeaScene3D self,
                                                   std::array<double, 3> minMeters,
                                                   std::array<double, 3> maxMeters,
                                                   double filmCoeffWm2K,
                                                   double sinkTempKelvin);
    [[nodiscard]] FeaScene3D withRadiationBox(this FeaScene3D self,
                                              std::array<double, 3> minMeters,
                                              std::array<double, 3> maxMeters,
                                              double emissivity,
                                              double sinkTempKelvin);

    // --- Multi-Body Nonlinear Contact, Tie & Bolt Pre-Tension ---
    [[nodiscard]] FeaScene3D withTieContact(this FeaScene3D self,
                                            std::string slavePartName,
                                            std::string masterPartName,
                                            double positionToleranceMeters = 0.02);
    [[nodiscard]] FeaScene3D withSurfaceContact(this FeaScene3D self,
                                                std::string slavePartName,
                                                std::string masterPartName,
                                                double frictionCoeff = 0.25,
                                                double penaltyStiffnessPaPerM = 1.0e10,
                                                double stickSlopePaPerM = 1.0e8);
    [[nodiscard]] FeaScene3D withPretensionBox(this FeaScene3D self,
                                               std::array<double, 3> minMeters,
                                               std::array<double, 3> maxMeters,
                                               std::array<double, 3> axisDir,
                                               double pretensionForceN);

    // --- One-Way Fluid-Structure Coupling (OpenFOAM / OpenLB 2D Velocity/Pressure -> CalculiX Surface Load) ---
    [[nodiscard]] FeaScene3D withFluidLoadFromOpenFoam(this FeaScene3D self,
                                                       const VelocityField2D& fluidField,
                                                       std::array<double, 3> targetBoxMin,
                                                       std::array<double, 3> targetBoxMax,
                                                       double fluidDensityKgPerM3 = 1.225,
                                                       double pressureScale = 1.0);

    [[nodiscard]] FeaScene3D withCache(this FeaScene3D self, PhysicsCachePolicy policy);

    [[nodiscard]] std::string contentHashHex() const;
    [[nodiscard]] FeaResult3D solve() const;

private:
    struct Data;
    std::shared_ptr<const Data> data_{};
    Data& ensureUnique();
};

} // namespace stucanvas::storm
