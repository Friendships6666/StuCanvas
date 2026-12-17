module;

#include "designated_init_only.h"

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

export module stucanvas.physics;

export namespace stucanvas::physics {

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
    void setVelocity(std::uint32_t bodyId,
                     std::array<double, 3> linear,
                     std::array<double, 3> angular = {0.0, 0.0, 0.0});
    void applyImpulse(std::uint32_t bodyId, std::array<double, 3> impulse);
    void setKinematicTarget(std::uint32_t bodyId,
                            std::array<double, 3> position,
                            std::array<double, 4> rotationQuat = {0.0, 0.0, 0.0, 1.0});

    // Advance physics by `iterations` steps (dt <= 0 uses config.fixedTimeStepSeconds)
    // and return the contiguous array of all body states.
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

class PhysicsWorld2D {
public:
    explicit PhysicsWorld2D(const PhysicsWorld2DConfig& config = {});
    ~PhysicsWorld2D();

    PhysicsWorld2D(const PhysicsWorld2D&) = delete;
    PhysicsWorld2D& operator=(const PhysicsWorld2D&) = delete;
    PhysicsWorld2D(PhysicsWorld2D&&) noexcept;
    PhysicsWorld2D& operator=(PhysicsWorld2D&&) noexcept;

    std::uint32_t addBody(const RigidBody2DDesc& desc);
    void setVelocity(std::uint32_t bodyId,
                     std::array<double, 2> linear,
                     double angular = 0.0);
    void applyImpulse(std::uint32_t bodyId, std::array<double, 2> impulse);
    void setTransform(std::uint32_t bodyId,
                      std::array<double, 2> position,
                      double angleRad = 0.0);

    // Advance physics by `iterations` steps (dt <= 0 uses config.fixedTimeStepSeconds)
    // and return the contiguous array of all body states.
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
    bool preferGpu{true};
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

    void step(double dt = 1.0 / 60.0);
    [[nodiscard]] FluidVoxelGrid readbackVoxelGrid(std::uint32_t maxDim = 96) const;
    [[nodiscard]] std::uint32_t activeBlockCount() const noexcept;
    [[nodiscard]] bool usingGpuBackend() const noexcept;

private:
    struct Impl;
    Impl* impl_{nullptr};
};

} // namespace stucanvas::physics
