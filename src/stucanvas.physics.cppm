module;

#include <array>
#include <cstdint>
#include <span>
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
    Cylinder = 3
};

struct Shape3DDesc {
    Shape3DKind kind{Shape3DKind::Box};
    std::array<double, 3> halfExtents{0.5, 0.5, 0.5}; // Box
    double radius{0.5};                              // Sphere, Capsule, Cylinder
    double halfHeight{0.5};                          // Capsule, Cylinder
};

struct RigidBody3DDesc {
    BodyMotionType motionType{BodyMotionType::Dynamic};
    Shape3DDesc shape{};
    std::array<double, 3> position{0.0, 0.0, 0.0};
    std::array<double, 4> rotationQuat{0.0, 0.0, 0.0, 1.0}; // x, y, z, w
    std::array<double, 3> linearVelocity{0.0, 0.0, 0.0};
    std::array<double, 3> angularVelocity{0.0, 0.0, 0.0};
    double mass{1.0};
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

struct PhysicsWorld3DConfig {
    std::array<double, 3> gravity{0.0, -9.81, 0.0};
    double fixedTimeStep{1.0 / 60.0};
    std::uint32_t collisionSteps{1};
    std::uint32_t maxBodies{16384};
    std::uint32_t workerThreads{0}; // 0 = auto
};

class PhysicsWorld3D {
public:
    explicit PhysicsWorld3D(const PhysicsWorld3DConfig& config = {});
    ~PhysicsWorld3D();

    PhysicsWorld3D(const PhysicsWorld3D&) = delete;
    PhysicsWorld3D& operator=(const PhysicsWorld3D&) = delete;
    PhysicsWorld3D(PhysicsWorld3D&&) noexcept;
    PhysicsWorld3D& operator=(PhysicsWorld3D&&) noexcept;

    [[nodiscard]] std::uint32_t addBody(const RigidBody3DDesc& desc);
    void setVelocity(std::uint32_t bodyId,
                     std::array<double, 3> linear,
                     std::array<double, 3> angular = {0.0, 0.0, 0.0});
    void applyImpulse(std::uint32_t bodyId, std::array<double, 3> impulse);
    void setKinematicTarget(std::uint32_t bodyId,
                            std::array<double, 3> position,
                            std::array<double, 4> rotationQuat = {0.0, 0.0, 0.0, 1.0});

    // Advance physics by `iterations` steps (dt <= 0 uses config.fixedTimeStep)
    // and return the contiguous array of all body states.
    [[nodiscard]] std::span<const BodyState3D> step(std::uint32_t iterations = 1, double dt = -1.0);

    // Run `iterations` steps and return per-iteration state arrays [iteration][bodyIdx].
    [[nodiscard]] std::vector<std::vector<BodyState3D>> simulateTrajectory(std::uint32_t iterations,
                                                                           double dt = -1.0);

    [[nodiscard]] std::span<const BodyState3D> states() const noexcept;
    [[nodiscard]] std::uint32_t bodyCount() const noexcept;
    [[nodiscard]] std::uint64_t stepCount() const noexcept;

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
    Shape2DKind kind{Shape2DKind::Box};
    double halfWidth{0.5};                     // Box
    double halfHeight{0.5};                    // Box
    double radius{0.5};                        // Circle, Capsule
    std::array<double, 2> pointA{-0.5, 0.0};   // Capsule, Segment
    std::array<double, 2> pointB{0.5, 0.0};    // Capsule, Segment
};

struct RigidBody2DDesc {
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
    std::array<double, 2> gravity{0.0, -9.81};
    double fixedTimeStep{1.0 / 60.0};
    std::uint32_t subStepCount{4};
};

class PhysicsWorld2D {
public:
    explicit PhysicsWorld2D(const PhysicsWorld2DConfig& config = {});
    ~PhysicsWorld2D();

    PhysicsWorld2D(const PhysicsWorld2D&) = delete;
    PhysicsWorld2D& operator=(const PhysicsWorld2D&) = delete;
    PhysicsWorld2D(PhysicsWorld2D&&) noexcept;
    PhysicsWorld2D& operator=(PhysicsWorld2D&&) noexcept;

    [[nodiscard]] std::uint32_t addBody(const RigidBody2DDesc& desc);
    void setVelocity(std::uint32_t bodyId,
                     std::array<double, 2> linear,
                     double angular = 0.0);
    void applyImpulse(std::uint32_t bodyId, std::array<double, 2> impulse);
    void setTransform(std::uint32_t bodyId,
                      std::array<double, 2> position,
                      double angleRad = 0.0);

    // Advance physics by `iterations` steps (dt <= 0 uses config.fixedTimeStep)
    // and return the contiguous array of all body states.
    [[nodiscard]] std::span<const BodyState2D> step(std::uint32_t iterations = 1, double dt = -1.0);

    // Run `iterations` steps and return per-iteration state arrays [iteration][bodyIdx].
    [[nodiscard]] std::vector<std::vector<BodyState2D>> simulateTrajectory(std::uint32_t iterations,
                                                                           double dt = -1.0);

    [[nodiscard]] std::span<const BodyState2D> states() const noexcept;
    [[nodiscard]] std::uint32_t bodyCount() const noexcept;
    [[nodiscard]] std::uint64_t stepCount() const noexcept;

private:
    struct Impl;
    Impl* impl_{nullptr};
};

} // namespace stucanvas::physics
