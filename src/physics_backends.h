#pragma once

#include <cstdint>

namespace stucanvas::physics::detail {

struct ScBody3DDesc {
    std::uint8_t motionType{1}; // 0=Static, 1=Dynamic, 2=Kinematic
    std::uint8_t shapeKind{0};  // 0=Box, 1=Sphere, 2=Capsule, 3=Cylinder
    double halfExtents[3]{0.5, 0.5, 0.5};
    double radius{0.5};
    double halfHeight{0.5};
    double position[3]{0.0, 0.0, 0.0};
    double rotationQuat[4]{0.0, 0.0, 0.0, 1.0};
    double linearVelocity[3]{0.0, 0.0, 0.0};
    double angularVelocity[3]{0.0, 0.0, 0.0};
    double mass{1.0};
    double friction{0.5};
    double restitution{0.2};
    double linearDamping{0.05};
    double angularDamping{0.05};
    double gravityFactor{1.0};
};

struct ScBodyState3D {
    std::uint32_t id{0};
    double position[3]{0.0, 0.0, 0.0};
    double rotationQuat[4]{0.0, 0.0, 0.0, 1.0};
    double matrixCols[16]{
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0};
    double linearVelocity[3]{0.0, 0.0, 0.0};
    double angularVelocity[3]{0.0, 0.0, 0.0};
    bool sleeping{false};
};

struct ScWorld3DConfig {
    double gravity[3]{0.0, -9.81, 0.0};
    double fixedTimeStep{1.0 / 60.0};
    std::uint32_t collisionSteps{1};
    std::uint32_t maxBodies{16384};
    std::uint32_t workerThreads{0};
};

struct ScBody2DDesc {
    std::uint8_t motionType{1};
    std::uint8_t shapeKind{0}; // 0=Box, 1=Circle, 2=Capsule, 3=Segment
    double halfWidth{0.5};
    double halfHeight{0.5};
    double radius{0.5};
    double pointA[2]{-0.5, 0.0};
    double pointB[2]{0.5, 0.0};
    double position[2]{0.0, 0.0};
    double angleRad{0.0};
    double linearVelocity[2]{0.0, 0.0};
    double angularVelocity{0.0};
    double density{1.0};
    double friction{0.5};
    double restitution{0.2};
    double linearDamping{0.02};
    double angularDamping{0.02};
    double gravityScale{1.0};
};

struct ScBodyState2D {
    std::uint32_t id{0};
    double position[2]{0.0, 0.0};
    double angleRad{0.0};
    double cosAngle{1.0};
    double sinAngle{0.0};
    double linearVelocity[2]{0.0, 0.0};
    double angularVelocity{0.0};
    bool awake{true};
};

struct ScWorld2DConfig {
    double gravity[2]{0.0, -9.81};
    double fixedTimeStep{1.0 / 60.0};
    std::uint32_t subStepCount{4};
};

class JoltWorldBackend {
public:
    explicit JoltWorldBackend(const ScWorld3DConfig& cfg);
    ~JoltWorldBackend();

    std::uint32_t addBody(const ScBody3DDesc& desc);
    void setVelocity(std::uint32_t bodyId, const double* linear, const double* angular);
    void applyImpulse(std::uint32_t bodyId, const double* impulse);
    void setKinematicTarget(std::uint32_t bodyId, const double* pos, const double* quat);
    void step(std::uint32_t iterations, double dt);

    const ScBodyState3D* statesData() const noexcept;
    std::uint32_t bodyCount() const noexcept;
    std::uint64_t stepCount() const noexcept;

private:
    struct Impl;
    Impl* impl_{nullptr};
};

class Box2dWorldBackend {
public:
    explicit Box2dWorldBackend(const ScWorld2DConfig& cfg);
    ~Box2dWorldBackend();

    std::uint32_t addBody(const ScBody2DDesc& desc);
    void setVelocity(std::uint32_t bodyId, const double* linear, double angular);
    void applyImpulse(std::uint32_t bodyId, const double* impulse);
    void setTransform(std::uint32_t bodyId, const double* pos, double angleRad);
    void step(std::uint32_t iterations, double dt);

    const ScBodyState2D* statesData() const noexcept;
    std::uint32_t bodyCount() const noexcept;
    std::uint64_t stepCount() const noexcept;

private:
    struct Impl;
    Impl* impl_{nullptr};
};

} // namespace stucanvas::physics::detail
