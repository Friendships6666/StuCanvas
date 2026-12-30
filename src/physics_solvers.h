#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <array>

namespace stucanvas::storm::detail {

// Shared by all three Jolt adapters. Jolt registration is process-wide.
void ensureJoltInitialized();

struct ScBody3DDesc {
    std::uint8_t motionType{1}; // 0=Static, 1=Dynamic, 2=Kinematic
    std::uint8_t shapeKind{0};  // 0=Box, 1=Sphere, 2=Capsule, 3=Cylinder, 4=ConvexHull, 5=TriangleMesh
    double halfExtents[3]{0.5, 0.5, 0.5};
    double radius{0.5};
    double halfHeight{0.5};
    const double* meshPositions{nullptr};
    std::size_t meshVertexCount{0};
    const std::uint32_t* meshIndices{nullptr};
    std::size_t meshTriangleCount{0};
    double convexRadius{0.02};
    double meshScale[3]{1.0, 1.0, 1.0};
    double position[3]{0.0, 0.0, 0.0};
    double rotationQuat[4]{0.0, 0.0, 0.0, 1.0};
    double linearVelocity[3]{0.0, 0.0, 0.0};
    double angularVelocity[3]{0.0, 0.0, 0.0};
    double massKg{1.0};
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

struct ScSoftBody3DDesc {
    const double* meshPositions{nullptr};
    std::size_t meshVertexCount{0};
    const std::uint32_t* meshIndices{nullptr};
    std::size_t meshTriangleCount{0};
    const double* vertexInvMasses{nullptr};
    std::size_t vertexInvMassCount{0};
    double position[3]{0.0, 0.0, 0.0};
    double rotationQuat[4]{0.0, 0.0, 0.0, 1.0};
    double compliance{1e-4};
    double bendCompliance{1e-3};
    double shearCompliance{1e-4};
    double pressure{0.0};
    double friction{0.3};
    double restitution{0.1};
    double linearDamping{0.1};
    double gravityFactor{1.0};
    double vertexRadius{0.01};
    std::uint32_t numIterations{5};
    bool facesDoubleSided{false};
    double surfaceDensity{0.14}, airDensity{1.225}, normalDrag{1.2}, tangentialDrag{0.025};
};

struct ScSoftBodyState3D {
    std::uint32_t id{0};
    double position[3]{0.0, 0.0, 0.0};
    const double* vertexPositions{nullptr};
    std::size_t vertexCount{0};
    const std::uint32_t* indices{nullptr};
    std::size_t triangleCount{0};
    bool sleeping{false};
};

struct ScWorld3DConfig {
    double gravityMps2[3]{0.0, -9.81, 0.0};
    double fixedTimeStepSeconds{1.0 / 60.0};
    std::uint32_t collisionSteps{1};
    std::uint32_t maxBodies{16384};
    std::uint32_t workerThreads{0};
    bool ipc{false};
    double activationDistance{}, minimumGap{}, stiffness{};
    std::uint32_t contactIterations{};
};

struct ScJoint3DDesc {
    std::uint8_t kind{0}; // 0=Fixed, 1=Point, 2=Hinge, 3=Slider, 4=Distance,
                          // 5=Cone, 6=SwingTwist, 7=Pulley, 8=Gear, 9=RackAndPinion
    std::uint32_t bodyA{0}; // 0 = world static anchor
    std::uint32_t bodyB{0};
    double anchorA[3]{0.0, 0.0, 0.0}; // world-space anchor
    double anchorB[3]{0.0, 0.0, 0.0}; // world-space anchor (for Distance/Pulley)
    double axis[3]{0.0, 1.0, 0.0};    // Hinge / Slider / Cone / Gear A world axis
    double axisB[3]{0.0, 1.0, 0.0};   // Gear B / Rack-and-Pinion slider axis
    double fixedPointA[3]{0.0, 0.0, 0.0}; // Pulley fixed point A
    double fixedPointB[3]{0.0, 0.0, 0.0}; // Pulley fixed point B
    double ratio{1.0};                // Pulley / Gear / RackAndPinion ratio
    double swingHalfConeRad{0.7853981633974483}; // Cone / SwingTwist half-cone angle
    bool enableLimits{false};
    double limitMin{0.0};
    double limitMax{0.0};
    double springFrequencyHz{0.0}; // Distance / limit spring
    double springDampingRatio{0.5};
    bool enableMotor{false};
    double motorTargetVelocity{0.0};
    double motorMaxForceOrTorque{100.0};
    std::uint32_t velocityIterations{}, positionIterations{};
};

struct ScForceField3DDesc {
    std::uint8_t kind{0}; // 0=Wind, 1=Vortex, 2=Radial, 3=Turbulence, 4=Drag, 5=Airflow
    double origin[3]{0.0, 0.0, 0.0};
    double direction[3]{1.0, 0.0, 0.0}; // Wind direction or Vortex axis
    double strength{1.0};
    double radiusMeters{0.0};           // 0 = infinite range
    double falloffPower{1.0};
    double turbulenceFrequency{1.5};
    double gustFrequencyHz{0.5};
    double gustAmplitude{0.0};
    bool affectRigidBodies{true};
    bool affectSoftBodies{true};
};

struct ScRaycastHit3D {
    bool hit{false};
    std::uint32_t bodyId{0};
    double fraction{1.0};
    double position[3]{0.0, 0.0, 0.0};
    double normal[3]{0.0, 1.0, 0.0};
};

struct ScJoint2DDesc {
    std::uint8_t kind{0}; // 0=Revolute, 1=Distance, 2=Prismatic, 3=Weld
    std::uint32_t bodyA{0};
    std::uint32_t bodyB{0};
    double anchorA[2]{0.0, 0.0}; // world-space anchor
    double anchorB[2]{0.0, 0.0}; // world-space anchor for Distance
    double axis[2]{1.0, 0.0};    // Prismatic world axis
    bool enableLimits{false};
    double limitMin{0.0};
    double limitMax{0.0};
    double springFrequencyHz{0.0};
    double springDampingRatio{0.5};
    bool enableMotor{false};
    double motorSpeed{0.0};
    double motorMaxForceOrTorque{50.0};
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
    double gravityMps2[2]{0.0, -9.81};
    double fixedTimeStepSeconds{1.0 / 60.0};
    std::uint32_t subStepCount{4};
};

class JoltWorldBackend {
public:
    static void validateWorkerCount(std::uint32_t count);
    explicit JoltWorldBackend(const ScWorld3DConfig& cfg);
    ~JoltWorldBackend();

    std::uint32_t addBody(const ScBody3DDesc& desc);
    std::uint32_t addSoftBody(const ScSoftBody3DDesc& desc);
    std::uint32_t addJoint(const ScJoint3DDesc& desc);
    std::uint32_t addForceField(const ScForceField3DDesc& desc);
    void setVelocity(std::uint32_t bodyId, const double* linear, const double* angular);
    void applyImpulse(std::uint32_t bodyId, const double* impulse);
    void applyForce(std::uint32_t bodyId, const double* forceN);
    void applyTorque(std::uint32_t bodyId, const double* torqueNm);
    void setKinematicTarget(std::uint32_t bodyId, const double* pos, const double* quat);
    ScRaycastHit3D raycast(const double* origin, const double* direction, double maxDistanceMeters) const;
    void step(std::uint32_t iterations, double dt);

    const ScBodyState3D* statesData() const noexcept;
    std::uint32_t bodyCount() const noexcept;
    const ScSoftBodyState3D* softBodyStatesData() const noexcept;
    std::uint32_t softBodyCount() const noexcept;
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
    std::uint32_t addJoint(const ScJoint2DDesc& desc);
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

// IPC Toolkit (exact CCD collision check isolated behind C++ ABI boundary)
bool scIpcIsStepCollisionFree(const double* verticesT0,
                              const double* verticesT1,
                              std::size_t vertexCount,
                              const std::uint32_t* triangleIndices,
                              std::size_t triangleCount,
                              double minDistance);

// NVIDIA Flow 2 (sparse-voxel gas/smoke/fire simulation isolated behind C++ ABI boundary)
struct ScFluidWorld3DConfig {
    double cellSizeMeters{0.05};
    std::uint32_t maxBlocks{1024};
    bool preferGpu{true};
    double gravityMps2[3]{0.0, -9.81, 0.0};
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

struct ScFluidSphereEmitterDesc {
    double position[3]{0.0, 0.0, 0.0};
    double radius{0.35};
    double velocity[3]{0.0, 1.5, 0.0};
    double temperature{0.8};
    double fuel{0.9};
    double smoke{0.6};
    double coupleRateVelocity{2.0};
    double coupleRateTemperature{4.0};
    double coupleRateFuel{4.0};
    double coupleRateSmoke{3.0};
    bool enabled{true};
};

struct ScFluidBoxEmitterDesc {
    double position[3]{0.0, 0.0, 0.0};
    double halfSize[3]{0.35, 0.35, 0.35};
    double velocity[3]{0.0, 1.0, 0.0};
    double temperature{0.0};
    double fuel{0.0};
    double smoke{0.8};
    double coupleRateVelocity{2.0};
    double coupleRateTemperature{2.0};
    double coupleRateFuel{2.0};
    double coupleRateSmoke{3.0};
    bool enabled{true};
};

struct ScFluidVoxelGrid {
    std::uint32_t width{0};
    std::uint32_t height{0};
    std::uint32_t depth{0};
    double boundsMin[3]{0.0, 0.0, 0.0};
    double boundsMax[3]{0.0, 0.0, 0.0};
    double cellSizeMeters{0.05};
    const float* smoke{nullptr};
    const float* temperature{nullptr};
    const float* burn{nullptr};
    const float* fuel{nullptr};
    std::size_t voxelCount{0};
    std::uint32_t activeBlockCount{0};
};

class NvFlowWorldBackend {
public:
    explicit NvFlowWorldBackend(const ScFluidWorld3DConfig& cfg);
    ~NvFlowWorldBackend();

    std::uint32_t addSphereEmitter(const ScFluidSphereEmitterDesc& desc);
    std::uint32_t addBoxEmitter(const ScFluidBoxEmitterDesc& desc);
    void updateSphereEmitter(std::uint32_t emitterId, const ScFluidSphereEmitterDesc& desc);
    void updateBoxEmitter(std::uint32_t emitterId, const ScFluidBoxEmitterDesc& desc);
    void step(double dt);
    ScFluidVoxelGrid readbackVoxelGrid(std::uint32_t maxDim) const;
    std::optional<std::array<double, 3>> sampleVelocityMps(std::array<double, 3> positionMeters) const;
    std::uint32_t activeBlockCount() const noexcept;
    bool usingGpuBackend() const noexcept;

private:
    struct Impl;
    Impl* impl_{nullptr};
};

} // namespace stucanvas::storm::detail
