#pragma once

#include <cstddef>
#include <cstdint>

namespace stucanvas::physics::detail {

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
    double pressure{0.0};
    double friction{0.3};
    double restitution{0.1};
    double linearDamping{0.1};
    double gravityFactor{1.0};
    double vertexRadius{0.01};
    std::uint32_t numIterations{5};
    bool facesDoubleSided{false};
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
    explicit JoltWorldBackend(const ScWorld3DConfig& cfg);
    ~JoltWorldBackend();

    std::uint32_t addBody(const ScBody3DDesc& desc);
    std::uint32_t addSoftBody(const ScSoftBody3DDesc& desc);
    void setVelocity(std::uint32_t bodyId, const double* linear, const double* angular);
    void applyImpulse(std::uint32_t bodyId, const double* impulse);
    void setKinematicTarget(std::uint32_t bodyId, const double* pos, const double* quat);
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
    std::uint32_t activeBlockCount() const noexcept;
    bool usingGpuBackend() const noexcept;

private:
    struct Impl;
    Impl* impl_{nullptr};
};

} // namespace stucanvas::physics::detail
