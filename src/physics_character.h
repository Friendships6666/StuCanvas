#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace stucanvas::storm::detail {

struct ScBoneDesc {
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

struct ScSkinWeight {
    std::array<std::uint32_t, 4> boneIndices{0U, 0U, 0U, 0U};
    std::array<float, 4> weights{1.0f, 0.0f, 0.0f, 0.0f};
    float maxDistanceMeters{0.0f}; // 0.0 = hard skinned, >0 = soft flesh jiggle
};

struct ScHairStrand {
    std::uint32_t rootBoneIndex{0U};
    std::vector<double> positionsXyz{}; // 3 * numPoints
};

struct ScPoseTargetEvent {
    std::uint32_t stepIndex{0U};
    std::uint32_t boneIndex{0U};
    std::array<double, 4> targetQuat{0.0, 0.0, 0.0, 1.0};
};

struct ScCharacterSimConfig {
    std::array<double, 3> gravityMps2{0.0, -9.81, 0.0};
    std::array<double, 3> windVelocityMps{0.0, 0.0, 0.0};
    double timeStepSeconds{1.0 / 60.0};
    double floorYMeters{0.0};
    bool enableFloor{true};
    bool activeRagdollMotors{true};
    double motorFrequencyHz{6.0};
    double motorDamping{0.85};
    bool pinRootBone{false};

    // Skinned mesh (Jolt native SkinVertices + SoftBodySharedSettings::Skinned)
    std::vector<double> skinBindPositionsXyz{};
    std::vector<std::uint32_t> skinTriIndices{};
    std::vector<ScSkinWeight> skinWeights{};
    double skinCompliance{2e-4};
    double skinBendCompliance{2e-3};
    double skinBackStopDistance{0.015};

    // Hair system (Jolt native Cosserat Rods: RodStretchShear + RodBendTwist + LRA)
    std::vector<ScHairStrand> hairStrands{};
    double hairStretchCompliance{1e-5};
    double hairBendTwistCompliance{3e-3};
    double hairLinearDamping{0.35};
    bool hairEnableLRA{true};

    // IPC Toolkit Codimensional Contact (1D Hair Strands + 2D Skinned Body + Coulomb Friction)
    bool enableIpcContact{true};
    double ipcActivationDistance{0.008};
    double ipcMinimumGap{0.0015};
    double ipcStiffness{2.0e4};
    double ipcFrictionCoeff{0.25};
    std::uint32_t ipcMaxNewtonIterations{10U};

    std::vector<ScBoneDesc> bones{};
    std::vector<ScPoseTargetEvent> poseTargets{};
};

struct ScCharacterFrame {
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
};

std::vector<ScCharacterFrame> scSimulateCharacter3D(const ScCharacterSimConfig &cfg,
                                                    std::uint32_t iterations,
                                                    std::uint32_t sampleEveryNSteps);

} // namespace stucanvas::storm::detail
