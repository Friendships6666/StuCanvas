#include "physics_character.h"
#include "physics_ipc.h"

#include <Jolt/Jolt.h>
#include "physics_solvers.h"
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Ragdoll/Ragdoll.h>
#include <Jolt/Physics/SoftBody/SoftBodyCreationSettings.h>
#include <Jolt/Physics/SoftBody/SoftBodyMotionProperties.h>
#include <Jolt/Physics/SoftBody/SoftBodySharedSettings.h>
#include <Jolt/Skeleton/Skeleton.h>
#include <Jolt/Skeleton/SkeletonPose.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

namespace stucanvas::storm::detail {

namespace {

constexpr float kDegToRad = 0.01745329251994329577f;

namespace CharLayers {
static constexpr JPH::ObjectLayer NON_MOVING = 0;
static constexpr JPH::ObjectLayer MOVING = 1;
static constexpr JPH::ObjectLayer NUM_LAYERS = 2;
} // namespace CharLayers

namespace CharBPLayers {
static constexpr JPH::BroadPhaseLayer NON_MOVING(0);
static constexpr JPH::BroadPhaseLayer MOVING(1);
static constexpr JPH::uint NUM_LAYERS(2);
} // namespace CharBPLayers

class CharBPLayerInterface final : public JPH::BroadPhaseLayerInterface {
public:
    CharBPLayerInterface() {
        map_[CharLayers::NON_MOVING] = CharBPLayers::NON_MOVING;
        map_[CharLayers::MOVING] = CharBPLayers::MOVING;
    }
    JPH::uint GetNumBroadPhaseLayers() const override { return CharBPLayers::NUM_LAYERS; }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer inLayer) const override { return map_[inLayer]; }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer inLayer) const override {
        return (static_cast<JPH::BroadPhaseLayer::Type>(inLayer) == 0) ? "NON_MOVING" : "MOVING";
    }
#endif
private:
    JPH::BroadPhaseLayer map_[CharLayers::NUM_LAYERS];
};

class CharObjVsBPFilter final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer inLayer1, JPH::BroadPhaseLayer inLayer2) const override {
        if (inLayer1 == CharLayers::NON_MOVING) return inLayer2 == CharBPLayers::MOVING;
        return true;
    }
};

class CharObjPairFilter final : public JPH::ObjectLayerPairFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer inObject1, JPH::ObjectLayer inObject2) const override {
        if (inObject1 == CharLayers::NON_MOVING) return inObject2 == CharLayers::MOVING;
        return true;
    }
};



[[nodiscard]] JPH::Vec3 toJphVec3(const std::array<double, 3>& v) noexcept {
    return JPH::Vec3(static_cast<float>(v[0]), static_cast<float>(v[1]), static_cast<float>(v[2]));
}

[[nodiscard]] JPH::Quat toJphQuat(const std::array<double, 4>& q) {
    const double length = std::hypot(std::hypot(q[0], q[1]), std::hypot(q[2], q[3]));
    if (!(length > 0) || !std::isfinite(length))
        throw std::invalid_argument("CharacterScene3D: invalid quaternion");
    return JPH::Quat(float(q[0] / length), float(q[1] / length), float(q[2] / length), float(q[3] / length));
}

} // namespace

std::vector<ScCharacterFrame> scSimulateCharacter3D(const ScCharacterSimConfig &cfg,
                                                    std::uint32_t iterations,
                                                    std::uint32_t sampleEveryNSteps) {
    if (cfg.bones.empty()) {
        throw std::invalid_argument("CharacterScene3D: at least one bone is required");
    }
    ensureJoltInitialized();

    const std::uint32_t stride = std::max(1U, sampleEveryNSteps);
    const std::size_t numBones = cfg.bones.size();
    const auto checkFloat = [](double v) {
        if (!std::isfinite(static_cast<float>(v)) || (v != 0 && static_cast<float>(v) == 0))
            throw std::invalid_argument("CharacterScene3D: parameter outside single-precision range");
    };
    const auto extraBodies = unsigned(cfg.enableFloor) + unsigned(!cfg.skinTriIndices.empty()) +
                             unsigned(!cfg.hairStrands.empty());
    if (numBones > 1024U - extraBodies)
        throw std::invalid_argument("CharacterScene3D: Jolt body capacity exceeded");
    for (double v : cfg.gravityMps2) checkFloat(v);
    for (double v : cfg.windVelocityMps) checkFloat(v);
    if (cfg.enableFloor) checkFloat(cfg.floorYMeters);
    for (double v : {cfg.motorFrequencyHz, cfg.motorDamping, cfg.skinCompliance, cfg.skinBendCompliance,
                     cfg.skinBackStopDistance, cfg.hairStretchCompliance, cfg.hairBendTwistCompliance,
                     cfg.hairLinearDamping}) {
        checkFloat(v);
        if (v < 0) throw std::invalid_argument("CharacterScene3D: negative motor, skin or hair parameter");
    }
    for (const auto& ev : cfg.poseTargets) {
        if (!cfg.activeRagdollMotors || ev.boneIndex == 0 || ev.boneIndex >= numBones)
            throw std::invalid_argument("CharacterScene3D: target requires a motorized child joint");
        (void)toJphQuat(ev.targetQuat);
    }
    if (!std::isfinite(cfg.timeStepSeconds) || cfg.timeStepSeconds <= 0.0 ||
        !std::isfinite(static_cast<float>(cfg.timeStepSeconds)) || static_cast<float>(cfg.timeStepSeconds) == 0)
        throw std::invalid_argument("CharacterScene3D: invalid time step");
    if (cfg.enableIpcContact && (!(cfg.ipcActivationDistance > 0) || !(cfg.ipcMinimumGap >= 0) ||
        !(cfg.ipcStiffness > 0) || !(cfg.ipcFrictionCoeff >= 0) || cfg.ipcMaxNewtonIterations == 0 ||
        !std::isfinite(cfg.ipcActivationDistance + cfg.ipcMinimumGap + cfg.ipcStiffness + cfg.ipcFrictionCoeff)))
        throw std::invalid_argument("CharacterScene3D: invalid IPC parameters");
    for (std::size_t i = 0; i < numBones; ++i) {
        const auto& b = cfg.bones[i];
        for (auto v : b.positionMeters) checkFloat(v);
        for (auto v : {b.massKg, b.halfHeightMeters, b.radiusMeters}) checkFloat(v);
        (void)toJphQuat(b.rotationQuat);
        if (i && !(b.twistMinDeg >= -180 && b.twistMinDeg <= b.twistMaxDeg && b.twistMaxDeg <= 180 &&
                   b.swingHalfConeDeg >= 0 && b.swingHalfConeDeg <= 180))
            throw std::invalid_argument("CharacterScene3D: invalid swing/twist limits");
        if (i == 0 ? b.parentIndex != -1 : (b.parentIndex < 0 || static_cast<std::size_t>(b.parentIndex) >= i))
            throw std::invalid_argument("CharacterScene3D: expected one root followed by children in parent-first order");
        if (!(b.massKg > 0 && b.halfHeightMeters > 0 && b.radiusMeters > 0) ||
            !std::isfinite(b.massKg + b.halfHeightMeters + b.radiusMeters))
            throw std::invalid_argument("CharacterScene3D: bone dimensions and mass must be positive and finite");
    }
    if (cfg.skinBindPositionsXyz.size() % 3 || cfg.skinTriIndices.size() % 3 ||
        (!cfg.skinTriIndices.empty() && cfg.skinBindPositionsXyz.size() < 9))
        throw std::invalid_argument("CharacterScene3D: incomplete skin geometry");
    // Validate ALL skin indices, skin bone weights, and hair root bone indices UPFRONT
    // before adding any Ragdoll/bodies into Jolt PhysicsSystem (prevents Jolt destructor asserts on throw).
    const std::size_t numSkinVertsPre = cfg.skinBindPositionsXyz.size() / 3U;
    if (cfg.skinTriIndices.empty() != cfg.skinBindPositionsXyz.empty() ||
        (!cfg.skinWeights.empty() && cfg.skinWeights.size() != numSkinVertsPre))
        throw std::invalid_argument("CharacterScene3D: incomplete skin geometry or vertex weights");
    for (double v : cfg.skinBindPositionsXyz) checkFloat(v);
    if (numSkinVertsPre >= 3U && !cfg.skinTriIndices.empty()) {
        for (std::size_t idx = 0; idx < cfg.skinTriIndices.size(); ++idx) {
            if (idx % 3 == 0) {
                const auto* tri = cfg.skinTriIndices.data() + idx;
                if (tri[0] == tri[1] || tri[1] == tri[2] || tri[2] == tri[0])
                    throw std::invalid_argument("CharacterScene3D: degenerate skin triangle");
            }
            if (cfg.skinTriIndices[idx] >= numSkinVertsPre) {
                throw std::out_of_range("CharacterScene3D: skin triangle vertex index out of range");
            }
        }
        for (std::size_t v = 0; v < std::min(numSkinVertsPre, cfg.skinWeights.size()); ++v) {
            const auto& sw = cfg.skinWeights[v];
            if (!(sw.maxDistanceMeters >= 0) || !std::isfinite(sw.maxDistanceMeters) ||
                std::abs(double(sw.weights[0]) + sw.weights[1] + sw.weights[2] + sw.weights[3] - 1) > 1e-5)
                throw std::invalid_argument("CharacterScene3D: require nonnegative skin distance and unit weight sum");
            for (std::size_t k = 0; k < 4U; ++k) {
                if (!std::isfinite(sw.weights[k]) || sw.weights[k] < 0)
                    throw std::invalid_argument("CharacterScene3D: invalid skin weight");
                if (sw.weights[k] > 0.0f && sw.boneIndices[k] >= numBones) {
                    throw std::out_of_range("CharacterScene3D: skin vertex weight references out-of-range boneIndex");
                }
            }
        }
    }
    for (const auto& strand : cfg.hairStrands) {
        const auto& xyz = strand.positionsXyz;
        if (xyz.size() < 6 || xyz.size() % 3)
            throw std::invalid_argument("CharacterScene3D: hair needs at least two complete points");
        for (double v : xyz) checkFloat(v);
        for (std::size_t k = 3; k < xyz.size(); k += 3) {
            const auto delta = [&](std::size_t i) { return float(xyz[i]) - float(xyz[i - 3]); };
            const float lengthSq = JPH::Vec3(delta(k), delta(k+1), delta(k+2)).LengthSq();
            if (!(lengthSq > 0) || !std::isfinite(lengthSq))
                throw std::invalid_argument("CharacterScene3D: degenerate hair segment");
        }
        if (strand.rootBoneIndex >= numBones) {
            throw std::out_of_range("CharacterScene3D: hair strand rootBoneIndex out of range");
        }
    }

    JPH::TempAllocatorImplWithMallocFallback tempAlloc(16U * 1024U * 1024U);
    const unsigned int hwThreads = std::max(1U, std::min(4U, std::thread::hardware_concurrency()));
    JPH::JobSystemThreadPool jobSystem(JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers,
                                       static_cast<int>(hwThreads > 1U ? hwThreads - 1U : 1U));

    CharBPLayerInterface bpLayer;
    CharObjVsBPFilter objVsBp;
    CharObjPairFilter objPair;

    JPH::PhysicsSystem physSys;
    physSys.Init(1024U, 0U, 1024U, 1024U, bpLayer, objVsBp, objPair);
    physSys.SetGravity(toJphVec3(cfg.gravityMps2));

    JPH::BodyInterface& bodyIface = physSys.GetBodyInterface();

    // Optional floor collider
    JPH::BodyID floorId;
    if (cfg.enableFloor) {
        JPH::BodyCreationSettings floorSettings(
            new JPH::BoxShape(JPH::Vec3(20.0f, 0.25f, 20.0f)),
            JPH::RVec3(0.0f, static_cast<float>(cfg.floorYMeters - 0.25), 0.0f),
            JPH::Quat::sIdentity(),
            JPH::EMotionType::Static,
            CharLayers::NON_MOVING);
        floorId = bodyIface.CreateAndAddBody(floorSettings, JPH::EActivation::DontActivate);
    }

    // 1. Build Jolt Native Skeleton & RagdollSettings
    JPH::Ref<JPH::Skeleton> skeleton = new JPH::Skeleton();
    for (const auto& b : cfg.bones) {
        skeleton->AddJoint(b.name.c_str(), b.parentIndex);
    }
    // AddJoint already stored the parent index. Name lookup aliases unnamed or repeated bones.

    JPH::Ref<JPH::RagdollSettings> ragSettings = new JPH::RagdollSettings();
    ragSettings->mSkeleton = skeleton;
    ragSettings->mParts.resize(numBones);

    std::vector<JPH::Mat44> bindWorldMatrices(numBones);
    for (std::size_t i = 0; i < numBones; ++i) {
        const auto& b = cfg.bones[i];
        const JPH::Vec3 pos = toJphVec3(b.positionMeters);
        const JPH::Quat rot = toJphQuat(b.rotationQuat);
        bindWorldMatrices[i] = JPH::Mat44::sRotationTranslation(rot, pos);

        auto& part = ragSettings->mParts[i];
        part.SetShape(new JPH::CapsuleShape(static_cast<float>(b.halfHeightMeters),
                                            static_cast<float>(b.radiusMeters)));
        part.mPosition = JPH::RVec3(pos);
        part.mRotation = rot;
        part.mMotionType = (i == 0U && cfg.pinRootBone) ? JPH::EMotionType::Kinematic : JPH::EMotionType::Dynamic;
        part.mObjectLayer = CharLayers::MOVING;
        part.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        part.mMassPropertiesOverride.mMass = static_cast<float>(b.massKg);
        part.mLinearDamping = 0.25f;
        part.mAngularDamping = 0.35f;

        if (b.parentIndex >= 0 && static_cast<std::size_t>(b.parentIndex) < numBones) {
            const auto& parentB = cfg.bones[static_cast<std::size_t>(b.parentIndex)];
            const JPH::Vec3 parentPos = toJphVec3(parentB.positionMeters);
            const JPH::Vec3 pivot = 0.5f * (parentPos + pos);
            JPH::Vec3 twistAxis = pos - parentPos;
            if (twistAxis.LengthSq() < 1e-6f) {
                twistAxis = JPH::Vec3::sAxisY();
            } else {
                twistAxis = twistAxis.Normalized();
            }
            JPH::Vec3 planeAxis = twistAxis.GetNormalizedPerpendicular();

            auto* constraint = new JPH::SwingTwistConstraintSettings();
            constraint->mDrawConstraintSize = 0.05f;
            constraint->mPosition1 = JPH::RVec3(pivot);
            constraint->mPosition2 = JPH::RVec3(pivot);
            constraint->mTwistAxis1 = twistAxis;
            constraint->mTwistAxis2 = twistAxis;
            constraint->mPlaneAxis1 = planeAxis;
            constraint->mPlaneAxis2 = planeAxis;
            constraint->mTwistMinAngle = static_cast<float>(b.twistMinDeg) * kDegToRad;
            constraint->mTwistMaxAngle = static_cast<float>(b.twistMaxDeg) * kDegToRad;
            constraint->mNormalHalfConeAngle = static_cast<float>(b.swingHalfConeDeg) * kDegToRad;
            constraint->mPlaneHalfConeAngle = static_cast<float>(b.swingHalfConeDeg) * kDegToRad;
            if (cfg.activeRagdollMotors) {
                constraint->mSwingMotorSettings = JPH::MotorSettings(
                    static_cast<float>(cfg.motorFrequencyHz),
                    static_cast<float>(cfg.motorDamping));
                constraint->mTwistMotorSettings = JPH::MotorSettings(
                    static_cast<float>(cfg.motorFrequencyHz),
                    static_cast<float>(cfg.motorDamping));
            }
            part.mToParent = constraint;
        }
    }

    // Exclude overlapping rest-pose capsules, including non-adjacent pairs such as chest/head.
    ragSettings->DisableParentChildCollisions(bindWorldMatrices.data());
    ragSettings->Stabilize();
    ragSettings->CalculateBodyIndexToConstraintIndex();
    ragSettings->CalculateConstraintIndexToBodyIdxPair();
    ragSettings->CalculateConstraintPriorities();

    std::unique_ptr<JPH::Ragdoll> ragdoll(ragSettings->CreateRagdoll(1U, 0U, &physSys));
    if (!ragdoll) {
        throw std::runtime_error("CharacterScene3D: Jolt Ragdoll creation failed");
    }
    ragdoll->AddToPhysicsSystem(JPH::EActivation::Activate);
    bool ragdollInSystem = true;
    JPH::BodyID skinBodyId;
    JPH::BodyID hairBodyId;
    bool skinAdded = false;
    bool hairAdded = false;
    struct CharCleanupGuard {
        JPH::Ragdoll* rag;
        bool& ragIn;
        JPH::BodyInterface& bi;
        JPH::BodyID& skinId;
        bool& skinIn;
        JPH::BodyID& hairId;
        bool& hairIn;
        JPH::BodyID floor;
        bool hasFloor;
        ~CharCleanupGuard() {
            if (ragIn && rag) {
                rag->RemoveFromPhysicsSystem();
                ragIn = false;
            }
            if (skinIn && !skinId.IsInvalid()) {
                bi.RemoveBody(skinId);
                bi.DestroyBody(skinId);
                skinIn = false;
            }
            if (hairIn && !hairId.IsInvalid()) {
                bi.RemoveBody(hairId);
                bi.DestroyBody(hairId);
                hairIn = false;
            }
            if (hasFloor && !floor.IsInvalid()) {
                bi.RemoveBody(floor);
                bi.DestroyBody(floor);
            }
        }
    } cleanupGuard{ragdoll.get(), ragdollInSystem, bodyIface, skinBodyId, skinAdded, hairBodyId, hairAdded, floorId, cfg.enableFloor};

    // Prepare target SkeletonPose (Jolt native)
    JPH::SkeletonPose targetPose;
    targetPose.SetSkeleton(skeleton);
    ragdoll->GetPose(targetPose);
    targetPose.CalculateJointStates();

    // 2. Build Jolt Native Skinned Soft-Tissue Mesh (SoftBodySharedSettings::Skinned + SkinVertices)
    const std::size_t numSkinVerts = cfg.skinBindPositionsXyz.size() / 3U;
    const bool hasSkin = (numSkinVerts >= 3U && !cfg.skinTriIndices.empty());
    if (hasSkin) {
        JPH::Ref<JPH::SoftBodySharedSettings> skinShared = new JPH::SoftBodySharedSettings();
        skinShared->mVertices.resize(numSkinVerts);
        for (std::size_t v = 0; v < numSkinVerts; ++v) {
            auto& jv = skinShared->mVertices[v];
            jv.mPosition = JPH::Float3(static_cast<float>(cfg.skinBindPositionsXyz[v * 3U + 0U]),
                                       static_cast<float>(cfg.skinBindPositionsXyz[v * 3U + 1U]),
                                       static_cast<float>(cfg.skinBindPositionsXyz[v * 3U + 2U]));
            jv.mInvMass = 1.0f;
        }
        const std::size_t triCount = cfg.skinTriIndices.size() / 3U;
        for (std::size_t t = 0; t < triCount; ++t) {
            skinShared->AddFace(JPH::SoftBodySharedSettings::Face(
                cfg.skinTriIndices[t * 3U + 0U],
                cfg.skinTriIndices[t * 3U + 1U],
                cfg.skinTriIndices[t * 3U + 2U]));
        }
        JPH::SoftBodySharedSettings::VertexAttributes va(
            static_cast<float>(cfg.skinCompliance),
            static_cast<float>(cfg.skinCompliance),
            static_cast<float>(cfg.skinBendCompliance));
        skinShared->CreateConstraints(&va, 1U, JPH::SoftBodySharedSettings::EBendType::Dihedral);

        // Bind inverse matrices for all bones (Jolt native InvBind)
        skinShared->mInvBindMatrices.reserve(numBones);
        for (std::size_t b = 0; b < numBones; ++b) {
            skinShared->mInvBindMatrices.emplace_back(static_cast<JPH::uint32>(b), bindWorldMatrices[b].Inversed());
        }

        // Bind per-vertex skin weights + backstop (Jolt native Skinned).
        // Jolt's SkinVertices loop breaks on the first zero weight, so compact all
        // positive weights to the front slots before calling NormalizeWeights().
        skinShared->mSkinnedConstraints.reserve(numSkinVerts);
        for (std::size_t v = 0; v < numSkinVerts; ++v) {
            const ScSkinWeight sw = (v < cfg.skinWeights.size()) ? cfg.skinWeights[v] : ScSkinWeight{};
            const float maxDist = sw.maxDistanceMeters;
            const float backStop = (maxDist > 1e-5f) ? static_cast<float>(cfg.skinBackStopDistance) : FLT_MAX;
            JPH::SoftBodySharedSettings::Skinned sc(static_cast<JPH::uint32>(v), maxDist, backStop, 40.0f);
            std::size_t outSlot = 0U;
            for (std::size_t k = 0; k < 4U; ++k) {
                if (sw.weights[k] > 0.0f) {
                    sc.mWeights[outSlot++] = JPH::SoftBodySharedSettings::SkinWeight(
                        static_cast<JPH::uint32>(sw.boneIndices[k]), sw.weights[k]);
                }
            }
            for (std::size_t k = outSlot; k < 4U; ++k) {
                sc.mWeights[k] = JPH::SoftBodySharedSettings::SkinWeight(0U, 0.0f);
            }
            if (outSlot == 0U) {
                sc.mWeights[0] = JPH::SoftBodySharedSettings::SkinWeight(0U, 1.0f);
            }
            sc.NormalizeWeights();
            skinShared->mSkinnedConstraints.push_back(sc);
        }
        skinShared->CalculateSkinnedConstraintNormals();
        skinShared->Optimize();

        JPH::SoftBodyCreationSettings skinCreate(skinShared, JPH::RVec3::sZero(), JPH::Quat::sIdentity(), CharLayers::MOVING);
        skinCreate.mNumIterations = 6U;
        skinCreate.mLinearDamping = 0.35f;
        skinCreate.mUpdatePosition = false;
        // Prevent skin soft body from colliding with internal ragdoll capsules (group 1)
        skinCreate.mCollisionGroup = JPH::CollisionGroup(nullptr, 1U, 0U);
        skinBodyId = bodyIface.CreateAndAddSoftBody(skinCreate, JPH::EActivation::Activate);
        if (skinBodyId.IsInvalid()) throw std::runtime_error("CharacterScene3D: failed to create skin");
        skinAdded = true;
    }

    // 3. Build Jolt Native Cosserat Rod Hair System (RodStretchShear + RodBendTwist + LRA)
    std::vector<double> hairInitPos;
    std::vector<std::uint32_t> hairEdges;
    std::vector<std::uint8_t> hairIsRoot;
    std::vector<std::uint32_t> hairRootBone;
    std::vector<std::pair<std::uint32_t, std::uint32_t>> hairLraPairs;

    JPH::Ref<JPH::SoftBodySharedSettings> hairShared = new JPH::SoftBodySharedSettings();
    for (const auto& strand : cfg.hairStrands) {
        const std::size_t pts = strand.positionsXyz.size() / 3U;
        if (pts < 2U) continue;
        const std::uint32_t baseV = static_cast<std::uint32_t>(hairInitPos.size() / 3U);
        const std::uint32_t firstRodIdx = static_cast<std::uint32_t>(hairShared->mRodStretchShearConstraints.size());
        if (strand.rootBoneIndex >= numBones) {
            throw std::out_of_range("CharacterScene3D: hair strand rootBoneIndex out of range");
        }
        const std::uint32_t boneIdx = strand.rootBoneIndex;

        for (std::size_t p = 0; p < pts; ++p) {
            const double px = strand.positionsXyz[p * 3U + 0U];
            const double py = strand.positionsXyz[p * 3U + 1U];
            const double pz = strand.positionsXyz[p * 3U + 2U];
            hairInitPos.insert(hairInitPos.end(), {px, py, pz});
            hairIsRoot.push_back(p == 0U ? 1U : 0U);
            hairRootBone.push_back(boneIdx);

            JPH::SoftBodySharedSettings::Vertex jv;
            jv.mPosition = JPH::Float3(static_cast<float>(px), static_cast<float>(py), static_cast<float>(pz));
            jv.mInvMass = (p == 0U) ? 0.0f : 1.0f;
            hairShared->mVertices.push_back(jv);

            if (p > 0U) {
                const std::uint32_t v0 = baseV + static_cast<std::uint32_t>(p - 1U);
                const std::uint32_t v1 = baseV + static_cast<std::uint32_t>(p);
                hairEdges.push_back(v0);
                hairEdges.push_back(v1);
                hairShared->mRodStretchShearConstraints.emplace_back(
                    v0, v1, static_cast<float>(cfg.hairStretchCompliance));
                if (cfg.hairEnableLRA) {
                    hairLraPairs.emplace_back(baseV, v1);
                }
            }
        }
        const std::uint32_t rodCount = static_cast<std::uint32_t>(pts - 1U);
        for (std::uint32_t r = 0; r + 1U < rodCount; ++r) {
            hairShared->mRodBendTwistConstraints.emplace_back(
                firstRodIdx + r, firstRodIdx + r + 1U, static_cast<float>(cfg.hairBendTwistCompliance));
        }
    }

    const std::size_t numHairVerts = hairInitPos.size() / 3U;
    const bool hasHair = (numHairVerts >= 2U && !hairEdges.empty());
    if (hasHair) {
        for (auto [vRoot, vDyn] : hairLraPairs) {
            hairShared->mLRAConstraints.emplace_back(vRoot, vDyn, 0.0f);
        }
        hairShared->CalculateRodProperties();
        if (cfg.hairEnableLRA) {
            hairShared->CalculateLRALengths(1.02f);
        }
        hairShared->Optimize();

        JPH::SoftBodyCreationSettings hairCreate(hairShared, JPH::RVec3::sZero(), JPH::Quat::sIdentity(), CharLayers::MOVING);
        hairCreate.mNumIterations = 8U;
        hairCreate.mLinearDamping = static_cast<float>(cfg.hairLinearDamping);
        hairCreate.mUpdatePosition = false;
        hairCreate.mCollisionGroup = JPH::CollisionGroup(nullptr, 1U, 0U);
        hairBodyId = bodyIface.CreateAndAddSoftBody(hairCreate, JPH::EActivation::Activate);
        if (hairBodyId.IsInvalid()) throw std::runtime_error("CharacterScene3D: failed to create hair");
        hairAdded = true;
    }

    // 4. Build Unified Codimensional IPC Contact (1D Hair Strands + 2D Skinned Body + Coulomb Friction)
    std::unique_ptr<CodimensionalContact> ipcContact;
    const std::size_t totalIpcVerts = (hasSkin ? numSkinVerts : 0U) + (hasHair ? numHairVerts : 0U);
    std::vector<double> ipcBeforeXyz;
    std::vector<double> ipcPredXyz;
    if (cfg.enableIpcContact && hasHair && totalIpcVerts > 0U) {
        ipcBeforeXyz.reserve(totalIpcVerts * 3U);
        std::vector<double> ipcInvMass;
        ipcInvMass.reserve(totalIpcVerts);
        std::vector<std::uint32_t> shiftedHairEdges;
        const std::uint32_t hairVertOffset = hasSkin ? static_cast<std::uint32_t>(numSkinVerts) : 0U;

        if (hasSkin) {
            ipcBeforeXyz.insert(ipcBeforeXyz.end(), cfg.skinBindPositionsXyz.begin(), cfg.skinBindPositionsXyz.end());
            // Skinned body acts as moving boundary for IPC hair contact (infinite mass relative to hair)
            ipcInvMass.insert(ipcInvMass.end(), numSkinVerts, 0.0);
        }
        ipcBeforeXyz.insert(ipcBeforeXyz.end(), hairInitPos.begin(), hairInitPos.end());
        for (std::size_t v = 0; v < numHairVerts; ++v) {
            ipcInvMass.push_back(hairIsRoot[v] != 0U ? 0.0 : 1.0);
        }
        shiftedHairEdges.reserve(hairEdges.size());
        for (std::uint32_t e : hairEdges) {
            shiftedHairEdges.push_back(hairVertOffset + e);
        }
        ipcPredXyz = ipcBeforeXyz;
        ipcContact = std::make_unique<CodimensionalContact>(
            ipcBeforeXyz,
            shiftedHairEdges,
            hasSkin ? cfg.skinTriIndices : std::vector<std::uint32_t>{},
            ipcInvMass,
            cfg.ipcActivationDistance,
            cfg.ipcMinimumGap,
            cfg.ipcStiffness,
            cfg.ipcFrictionCoeff,
            cfg.ipcMaxNewtonIterations);
    }

    // 5. Coupled Simulation Loop (Jolt Ragdoll + Jolt SkinVertices + Jolt Cosserat Hair + IPC Barrier & Friction)
    std::vector<ScCharacterFrame> frames;
    const double dt = cfg.timeStepSeconds;
    const JPH::Vec3 windAcc = toJphVec3(cfg.windVelocityMps);
    const bool hasWind = (windAcc.LengthSq() > 1e-8f);

    for (std::uint32_t step = 0U; step < iterations; ++step) {
        // Apply any scheduled target pose rotations
        for (const auto& ev : cfg.poseTargets) {
            if (ev.stepIndex == step) {
                targetPose.GetJoint(static_cast<int>(ev.boneIndex)).mRotation = toJphQuat(ev.targetQuat);
            }
        }
        if (cfg.activeRagdollMotors) {
            targetPose.CalculateJointMatrices();
            ragdoll->DriveToPoseUsingMotors(targetPose);
        }

        // Snapshot pre-step positions for IPC CCD
        if (ipcContact) {
            std::size_t cursor = 0U;
            if (hasSkin) {
                JPH::BodyLockRead lock(physSys.GetBodyLockInterface(), skinBodyId);
                if (lock.Succeeded()) {
                    const auto* mp = static_cast<const JPH::SoftBodyMotionProperties*>(lock.GetBody().GetMotionProperties());
                    for (const auto& v : mp->GetVertices()) {
                        ipcBeforeXyz[cursor++] = static_cast<double>(v.mPosition.GetX());
                        ipcBeforeXyz[cursor++] = static_cast<double>(v.mPosition.GetY());
                        ipcBeforeXyz[cursor++] = static_cast<double>(v.mPosition.GetZ());
                    }
                }
            }
            if (hasHair) {
                JPH::BodyLockRead lock(physSys.GetBodyLockInterface(), hairBodyId);
                if (lock.Succeeded()) {
                    const auto* mp = static_cast<const JPH::SoftBodyMotionProperties*>(lock.GetBody().GetMotionProperties());
                    for (const auto& v : mp->GetVertices()) {
                        ipcBeforeXyz[cursor++] = static_cast<double>(v.mPosition.GetX());
                        ipcBeforeXyz[cursor++] = static_cast<double>(v.mPosition.GetY());
                        ipcBeforeXyz[cursor++] = static_cast<double>(v.mPosition.GetZ());
                    }
                }
            }
            if (cursor != ipcBeforeXyz.size()) throw std::runtime_error("IPC: incomplete character snapshot");
        }

        // Apply optional wind impulse to dynamic hair vertices
        if (hasHair && hasWind) {
            JPH::BodyLockWrite lock(physSys.GetBodyLockInterface(), hairBodyId);
            if (lock.Succeeded()) {
                auto* mp = static_cast<JPH::SoftBodyMotionProperties*>(lock.GetBody().GetMotionProperties());
                auto& verts = mp->GetVertices();
                for (std::size_t v = 0; v < verts.size(); ++v) {
                    if (verts[v].mInvMass > 0.0f) {
                        verts[v].mVelocity += windAcc * static_cast<float>(dt);
                    }
                }
            }
        }

        // Extract live world-space skeleton joint matrices from Jolt Ragdoll -> drive native Jolt SkinVertices
        JPH::RVec3 rootOffset = JPH::RVec3::sZero();
        std::vector<JPH::Mat44> localJointMats(numBones);
        ragdoll->GetPose(rootOffset, localJointMats.data());
        std::vector<JPH::Mat44> worldJointMats(numBones);
        const JPH::Mat44 rootTrans = JPH::Mat44::sTranslation(JPH::Vec3(rootOffset));
        for (std::size_t b = 0; b < numBones; ++b) {
            worldJointMats[b] = rootTrans * localJointMats[b];
        }

        if (hasSkin) {
            JPH::BodyLockWrite lock(physSys.GetBodyLockInterface(), skinBodyId);
            if (lock.Succeeded()) {
                auto* mp = static_cast<JPH::SoftBodyMotionProperties*>(lock.GetBody().GetMotionProperties());
                mp->SkinVertices(JPH::RMat44::sIdentity(), worldJointMats.data(),
                                 static_cast<JPH::uint>(numBones), /*inHardSkinAll=*/(step == 0U), tempAlloc);
            }
        }
        if (hasHair) {
            JPH::BodyLockWrite lock(physSys.GetBodyLockInterface(), hairBodyId);
            if (lock.Succeeded()) {
                auto* mp = static_cast<JPH::SoftBodyMotionProperties*>(lock.GetBody().GetMotionProperties());
                // Hard-lock pinned root vertices directly to their exact world-space skull bone transform
                auto& verts = mp->GetVertices();
                for (std::size_t v = 0; v < verts.size(); ++v) {
                    if (hairIsRoot[v] != 0U) {
                        const std::size_t bi = hairRootBone[v];
                        const JPH::Vec3 bindP(static_cast<float>(hairInitPos[v * 3U + 0U]),
                                              static_cast<float>(hairInitPos[v * 3U + 1U]),
                                              static_cast<float>(hairInitPos[v * 3U + 2U]));
                        const JPH::Vec3 worldP = (worldJointMats[bi] * bindWorldMatrices[bi].Inversed()) * bindP;
                        verts[v].mPosition = worldP;
                        verts[v].mVelocity = JPH::Vec3::sZero();
                    }
                }
            }
        }

        // Advance Jolt Physics (Ragdoll + Skinned Soft Tissue + Cosserat Rod Hair)
        if (physSys.Update(static_cast<float>(dt), 1, &tempAlloc, &jobSystem) != JPH::EPhysicsUpdateError::None)
            throw std::runtime_error("CharacterScene3D: Jolt contact capacity exhausted");

        // Enforce IPC Codimensional Barrier + Coulomb Friction Contact (Hair <-> Head/Body & Hair <-> Hair)
        CodimensionalContactResult ipcRes{};
        if (ipcContact) {
            std::size_t cursor = 0U;
            if (hasSkin) {
                JPH::BodyLockRead lock(physSys.GetBodyLockInterface(), skinBodyId);
                if (lock.Succeeded()) {
                    const auto* mp = static_cast<const JPH::SoftBodyMotionProperties*>(lock.GetBody().GetMotionProperties());
                    for (const auto& v : mp->GetVertices()) {
                        ipcPredXyz[cursor++] = static_cast<double>(v.mPosition.GetX());
                        ipcPredXyz[cursor++] = static_cast<double>(v.mPosition.GetY());
                        ipcPredXyz[cursor++] = static_cast<double>(v.mPosition.GetZ());
                    }
                }
            }
            const std::size_t hairStart = cursor;
            if (hasHair) {
                JPH::BodyLockRead lock(physSys.GetBodyLockInterface(), hairBodyId);
                if (lock.Succeeded()) {
                    const auto* mp = static_cast<const JPH::SoftBodyMotionProperties*>(lock.GetBody().GetMotionProperties());
                    for (const auto& v : mp->GetVertices()) {
                        ipcPredXyz[cursor++] = static_cast<double>(v.mPosition.GetX());
                        ipcPredXyz[cursor++] = static_cast<double>(v.mPosition.GetY());
                        ipcPredXyz[cursor++] = static_cast<double>(v.mPosition.GetZ());
                    }
                }
            }

            if (cursor != ipcPredXyz.size()) throw std::runtime_error("IPC: incomplete character prediction");
            ipcRes = ipcContact->project(ipcBeforeXyz, ipcPredXyz, dt);

            // Write IPC-projected collision-free positions & velocities back into Jolt hair body
            if (hasHair) {
                JPH::BodyLockWrite lock(physSys.GetBodyLockInterface(), hairBodyId);
                if (lock.Succeeded()) {
                    auto* mp = static_cast<JPH::SoftBodyMotionProperties*>(lock.GetBody().GetMotionProperties());
                    auto& verts = mp->GetVertices();
                    const float invDt = static_cast<float>(1.0 / dt);
                    for (std::size_t v = 0; v < verts.size(); ++v) {
                        if (verts[v].mInvMass > 0.0f) {
                            const std::size_t idx = hairStart + v * 3U;
                            const JPH::Vec3 newP(static_cast<float>(ipcPredXyz[idx + 0U]),
                                                 static_cast<float>(ipcPredXyz[idx + 1U]),
                                                 static_cast<float>(ipcPredXyz[idx + 2U]));
                            // Preserve the integrator's velocity when no IPC correction is needed.
                            verts[v].mVelocity += (newP - verts[v].mPosition) * invDt;
                            verts[v].mPosition = newP;
                        }
                    }
                }
            }
        }

        const std::uint32_t stepNum = step + 1U;
        if ((stepNum % stride) == 0U || stepNum == iterations) {
            ScCharacterFrame frame{};
            frame.stepIndex = stepNum;
            frame.timeSeconds = static_cast<double>(stepNum) * dt;
            frame.ipcCollisionFree = ipcRes.collisionFree;
            frame.minHairBodyDistanceMeters = ipcRes.minDistanceMeters;

            JPH::RVec3 outRoot = JPH::RVec3::sZero();
            std::vector<JPH::Mat44> outLocalMats(numBones);
            ragdoll->GetPose(outRoot, outLocalMats.data());
            const JPH::Mat44 outRootTrans = JPH::Mat44::sTranslation(JPH::Vec3(outRoot));
            frame.bonePositionsXyz.reserve(numBones * 3U);
            frame.boneRotationsQuat.reserve(numBones * 4U);
            for (std::size_t b = 0; b < numBones; ++b) {
                const JPH::Mat44 wm = outRootTrans * outLocalMats[b];
                const JPH::Vec3 p = wm.GetTranslation();
                const JPH::Quat q = wm.GetQuaternion();
                frame.bonePositionsXyz.insert(frame.bonePositionsXyz.end(), {p.GetX(), p.GetY(), p.GetZ()});
                frame.boneRotationsQuat.insert(frame.boneRotationsQuat.end(), {q.GetX(), q.GetY(), q.GetZ(), q.GetW()});
            }

            if (hasSkin) {
                frame.skinnedTriIndices = cfg.skinTriIndices;
                frame.skinnedPositionsXyz.reserve(numSkinVerts * 3U);
                JPH::BodyLockRead lock(physSys.GetBodyLockInterface(), skinBodyId);
                if (lock.Succeeded()) {
                    const auto* mp = static_cast<const JPH::SoftBodyMotionProperties*>(lock.GetBody().GetMotionProperties());
                    for (const auto& v : mp->GetVertices()) {
                        frame.skinnedPositionsXyz.insert(frame.skinnedPositionsXyz.end(),
                                                         {v.mPosition.GetX(), v.mPosition.GetY(), v.mPosition.GetZ()});
                    }
                }
            }

            if (hasHair) {
                frame.hairEdgeIndices = hairEdges;
                frame.hairPositionsXyz.reserve(numHairVerts * 3U);
                JPH::BodyLockRead lock(physSys.GetBodyLockInterface(), hairBodyId);
                if (lock.Succeeded()) {
                    const auto* mp = static_cast<const JPH::SoftBodyMotionProperties*>(lock.GetBody().GetMotionProperties());
                    for (const auto& v : mp->GetVertices()) {
                        frame.hairPositionsXyz.insert(frame.hairPositionsXyz.end(),
                                                      {v.mPosition.GetX(), v.mPosition.GetY(), v.mPosition.GetZ()});
                    }
                }
            }

            frames.push_back(std::move(frame));
        }
    }

    return frames;
}

} // namespace stucanvas::storm::detail
