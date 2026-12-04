#include "physics_backends.h"

#include <Jolt/Jolt.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/SoftBody/SoftBodyCreationSettings.h>
#include <Jolt/Physics/SoftBody/SoftBodyMotionProperties.h>
#include <Jolt/Physics/SoftBody/SoftBodySharedSettings.h>
#include <Jolt/RegisterTypes.h>

#include <box2d/box2d.h>

#include <ipc/ipc.hpp>

#include <NvFlowLoader.h>
#include <nanovdb/NanoVDB.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

namespace {

namespace Layers {
static constexpr JPH::ObjectLayer NON_MOVING = 0;
static constexpr JPH::ObjectLayer MOVING = 1;
static constexpr JPH::ObjectLayer NUM_LAYERS = 2;
} // namespace Layers

namespace BroadPhaseLayers {
static constexpr JPH::BroadPhaseLayer NON_MOVING(0);
static constexpr JPH::BroadPhaseLayer MOVING(1);
static constexpr JPH::uint NUM_LAYERS(2);
} // namespace BroadPhaseLayers

class BPLayerInterfaceImpl final : public JPH::BroadPhaseLayerInterface {
public:
    BPLayerInterfaceImpl() {
        objectToBroadPhase_[Layers::NON_MOVING] = BroadPhaseLayers::NON_MOVING;
        objectToBroadPhase_[Layers::MOVING] = BroadPhaseLayers::MOVING;
    }

    JPH::uint GetNumBroadPhaseLayers() const override {
        return BroadPhaseLayers::NUM_LAYERS;
    }

    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer inLayer) const override {
        return objectToBroadPhase_[inLayer];
    }

#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer inLayer) const override {
        switch (static_cast<JPH::BroadPhaseLayer::Type>(inLayer)) {
        case 0: return "NON_MOVING";
        case 1: return "MOVING";
        default: return "UNKNOWN";
        }
    }
#endif

private:
    JPH::BroadPhaseLayer objectToBroadPhase_[Layers::NUM_LAYERS];
};

class ObjectVsBroadPhaseLayerFilterImpl final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer inLayer1, JPH::BroadPhaseLayer inLayer2) const override {
        if (inLayer1 == Layers::NON_MOVING) {
            return inLayer2 == BroadPhaseLayers::MOVING;
        }
        return true;
    }
};

class ObjectLayerPairFilterImpl final : public JPH::ObjectLayerPairFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer inObject1, JPH::ObjectLayer inObject2) const override {
        if (inObject1 == Layers::NON_MOVING) {
            return inObject2 == MOVING;
        }
        return true;
    }

private:
    static constexpr JPH::ObjectLayer MOVING = Layers::MOVING;
};

void ensureJoltInitialized() {
    static std::once_flag flag;
    std::call_once(flag, []() {
        JPH::RegisterDefaultAllocator();
        JPH::Factory::sInstance = new JPH::Factory();
        JPH::RegisterTypes();
    });
}

JPH::EMotionType toJoltMotion(std::uint8_t m) noexcept {
    switch (m) {
    case 0: return JPH::EMotionType::Static;
    case 2: return JPH::EMotionType::Kinematic;
    case 1:
    default: return JPH::EMotionType::Dynamic;
    }
}

b2BodyType toBox2dMotion(std::uint8_t m) noexcept {
    switch (m) {
    case 0: return b2_staticBody;
    case 2: return b2_kinematicBody;
    case 1:
    default: return b2_dynamicBody;
    }
}

} // namespace

namespace stucanvas::physics::detail {

struct JoltWorldBackend::Impl {
    ScWorld3DConfig config{};
    std::unique_ptr<JPH::TempAllocatorImpl> tempAllocator{};
    std::unique_ptr<JPH::JobSystemThreadPool> jobSystem{};
    BPLayerInterfaceImpl broadPhaseLayerInterface{};
    ObjectVsBroadPhaseLayerFilterImpl objectVsBroadPhaseFilter{};
    ObjectLayerPairFilterImpl objectLayerPairFilter{};
    JPH::PhysicsSystem physicsSystem{};
    std::vector<JPH::BodyID> bodyIds{};
    std::vector<ScBodyState3D> cachedStates{};
    std::vector<JPH::BodyID> softBodyIds{};
    std::vector<std::vector<std::uint32_t>> softBodyIndices{};
    std::vector<std::vector<double>> softBodyVertexPositions{};
    std::vector<ScSoftBodyState3D> cachedSoftBodyStates{};
    std::uint64_t stepCount{0};
    bool dirtyOptimize{true};
    struct PendingKinematicTarget {
        std::uint32_t bodyId{0};
        JPH::RVec3 pos{0.0, 0.0, 0.0};
        JPH::Quat quat{JPH::Quat::sIdentity()};
    };
    std::vector<PendingKinematicTarget> pendingKinematicTargets{};

    void syncStates() {
        const auto& bi = physicsSystem.GetBodyInterfaceNoLock();
        cachedStates.resize(bodyIds.size());
        for (std::size_t i = 0; i < bodyIds.size(); ++i) {
            const JPH::BodyID bid = bodyIds[i];
            ScBodyState3D& st = cachedStates[i];
            st.id = static_cast<std::uint32_t>(i + 1U);

            const JPH::RVec3 pos = bi.GetPosition(bid);
            const JPH::Quat rot = bi.GetRotation(bid).Normalized();
            const JPH::Vec3 linVel = bi.GetLinearVelocity(bid);
            const JPH::Vec3 angVel = bi.GetAngularVelocity(bid);
            const JPH::Mat44 mat = JPH::Mat44::sRotationTranslation(rot, pos);

            st.position[0] = pos.GetX();
            st.position[1] = pos.GetY();
            st.position[2] = pos.GetZ();
            st.rotationQuat[0] = rot.GetX();
            st.rotationQuat[1] = rot.GetY();
            st.rotationQuat[2] = rot.GetZ();
            st.rotationQuat[3] = rot.GetW();
            for (JPH::uint col = 0; col < 4U; ++col) {
                const JPH::Vec4 c = mat.GetColumn4(col);
                st.matrixCols[static_cast<std::size_t>(col) * 4U + 0U] = c.GetX();
                st.matrixCols[static_cast<std::size_t>(col) * 4U + 1U] = c.GetY();
                st.matrixCols[static_cast<std::size_t>(col) * 4U + 2U] = c.GetZ();
                st.matrixCols[static_cast<std::size_t>(col) * 4U + 3U] = c.GetW();
            }
            st.linearVelocity[0] = linVel.GetX();
            st.linearVelocity[1] = linVel.GetY();
            st.linearVelocity[2] = linVel.GetZ();
            st.angularVelocity[0] = angVel.GetX();
            st.angularVelocity[1] = angVel.GetY();
            st.angularVelocity[2] = angVel.GetZ();
            st.sleeping = !bi.IsActive(bid);
        }

        cachedSoftBodyStates.resize(softBodyIds.size());
        const auto& lockIf = physicsSystem.GetBodyLockInterfaceNoLock();
        for (std::size_t i = 0; i < softBodyIds.size(); ++i) {
            const JPH::BodyID bid = softBodyIds[i];
            ScSoftBodyState3D& sst = cachedSoftBodyStates[i];
            sst.id = static_cast<std::uint32_t>(i + 1U);
            sst.indices = softBodyIndices[i].data();
            sst.triangleCount = softBodyIndices[i].size() / 3U;

            JPH::BodyLockRead lock(lockIf, bid);
            if (!lock.Succeeded()) continue;
            const JPH::Body& body = lock.GetBody();
            const JPH::RMat44 comTransform = body.GetCenterOfMassTransform();
            const JPH::RVec3 pos = body.GetPosition();
            sst.position[0] = pos.GetX();
            sst.position[1] = pos.GetY();
            sst.position[2] = pos.GetZ();
            sst.sleeping = !body.IsActive();

            const auto* mp = static_cast<const JPH::SoftBodyMotionProperties*>(body.GetMotionProperties());
            const auto& verts = mp->GetVertices();
            auto& outPos = softBodyVertexPositions[i];
            outPos.resize(verts.size() * 3U);
            for (std::size_t vi = 0; vi < verts.size(); ++vi) {
                const JPH::RVec3 wp = comTransform * verts[vi].mPosition;
                outPos[vi * 3U + 0U] = wp.GetX();
                outPos[vi * 3U + 1U] = wp.GetY();
                outPos[vi * 3U + 2U] = wp.GetZ();
            }
            sst.vertexPositions = outPos.data();
            sst.vertexCount = verts.size();
        }
    }
};

JoltWorldBackend::JoltWorldBackend(const ScWorld3DConfig& cfg) {
    auto ownedImpl = std::make_unique<Impl>();
    ensureJoltInitialized();
    ownedImpl->config = cfg;
    ownedImpl->tempAllocator = std::make_unique<JPH::TempAllocatorImpl>(10U * 1024U * 1024U);
    const unsigned int hwThreads = std::max(1u, std::thread::hardware_concurrency());
    const unsigned int workers = (cfg.workerThreads == 0)
        ? std::max(1u, hwThreads - 1u)
        : cfg.workerThreads;
    ownedImpl->jobSystem = std::make_unique<JPH::JobSystemThreadPool>(
        JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers, static_cast<int>(workers));

    const JPH::uint maxBodies = std::max<JPH::uint>(64u, cfg.maxBodies);
    ownedImpl->physicsSystem.Init(
        maxBodies, 0, maxBodies * 2u, maxBodies,
        ownedImpl->broadPhaseLayerInterface,
        ownedImpl->objectVsBroadPhaseFilter,
        ownedImpl->objectLayerPairFilter);
    ownedImpl->physicsSystem.SetGravity(JPH::Vec3(
        static_cast<float>(cfg.gravityMps2[0]),
        static_cast<float>(cfg.gravityMps2[1]),
        static_cast<float>(cfg.gravityMps2[2])));
    impl_ = ownedImpl.release();
}

JoltWorldBackend::~JoltWorldBackend() {
    if (impl_ != nullptr) {
        auto& bi = impl_->physicsSystem.GetBodyInterface();
        for (const JPH::BodyID bid : impl_->bodyIds) {
            if (!bid.IsInvalid()) {
                bi.RemoveBody(bid);
                bi.DestroyBody(bid);
            }
        }
        delete impl_;
        impl_ = nullptr;
    }
}

std::uint32_t JoltWorldBackend::addBody(const ScBody3DDesc& desc) {
    JPH::ShapeRefC shape;
    switch (desc.shapeKind) {
    case 1:
        shape = new JPH::SphereShape(static_cast<float>(std::max(0.001, desc.radius)));
        break;
    case 2:
        shape = new JPH::CapsuleShape(
            static_cast<float>(std::max(0.001, desc.halfHeight)),
            static_cast<float>(std::max(0.001, desc.radius)));
        break;
    case 3:
        shape = new JPH::CylinderShape(
            static_cast<float>(std::max(0.001, desc.halfHeight)),
            static_cast<float>(std::max(0.001, desc.radius)));
        break;
    case 4: { // ConvexHull
        if (desc.meshPositions == nullptr || desc.meshVertexCount < 4U) {
            throw std::invalid_argument("JoltWorldBackend::addBody: ConvexHull requires >= 4 vertices");
        }
        JPH::Array<JPH::Vec3> pts;
        pts.reserve(desc.meshVertexCount);
        for (std::size_t i = 0; i < desc.meshVertexCount; ++i) {
            pts.emplace_back(
                static_cast<float>(desc.meshPositions[i * 3U + 0U] * desc.meshScale[0]),
                static_cast<float>(desc.meshPositions[i * 3U + 1U] * desc.meshScale[1]),
                static_cast<float>(desc.meshPositions[i * 3U + 2U] * desc.meshScale[2]));
        }
        JPH::ConvexHullShapeSettings hullSettings(
            pts, static_cast<float>(std::max(0.001, desc.convexRadius)));
        const auto res = hullSettings.Create();
        if (res.HasError()) {
            throw std::runtime_error(std::string("JoltWorldBackend::addBody(ConvexHull): ") + res.GetError().c_str());
        }
        shape = res.Get();
        break;
    }
    case 5: { // TriangleMesh (Static)
        if (desc.motionType != 0) {
            throw std::invalid_argument(
                "JoltWorldBackend::addBody: TriangleMesh requires MotionType::Static (use ConvexHull for Dynamic/Kinematic)");
        }
        if (desc.meshPositions == nullptr || desc.meshVertexCount < 3U ||
            desc.meshIndices == nullptr || desc.meshTriangleCount < 1U) {
            throw std::invalid_argument("JoltWorldBackend::addBody: TriangleMesh requires valid vertices and indices");
        }
        JPH::TriangleList tris;
        tris.reserve(desc.meshTriangleCount);
        for (std::size_t t = 0; t < desc.meshTriangleCount; ++t) {
            const std::uint32_t i0 = desc.meshIndices[t * 3U + 0U];
            const std::uint32_t i1 = desc.meshIndices[t * 3U + 1U];
            const std::uint32_t i2 = desc.meshIndices[t * 3U + 2U];
            if (i0 >= desc.meshVertexCount || i1 >= desc.meshVertexCount || i2 >= desc.meshVertexCount) {
                throw std::out_of_range("JoltWorldBackend::addBody(TriangleMesh): triangle index out of range");
            }
            const JPH::Float3 v0(
                static_cast<float>(desc.meshPositions[i0 * 3U + 0U] * desc.meshScale[0]),
                static_cast<float>(desc.meshPositions[i0 * 3U + 1U] * desc.meshScale[1]),
                static_cast<float>(desc.meshPositions[i0 * 3U + 2U] * desc.meshScale[2]));
            const JPH::Float3 v1(
                static_cast<float>(desc.meshPositions[i1 * 3U + 0U] * desc.meshScale[0]),
                static_cast<float>(desc.meshPositions[i1 * 3U + 1U] * desc.meshScale[1]),
                static_cast<float>(desc.meshPositions[i1 * 3U + 2U] * desc.meshScale[2]));
            const JPH::Float3 v2(
                static_cast<float>(desc.meshPositions[i2 * 3U + 0U] * desc.meshScale[0]),
                static_cast<float>(desc.meshPositions[i2 * 3U + 1U] * desc.meshScale[1]),
                static_cast<float>(desc.meshPositions[i2 * 3U + 2U] * desc.meshScale[2]));
            const JPH::Vec3 e1(v1.x - v0.x, v1.y - v0.y, v1.z - v0.z);
            const JPH::Vec3 e2(v2.x - v0.x, v2.y - v0.y, v2.z - v0.z);
            if (e1.Cross(e2).LengthSq() > 1e-12f) {
                tris.emplace_back(v0, v1, v2);
            }
        }
        if (tris.empty()) {
            throw std::invalid_argument("JoltWorldBackend::addBody(TriangleMesh): all triangles were degenerate");
        }
        JPH::MeshShapeSettings meshSettings(std::move(tris));
        const auto res = meshSettings.Create();
        if (res.HasError()) {
            throw std::runtime_error(std::string("JoltWorldBackend::addBody(TriangleMesh): ") + res.GetError().c_str());
        }
        shape = res.Get();
        break;
    }
    case 0:
    default:
        shape = new JPH::BoxShape(JPH::Vec3(
            static_cast<float>(std::max(0.001, desc.halfExtents[0])),
            static_cast<float>(std::max(0.001, desc.halfExtents[1])),
            static_cast<float>(std::max(0.001, desc.halfExtents[2]))));
        break;
    }

    const JPH::EMotionType motion = toJoltMotion(desc.motionType);
    const JPH::ObjectLayer layer = (desc.motionType == 0) ? Layers::NON_MOVING : Layers::MOVING;

    JPH::Quat q(
        static_cast<float>(desc.rotationQuat[0]),
        static_cast<float>(desc.rotationQuat[1]),
        static_cast<float>(desc.rotationQuat[2]),
        static_cast<float>(desc.rotationQuat[3]));
    q = (q.LengthSq() < 1e-8f) ? JPH::Quat::sIdentity() : q.Normalized();

    JPH::BodyCreationSettings bcs(
        shape,
        JPH::RVec3(static_cast<JPH::Real>(desc.position[0]),
                   static_cast<JPH::Real>(desc.position[1]),
                   static_cast<JPH::Real>(desc.position[2])),
        q, motion, layer);
    bcs.mFriction = static_cast<float>(std::clamp(desc.friction, 0.0, 2.0));
    bcs.mRestitution = static_cast<float>(std::clamp(desc.restitution, 0.0, 1.0));
    bcs.mLinearDamping = static_cast<float>(std::max(0.0, desc.linearDamping));
    bcs.mAngularDamping = static_cast<float>(std::max(0.0, desc.angularDamping));
    bcs.mGravityFactor = static_cast<float>(desc.gravityFactor);
    bcs.mLinearVelocity = JPH::Vec3(
        static_cast<float>(desc.linearVelocity[0]),
        static_cast<float>(desc.linearVelocity[1]),
        static_cast<float>(desc.linearVelocity[2]));
    bcs.mAngularVelocity = JPH::Vec3(
        static_cast<float>(desc.angularVelocity[0]),
        static_cast<float>(desc.angularVelocity[1]),
        static_cast<float>(desc.angularVelocity[2]));
    if (desc.motionType == 1 && desc.massKg > 0.0) {
        bcs.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        bcs.mMassPropertiesOverride.mMass = static_cast<float>(desc.massKg);
    }

    auto& bi = impl_->physicsSystem.GetBodyInterface();
    const JPH::BodyID bid = bi.CreateAndAddBody(
        bcs, (desc.motionType == 0) ? JPH::EActivation::DontActivate : JPH::EActivation::Activate);
    if (bid.IsInvalid()) {
        throw std::runtime_error("JoltWorldBackend::addBody: body limit exceeded");
    }

    impl_->bodyIds.push_back(bid);
    impl_->dirtyOptimize = true;
    impl_->syncStates();
    return static_cast<std::uint32_t>(impl_->bodyIds.size());
}

std::uint32_t JoltWorldBackend::addSoftBody(const ScSoftBody3DDesc& desc) {
    if (desc.meshPositions == nullptr || desc.meshVertexCount < 3U ||
        desc.meshIndices == nullptr || desc.meshTriangleCount < 1U) {
        throw std::invalid_argument("JoltWorldBackend::addSoftBody: requires valid mesh vertices and triangles");
    }
    if (desc.vertexInvMasses != nullptr && desc.vertexInvMassCount != desc.meshVertexCount) {
        throw std::invalid_argument("JoltWorldBackend::addSoftBody: vertexInvMasses count mismatch");
    }

    JPH::Ref<JPH::SoftBodySharedSettings> shared = new JPH::SoftBodySharedSettings();
    shared->mVertices.resize(desc.meshVertexCount);
    for (std::size_t i = 0; i < desc.meshVertexCount; ++i) {
        JPH::SoftBodySharedSettings::Vertex v;
        v.mPosition = JPH::Float3(
            static_cast<float>(desc.meshPositions[i * 3U + 0U]),
            static_cast<float>(desc.meshPositions[i * 3U + 1U]),
            static_cast<float>(desc.meshPositions[i * 3U + 2U]));
        v.mVelocity = JPH::Float3(0.0f, 0.0f, 0.0f);
        v.mInvMass = (desc.vertexInvMasses != nullptr)
            ? static_cast<float>(std::max(0.0, desc.vertexInvMasses[i]))
            : 1.0f;
        shared->mVertices[i] = v;
    }

    shared->mFaces.reserve(desc.meshTriangleCount);
    std::vector<std::uint32_t> indicesCopy(desc.meshIndices, desc.meshIndices + desc.meshTriangleCount * 3U);
    for (std::size_t t = 0; t < desc.meshTriangleCount; ++t) {
        const std::uint32_t i0 = indicesCopy[t * 3U + 0U];
        const std::uint32_t i1 = indicesCopy[t * 3U + 1U];
        const std::uint32_t i2 = indicesCopy[t * 3U + 2U];
        if (i0 >= desc.meshVertexCount || i1 >= desc.meshVertexCount || i2 >= desc.meshVertexCount) {
            throw std::out_of_range("JoltWorldBackend::addSoftBody: triangle index out of range");
        }
        JPH::SoftBodySharedSettings::Face f;
        f.mVertex[0] = i0;
        f.mVertex[1] = i1;
        f.mVertex[2] = i2;
        f.mMaterialIndex = 0;
        shared->mFaces.push_back(f);
    }

    const float comp = static_cast<float>(std::max(0.0, desc.compliance));
    const float bendComp = static_cast<float>(std::max(0.0, desc.bendCompliance));
    const JPH::SoftBodySharedSettings::VertexAttributes vAttr(comp, comp, bendComp);
    shared->CreateConstraints(&vAttr, 1U, JPH::SoftBodySharedSettings::EBendType::Dihedral);
    shared->Optimize();

    JPH::Quat q(
        static_cast<float>(desc.rotationQuat[0]),
        static_cast<float>(desc.rotationQuat[1]),
        static_cast<float>(desc.rotationQuat[2]),
        static_cast<float>(desc.rotationQuat[3]));
    q = (q.LengthSq() < 1e-8f) ? JPH::Quat::sIdentity() : q.Normalized();

    JPH::SoftBodyCreationSettings sbcs(
        shared,
        JPH::RVec3(static_cast<JPH::Real>(desc.position[0]),
                   static_cast<JPH::Real>(desc.position[1]),
                   static_cast<JPH::Real>(desc.position[2])),
        q,
        Layers::MOVING);
    sbcs.mNumIterations = std::max<std::uint32_t>(1U, desc.numIterations);
    sbcs.mLinearDamping = static_cast<float>(std::max(0.0, desc.linearDamping));
    sbcs.mRestitution = static_cast<float>(std::clamp(desc.restitution, 0.0, 1.0));
    sbcs.mFriction = static_cast<float>(std::clamp(desc.friction, 0.0, 2.0));
    sbcs.mPressure = static_cast<float>(std::max(0.0, desc.pressure));
    sbcs.mGravityFactor = static_cast<float>(desc.gravityFactor);
    sbcs.mVertexRadius = static_cast<float>(std::max(0.0, desc.vertexRadius));
    sbcs.mFacesDoubleSided = desc.facesDoubleSided;

    auto& bi = impl_->physicsSystem.GetBodyInterface();
    const JPH::BodyID bid = bi.CreateAndAddSoftBody(sbcs, JPH::EActivation::Activate);
    if (bid.IsInvalid()) {
        throw std::runtime_error("JoltWorldBackend::addSoftBody: body limit exceeded");
    }

    impl_->softBodyIds.push_back(bid);
    impl_->softBodyIndices.push_back(std::move(indicesCopy));
    impl_->softBodyVertexPositions.emplace_back(desc.meshVertexCount * 3U, 0.0);
    impl_->dirtyOptimize = true;
    impl_->syncStates();
    return static_cast<std::uint32_t>(impl_->softBodyIds.size());
}

void JoltWorldBackend::setVelocity(std::uint32_t bodyId, const double* linear, const double* angular) {
    if (bodyId == 0 || bodyId > impl_->bodyIds.size()) {
        throw std::out_of_range("PhysicsWorld3D::setVelocity: invalid body id");
    }
    impl_->physicsSystem.GetBodyInterface().SetLinearAndAngularVelocity(
        impl_->bodyIds[bodyId - 1U],
        JPH::Vec3(static_cast<float>(linear[0]), static_cast<float>(linear[1]), static_cast<float>(linear[2])),
        JPH::Vec3(static_cast<float>(angular[0]), static_cast<float>(angular[1]), static_cast<float>(angular[2])));
}

void JoltWorldBackend::applyImpulse(std::uint32_t bodyId, const double* impulse) {
    if (bodyId == 0 || bodyId > impl_->bodyIds.size()) {
        throw std::out_of_range("PhysicsWorld3D::applyImpulse: invalid body id");
    }
    impl_->physicsSystem.GetBodyInterface().AddImpulse(
        impl_->bodyIds[bodyId - 1U],
        JPH::Vec3(static_cast<float>(impulse[0]), static_cast<float>(impulse[1]), static_cast<float>(impulse[2])));
}

void JoltWorldBackend::setKinematicTarget(std::uint32_t bodyId, const double* pos, const double* quat) {
    if (bodyId == 0 || bodyId > impl_->bodyIds.size()) {
        throw std::out_of_range("PhysicsWorld3D::setKinematicTarget: invalid body id");
    }
    JPH::Quat q(
        static_cast<float>(quat[0]), static_cast<float>(quat[1]),
        static_cast<float>(quat[2]), static_cast<float>(quat[3]));
    q = (q.LengthSq() < 1e-8f) ? JPH::Quat::sIdentity() : q.Normalized();
    const JPH::RVec3 targetPos(
        static_cast<JPH::Real>(pos[0]),
        static_cast<JPH::Real>(pos[1]),
        static_cast<JPH::Real>(pos[2]));
    for (auto& kt : impl_->pendingKinematicTargets) {
        if (kt.bodyId == bodyId) {
            kt.pos = targetPos;
            kt.quat = q;
            return;
        }
    }
    impl_->pendingKinematicTargets.push_back(Impl::PendingKinematicTarget{bodyId, targetPos, q});
}

void JoltWorldBackend::step(std::uint32_t iterations, double dt) {
    if (impl_->dirtyOptimize) {
        impl_->physicsSystem.OptimizeBroadPhase();
        impl_->dirtyOptimize = false;
    }
    const float stepDt = static_cast<float>(dt > 0.0 ? dt : impl_->config.fixedTimeStepSeconds);
    const int subSteps = static_cast<int>(std::max<std::uint32_t>(1U, impl_->config.collisionSteps));
    if (iterations != 0U && !impl_->pendingKinematicTargets.empty()) {
        const float totalKinDt = std::max(1e-5f, stepDt * static_cast<float>(iterations));
        auto& bi = impl_->physicsSystem.GetBodyInterface();
        for (const auto& kt : impl_->pendingKinematicTargets) {
            bi.MoveKinematic(impl_->bodyIds[kt.bodyId - 1U], kt.pos, kt.quat, totalKinDt);
        }
        impl_->pendingKinematicTargets.clear();
    }
    for (std::uint32_t i = 0; i < iterations; ++i) {
        impl_->physicsSystem.Update(stepDt, subSteps, impl_->tempAllocator.get(), impl_->jobSystem.get());
        ++impl_->stepCount;
    }
    impl_->syncStates();
}

const ScBodyState3D* JoltWorldBackend::statesData() const noexcept {
    return impl_->cachedStates.data();
}

std::uint32_t JoltWorldBackend::bodyCount() const noexcept {
    return static_cast<std::uint32_t>(impl_->bodyIds.size());
}

const ScSoftBodyState3D* JoltWorldBackend::softBodyStatesData() const noexcept {
    return impl_->cachedSoftBodyStates.data();
}

std::uint32_t JoltWorldBackend::softBodyCount() const noexcept {
    return static_cast<std::uint32_t>(impl_->softBodyIds.size());
}

std::uint64_t JoltWorldBackend::stepCount() const noexcept {
    return impl_->stepCount;
}

// ============================================================================
// Box2dWorldBackend
// ============================================================================

struct Box2dWorldBackend::Impl {
    ScWorld2DConfig config{};
    b2WorldId worldId{b2_nullWorldId};
    std::vector<b2BodyId> bodyIds{};
    std::vector<ScBodyState2D> cachedStates{};
    std::uint64_t stepCount{0};

    void syncStates() {
        cachedStates.resize(bodyIds.size());
        for (std::size_t i = 0; i < bodyIds.size(); ++i) {
            const b2BodyId bid = bodyIds[i];
            ScBodyState2D& st = cachedStates[i];
            st.id = static_cast<std::uint32_t>(i + 1U);

            const b2Vec2 pos = b2Body_GetPosition(bid);
            const b2Rot rot = b2Body_GetRotation(bid);
            const b2Vec2 linVel = b2Body_GetLinearVelocity(bid);

            st.position[0] = pos.x;
            st.position[1] = pos.y;
            st.cosAngle = rot.c;
            st.sinAngle = rot.s;
            st.angleRad = b2Rot_GetAngle(rot);
            st.linearVelocity[0] = linVel.x;
            st.linearVelocity[1] = linVel.y;
            st.angularVelocity = b2Body_GetAngularVelocity(bid);
            st.awake = b2Body_IsAwake(bid);
        }
    }
};

Box2dWorldBackend::Box2dWorldBackend(const ScWorld2DConfig& cfg)
    : impl_(new Impl()) {
    impl_->config = cfg;
    b2WorldDef wd = b2DefaultWorldDef();
    wd.gravity = b2Vec2{static_cast<float>(cfg.gravityMps2[0]), static_cast<float>(cfg.gravityMps2[1])};
    impl_->worldId = b2CreateWorld(&wd);
}

Box2dWorldBackend::~Box2dWorldBackend() {
    if (impl_ != nullptr) {
        if (b2World_IsValid(impl_->worldId)) {
            b2DestroyWorld(impl_->worldId);
        }
        delete impl_;
        impl_ = nullptr;
    }
}

std::uint32_t Box2dWorldBackend::addBody(const ScBody2DDesc& desc) {
    b2BodyDef bd = b2DefaultBodyDef();
    bd.type = toBox2dMotion(desc.motionType);
    bd.position = b2Vec2{static_cast<float>(desc.position[0]), static_cast<float>(desc.position[1])};
    bd.rotation = b2MakeRot(static_cast<float>(desc.angleRad));
    bd.linearVelocity = b2Vec2{static_cast<float>(desc.linearVelocity[0]), static_cast<float>(desc.linearVelocity[1])};
    bd.angularVelocity = static_cast<float>(desc.angularVelocity);
    bd.linearDamping = static_cast<float>(std::max(0.0, desc.linearDamping));
    bd.angularDamping = static_cast<float>(std::max(0.0, desc.angularDamping));
    bd.gravityScale = static_cast<float>(desc.gravityScale);

    const b2BodyId bid = b2CreateBody(impl_->worldId, &bd);

    b2ShapeDef sd = b2DefaultShapeDef();
    sd.density = static_cast<float>(std::max(0.0, desc.density));
    sd.material.friction = static_cast<float>(std::clamp(desc.friction, 0.0, 2.0));
    sd.material.restitution = static_cast<float>(std::clamp(desc.restitution, 0.0, 1.0));

    switch (desc.shapeKind) {
    case 1: {
        b2Circle circle{};
        circle.radius = static_cast<float>(std::max(0.001, desc.radius));
        b2CreateCircleShape(bid, &sd, &circle);
        break;
    }
    case 2: {
        b2Capsule cap{};
        cap.center1 = b2Vec2{static_cast<float>(desc.pointA[0]), static_cast<float>(desc.pointA[1])};
        cap.center2 = b2Vec2{static_cast<float>(desc.pointB[0]), static_cast<float>(desc.pointB[1])};
        cap.radius = static_cast<float>(std::max(0.001, desc.radius));
        b2CreateCapsuleShape(bid, &sd, &cap);
        break;
    }
    case 3: {
        b2Segment seg{};
        seg.point1 = b2Vec2{static_cast<float>(desc.pointA[0]), static_cast<float>(desc.pointA[1])};
        seg.point2 = b2Vec2{static_cast<float>(desc.pointB[0]), static_cast<float>(desc.pointB[1])};
        b2CreateSegmentShape(bid, &sd, &seg);
        break;
    }
    case 0:
    default: {
        const b2Polygon box = b2MakeBox(
            static_cast<float>(std::max(0.001, desc.halfWidth)),
            static_cast<float>(std::max(0.001, desc.halfHeight)));
        b2CreatePolygonShape(bid, &sd, &box);
        break;
    }
    }

    impl_->bodyIds.push_back(bid);
    impl_->syncStates();
    return static_cast<std::uint32_t>(impl_->bodyIds.size());
}

void Box2dWorldBackend::setVelocity(std::uint32_t bodyId, const double* linear, double angular) {
    if (bodyId == 0 || bodyId > impl_->bodyIds.size()) {
        throw std::out_of_range("PhysicsWorld2D::setVelocity: invalid body id");
    }
    const b2BodyId bid = impl_->bodyIds[bodyId - 1U];
    b2Body_SetLinearVelocity(bid, b2Vec2{static_cast<float>(linear[0]), static_cast<float>(linear[1])});
    b2Body_SetAngularVelocity(bid, static_cast<float>(angular));
}

void Box2dWorldBackend::applyImpulse(std::uint32_t bodyId, const double* impulse) {
    if (bodyId == 0 || bodyId > impl_->bodyIds.size()) {
        throw std::out_of_range("PhysicsWorld2D::applyImpulse: invalid body id");
    }
    b2Body_ApplyLinearImpulseToCenter(
        impl_->bodyIds[bodyId - 1U],
        b2Vec2{static_cast<float>(impulse[0]), static_cast<float>(impulse[1])}, true);
}

void Box2dWorldBackend::setTransform(std::uint32_t bodyId, const double* pos, double angleRad) {
    if (bodyId == 0 || bodyId > impl_->bodyIds.size()) {
        throw std::out_of_range("PhysicsWorld2D::setTransform: invalid body id");
    }
    b2Body_SetTransform(
        impl_->bodyIds[bodyId - 1U],
        b2Vec2{static_cast<float>(pos[0]), static_cast<float>(pos[1])},
        b2MakeRot(static_cast<float>(angleRad)));
}

void Box2dWorldBackend::step(std::uint32_t iterations, double dt) {
    const float stepDt = static_cast<float>(dt > 0.0 ? dt : impl_->config.fixedTimeStepSeconds);
    const int subSteps = static_cast<int>(std::max<std::uint32_t>(1U, impl_->config.subStepCount));
    for (std::uint32_t i = 0; i < iterations; ++i) {
        b2World_Step(impl_->worldId, stepDt, subSteps);
        ++impl_->stepCount;
    }
    impl_->syncStates();
}

const ScBodyState2D* Box2dWorldBackend::statesData() const noexcept {
    return impl_->cachedStates.data();
}

std::uint32_t Box2dWorldBackend::bodyCount() const noexcept {
    return static_cast<std::uint32_t>(impl_->bodyIds.size());
}

std::uint64_t Box2dWorldBackend::stepCount() const noexcept {
    return impl_->stepCount;
}

bool scIpcIsStepCollisionFree(const double* verticesT0,
                              const double* verticesT1,
                              std::size_t vertexCount,
                              const std::uint32_t* triangleIndices,
                              std::size_t triangleCount,
                              double minDistance) {
    if (verticesT0 == nullptr || verticesT1 == nullptr || triangleIndices == nullptr ||
        vertexCount < 3U || triangleCount < 1U) {
        return true;
    }
    Eigen::MatrixXd V0(static_cast<Eigen::Index>(vertexCount), 3);
    Eigen::MatrixXd V1(static_cast<Eigen::Index>(vertexCount), 3);
    for (std::size_t i = 0; i < vertexCount; ++i) {
        const auto row = static_cast<Eigen::Index>(i);
        V0(row, 0) = verticesT0[i * 3U + 0U];
        V0(row, 1) = verticesT0[i * 3U + 1U];
        V0(row, 2) = verticesT0[i * 3U + 2U];
        V1(row, 0) = verticesT1[i * 3U + 0U];
        V1(row, 1) = verticesT1[i * 3U + 1U];
        V1(row, 2) = verticesT1[i * 3U + 2U];
    }
    Eigen::MatrixXi F(static_cast<Eigen::Index>(triangleCount), 3);
    for (std::size_t t = 0; t < triangleCount; ++t) {
        const auto row = static_cast<Eigen::Index>(t);
        F(row, 0) = static_cast<int>(triangleIndices[t * 3U + 0U]);
        F(row, 1) = static_cast<int>(triangleIndices[t * 3U + 1U]);
        F(row, 2) = static_cast<int>(triangleIndices[t * 3U + 2U]);
    }
    Eigen::MatrixXi E(static_cast<Eigen::Index>(triangleCount) * 3, 2);
    for (std::size_t t = 0; t < triangleCount; ++t) {
        const auto r = static_cast<Eigen::Index>(t);
        E(r * 3 + 0, 0) = F(r, 0); E(r * 3 + 0, 1) = F(r, 1);
        E(r * 3 + 1, 0) = F(r, 1); E(r * 3 + 1, 1) = F(r, 2);
        E(r * 3 + 2, 0) = F(r, 2); E(r * 3 + 2, 1) = F(r, 0);
    }
    const ipc::CollisionMesh mesh(V0, E, F);
    return ipc::is_step_collision_free(mesh, V0, V1, minDistance);
}

// ============================================================================
// NVIDIA Flow 2 Backend
// ============================================================================

namespace {
void nvFlowPrintError(const char* str, void* /*userdata*/) {
    if (str && str[0] != '\0') {
        // Keep stderr clean on expected probe fallback; errors throw std::runtime_error if fatal
    }
}
void nvFlowLogPrint(NvFlowLogLevel /*level*/, const char* /*format*/, ...) {}
} // namespace

struct NvFlowWorldBackend::Impl {
    ScFluidWorld3DConfig cfg{};
    NvFlowLoader loader{};
    NvFlowDeviceManager* deviceManager{nullptr};
    NvFlowDevice* device{nullptr};
    NvFlowDeviceQueue* deviceQueue{nullptr};
    NvFlowContextInterface contextInterface{};
    NvFlowGrid* grid{nullptr};
    NvFlowGridParamsNamed* gridParamsNamed{nullptr};
    bool gpuBackend{false};

    double simTime{0.0};
    NvFlowUint64 version{1ULL};

    std::vector<NvFlowGridEmitterSphereParams> sphereEmitters;
    std::vector<NvFlowGridEmitterBoxParams> boxEmitters;

    // Latest NanoVDB readback snapshots (raw NanoVDB bytes)
    struct alignas(32) AlignedChunk32 {
        std::array<std::uint8_t, 32> bytes{};
    };
    struct AlignedBuffer32 {
        std::vector<AlignedChunk32> chunks{};
        std::size_t byteSize{0};
        void assign(const std::uint8_t* src, std::size_t n) {
            byteSize = n;
            chunks.resize((n + 31U) / 32U);
            if (n > 0U && src != nullptr) {
                std::memcpy(chunks.data(), src, n);
            }
        }
        [[nodiscard]] const std::uint8_t* data() const noexcept {
            return chunks.empty() ? nullptr : reinterpret_cast<const std::uint8_t*>(chunks.data());
        }
        [[nodiscard]] std::size_t size() const noexcept { return byteSize; }
    };
    AlignedBuffer32 smokeNanoVdb;
    AlignedBuffer32 temperatureNanoVdb;
    AlignedBuffer32 burnNanoVdb;
    AlignedBuffer32 fuelNanoVdb;

    // Scratch buffers returned by readbackVoxelGrid()
    mutable std::vector<float> denseSmoke;
    mutable std::vector<float> denseTemperature;
    mutable std::vector<float> denseBurn;
    mutable std::vector<float> denseFuel;

    ~Impl() {
        if (gridParamsNamed && loader.gridParamsInterface.destroyGridParamsNamed) {
            loader.gridParamsInterface.destroyGridParamsNamed(gridParamsNamed);
            gridParamsNamed = nullptr;
        }
        if (grid && deviceQueue && loader.gridInterface.destroyGrid && loader.deviceInterface.getContext) {
            NvFlowContext* ctx = loader.deviceInterface.getContext(deviceQueue);
            loader.gridInterface.destroyGrid(ctx, grid);
            grid = nullptr;
        }
        if (device && deviceManager && loader.deviceInterface.destroyDevice) {
            if (deviceQueue && loader.deviceInterface.waitIdle) {
                loader.deviceInterface.waitIdle(deviceQueue);
            }
            loader.deviceInterface.destroyDevice(deviceManager, device);
            device = nullptr;
        }
        if (deviceManager && loader.deviceInterface.destroyDeviceManager) {
            loader.deviceInterface.destroyDeviceManager(deviceManager);
            deviceManager = nullptr;
        }
        NvFlowLoaderDestroy(&loader);
    }
};

NvFlowWorldBackend::NvFlowWorldBackend(const ScFluidWorld3DConfig& cfg)
    : impl_(new Impl()) {
    impl_->cfg = cfg;
    const std::string flowLib = std::string(STUCANVAS_NVFLOW_LIB_DIR) + "/libnvflow.so";
    const std::string extLib = std::string(STUCANVAS_NVFLOW_LIB_DIR) + "/libnvflowext.so";

    auto tryInitApi = [&](NvFlowContextApi api) -> bool {
        if (impl_->loader.module_nvflow || impl_->loader.module_nvflowext) {
            NvFlowLoaderDestroy(&impl_->loader);
        }
        std::memset(&impl_->loader, 0, sizeof(impl_->loader));
        NvFlowLoaderInitDeviceAPICustom(
            &impl_->loader,
            nvFlowPrintError,
            nullptr,
            api,
            nullptr,
            flowLib.c_str(),
            nullptr,
            extLib.c_str());
        if (!impl_->loader.module_nvflow || !impl_->loader.module_nvflowext) {
            return false;
        }
        impl_->deviceManager = impl_->loader.deviceInterface.createDeviceManager(NV_FLOW_FALSE, nullptr, 0U);
        if (!impl_->deviceManager) {
            return false;
        }
        NvFlowDeviceDesc devDesc = {};
        devDesc.deviceIndex = 0U;
        devDesc.enableExternalUsage = NV_FLOW_FALSE;
        devDesc.logPrint = nvFlowLogPrint;
        impl_->device = impl_->loader.deviceInterface.createDevice(impl_->deviceManager, &devDesc);
        if (!impl_->device) {
            impl_->loader.deviceInterface.destroyDeviceManager(impl_->deviceManager);
            impl_->deviceManager = nullptr;
            return false;
        }
        impl_->deviceQueue = impl_->loader.deviceInterface.getDeviceQueue(impl_->device);
        NvFlowContextInterface_duplicate(
            &impl_->contextInterface,
            impl_->loader.deviceInterface.getContextInterface(impl_->deviceQueue));
        NvFlowContext* ctx = impl_->loader.deviceInterface.getContext(impl_->deviceQueue);

        NvFlowGridDesc gridDesc = NvFlowGridDesc_default;
        gridDesc.maxLocations = std::max<NvFlowUint>(256U, cfg.maxBlocks);
        impl_->grid = impl_->loader.gridInterface.createGrid(
            &impl_->contextInterface,
            ctx,
            impl_->loader.opList_orig,
            impl_->loader.extOpList_orig,
            &gridDesc);
        if (!impl_->grid) {
            if (impl_->device && impl_->loader.deviceInterface.destroyDevice) {
                impl_->loader.deviceInterface.destroyDevice(impl_->deviceManager, impl_->device);
                impl_->device = nullptr;
            }
            impl_->deviceQueue = nullptr;
            if (impl_->deviceManager && impl_->loader.deviceInterface.destroyDeviceManager) {
                impl_->loader.deviceInterface.destroyDeviceManager(impl_->deviceManager);
                impl_->deviceManager = nullptr;
            }
            NvFlowLoaderDestroy(&impl_->loader);
            std::memset(&impl_->loader, 0, sizeof(impl_->loader));
            return false;
        }
        impl_->gridParamsNamed = impl_->loader.gridParamsInterface.createGridParamsNamed("stucanvasFlow");
        impl_->gpuBackend = (api == eNvFlowContextApi_vulkan);
        return true;
    };

    bool ok = false;
    if (cfg.preferGpu) {
        ok = tryInitApi(eNvFlowContextApi_vulkan);
    }
    if (!ok) {
        ok = tryInitApi(eNvFlowContextApi_cpu);
    }
    if (!ok) {
        delete impl_;
        impl_ = nullptr;
        throw std::runtime_error("NvFlowWorldBackend: failed to initialize NVIDIA Flow 2 (Vulkan and CPU)");
    }
}

NvFlowWorldBackend::~NvFlowWorldBackend() {
    delete impl_;
    impl_ = nullptr;
}

static NvFlowGridEmitterSphereParams makeFlowSphereEmitter(const ScFluidSphereEmitterDesc& d, NvFlowUint64 luid) {
    NvFlowGridEmitterSphereParams p = NvFlowEmitterSphereParams_default;
    p.luid = luid;
    p.enabled = d.enabled ? NV_FLOW_TRUE : NV_FLOW_FALSE;
    p.position = {static_cast<float>(d.position[0]), static_cast<float>(d.position[1]), static_cast<float>(d.position[2])};
    p.radius = static_cast<float>(std::max(1e-4, d.radius));
    p.radiusIsWorldSpace = NV_FLOW_TRUE;
    p.velocity = {static_cast<float>(d.velocity[0]), static_cast<float>(d.velocity[1]), static_cast<float>(d.velocity[2])};
    p.velocityIsWorldSpace = NV_FLOW_TRUE;
    p.temperature = static_cast<float>(d.temperature);
    p.fuel = static_cast<float>(d.fuel);
    p.smoke = static_cast<float>(d.smoke);
    p.coupleRateVelocity = static_cast<float>(d.coupleRateVelocity);
    p.coupleRateTemperature = static_cast<float>(d.coupleRateTemperature);
    p.coupleRateFuel = static_cast<float>(d.coupleRateFuel);
    p.coupleRateSmoke = static_cast<float>(d.coupleRateSmoke);
    return p;
}

static NvFlowGridEmitterBoxParams makeFlowBoxEmitter(const ScFluidBoxEmitterDesc& d, NvFlowUint64 luid) {
    NvFlowGridEmitterBoxParams p = NvFlowEmitterBoxParams_default;
    p.luid = luid;
    p.enabled = d.enabled ? NV_FLOW_TRUE : NV_FLOW_FALSE;
    p.position = {static_cast<float>(d.position[0]), static_cast<float>(d.position[1]), static_cast<float>(d.position[2])};
    p.halfSize = {static_cast<float>(std::max(1e-4, d.halfSize[0])),
                  static_cast<float>(std::max(1e-4, d.halfSize[1])),
                  static_cast<float>(std::max(1e-4, d.halfSize[2]))};
    p.velocity = {static_cast<float>(d.velocity[0]), static_cast<float>(d.velocity[1]), static_cast<float>(d.velocity[2])};
    p.velocityIsWorldSpace = NV_FLOW_TRUE;
    p.temperature = static_cast<float>(d.temperature);
    p.fuel = static_cast<float>(d.fuel);
    p.smoke = static_cast<float>(d.smoke);
    p.coupleRateVelocity = static_cast<float>(d.coupleRateVelocity);
    p.coupleRateTemperature = static_cast<float>(d.coupleRateTemperature);
    p.coupleRateFuel = static_cast<float>(d.coupleRateFuel);
    p.coupleRateSmoke = static_cast<float>(d.coupleRateSmoke);
    return p;
}

std::uint32_t NvFlowWorldBackend::addSphereEmitter(const ScFluidSphereEmitterDesc& desc) {
    const std::uint32_t idx = static_cast<std::uint32_t>(impl_->sphereEmitters.size());
    impl_->sphereEmitters.push_back(makeFlowSphereEmitter(desc, 1000ULL + idx));
    return idx;
}

std::uint32_t NvFlowWorldBackend::addBoxEmitter(const ScFluidBoxEmitterDesc& desc) {
    const std::uint32_t idx = static_cast<std::uint32_t>(impl_->boxEmitters.size());
    impl_->boxEmitters.push_back(makeFlowBoxEmitter(desc, 20000ULL + idx));
    return idx;
}

void NvFlowWorldBackend::updateSphereEmitter(std::uint32_t emitterId, const ScFluidSphereEmitterDesc& desc) {
    if (emitterId >= impl_->sphereEmitters.size()) {
        throw std::out_of_range("NvFlowWorldBackend::updateSphereEmitter: invalid emitter id");
    }
    impl_->sphereEmitters[emitterId] = makeFlowSphereEmitter(desc, 1000ULL + emitterId);
}

void NvFlowWorldBackend::updateBoxEmitter(std::uint32_t emitterId, const ScFluidBoxEmitterDesc& desc) {
    if (emitterId >= impl_->boxEmitters.size()) {
        throw std::out_of_range("NvFlowWorldBackend::updateBoxEmitter: invalid emitter id");
    }
    impl_->boxEmitters[emitterId] = makeFlowBoxEmitter(desc, 20000ULL + emitterId);
}

void NvFlowWorldBackend::step(double dt) {
    const double safeDt = (std::isfinite(dt) && dt > 0.0) ? dt : (1.0 / 60.0);
    const float clampedDt = static_cast<float>(std::clamp(safeDt, 1e-4, 0.1));
    NvFlowGridSimulateLayerParams simParams = NvFlowGridSimulateLayerParams_default;
    simParams.densityCellSize = static_cast<float>(std::max(1e-3, impl_->cfg.cellSizeMeters));
    simParams.advection.combustionEnabled = impl_->cfg.combustionEnabled ? NV_FLOW_TRUE : NV_FLOW_FALSE;
    simParams.advection.buoyancyPerTemp = static_cast<float>(impl_->cfg.buoyancyPerTemp);
    simParams.advection.buoyancyPerSmoke = static_cast<float>(impl_->cfg.buoyancyPerSmoke);
    simParams.advection.coolingRate = static_cast<float>(impl_->cfg.coolingRate);
    simParams.advection.ignitionTemp = static_cast<float>(impl_->cfg.ignitionTemp);
    simParams.advection.burnPerTemp = static_cast<float>(impl_->cfg.burnPerTemp);
    simParams.advection.fuelPerBurn = static_cast<float>(impl_->cfg.fuelPerBurn);
    simParams.advection.tempPerBurn = static_cast<float>(impl_->cfg.tempPerBurn);
    simParams.advection.smokePerBurn = static_cast<float>(impl_->cfg.smokePerBurn);
    simParams.advection.divergencePerBurn = static_cast<float>(impl_->cfg.divergencePerBurn);
    simParams.advection.gravity = {
        static_cast<float>(impl_->cfg.gravityMps2[0]),
        static_cast<float>(impl_->cfg.gravityMps2[1]),
        static_cast<float>(impl_->cfg.gravityMps2[2])};
    simParams.vorticity.enabled = (impl_->cfg.vorticityStrength > 0.0) ? NV_FLOW_TRUE : NV_FLOW_FALSE;
    simParams.vorticity.forceScale = static_cast<float>(impl_->cfg.vorticityStrength);
    simParams.nanoVdbExport.enabled = NV_FLOW_TRUE;
    simParams.nanoVdbExport.readbackEnabled = NV_FLOW_TRUE;
    simParams.nanoVdbExport.temperatureEnabled = NV_FLOW_TRUE;
    simParams.nanoVdbExport.fuelEnabled = NV_FLOW_TRUE;
    simParams.nanoVdbExport.burnEnabled = NV_FLOW_TRUE;
    simParams.nanoVdbExport.smokeEnabled = NV_FLOW_TRUE;

    NvFlowGridSimulateLayerParams* pSim = &simParams;
    std::vector<NvFlowGridEmitterSphereParams*> spherePtrs;
    spherePtrs.reserve(impl_->sphereEmitters.size());
    for (auto& s : impl_->sphereEmitters) spherePtrs.push_back(&s);
    std::vector<NvFlowGridEmitterBoxParams*> boxPtrs;
    boxPtrs.reserve(impl_->boxEmitters.size());
    for (auto& b : impl_->boxEmitters) boxPtrs.push_back(&b);

    std::vector<NvFlowDatabaseTypeSnapshot> typeSnapshots;
    typeSnapshots.push_back({impl_->version, &NvFlowGridSimulateLayerParams_NvFlowReflectDataType, reinterpret_cast<NvFlowUint8**>(&pSim), 1ULL});
    if (!spherePtrs.empty()) {
        typeSnapshots.push_back({impl_->version, &NvFlowGridEmitterSphereParams_NvFlowReflectDataType, reinterpret_cast<NvFlowUint8**>(spherePtrs.data()), spherePtrs.size()});
    }
    if (!boxPtrs.empty()) {
        typeSnapshots.push_back({impl_->version, &NvFlowGridEmitterBoxParams_NvFlowReflectDataType, reinterpret_cast<NvFlowUint8**>(boxPtrs.data()), boxPtrs.size()});
    }

    NvFlowDatabaseSnapshot dbSnap{impl_->version, typeSnapshots.data(), typeSnapshots.size()};
    NvFlowGridParamsDescSnapshot commitSnap{dbSnap, impl_->simTime, clampedDt, NV_FLOW_FALSE, nullptr, 0ULL};

    NvFlowGridParams* gridParams = impl_->loader.gridParamsInterface.mapGridParamsNamed(impl_->gridParamsNamed);
    impl_->loader.gridParamsInterface.commitParams(gridParams, &commitSnap);

    NvFlowGridParamsDesc gridParamsDesc = {};
    NvFlowGridParamsSnapshot* paramsSnapshot = impl_->loader.gridParamsInterface.getParamsSnapshot(gridParams, impl_->simTime, 0ULL);
    if (paramsSnapshot != nullptr && impl_->loader.gridParamsInterface.mapParamsDesc(gridParams, paramsSnapshot, &gridParamsDesc)) {
        NvFlowContext* ctx = impl_->loader.deviceInterface.getContext(impl_->deviceQueue);
        impl_->loader.gridInterface.simulate(ctx, impl_->grid, &gridParamsDesc, NV_FLOW_FALSE);

        NvFlowGridRenderData renderData = {};
        impl_->loader.gridInterface.getRenderData(ctx, impl_->grid, &renderData);

        NvFlowUint64 flushedFrameId = 0ULL;
        if (impl_->loader.deviceInterface.flush(impl_->deviceQueue, &flushedFrameId, nullptr, nullptr) != 0) {
            impl_->loader.gridParamsInterface.unmapParamsDesc(gridParams, paramsSnapshot);
            throw std::runtime_error("NvFlowWorldBackend::step: device flush failed");
        }
        impl_->loader.deviceInterface.waitForFrame(impl_->deviceQueue, flushedFrameId);

        auto copyReadback = [](const NvFlowUint8* src, NvFlowUint64 sz, Impl::AlignedBuffer32& dst) {
            if (src != nullptr && sz > 0ULL) {
                dst.assign(src, static_cast<std::size_t>(sz));
            }
        };
        if (renderData.nanoVdb.readbacks != nullptr && renderData.nanoVdb.readbackCount > 0ULL) {
            const auto& rb = renderData.nanoVdb.readbacks[renderData.nanoVdb.readbackCount - 1ULL];
            copyReadback(rb.smokeNanoVdbReadback, rb.smokeNanoVdbReadbackSize, impl_->smokeNanoVdb);
            copyReadback(rb.temperatureNanoVdbReadback, rb.temperatureNanoVdbReadbackSize, impl_->temperatureNanoVdb);
            copyReadback(rb.burnNanoVdbReadback, rb.burnNanoVdbReadbackSize, impl_->burnNanoVdb);
            copyReadback(rb.fuelNanoVdbReadback, rb.fuelNanoVdbReadbackSize, impl_->fuelNanoVdb);
        }
        impl_->loader.gridParamsInterface.unmapParamsDesc(gridParams, paramsSnapshot);
    } else {
        std::fprintf(stderr, "[NvFlow] mapParamsDesc failed: snap=%p\n", (void*)paramsSnapshot);
    }
    impl_->simTime += static_cast<double>(clampedDt);
    impl_->version++;
}

ScFluidVoxelGrid NvFlowWorldBackend::readbackVoxelGrid(std::uint32_t maxDim) const {
    ScFluidVoxelGrid out{};
    out.cellSizeMeters = impl_->cfg.cellSizeMeters;
    out.activeBlockCount = activeBlockCount();

    auto asGrid = [](const Impl::AlignedBuffer32& bytes) -> const nanovdb::FloatGrid* {
        if (bytes.size() < sizeof(nanovdb::GridData)) return nullptr;
        const auto* g = reinterpret_cast<const nanovdb::FloatGrid*>(bytes.data());
        if (!g->isValid()) return nullptr;
        return g;
    };
    const nanovdb::FloatGrid* gSmoke = asGrid(impl_->smokeNanoVdb);
    const nanovdb::FloatGrid* gTemp = asGrid(impl_->temperatureNanoVdb);
    const nanovdb::FloatGrid* gBurn = asGrid(impl_->burnNanoVdb);
    const nanovdb::FloatGrid* gFuel = asGrid(impl_->fuelNanoVdb);

    bool hasBounds = false;
    nanovdb::Vec3d bMin(0.0), bMax(0.0);
    auto accumBounds = [&](const nanovdb::FloatGrid* g) {
        if (!g) return;
        const auto wb = g->worldBBox();
        if (wb.empty()) return;
        if (!hasBounds) {
            bMin = wb.min();
            bMax = wb.max();
            hasBounds = true;
        } else {
            for (int k = 0; k < 3; ++k) {
                bMin[k] = std::min(bMin[k], wb.min()[k]);
                bMax[k] = std::max(bMax[k], wb.max()[k]);
            }
        }
    };
    accumBounds(gSmoke);
    accumBounds(gTemp);
    accumBounds(gBurn);
    accumBounds(gFuel);

    if (!hasBounds) {
        return out;
    }

    const double cs = std::max(1e-4, impl_->cfg.cellSizeMeters);
    const double spanX = std::max(cs, bMax[0] - bMin[0]);
    const double spanY = std::max(cs, bMax[1] - bMin[1]);
    const double spanZ = std::max(cs, bMax[2] - bMin[2]);
    std::uint32_t nx = std::max<std::uint32_t>(1U, static_cast<std::uint32_t>(std::ceil(spanX / cs)));
    std::uint32_t ny = std::max<std::uint32_t>(1U, static_cast<std::uint32_t>(std::ceil(spanY / cs)));
    std::uint32_t nz = std::max<std::uint32_t>(1U, static_cast<std::uint32_t>(std::ceil(spanZ / cs)));

    const std::uint32_t clampedMax = std::clamp<std::uint32_t>(maxDim, 8U, 512U);
    const std::uint32_t peak = std::max({nx, ny, nz});
    if (peak > clampedMax) {
        const double s = static_cast<double>(clampedMax) / static_cast<double>(peak);
        nx = std::max<std::uint32_t>(1U, static_cast<std::uint32_t>(std::round(nx * s)));
        ny = std::max<std::uint32_t>(1U, static_cast<std::uint32_t>(std::round(ny * s)));
        nz = std::max<std::uint32_t>(1U, static_cast<std::uint32_t>(std::round(nz * s)));
    }

    const std::size_t total = static_cast<std::size_t>(nx) * ny * nz;
    impl_->denseSmoke.assign(total, 0.0f);
    impl_->denseTemperature.assign(total, 0.0f);
    impl_->denseBurn.assign(total, 0.0f);
    impl_->denseFuel.assign(total, 0.0f);

    auto sampleChannel = [&](const nanovdb::FloatGrid* g, std::vector<float>& dst) {
        if (!g) return;
        auto acc = g->getAccessor();
        for (std::uint32_t z = 0; z < nz; ++z) {
            const double wz = bMin[2] + (static_cast<double>(z) + 0.5) * spanZ / nz;
            for (std::uint32_t y = 0; y < ny; ++y) {
                const double wy = bMin[1] + (static_cast<double>(y) + 0.5) * spanY / ny;
                for (std::uint32_t x = 0; x < nx; ++x) {
                    const double wx = bMin[0] + (static_cast<double>(x) + 0.5) * spanX / nx;
                    const nanovdb::Vec3d idxPos = g->worldToIndex(nanovdb::Vec3d(wx, wy, wz));
                    const int ix = static_cast<int>(std::floor(idxPos[0]));
                    const int iy = static_cast<int>(std::floor(idxPos[1]));
                    const int iz = static_cast<int>(std::floor(idxPos[2]));
                    const float fx = static_cast<float>(idxPos[0] - ix);
                    const float fy = static_cast<float>(idxPos[1] - iy);
                    const float fz = static_cast<float>(idxPos[2] - iz);
                    auto gv = [&](int dx, int dy, int dz) noexcept {
                        return std::max(0.0f, acc.getValue(nanovdb::Coord(ix + dx, iy + dy, iz + dz)));
                    };
                    const float c00 = gv(0, 0, 0) * (1.0f - fx) + gv(1, 0, 0) * fx;
                    const float c10 = gv(0, 1, 0) * (1.0f - fx) + gv(1, 1, 0) * fx;
                    const float c01 = gv(0, 0, 1) * (1.0f - fx) + gv(1, 0, 1) * fx;
                    const float c11 = gv(0, 1, 1) * (1.0f - fx) + gv(1, 1, 1) * fx;
                    const float c0 = c00 * (1.0f - fy) + c10 * fy;
                    const float c1 = c01 * (1.0f - fy) + c11 * fy;
                    const std::size_t flat = (static_cast<std::size_t>(z) * ny + y) * nx + x;
                    dst[flat] = c0 * (1.0f - fz) + c1 * fz;
                }
            }
        }
    };

    sampleChannel(gSmoke, impl_->denseSmoke);
    sampleChannel(gTemp, impl_->denseTemperature);
    sampleChannel(gBurn, impl_->denseBurn);
    sampleChannel(gFuel, impl_->denseFuel);

    out.width = nx;
    out.height = ny;
    out.depth = nz;
    for (int k = 0; k < 3; ++k) {
        out.boundsMin[k] = bMin[k];
        out.boundsMax[k] = bMax[k];
    }
    out.voxelCount = total;
    out.smoke = impl_->denseSmoke.data();
    out.temperature = impl_->denseTemperature.data();
    out.burn = impl_->denseBurn.data();
    out.fuel = impl_->denseFuel.data();
    return out;
}

std::uint32_t NvFlowWorldBackend::activeBlockCount() const noexcept {
    if (!impl_ || !impl_->grid || !impl_->loader.gridInterface.getActiveBlockCount) {
        return 0U;
    }
    return impl_->loader.gridInterface.getActiveBlockCount(impl_->grid);
}

bool NvFlowWorldBackend::usingGpuBackend() const noexcept {
    return impl_ != nullptr && impl_->gpuBackend;
}

} // namespace stucanvas::physics::detail
