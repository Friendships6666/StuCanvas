#include "physics_backends.h"

#include <Jolt/Jolt.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

#include <box2d/box2d.h>

#include <algorithm>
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
    std::uint64_t stepCount{0};
    bool dirtyOptimize{true};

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
            for (int col = 0; col < 4; ++col) {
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
    }
};

JoltWorldBackend::JoltWorldBackend(const ScWorld3DConfig& cfg)
    : impl_(new Impl()) {
    ensureJoltInitialized();
    impl_->config = cfg;
    impl_->tempAllocator = std::make_unique<JPH::TempAllocatorImpl>(10U * 1024U * 1024U);
    const unsigned int hwThreads = std::max(1u, std::thread::hardware_concurrency());
    const unsigned int workers = (cfg.workerThreads == 0)
        ? std::max(1u, hwThreads - 1u)
        : cfg.workerThreads;
    impl_->jobSystem = std::make_unique<JPH::JobSystemThreadPool>(
        JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers, static_cast<int>(workers));

    const JPH::uint maxBodies = std::max<JPH::uint>(64u, cfg.maxBodies);
    impl_->physicsSystem.Init(
        maxBodies, 0, maxBodies * 2u, maxBodies,
        impl_->broadPhaseLayerInterface,
        impl_->objectVsBroadPhaseFilter,
        impl_->objectLayerPairFilter);
    impl_->physicsSystem.SetGravity(JPH::Vec3(
        static_cast<float>(cfg.gravity[0]),
        static_cast<float>(cfg.gravity[1]),
        static_cast<float>(cfg.gravity[2])));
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
        JPH::RVec3(desc.position[0], desc.position[1], desc.position[2]),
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
    if (desc.motionType == 1 && desc.mass > 0.0) {
        bcs.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        bcs.mMassPropertiesOverride.mMass = static_cast<float>(desc.mass);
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
    const float dt = static_cast<float>(std::max(1e-5, impl_->config.fixedTimeStep));
    impl_->physicsSystem.GetBodyInterface().MoveKinematic(
        impl_->bodyIds[bodyId - 1U], JPH::RVec3(pos[0], pos[1], pos[2]), q, dt);
}

void JoltWorldBackend::step(std::uint32_t iterations, double dt) {
    if (impl_->dirtyOptimize) {
        impl_->physicsSystem.OptimizeBroadPhase();
        impl_->dirtyOptimize = false;
    }
    const float stepDt = static_cast<float>(dt > 0.0 ? dt : impl_->config.fixedTimeStep);
    const int subSteps = static_cast<int>(std::max<std::uint32_t>(1U, impl_->config.collisionSteps));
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
    wd.gravity = b2Vec2{static_cast<float>(cfg.gravity[0]), static_cast<float>(cfg.gravity[1])};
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
    const float stepDt = static_cast<float>(dt > 0.0 ? dt : impl_->config.fixedTimeStep);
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

} // namespace stucanvas::physics::detail
