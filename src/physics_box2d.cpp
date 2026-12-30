#include "physics_solvers.h"

#include <box2d/box2d.h>
#include <box2d/constants.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>


namespace stucanvas::storm::detail {

namespace {
// Convert the public SI angle once. Box2D's deterministic trigonometric
// approximations otherwise bias initial poses and joint reference frames.
b2Rot rotationFromRadians(double radians) noexcept {
    return {static_cast<float>(std::cos(radians)), static_cast<float>(std::sin(radians))};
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

// ============================================================================
// Box2dWorldBackend
// ============================================================================

struct Box2dWorldBackend::Impl {
    ScWorld2DConfig config{};
    b2WorldId worldId{b2_nullWorldId};
    std::vector<b2BodyId> bodyIds{};
    std::vector<ScBodyState2D> cachedStates{};
    std::uint64_t stepCount{0};
    std::uint32_t jointCount{0};

    void syncOneBody(std::size_t i) {
        if (i >= cachedStates.size()) cachedStates.resize(bodyIds.size());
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
        st.angleRad = std::atan2(st.sinAngle, st.cosAngle);
        st.linearVelocity[0] = linVel.x;
        st.linearVelocity[1] = linVel.y;
        st.angularVelocity = b2Body_GetAngularVelocity(bid);
        if (!b2IsValidVec2(pos) || !b2IsValidVec2(linVel) || !b2IsValidRot(rot) ||
            !std::isfinite(st.angularVelocity))
            throw std::runtime_error("Box2D: invalid rigid body state");
        st.awake = b2Body_IsAwake(bid);
    }

    void syncStates() {
        cachedStates.resize(bodyIds.size());
        for (std::size_t i = 0; i < bodyIds.size(); ++i) {
            syncOneBody(i);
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
    const auto finite = [](double x) { return std::isfinite(static_cast<float>(x)); };
    const auto positive = [&](double x) { return finite(x) && static_cast<float>(x)>0; };
    if (desc.motionType>2 || desc.shapeKind>3 ||
        !finite(desc.position[0]) || !finite(desc.position[1]) || !finite(desc.angleRad) ||
        !finite(desc.linearVelocity[0]) || !finite(desc.linearVelocity[1]) || !finite(desc.angularVelocity) ||
        !finite(desc.linearDamping) || desc.linearDamping<0 || !finite(desc.angularDamping) || desc.angularDamping<0 ||
        !finite(desc.gravityScale) || !finite(desc.density) || desc.density<0 ||
        !finite(desc.friction) || desc.friction<0 || !(desc.restitution>=0 && desc.restitution<=1))
        throw std::invalid_argument("Box2D: invalid body parameter");
    if (desc.motionType==1 && (!positive(desc.density) || desc.shapeKind==3))
        throw std::invalid_argument("Box2D: dynamic body needs positive density and a shape with area");
    if (desc.shapeKind==0 && (!positive(desc.halfWidth) || !positive(desc.halfHeight)))
        throw std::invalid_argument("Box2D: invalid box half extents");
    if ((desc.shapeKind==1 || desc.shapeKind==2) && !positive(desc.radius))
        throw std::invalid_argument("Box2D: invalid circle/capsule radius");
    if (desc.shapeKind == 2 || desc.shapeKind == 3) {
        const b2Vec2 a{static_cast<float>(desc.pointA[0]), static_cast<float>(desc.pointA[1])};
        const b2Vec2 b{static_cast<float>(desc.pointB[0]), static_cast<float>(desc.pointB[1])};
        const float lengthSq = b2DistanceSquared(a, b);
        if (!std::isfinite(lengthSq) || lengthSq <= B2_LINEAR_SLOP * B2_LINEAR_SLOP)
            throw std::invalid_argument("Box2D: capsule/segment endpoints must exceed the solver's linear slop");
    }
    b2BodyDef bd = b2DefaultBodyDef();
    bd.type = toBox2dMotion(desc.motionType);
    bd.position = b2Vec2{static_cast<float>(desc.position[0]), static_cast<float>(desc.position[1])};
    bd.rotation = rotationFromRadians(desc.angleRad);
    bd.linearVelocity = b2Vec2{static_cast<float>(desc.linearVelocity[0]), static_cast<float>(desc.linearVelocity[1])};
    bd.angularVelocity = static_cast<float>(desc.angularVelocity);
    bd.linearDamping = static_cast<float>(std::max(0.0, desc.linearDamping));
    bd.angularDamping = static_cast<float>(std::max(0.0, desc.angularDamping));
    bd.gravityScale = static_cast<float>(desc.gravityScale);

    const b2BodyId bid = b2CreateBody(impl_->worldId, &bd);

    if (B2_IS_NULL(bid)) throw std::runtime_error("Box2D: body creation failed");
    b2ShapeId shape = b2_nullShapeId;
    b2ShapeDef sd = b2DefaultShapeDef();
    sd.density = static_cast<float>(std::max(0.0, desc.density));
    sd.material.friction = static_cast<float>(desc.friction);
    sd.material.restitution = static_cast<float>(std::clamp(desc.restitution, 0.0, 1.0));

    switch (desc.shapeKind) {
    case 1: {
        b2Circle circle{};
        circle.radius = static_cast<float>(desc.radius);
        shape = b2CreateCircleShape(bid, &sd, &circle);
        break;
    }
    case 2: {
        b2Capsule cap{};
        cap.center1 = b2Vec2{static_cast<float>(desc.pointA[0]), static_cast<float>(desc.pointA[1])};
        cap.center2 = b2Vec2{static_cast<float>(desc.pointB[0]), static_cast<float>(desc.pointB[1])};
        cap.radius = static_cast<float>(desc.radius);
        shape = b2CreateCapsuleShape(bid, &sd, &cap);
        break;
    }
    case 3: {
        b2Segment seg{};
        seg.point1 = b2Vec2{static_cast<float>(desc.pointA[0]), static_cast<float>(desc.pointA[1])};
        seg.point2 = b2Vec2{static_cast<float>(desc.pointB[0]), static_cast<float>(desc.pointB[1])};
        shape = b2CreateSegmentShape(bid, &sd, &seg);
        break;
    }
    case 0:
    default: {
        const b2Polygon box = b2MakeBox(
            static_cast<float>(desc.halfWidth),
            static_cast<float>(desc.halfHeight));
        shape = b2CreatePolygonShape(bid, &sd, &box);
        break;
    }
    }

    if (B2_IS_NULL(shape)) {
        b2DestroyBody(bid);
        throw std::runtime_error("Box2D: shape creation failed");
    }
    if (desc.motionType == 1) {
        const float mass = b2Body_GetMass(bid);
        const float inertia = b2Body_GetRotationalInertia(bid);
        if (!positive(mass) || !positive(inertia) || !finite(1.0/mass) || !finite(1.0/inertia)) {
            b2DestroyBody(bid);
            throw std::invalid_argument("Box2D: mass or rotational inertia outside solver precision");
        }
    }
    impl_->bodyIds.push_back(bid);
    impl_->syncOneBody(impl_->bodyIds.size() - 1U);
    return static_cast<std::uint32_t>(impl_->bodyIds.size());
}

void Box2dWorldBackend::setVelocity(std::uint32_t bodyId, const double* linear, double angular) {
    if (bodyId == 0 || bodyId > impl_->bodyIds.size()) {
        throw std::out_of_range("PhysicsWorld2D::setVelocity: invalid body id");
    }
    if (!linear || !std::isfinite(linear[0]) || !std::isfinite(linear[1]) || !std::isfinite(angular)) {
        throw std::invalid_argument("PhysicsWorld2D::setVelocity: nonfinite velocity");
    }
    const b2BodyId bid = impl_->bodyIds[bodyId - 1U];
    b2Body_SetLinearVelocity(bid, b2Vec2{static_cast<float>(linear[0]), static_cast<float>(linear[1])});
    b2Body_SetAngularVelocity(bid, static_cast<float>(angular));
}

void Box2dWorldBackend::applyImpulse(std::uint32_t bodyId, const double* impulse) {
    if (bodyId == 0 || bodyId > impl_->bodyIds.size()) {
        throw std::out_of_range("PhysicsWorld2D::applyImpulse: invalid body id");
    }
    if (!impulse || !std::isfinite(impulse[0]) || !std::isfinite(impulse[1])) {
        throw std::invalid_argument("PhysicsWorld2D::applyImpulse: nonfinite impulse");
    }
    b2Body_ApplyLinearImpulseToCenter(
        impl_->bodyIds[bodyId - 1U],
        b2Vec2{static_cast<float>(impulse[0]), static_cast<float>(impulse[1])}, true);
}

void Box2dWorldBackend::setTransform(std::uint32_t bodyId, const double* pos, double angleRad) {
    if (bodyId == 0 || bodyId > impl_->bodyIds.size()) {
        throw std::out_of_range("PhysicsWorld2D::setTransform: invalid body id");
    }
    if (!pos || !std::isfinite(pos[0]) || !std::isfinite(pos[1]) || !std::isfinite(angleRad)) {
        throw std::invalid_argument("PhysicsWorld2D::setTransform: nonfinite transform");
    }
    b2Body_SetTransform(
        impl_->bodyIds[bodyId - 1U],
        b2Vec2{static_cast<float>(pos[0]), static_cast<float>(pos[1])},
        rotationFromRadians(angleRad));
}

std::uint32_t Box2dWorldBackend::addJoint(const ScJoint2DDesc& desc) {
    if (desc.bodyA == 0U || desc.bodyA > impl_->bodyIds.size() ||
        desc.bodyB == 0U || desc.bodyB > impl_->bodyIds.size()) {
        throw std::out_of_range("PhysicsWorld2D::addJoint: invalid body id(s)");
    }
    if (desc.bodyA == desc.bodyB)
        throw std::invalid_argument("Box2D: cannot constrain a body to itself");
    const auto finite = [](double x) {
        const float f = static_cast<float>(x);
        return std::isfinite(f) && (x == 0 || f != 0);
    };
    if (desc.kind>3 || !finite(desc.anchorA[0]) || !finite(desc.anchorA[1]) ||
        (desc.kind==1 && (!finite(desc.anchorB[0]) || !finite(desc.anchorB[1]))) ||
        !finite(desc.springFrequencyHz) || desc.springFrequencyHz<0 ||
        !finite(desc.springDampingRatio) || desc.springDampingRatio<0)
        throw std::invalid_argument("Box2D: invalid joint anchor or spring");
    if (desc.enableMotor && (desc.kind==3 || !finite(desc.motorSpeed) ||
        !finite(desc.motorMaxForceOrTorque) || desc.motorMaxForceOrTorque<0))
        throw std::invalid_argument("Box2D: invalid or unsupported joint motor");
    if (desc.enableLimits && (desc.kind==3 || !finite(desc.limitMin) || !finite(desc.limitMax) ||
        desc.limitMin>desc.limitMax ||
        (desc.limitMin<desc.limitMax && float(desc.limitMin)==float(desc.limitMax)) ||
        (desc.kind==0 &&
        (desc.limitMin < -0.99f*B2_PI || desc.limitMax > 0.99f*B2_PI))))
        throw std::invalid_argument("Box2D: invalid or unsupported joint limits");
    b2JointId created = b2_nullJointId;
    const b2BodyId bA = impl_->bodyIds[desc.bodyA - 1U];
    const b2BodyId bB = impl_->bodyIds[desc.bodyB - 1U];
    if (b2Body_GetType(bA) != b2_dynamicBody && b2Body_GetType(bB) != b2_dynamicBody)
        throw std::invalid_argument("Box2D: a constraint needs at least one dynamic body");
    const b2Vec2 wAnchorA{static_cast<float>(desc.anchorA[0]), static_cast<float>(desc.anchorA[1])};
    const b2Vec2 wAnchorB{static_cast<float>(desc.anchorB[0]), static_cast<float>(desc.anchorB[1])};

    switch (desc.kind) {
        case 0: { // Revolute
            b2RevoluteJointDef def = b2DefaultRevoluteJointDef();
            def.base.bodyIdA = bA;
            def.base.bodyIdB = bB;
            def.base.localFrameA.p = b2Body_GetLocalPoint(bA, wAnchorA);
            def.base.localFrameB.p = b2Body_GetLocalPoint(bB, wAnchorA);
            def.enableLimit = desc.enableLimits;
            if (desc.enableLimits) def.lowerAngle = static_cast<float>(desc.limitMin);
            if (desc.enableLimits) def.upperAngle = static_cast<float>(desc.limitMax);
            def.enableMotor = desc.enableMotor;
            if (desc.enableMotor) def.motorSpeed = static_cast<float>(desc.motorSpeed);
            if (desc.enableMotor) def.maxMotorTorque = static_cast<float>(desc.motorMaxForceOrTorque);
            // Both joint frames coincide at assembly, including pre-rotated bodies.
            def.base.localFrameB.q = b2InvMulRot(b2Body_GetRotation(bB), b2Body_GetRotation(bA));
            def.enableSpring = desc.springFrequencyHz > 0;
            def.hertz = static_cast<float>(desc.springFrequencyHz);
            def.dampingRatio = static_cast<float>(desc.springDampingRatio);
            created = b2CreateRevoluteJoint(impl_->worldId, &def);
            break;
        }
        case 1: { // Distance / Spring
            b2DistanceJointDef def = b2DefaultDistanceJointDef();
            def.base.bodyIdA = bA;
            def.base.bodyIdB = bB;
            def.base.localFrameA.p = b2Body_GetLocalPoint(bA, wAnchorA);
            def.base.localFrameB.p = b2Body_GetLocalPoint(bB, wAnchorB);
            const float dx = wAnchorB.x - wAnchorA.x;
            const float dy = wAnchorB.y - wAnchorA.y;
            def.length = std::hypot(dx, dy);
            if (!std::isfinite(def.length) || def.length < B2_LINEAR_SLOP)
                throw std::invalid_argument("Box2D: distance anchors must be separated by at least linear slop");
            if (desc.enableMotor) {
                def.enableMotor = true;
                def.enableSpring = true;
                def.hertz = 0.0f;
                def.motorSpeed = static_cast<float>(desc.motorSpeed);
                def.maxMotorForce = static_cast<float>(desc.motorMaxForceOrTorque);
            }
            if (desc.springFrequencyHz > 0.0) {
                def.enableSpring = true;
                def.hertz = static_cast<float>(desc.springFrequencyHz);
                def.dampingRatio = static_cast<float>(desc.springDampingRatio);
            }
            if (desc.enableLimits) {
                const float lo = static_cast<float>(desc.limitMin);
                if (lo < B2_LINEAR_SLOP)
                    throw std::invalid_argument("Box2D: distance minimum below linear slop");
                const float hi = static_cast<float>(desc.limitMax);
                if (hi == lo) {
                    if (desc.enableMotor) throw std::invalid_argument("Box2D: motor conflicts with fixed distance");
                    def.enableSpring = false;
                    def.enableMotor = false;
                    // Equal min/max limits: Box2D's rigid distance branch targets def.length directly
                    def.length = static_cast<float>(lo);
                    def.enableLimit = false;
                } else {
                    // Box2D v3 only enforces [minLength, maxLength] limits when enableSpring is true;
                    // setting hertz=0 disables the spring force while activating the distance limits.
                    if (!def.enableSpring) {
                        def.enableSpring = true;
                        def.hertz = 0.0f;
                        def.dampingRatio = 0.0f;
                    }
                    def.enableLimit = true;
                    def.minLength = static_cast<float>(lo);
                    def.maxLength = static_cast<float>(hi);
                }
            }
            created = b2CreateDistanceJoint(impl_->worldId, &def);
            break;
        }
        case 2: { // Prismatic
            b2PrismaticJointDef def = b2DefaultPrismaticJointDef();
            def.base.bodyIdA = bA;
            def.base.bodyIdB = bB;
            def.base.localFrameA.p = b2Body_GetLocalPoint(bA, wAnchorA);
            def.base.localFrameB.p = b2Body_GetLocalPoint(bB, wAnchorA);
            const double length = std::hypot(desc.axis[0], desc.axis[1]);
            if (!(length>0) || !std::isfinite(length))
                throw std::invalid_argument("Box2D: invalid slider axis");
            const b2Vec2 wAxis{static_cast<float>(desc.axis[0]/length), static_cast<float>(desc.axis[1]/length)};
            const b2Vec2 localAxisB = b2Body_GetLocalVector(bB, wAxis);
            def.base.localFrameB.q = b2Rot{localAxisB.x, localAxisB.y};
            const b2Vec2 localAxis = b2Body_GetLocalVector(bA, wAxis);
            def.base.localFrameA.q = b2Rot{localAxis.x, localAxis.y};
            def.enableLimit = desc.enableLimits;
            if (desc.enableLimits) def.lowerTranslation = static_cast<float>(desc.limitMin);
            if (desc.enableLimits) def.upperTranslation = static_cast<float>(desc.limitMax);
            def.enableMotor = desc.enableMotor;
            if (desc.enableMotor) def.motorSpeed = static_cast<float>(desc.motorSpeed);
            if (desc.enableMotor) def.maxMotorForce = static_cast<float>(desc.motorMaxForceOrTorque);
            def.enableSpring = desc.springFrequencyHz > 0;
            def.hertz = static_cast<float>(desc.springFrequencyHz);
            def.dampingRatio = static_cast<float>(desc.springDampingRatio);
            created = b2CreatePrismaticJoint(impl_->worldId, &def);
            break;
        }
        case 3: // Weld
        default: {
            b2WeldJointDef def = b2DefaultWeldJointDef();
            def.base.bodyIdA = bA;
            def.base.bodyIdB = bB;
            def.base.localFrameA.p = b2Body_GetLocalPoint(bA, wAnchorA);
            def.base.localFrameB.p = b2Body_GetLocalPoint(bB, wAnchorA);
            // Both joint frames coincide at assembly, including pre-rotated bodies.
            def.base.localFrameB.q = b2InvMulRot(b2Body_GetRotation(bB), b2Body_GetRotation(bA));
            def.linearHertz = def.angularHertz = static_cast<float>(desc.springFrequencyHz);
            def.linearDampingRatio = def.angularDampingRatio = static_cast<float>(desc.springDampingRatio);
            created = b2CreateWeldJoint(impl_->worldId, &def);
            break;
        }
    }
    if (B2_IS_NULL(created)) throw std::runtime_error("Box2D: joint creation failed");
    return ++impl_->jointCount;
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




} // namespace stucanvas::storm::detail
