module;

#include "physics_backends.h"

#include <array>
#include <cstdint>
#include <cstring>
#include <memory>
#include <span>
#include <stdexcept>
#include <vector>

module stucanvas.physics;

namespace stucanvas::physics {

// ============================================================================
// PhysicsWorld3D
// ============================================================================

struct PhysicsWorld3D::Impl {
    std::unique_ptr<detail::JoltWorldBackend> backend{};
    std::vector<BodyState3D> outStates{};

    void syncOut() {
        const std::uint32_t n = backend->bodyCount();
        const detail::ScBodyState3D* src = backend->statesData();
        outStates.resize(n);
        for (std::uint32_t i = 0; i < n; ++i) {
            BodyState3D& d = outStates[i];
            const detail::ScBodyState3D& s = src[i];
            d.id = s.id;
            std::memcpy(d.position.data(), s.position, sizeof(s.position));
            std::memcpy(d.rotationQuat.data(), s.rotationQuat, sizeof(s.rotationQuat));
            std::memcpy(d.matrixCols.data(), s.matrixCols, sizeof(s.matrixCols));
            std::memcpy(d.linearVelocity.data(), s.linearVelocity, sizeof(s.linearVelocity));
            std::memcpy(d.angularVelocity.data(), s.angularVelocity, sizeof(s.angularVelocity));
            d.sleeping = s.sleeping;
        }
    }
};

PhysicsWorld3D::PhysicsWorld3D(const PhysicsWorld3DConfig& config)
    : impl_(new Impl()) {
    detail::ScWorld3DConfig cfg{};
    std::memcpy(cfg.gravity, config.gravity.data(), sizeof(cfg.gravity));
    cfg.fixedTimeStep = config.fixedTimeStep;
    cfg.collisionSteps = config.collisionSteps;
    cfg.maxBodies = config.maxBodies;
    cfg.workerThreads = config.workerThreads;
    impl_->backend = std::make_unique<detail::JoltWorldBackend>(cfg);
}

PhysicsWorld3D::~PhysicsWorld3D() {
    delete impl_;
    impl_ = nullptr;
}

PhysicsWorld3D::PhysicsWorld3D(PhysicsWorld3D&& other) noexcept
    : impl_(other.impl_) {
    other.impl_ = nullptr;
}

PhysicsWorld3D& PhysicsWorld3D::operator=(PhysicsWorld3D&& other) noexcept {
    if (this != &other) {
        delete impl_;
        impl_ = other.impl_;
        other.impl_ = nullptr;
    }
    return *this;
}

std::uint32_t PhysicsWorld3D::addBody(const RigidBody3DDesc& desc) {
    if (impl_ == nullptr) {
        throw std::runtime_error("PhysicsWorld3D::addBody: null world");
    }
    detail::ScBody3DDesc d{};
    d.motionType = static_cast<std::uint8_t>(desc.motionType);
    d.shapeKind = static_cast<std::uint8_t>(desc.shape.kind);
    std::memcpy(d.halfExtents, desc.shape.halfExtents.data(), sizeof(d.halfExtents));
    d.radius = desc.shape.radius;
    d.halfHeight = desc.shape.halfHeight;
    std::memcpy(d.position, desc.position.data(), sizeof(d.position));
    std::memcpy(d.rotationQuat, desc.rotationQuat.data(), sizeof(d.rotationQuat));
    std::memcpy(d.linearVelocity, desc.linearVelocity.data(), sizeof(d.linearVelocity));
    std::memcpy(d.angularVelocity, desc.angularVelocity.data(), sizeof(d.angularVelocity));
    d.mass = desc.mass;
    d.friction = desc.friction;
    d.restitution = desc.restitution;
    d.linearDamping = desc.linearDamping;
    d.angularDamping = desc.angularDamping;
    d.gravityFactor = desc.gravityFactor;

    const std::uint32_t id = impl_->backend->addBody(d);
    impl_->syncOut();
    return id;
}

void PhysicsWorld3D::setVelocity(std::uint32_t bodyId,
                                 std::array<double, 3> linear,
                                 std::array<double, 3> angular) {
    impl_->backend->setVelocity(bodyId, linear.data(), angular.data());
}

void PhysicsWorld3D::applyImpulse(std::uint32_t bodyId, std::array<double, 3> impulse) {
    impl_->backend->applyImpulse(bodyId, impulse.data());
}

void PhysicsWorld3D::setKinematicTarget(std::uint32_t bodyId,
                                        std::array<double, 3> position,
                                        std::array<double, 4> rotationQuat) {
    impl_->backend->setKinematicTarget(bodyId, position.data(), rotationQuat.data());
}

std::span<const BodyState3D> PhysicsWorld3D::step(std::uint32_t iterations, double dt) {
    if (impl_ == nullptr) {
        return {};
    }
    impl_->backend->step(iterations, dt);
    impl_->syncOut();
    return impl_->outStates;
}

std::vector<std::vector<BodyState3D>> PhysicsWorld3D::simulateTrajectory(std::uint32_t iterations,
                                                                           double dt) {
    std::vector<std::vector<BodyState3D>> out;
    out.reserve(iterations);
    for (std::uint32_t i = 0; i < iterations; ++i) {
        const auto s = step(1U, dt);
        out.emplace_back(s.begin(), s.end());
    }
    return out;
}

std::span<const BodyState3D> PhysicsWorld3D::states() const noexcept {
    return impl_ == nullptr ? std::span<const BodyState3D>{} : std::span<const BodyState3D>{impl_->outStates};
}

std::uint32_t PhysicsWorld3D::bodyCount() const noexcept {
    return impl_ == nullptr ? 0U : impl_->backend->bodyCount();
}

std::uint64_t PhysicsWorld3D::stepCount() const noexcept {
    return impl_ == nullptr ? 0ULL : impl_->backend->stepCount();
}

// ============================================================================
// PhysicsWorld2D
// ============================================================================

struct PhysicsWorld2D::Impl {
    std::unique_ptr<detail::Box2dWorldBackend> backend{};
    std::vector<BodyState2D> outStates{};

    void syncOut() {
        const std::uint32_t n = backend->bodyCount();
        const detail::ScBodyState2D* src = backend->statesData();
        outStates.resize(n);
        for (std::uint32_t i = 0; i < n; ++i) {
            BodyState2D& d = outStates[i];
            const detail::ScBodyState2D& s = src[i];
            d.id = s.id;
            std::memcpy(d.position.data(), s.position, sizeof(s.position));
            d.angleRad = s.angleRad;
            d.cosAngle = s.cosAngle;
            d.sinAngle = s.sinAngle;
            std::memcpy(d.linearVelocity.data(), s.linearVelocity, sizeof(s.linearVelocity));
            d.angularVelocity = s.angularVelocity;
            d.awake = s.awake;
        }
    }
};

PhysicsWorld2D::PhysicsWorld2D(const PhysicsWorld2DConfig& config)
    : impl_(new Impl()) {
    detail::ScWorld2DConfig cfg{};
    std::memcpy(cfg.gravity, config.gravity.data(), sizeof(cfg.gravity));
    cfg.fixedTimeStep = config.fixedTimeStep;
    cfg.subStepCount = config.subStepCount;
    impl_->backend = std::make_unique<detail::Box2dWorldBackend>(cfg);
}

PhysicsWorld2D::~PhysicsWorld2D() {
    delete impl_;
    impl_ = nullptr;
}

PhysicsWorld2D::PhysicsWorld2D(PhysicsWorld2D&& other) noexcept
    : impl_(other.impl_) {
    other.impl_ = nullptr;
}

PhysicsWorld2D& PhysicsWorld2D::operator=(PhysicsWorld2D&& other) noexcept {
    if (this != &other) {
        delete impl_;
        impl_ = other.impl_;
        other.impl_ = nullptr;
    }
    return *this;
}

std::uint32_t PhysicsWorld2D::addBody(const RigidBody2DDesc& desc) {
    if (impl_ == nullptr) {
        throw std::runtime_error("PhysicsWorld2D::addBody: null world");
    }
    detail::ScBody2DDesc d{};
    d.motionType = static_cast<std::uint8_t>(desc.motionType);
    d.shapeKind = static_cast<std::uint8_t>(desc.shape.kind);
    d.halfWidth = desc.shape.halfWidth;
    d.halfHeight = desc.shape.halfHeight;
    d.radius = desc.shape.radius;
    std::memcpy(d.pointA, desc.shape.pointA.data(), sizeof(d.pointA));
    std::memcpy(d.pointB, desc.shape.pointB.data(), sizeof(d.pointB));
    std::memcpy(d.position, desc.position.data(), sizeof(d.position));
    d.angleRad = desc.angleRad;
    std::memcpy(d.linearVelocity, desc.linearVelocity.data(), sizeof(d.linearVelocity));
    d.angularVelocity = desc.angularVelocity;
    d.density = desc.density;
    d.friction = desc.friction;
    d.restitution = desc.restitution;
    d.linearDamping = desc.linearDamping;
    d.angularDamping = desc.angularDamping;
    d.gravityScale = desc.gravityScale;

    const std::uint32_t id = impl_->backend->addBody(d);
    impl_->syncOut();
    return id;
}

void PhysicsWorld2D::setVelocity(std::uint32_t bodyId,
                                 std::array<double, 2> linear,
                                 double angular) {
    impl_->backend->setVelocity(bodyId, linear.data(), angular);
}

void PhysicsWorld2D::applyImpulse(std::uint32_t bodyId, std::array<double, 2> impulse) {
    impl_->backend->applyImpulse(bodyId, impulse.data());
}

void PhysicsWorld2D::setTransform(std::uint32_t bodyId,
                                  std::array<double, 2> position,
                                  double angleRad) {
    impl_->backend->setTransform(bodyId, position.data(), angleRad);
}

std::span<const BodyState2D> PhysicsWorld2D::step(std::uint32_t iterations, double dt) {
    if (impl_ == nullptr) {
        return {};
    }
    impl_->backend->step(iterations, dt);
    impl_->syncOut();
    return impl_->outStates;
}

std::vector<std::vector<BodyState2D>> PhysicsWorld2D::simulateTrajectory(std::uint32_t iterations,
                                                                           double dt) {
    std::vector<std::vector<BodyState2D>> out;
    out.reserve(iterations);
    for (std::uint32_t i = 0; i < iterations; ++i) {
        const auto s = step(1U, dt);
        out.emplace_back(s.begin(), s.end());
    }
    return out;
}

std::span<const BodyState2D> PhysicsWorld2D::states() const noexcept {
    return impl_ == nullptr ? std::span<const BodyState2D>{} : std::span<const BodyState2D>{impl_->outStates};
}

std::uint32_t PhysicsWorld2D::bodyCount() const noexcept {
    return impl_ == nullptr ? 0U : impl_->backend->bodyCount();
}

std::uint64_t PhysicsWorld2D::stepCount() const noexcept {
    return impl_ == nullptr ? 0ULL : impl_->backend->stepCount();
}

} // namespace stucanvas::physics
