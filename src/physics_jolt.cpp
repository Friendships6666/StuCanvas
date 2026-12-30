#include "physics_solvers.h"

#include <Jolt/Jolt.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Body/BodyLockMulti.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ScaleHelpers.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Constraints/ConeConstraint.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include <Jolt/Physics/Constraints/FixedConstraint.h>
#include <Jolt/Physics/Constraints/GearConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/PointConstraint.h>
#include <Jolt/Physics/Constraints/PulleyConstraint.h>
#include <Jolt/Physics/Constraints/RackAndPinionConstraint.h>
#include <Jolt/Physics/Constraints/SliderConstraint.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/SoftBody/SoftBodyCreationSettings.h>
#include <Jolt/Physics/SoftBody/SoftBodyMotionProperties.h>
#include <Jolt/Physics/SoftBody/SoftBodySharedSettings.h>
#include <Jolt/RegisterTypes.h>

#include "physics_ipc.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <unordered_map>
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

JPH::EMotionType toJoltMotion(std::uint8_t m) noexcept {
    switch (m) {
    case 0: return JPH::EMotionType::Static;
    case 2: return JPH::EMotionType::Kinematic;
    case 1:
    default: return JPH::EMotionType::Dynamic;
    }
}

} // namespace

namespace stucanvas::storm::detail {

void ensureJoltInitialized() {
    static std::once_flag flag;
    std::call_once(flag, []() {
        if (JPH::Factory::sInstance != nullptr) return;
        JPH::RegisterDefaultAllocator();
        JPH::Factory::sInstance = new JPH::Factory();
        JPH::RegisterTypes();
    });
}

static void checkFieldResult(JPH::Vec3Arg v, float dragRate = 0) {
    if (!std::isfinite(v.GetX()) || !std::isfinite(v.GetY()) || !std::isfinite(v.GetZ()) ||
        !std::isfinite(dragRate))
        throw std::runtime_error("Jolt: force field overflow");
}

static JPH::Vec3 evalField(const ScForceField3DDesc &f, const JPH::Vec3 &worldPos, const JPH::Vec3 & /*vel*/,
                           double simTime) noexcept {
    const JPH::Vec3 orig(static_cast<float>(f.origin[0]), static_cast<float>(f.origin[1]),
                         static_cast<float>(f.origin[2]));
    const JPH::Vec3 rel = worldPos - orig;
    float attenuation = 1.0f;
    if (f.radiusMeters > 0) {
        const float dist = rel.Length();
        if (dist >= static_cast<float>(f.radiusMeters))
            return JPH::Vec3::sZero();
        const float u = 1.0f - dist / static_cast<float>(f.radiusMeters);
        attenuation = std::pow(std::max(0.0f, u), static_cast<float>(f.falloffPower));
    }
    const float gust =
        1.0f + static_cast<float>(f.gustAmplitude * std::sin(6.283185307179586 * f.gustFrequencyHz * simTime));
    const float str = static_cast<float>(f.strength) * attenuation * gust;

    JPH::Vec3 dir(static_cast<float>(f.direction[0]), static_cast<float>(f.direction[1]),
                  static_cast<float>(f.direction[2]));
    // Direction is normalized once on insertion, before narrowing to float.

    switch (f.kind) {
    case 0: // Wind acceleration
    case 5: // Airflow velocity
        return dir * str;
    case 1: { // Vortex (swirl around `dir` axis through `orig`)
        const JPH::Vec3 radial = rel - dir * rel.Dot(dir);
        const float rLen = radial.Length();
        if (rLen == 0.0f)
            return JPH::Vec3::sZero();
        const JPH::Vec3 tangent = dir.Cross(radial / rLen);
        return tangent * str;
    }
    case 2: { // Radial (positive = push outward, negative = attract inward)
        const float rLen = rel.Length();
        if (rLen == 0.0f)
            return JPH::Vec3::sZero();
        return (rel / rLen) * str;
    }
    case 3: { // Turbulence (smooth curl-like trigonometric field)
        const double k = f.turbulenceFrequency;
        const double t = simTime * 2.1;
        const float ax = static_cast<float>(std::sin(worldPos.GetY() * k + t) * std::cos(worldPos.GetZ() * k * 0.7 - t * 0.5));
        const float ay = static_cast<float>(std::sin(worldPos.GetZ() * k - t * 0.8) * std::cos(worldPos.GetX() * k * 0.7 + t * 0.4));
        const float az = static_cast<float>(std::sin(worldPos.GetX() * k + t * 0.6) * std::cos(worldPos.GetY() * k * 0.7 - t * 0.9));
        return JPH::Vec3(ax, ay, az) * str;
    }
    case 4: // Drag (handled via exact exponential damping in step() to prevent explicit-Euler energy injection)
        return JPH::Vec3::sZero();
    default:
        return JPH::Vec3::sZero();
    }
}

struct JoltWorldBackend::Impl {
    ScWorld3DConfig config{};
    std::unique_ptr<JPH::TempAllocatorImplWithMallocFallback> tempAllocator{};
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
    std::vector<JPH::Ref<JPH::Constraint>> constraints{};
    struct AxisConstraintRef {
        const JPH::TwoBodyConstraint* constraint{nullptr};
        JPH::Vec3 worldAxis{JPH::Vec3::sZero()};
        const JPH::Body* b1{nullptr};
        const JPH::Body* b2{nullptr};
    };
    struct PendingGearRef {
        JPH::GearConstraint* gear{nullptr};
        const JPH::Body* bA{nullptr};
        const JPH::Body* bB{nullptr};
        JPH::Vec3 axisA{JPH::Vec3::sZero()};
        JPH::Vec3 axisB{JPH::Vec3::sZero()};
        bool bound{false};
    };
    struct PendingRackRef {
        JPH::RackAndPinionConstraint* rack{nullptr};
        const JPH::Body* bA{nullptr};
        const JPH::Body* bB{nullptr};
        JPH::Vec3 axisA{JPH::Vec3::sZero()};
        JPH::Vec3 axisB{JPH::Vec3::sZero()};
        bool bound{false};
    };
    std::unordered_map<JPH::uint32, std::vector<AxisConstraintRef>> hingesByBody{};
    std::unordered_map<JPH::uint32, std::vector<AxisConstraintRef>> slidersByBody{};
    bool bindingsDirty{false};
    std::vector<PendingGearRef> pendingGears{};
    std::vector<PendingRackRef> pendingRacks{};
    std::vector<ScForceField3DDesc> forceFields{};
    double simTimeSeconds{0.0};
    double timeError{0.0};
    std::uint64_t stepCount{0};
    bool dirtyOptimize{true};
    struct PendingKinematicTarget {
        std::uint32_t bodyId{0};
        JPH::RVec3 pos{0.0, 0.0, 0.0};
        JPH::Quat quat{JPH::Quat::sIdentity()};
    };
    std::vector<PendingKinematicTarget> pendingKinematicTargets{};

    struct AirSurface {
        double density, normal, tangent;
        std::vector<float> inverseMass;
        std::vector<JPH::Vec3> forces;
        std::vector<JPH::Mat44> drag;
        AirSurface(const ScSoftBody3DDesc &desc, const std::vector<std::uint32_t> &faces)
            : density(desc.airDensity), normal(desc.normalDrag), tangent(desc.tangentialDrag),
              inverseMass(desc.meshVertexCount, 0.0f) {
            const auto rest = [&](std::uint32_t i) {
                const double *p = desc.meshPositions + 3U * i;
                return JPH::Vec3(float(p[0]), float(p[1]), float(p[2]));
            };
            for (std::size_t t = 0; t < faces.size(); t += 3) {
                const auto a = faces[t], b = faces[t + 1], c = faces[t + 2];
                const float mass =
                    (rest(b) - rest(a)).Cross(rest(c) - rest(a)).Length() * float(desc.surfaceDensity / 6.);
                for (auto i : {a, b, c})
                    inverseMass[i] += mass;
            }
            for (std::size_t i = 0; i < inverseMass.size(); ++i) {
                const float areaInvM = inverseMass[i] > 0.0f ? (1.0f / inverseMass[i]) : 0.0f;
                const float userScale = (desc.vertexInvMasses != nullptr)
                                            ? std::max(0.0f, static_cast<float>(desc.vertexInvMasses[i]))
                                            : 1.0f;
                inverseMass[i] = areaInvM * userScale;
            }
        }
    };
    std::vector<AirSurface> air;
    bool hasAirflow{false};
    std::unique_ptr<ClothContact> contact;
    std::vector<double> previous, predicted;

    void collectCloth(std::vector<double> &positions, bool initialize) {
        positions.clear();
        std::vector<std::uint32_t> faces;
        std::vector<double> weights;
        for (std::size_t i = 0; i < softBodyIds.size(); ++i) {
            JPH::BodyLockRead lock(physicsSystem.GetBodyLockInterface(), softBodyIds[i]);
            if (!lock.Succeeded())
                throw std::runtime_error("IPC: cloth body unavailable");
            const auto &body = lock.GetBody();
            const auto transform = body.GetCenterOfMassTransform();
            const auto &verts =
                static_cast<const JPH::SoftBodyMotionProperties *>(body.GetMotionProperties())->GetVertices();
            if (initialize) {
                const auto offset = static_cast<std::uint32_t>(weights.size());
                for (auto v : softBodyIndices[i])
                    faces.push_back(offset + v);
                for (const auto &v : verts)
                    weights.push_back(v.mInvMass);
            }
            for (const auto &v : verts) {
                const auto p = transform * v.mPosition;
                positions.insert(positions.end(), {p.GetX(), p.GetY(), p.GetZ()});
            }
        }
        if (initialize)
            contact = std::make_unique<ClothContact>(config, positions, faces, weights);
    }

    void resolveContacts(float dt) {
        collectCloth(predicted, false);
        contact->project(previous, predicted, dt);
        bool corrected = false;
        std::size_t k = 0;
        for (auto id : softBodyIds) {
            bool changed = false;
            {
                JPH::BodyLockWrite lock(physicsSystem.GetBodyLockInterface(), id);
                if (!lock.Succeeded())
                    throw std::runtime_error("IPC: cloth body unavailable");
                auto &body = lock.GetBody();
                auto &verts = static_cast<JPH::SoftBodyMotionProperties *>(body.GetMotionProperties())->GetVertices();
                const auto transform = body.GetCenterOfMassTransform();
                for (auto &v : verts) {
                    const auto p = transform * v.mPosition;
                    const JPH::Vec3 delta(float(predicted[k] - p.GetX()), float(predicted[k + 1] - p.GetY()),
                                          float(predicted[k + 2] - p.GetZ()));
                    k += 3;
                    if (v.mInvMass <= 0 || delta.LengthSq() == 0)
                        continue;
                    const auto local = transform.Multiply3x3Transposed(delta);
                    v.mPosition += local;
                    v.mVelocity += local / dt;
                    changed = true;
                }
            }
            if (changed) {
                corrected = true;
                physicsSystem.GetBodyInterface().ActivateBody(id);
            }
        }
        if (corrected) {
            // IPC works in double precision. Verify what Jolt actually stored
            // after float conversion and the world/local round trip.
            collectCloth(predicted, false);
            contact->verifyStep(previous, predicted);
        }
    }

    // Evaluate aerodynamic drag per deformed triangle using each vertex's OWN
    // relative velocity and actual effective inverse mass, then apply the
    // semi-implicit denominator ONCE per vertex so no individual vertex can
    // overshoot the local wind velocity regardless of valence or velocity gradient.
    bool applyAirflow(std::size_t i, JPH::SoftBodyMotionProperties &mp, const JPH::RMat44 &com, float dt) {
        auto &s = air[i];
        auto &verts = mp.GetVertices();
        const auto &faces = softBodyIndices[i];
        s.forces.assign(verts.size(), JPH::Vec3::sZero());
        s.drag.assign(verts.size(), JPH::Mat44::sZero());
        for (std::size_t t = 0; t < faces.size(); t += 3) {
            const auto a = faces[t], b = faces[t + 1], c = faces[t + 2];
            const auto &va = verts[a];
            const auto &vb = verts[b];
            const auto &vc = verts[c];
            const auto cross = (vb.mPosition - va.mPosition).Cross(vc.mPosition - va.mPosition);
            const float twiceArea = cross.Length();
            if (twiceArea < 1e-12f)
                continue;
            const auto normal = cross / twiceArea;
            const auto center = com * ((va.mPosition + vb.mPosition + vc.mPosition) / 3.f);
            JPH::Vec3 flow = JPH::Vec3::sZero();
            for (const auto &f : forceFields)
                if (f.kind == 5 && f.affectSoftBodies)
                    flow += evalField(f, center, JPH::Vec3::sZero(), simTimeSeconds);
            checkFieldResult(flow);
            const auto flowLocal = com.Multiply3x3Transposed(flow);
            const float scale = float(s.density / 12.) * twiceArea; // 1/2 rho * area / 3
            for (auto j : {a, b, c}) {
                const auto rel = flowLocal - verts[j].mVelocity;
                const float vn = rel.Dot(normal);
                const auto tangent = rel - vn * normal;
                const float kn = scale * float(s.normal) * std::abs(vn);
                const float kt = scale * float(s.tangent) * tangent.Length();
                s.forces[j] += normal * (vn * kn) + tangent * kt;
                // Freeze each face's coefficients for a linearly implicit step.
                // K = kn nnᵀ + kt (I - nnᵀ), including non-coplanar neighbours.
                s.drag[j] += JPH::Mat44::sIdentity()*kt + JPH::Mat44::sOuterProduct(normal,normal)*(kn-kt);
            }
        }
        bool active = false;
        for (std::size_t j = 0; j < verts.size(); ++j) {
            if (verts[j].mInvMass <= 0)
                continue;
            const float invM = s.inverseMass[j];
            if (s.forces[j].LengthSq() == 0) continue;
            const float h = dt * invM;
            const auto system = JPH::Mat44::sIdentity() + s.drag[j]*h;
            JPH::Mat44 inverse;
            if (!inverse.SetInversed3x3(system))
                throw std::runtime_error("Jolt: singular cloth drag matrix");
            const auto dv = inverse.Multiply3x3(s.forces[j]*h);
            if (!std::isfinite(dv.LengthSq()))
                throw std::runtime_error("Jolt: non-finite cloth drag increment");
            if (dv.LengthSq() > 0) {
                verts[j].mVelocity += dv;
                active = true;
            }
        }
        return active;
    }

    void syncOneBody(std::size_t i) {
        if (i >= cachedStates.size()) cachedStates.resize(bodyIds.size());
        const auto& bi = physicsSystem.GetBodyInterfaceNoLock();
        const JPH::BodyID bid = bodyIds[i];
        ScBodyState3D& st = cachedStates[i];
        st.id = static_cast<std::uint32_t>(i + 1U);

        const JPH::RVec3 pos = bi.GetPosition(bid);
        const JPH::Quat rot = bi.GetRotation(bid).Normalized();
        const JPH::Vec3 linVel = bi.GetLinearVelocity(bid);
        const JPH::Vec3 angVel = bi.GetAngularVelocity(bid);
        auto finite = [](const auto& v) {
            return std::isfinite(v.GetX()) && std::isfinite(v.GetY()) && std::isfinite(v.GetZ());
        };
        if (!finite(pos) || !finite(linVel) || !finite(angVel) || !finite(rot) || !std::isfinite(rot.GetW()))
            throw std::runtime_error("Jolt: nonfinite rigid body state");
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

    void syncStates() {
        cachedStates.resize(bodyIds.size());
        for (std::size_t i = 0; i < bodyIds.size(); ++i) {
            syncOneBody(i);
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
            if (!lock.Succeeded()) throw std::runtime_error("Jolt: unavailable soft body state");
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
                if (!std::isfinite(wp.GetX()) || !std::isfinite(wp.GetY()) || !std::isfinite(wp.GetZ()))
                    throw std::runtime_error("Jolt: nonfinite soft body vertex");
                outPos[vi * 3U + 0U] = wp.GetX();
                outPos[vi * 3U + 1U] = wp.GetY();
                outPos[vi * 3U + 2U] = wp.GetZ();
            }
            sst.vertexPositions = outPos.data();
            sst.vertexCount = verts.size();
        }
    }
};

void JoltWorldBackend::validateWorkerCount(std::uint32_t count) {
    if (count > JPH::cMaxPhysicsJobs)
        throw std::invalid_argument("Jolt: worker count exceeds job capacity");
}

JoltWorldBackend::JoltWorldBackend(const ScWorld3DConfig& cfg) {
    validateWorkerCount(cfg.workerThreads);
    if (!cfg.maxBodies || cfg.maxBodies > JPH::BodyID::cMaxBodyIndex + 1U)
        throw std::invalid_argument("Jolt: invalid world capacity");
    auto ownedImpl = std::make_unique<Impl>();
    ensureJoltInitialized();
    ownedImpl->config = cfg;
    ownedImpl->tempAllocator = std::make_unique<JPH::TempAllocatorImplWithMallocFallback>(10U * 1024U * 1024U);
    const unsigned int hwThreads = std::max(1u, std::thread::hardware_concurrency());
    const unsigned int workers = (cfg.workerThreads == 0)
        ? std::clamp(hwThreads > 1u ? hwThreads - 1u : 1u, 1u, 8u)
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
        for (const JPH::BodyID bid : impl_->softBodyIds) {
            bi.RemoveBody(bid);
            bi.DestroyBody(bid);
        }
        delete impl_;
        impl_ = nullptr;
    }
}

std::uint32_t JoltWorldBackend::addBody(const ScBody3DDesc& desc) {
    if (impl_->bodyIds.size() + impl_->softBodyIds.size() >= impl_->config.maxBodies)
        throw std::runtime_error("Jolt: configured world body limit reached");
    const auto positive = [](double v) {
        return static_cast<float>(v)>0 && std::isfinite(static_cast<float>(v));
    };
    for (double x : {desc.friction, desc.linearDamping, desc.angularDamping, desc.gravityFactor})
        if (!std::isfinite(static_cast<float>(x))) throw std::invalid_argument("Jolt: rigid parameter out of range");
    if (desc.motionType>2 || desc.shapeKind>5 || (desc.motionType==1 && !positive(desc.massKg)) ||
        !(desc.friction>=0 && desc.restitution>=0 && desc.restitution<=1 &&
          desc.linearDamping>=0 && desc.angularDamping>=0) ||
        !std::isfinite(desc.friction+desc.linearDamping+desc.angularDamping+desc.gravityFactor))
        throw std::invalid_argument("Jolt: invalid rigid body parameters");
    if ((desc.shapeKind==0 && (!positive(desc.halfExtents[0]) || !positive(desc.halfExtents[1]) ||
                              !positive(desc.halfExtents[2]))) ||
        (desc.shapeKind>=1 && desc.shapeKind<=3 && !positive(desc.radius)) ||
        ((desc.shapeKind==2 || desc.shapeKind==3) && !positive(desc.halfHeight)) ||
        (desc.shapeKind==4 && (!(desc.convexRadius>=0) || !std::isfinite(desc.convexRadius))))
        throw std::invalid_argument("Jolt: invalid shape dimensions");
    if (desc.shapeKind == 4 || desc.shapeKind == 5) {
        for (auto scale : desc.meshScale)
            if (!positive(std::abs(scale))) throw std::invalid_argument("Jolt: invalid mesh scale");
        if (desc.meshPositions)
            for (std::size_t i=0; i<3*desc.meshVertexCount; ++i)
                if (!std::isfinite(static_cast<float>(desc.meshPositions[i]*desc.meshScale[i%3])))
                    throw std::invalid_argument("Jolt: nonfinite scaled mesh coordinate");
    }
    JPH::ShapeRefC shape;
    switch (desc.shapeKind) {
    case 1:
        shape = new JPH::SphereShape(static_cast<float>(desc.radius));
        break;
    case 2:
        shape = new JPH::CapsuleShape(
            static_cast<float>(desc.halfHeight),
            static_cast<float>(desc.radius));
        break;
    case 3:
        shape = new JPH::CylinderShape(
            static_cast<float>(desc.halfHeight),
            static_cast<float>(desc.radius));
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
            pts, static_cast<float>(desc.convexRadius));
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
        const bool flipWinding = JPH::ScaleHelpers::IsInsideOut(JPH::Vec3(
            static_cast<float>(desc.meshScale[0]), static_cast<float>(desc.meshScale[1]),
            static_cast<float>(desc.meshScale[2])));
        JPH::TriangleList tris;
        tris.reserve(desc.meshTriangleCount);
        for (std::size_t t = 0; t < desc.meshTriangleCount; ++t) {
            const std::uint32_t i0 = desc.meshIndices[t * 3U + 0U];
            const std::uint32_t i1 = desc.meshIndices[t * 3U + (flipWinding ? 2U : 1U)];
            const std::uint32_t i2 = desc.meshIndices[t * 3U + (flipWinding ? 1U : 2U)];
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
            if (e1.Cross(e2).LengthSq() > 1e-20f) {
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
            static_cast<float>(desc.halfExtents[0]),
            static_cast<float>(desc.halfExtents[1]),
            static_cast<float>(desc.halfExtents[2])));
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
    bcs.mFriction = static_cast<float>(desc.friction);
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
    impl_->syncOneBody(impl_->bodyIds.size() - 1U);
    return static_cast<std::uint32_t>(impl_->bodyIds.size());
}

std::uint32_t JoltWorldBackend::addSoftBody(const ScSoftBody3DDesc& desc) {
    if (impl_->bodyIds.size() + impl_->softBodyIds.size() >= impl_->config.maxBodies)
        throw std::runtime_error("Jolt: configured world body limit reached");
    if (desc.meshPositions == nullptr || desc.meshVertexCount < 3U ||
        desc.meshIndices == nullptr || desc.meshTriangleCount < 1U) {
        throw std::invalid_argument("JoltWorldBackend::addSoftBody: requires valid mesh vertices and triangles");
    }
    if (desc.vertexInvMasses != nullptr && desc.vertexInvMassCount != desc.meshVertexCount) {
        throw std::invalid_argument("JoltWorldBackend::addSoftBody: vertexInvMasses count mismatch");
    }

    for (double x : {desc.friction, desc.pressure, desc.linearDamping, desc.gravityFactor, desc.vertexRadius,
                     desc.surfaceDensity, desc.airDensity, desc.normalDrag, desc.tangentialDrag})
        if (!std::isfinite(static_cast<float>(x))) throw std::invalid_argument("Jolt: cloth parameter out of range");
    if (!(desc.compliance >= 0 && desc.bendCompliance >= 0 && desc.vertexRadius >= 0 &&
          desc.linearDamping >= 0 && desc.pressure >= 0 && desc.numIterations > 0 &&
          desc.friction>=0 && std::isfinite(desc.friction) && desc.restitution>=0 && desc.restitution<=1) ||
        !std::isfinite(desc.compliance+desc.bendCompliance+desc.vertexRadius+desc.linearDamping+desc.pressure))
        throw std::invalid_argument("Jolt: invalid soft body parameters");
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
        if ((desc.vertexInvMasses && (!(desc.vertexInvMasses[i] >= 0) || !std::isfinite(v.mInvMass) ||
                                     (desc.vertexInvMasses[i]>0 && v.mInvMass==0))) ||
            !std::isfinite(v.mPosition.x) || !std::isfinite(v.mPosition.y) || !std::isfinite(v.mPosition.z))
            throw std::invalid_argument("Jolt: invalid cloth vertex or inverse mass");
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
        const auto a = JPH::Vec3(shared->mVertices[i0].mPosition);
        const auto b = JPH::Vec3(shared->mVertices[i1].mPosition);
        const auto c = JPH::Vec3(shared->mVertices[i2].mPosition);
        const float area2 = (b-a).Cross(c-a).LengthSq();
        if (!(area2 > 0) || !std::isfinite(area2))
            throw std::invalid_argument("Jolt: degenerate cloth triangle");
        JPH::SoftBodySharedSettings::Face f;
        f.mVertex[0] = i0;
        f.mVertex[1] = i1;
        f.mVertex[2] = i2;
        f.mMaterialIndex = 0;
        shared->mFaces.push_back(f);
    }

    for (double c : {desc.compliance, desc.shearCompliance, desc.bendCompliance})
        if (!(c>=0 && c<std::numeric_limits<float>::max()) || (c>0 && static_cast<float>(c)==0))
            throw std::invalid_argument("Jolt: invalid stretch, shear or bend compliance");
    const float comp = static_cast<float>(desc.compliance);
    const float bendComp = static_cast<float>(std::max(0.0, desc.bendCompliance));
    const JPH::SoftBodySharedSettings::VertexAttributes vAttr(comp, static_cast<float>(desc.shearCompliance), bendComp);
    shared->CreateConstraints(&vAttr, 1U, JPH::SoftBodySharedSettings::EBendType::Dihedral);
    // Jolt skips a dihedral if both opposite corners are pinned. The
    // shared edge may still move and must resist folding in this case.
    if (desc.vertexInvMasses) {
        std::unordered_map<std::uint64_t,std::uint32_t> pinnedOpposite;
        bool added=false;
        for (const auto& face : shared->mFaces) {
            for (unsigned k=0; k<3; ++k) {
                const auto opposite=face.mVertex[k];
                if (shared->mVertices[opposite].mInvMass>0) continue;
                const auto [a,b]=std::minmax(face.mVertex[(k+1)%3],face.mVertex[(k+2)%3]);
                if (shared->mVertices[a].mInvMass==0 && shared->mVertices[b].mInvMass==0) continue;
                const auto key=(std::uint64_t(a)<<32)|b;
                auto [it,first]=pinnedOpposite.emplace(key,opposite);
                if (!first && it->second!=opposite) {
                    shared->mDihedralBendConstraints.emplace_back(a,b,it->second,opposite,bendComp);
                    added=true;
                }
            }
        }
        if (added) shared->CalculateBendConstraintConstants();
    }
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
    sbcs.mFriction = static_cast<float>(desc.friction);
    sbcs.mPressure = static_cast<float>(std::max(0.0, desc.pressure));
    sbcs.mGravityFactor = static_cast<float>(desc.gravityFactor);
    sbcs.mVertexRadius = static_cast<float>(std::max(0.0, desc.vertexRadius));
    sbcs.mFacesDoubleSided = desc.facesDoubleSided;

    auto& bi = impl_->physicsSystem.GetBodyInterface();
    const JPH::BodyID bid = bi.CreateAndAddSoftBody(sbcs, JPH::EActivation::Activate);
    if (bid.IsInvalid()) {
        throw std::runtime_error("JoltWorldBackend::addSoftBody: body limit exceeded");
    }

    impl_->air.emplace_back(desc,indicesCopy);
    impl_->contact.reset();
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

std::uint32_t JoltWorldBackend::addJoint(const ScJoint3DDesc& desc) {
    if (desc.bodyA > impl_->bodyIds.size() || desc.bodyB > impl_->bodyIds.size() ||
        desc.bodyA == desc.bodyB) {
        throw std::out_of_range("PhysicsWorld3D::addJoint: invalid body id(s)");
    }

    for (const auto* point : {desc.anchorA,desc.anchorB,desc.fixedPointA,desc.fixedPointB})
        for (unsigned i=0; i<3; ++i)
            if (!std::isfinite(static_cast<float>(point[i])))
                throw std::invalid_argument("Jolt: non-finite joint anchor");
    const auto representable = [](double x) {
        const float f = static_cast<float>(x);
        return std::isfinite(f) && (x == 0 || f != 0);
    };
    const bool axial = desc.kind==2 || desc.kind==3;
    constexpr double pi = 3.141592653589793;
    if (desc.kind>9 || desc.velocityIterations>255 || desc.positionIterations>255 ||
        !(desc.springFrequencyHz>=0 && desc.springDampingRatio>=0) ||
        !representable(desc.springFrequencyHz) || !representable(desc.springDampingRatio))
        throw std::invalid_argument("Jolt: invalid constraint or solver parameters");
    if (desc.enableMotor && (!axial || !(desc.motorMaxForceOrTorque>=0) ||
        !representable(desc.motorTargetVelocity) || !representable(desc.motorMaxForceOrTorque)))
        throw std::invalid_argument("Jolt: invalid or unsupported motor");
    if (desc.springFrequencyHz>0 && desc.kind!=4 && !(axial && desc.enableLimits))
        throw std::invalid_argument("Jolt: spring needs a distance joint or enabled hinge/slider limits");
    if (desc.enableLimits) {
        const double lo=desc.limitMin, hi=desc.limitMax;
        if (!(lo<=hi) || !representable(lo) || !representable(hi) ||
            (lo < hi && static_cast<float>(lo)==static_cast<float>(hi)) ||
            (!axial && desc.kind!=4 && desc.kind!=6 && desc.kind!=7) ||
            ((axial || desc.kind==6) && (lo>0 || hi<0)) ||
            ((desc.kind==2 || desc.kind==6) && (lo < -pi || hi>pi)) ||
            ((desc.kind==4 || desc.kind==7) && lo<0) ||
            (axial && static_cast<float>(lo)==static_cast<float>(hi) && desc.springFrequencyHz==0))
            throw std::invalid_argument("Jolt: invalid joint limits, use Fixed for a locked hinge or slider");
    }
    if ((desc.kind==5 || desc.kind==6) && !(desc.swingHalfConeRad>=0 && desc.swingHalfConeRad<=pi))
        throw std::invalid_argument("Jolt: invalid cone angle");
    auto checkAxis = [](const double* v) {
        const double norm=std::hypot(v[0],v[1],v[2]);
        if (!(norm>0) || !std::isfinite(norm)) throw std::invalid_argument("Jolt: invalid joint axis");
        return JPH::Vec3(float(v[0]/norm),float(v[1]/norm),float(v[2]/norm));
    };
    auto& lockIf = impl_->physicsSystem.GetBodyLockInterface();
    JPH::Body* bA = &JPH::Body::sFixedToWorld;
    JPH::Body* bB = &JPH::Body::sFixedToWorld;

    JPH::BodyID ids[2];
    int idCount = 0;
    if (desc.bodyA != 0U) ids[idCount++] = impl_->bodyIds[desc.bodyA - 1U];
    if (desc.bodyB != 0U && desc.bodyB != desc.bodyA) ids[idCount++] = impl_->bodyIds[desc.bodyB - 1U];

    JPH::BodyLockMultiWrite multiLock(lockIf, ids, idCount);
    if (desc.bodyA != 0U) {
        bA = multiLock.GetBody(0);
        if (bA == nullptr) throw std::runtime_error("PhysicsWorld3D::addJoint: failed to lock bodyA");
    }
    if (desc.bodyB != 0U) {
        bB = (desc.bodyB == desc.bodyA) ? bA : multiLock.GetBody(desc.bodyA != 0U ? 1 : 0);
        if (bB == nullptr) throw std::runtime_error("PhysicsWorld3D::addJoint: failed to lock bodyB");
    }

    if (!bA->IsDynamic() && !bB->IsDynamic())
        throw std::invalid_argument("Jolt: a constraint needs at least one dynamic body");

    const JPH::RVec3 anchorA(static_cast<JPH::Real>(desc.anchorA[0]),
                             static_cast<JPH::Real>(desc.anchorA[1]),
                             static_cast<JPH::Real>(desc.anchorA[2]));
    const JPH::RVec3 anchorB(static_cast<JPH::Real>(desc.anchorB[0]),
                             static_cast<JPH::Real>(desc.anchorB[1]),
                             static_cast<JPH::Real>(desc.anchorB[2]));
    JPH::Vec3 axis = (axial || desc.kind==5 || desc.kind==6 || desc.kind>=8)
        ? checkAxis(desc.axis) : JPH::Vec3::sAxisY();

    if (desc.kind >= 7 && (!std::isfinite(static_cast<float>(desc.ratio)) || static_cast<float>(desc.ratio) == 0))
        throw std::invalid_argument("Jolt: invalid transmission ratio");
    // Measure support angles along the dynamic body's positive world axis.
    // Reverse limits and motor targets too, preserving the public relative velocity convention.
    const bool reverseSupport = (desc.kind == 2 || desc.kind == 3) && bB->IsStatic() && !bA->IsStatic();
    if (reverseSupport) axis = -axis;
    JPH::Ref<JPH::Constraint> constraint{};
    switch (desc.kind) {
        case 0: { // Fixed
            JPH::FixedConstraintSettings s;
            s.mSpace = JPH::EConstraintSpace::WorldSpace;
            s.mAutoDetectPoint = false;
            s.mPoint1 = anchorA;
            s.mPoint2 = anchorA;
            constraint = s.Create(*bA, *bB);
            break;
        }
        case 1: { // Point (Ball-and-Socket)
            JPH::PointConstraintSettings s;
            s.mSpace = JPH::EConstraintSpace::WorldSpace;
            s.mPoint1 = anchorA;
            s.mPoint2 = anchorA;
            constraint = s.Create(*bA, *bB);
            break;
        }
        case 2: { // Hinge (Revolute)
            JPH::HingeConstraintSettings s;
            s.mSpace = JPH::EConstraintSpace::WorldSpace;
            s.mPoint1 = anchorA;
            s.mPoint2 = anchorA;
            s.mHingeAxis1 = axis;
            s.mHingeAxis2 = axis;
            const JPH::Vec3 normal = axis.GetNormalizedPerpendicular();
            s.mNormalAxis1 = normal;
            s.mNormalAxis2 = normal;
            if (desc.enableLimits) {
                s.mLimitsMin = static_cast<float>(reverseSupport ? -desc.limitMax : desc.limitMin);
                s.mLimitsMax = static_cast<float>(reverseSupport ? -desc.limitMin : desc.limitMax);
            }
            if (desc.springFrequencyHz > 0.0) {
                s.mLimitsSpringSettings.mMode = JPH::ESpringMode::FrequencyAndDamping;
                s.mLimitsSpringSettings.mFrequency = static_cast<float>(desc.springFrequencyHz);
                s.mLimitsSpringSettings.mDamping = static_cast<float>(desc.springDampingRatio);
            }
            auto* hinge = static_cast<JPH::HingeConstraint*>(s.Create(*bA, *bB));
            if (desc.enableMotor) {
                hinge->GetMotorSettings().SetTorqueLimit(static_cast<float>(desc.motorMaxForceOrTorque));
                hinge->SetMotorState(JPH::EMotorState::Velocity);
                hinge->SetTargetAngularVelocity(static_cast<float>(reverseSupport ? -desc.motorTargetVelocity : desc.motorTargetVelocity));
            }
            constraint = hinge;
            break;
        }
        case 3: { // Slider (Prismatic)
            JPH::SliderConstraintSettings s;
            s.mSpace = JPH::EConstraintSpace::WorldSpace;
            s.mAutoDetectPoint = false;
            s.mPoint1 = anchorA;
            s.mPoint2 = anchorA;
            s.mSliderAxis1 = axis;
            s.mSliderAxis2 = axis;
            const JPH::Vec3 normal = axis.GetNormalizedPerpendicular();
            s.mNormalAxis1 = normal;
            s.mNormalAxis2 = normal;
            if (desc.enableLimits) {
                s.mLimitsMin = static_cast<float>(reverseSupport ? -desc.limitMax : desc.limitMin);
                s.mLimitsMax = static_cast<float>(reverseSupport ? -desc.limitMin : desc.limitMax);
            }
            if (desc.springFrequencyHz > 0.0) {
                s.mLimitsSpringSettings.mMode = JPH::ESpringMode::FrequencyAndDamping;
                s.mLimitsSpringSettings.mFrequency = static_cast<float>(desc.springFrequencyHz);
                s.mLimitsSpringSettings.mDamping = static_cast<float>(desc.springDampingRatio);
            }
            auto* slider = static_cast<JPH::SliderConstraint*>(s.Create(*bA, *bB));
            if (desc.enableMotor) {
                slider->GetMotorSettings().SetForceLimit(static_cast<float>(desc.motorMaxForceOrTorque));
                slider->SetMotorState(JPH::EMotorState::Velocity);
                slider->SetTargetVelocity(static_cast<float>(reverseSupport ? -desc.motorTargetVelocity : desc.motorTargetVelocity));
            }
            constraint = slider;
            break;
        }
        case 4: { // Distance / Spring
            JPH::DistanceConstraintSettings s;
            s.mSpace = JPH::EConstraintSpace::WorldSpace;
            s.mPoint1 = anchorA;
            s.mPoint2 = anchorB;
            if (desc.enableLimits) {
                s.mMinDistance = static_cast<float>(std::max(0.0, desc.limitMin));
                s.mMaxDistance = static_cast<float>(std::max(desc.limitMin, desc.limitMax));
            }
            if (desc.springFrequencyHz > 0.0) {
                s.mLimitsSpringSettings.mMode = JPH::ESpringMode::FrequencyAndDamping;
                s.mLimitsSpringSettings.mFrequency = static_cast<float>(desc.springFrequencyHz);
                s.mLimitsSpringSettings.mDamping = static_cast<float>(desc.springDampingRatio);
            }
            constraint = s.Create(*bA, *bB);
            break;
        }
        case 5: { // Cone
            JPH::ConeConstraintSettings s;
            s.mSpace = JPH::EConstraintSpace::WorldSpace;
            s.mPoint1 = anchorA;
            s.mPoint2 = anchorA;
            s.mTwistAxis1 = axis;
            s.mTwistAxis2 = axis;
            s.mHalfConeAngle = static_cast<float>(std::clamp(desc.swingHalfConeRad, 0.0, 3.141592653589793));
            constraint = s.Create(*bA, *bB);
            break;
        }
        case 6: { // SwingTwist
            JPH::SwingTwistConstraintSettings s;
            s.mSpace = JPH::EConstraintSpace::WorldSpace;
            s.mPosition1 = anchorA;
            s.mPosition2 = anchorA;
            s.mTwistAxis1 = axis;
            s.mTwistAxis2 = axis;
            const JPH::Vec3 plane = axis.GetNormalizedPerpendicular();
            s.mPlaneAxis1 = plane;
            s.mPlaneAxis2 = plane;
            s.mNormalHalfConeAngle = static_cast<float>(std::clamp(desc.swingHalfConeRad, 0.0, 3.141592653589793));
            s.mPlaneHalfConeAngle = static_cast<float>(std::clamp(desc.swingHalfConeRad, 0.0, 3.141592653589793));
            if (desc.enableLimits) {
                s.mTwistMinAngle = static_cast<float>(desc.limitMin);
                s.mTwistMaxAngle = static_cast<float>(desc.limitMax);
            }
            constraint = s.Create(*bA, *bB);
            break;
        }
        case 7: { // Pulley
            if (desc.ratio <= 0.0) {
                throw std::invalid_argument("JoltWorldBackend::addJoint(Pulley): ratio must be strictly positive");
            }
            JPH::PulleyConstraintSettings s;
            s.mSpace = JPH::EConstraintSpace::WorldSpace;
            s.mBodyPoint1 = anchorA;
            s.mBodyPoint2 = anchorB;
            s.mFixedPoint1 = JPH::RVec3(static_cast<JPH::Real>(desc.fixedPointA[0]),
                                        static_cast<JPH::Real>(desc.fixedPointA[1]),
                                        static_cast<JPH::Real>(desc.fixedPointA[2]));
            s.mFixedPoint2 = JPH::RVec3(static_cast<JPH::Real>(desc.fixedPointB[0]),
                                        static_cast<JPH::Real>(desc.fixedPointB[1]),
                                        static_cast<JPH::Real>(desc.fixedPointB[2]));
            s.mRatio = static_cast<float>(desc.ratio);
            if (desc.enableLimits) {
                s.mMinLength = static_cast<float>(desc.limitMin);
                s.mMaxLength = static_cast<float>(desc.limitMax);
            }
            constraint = s.Create(*bA, *bB);
            break;
        }
        case 8: { // Gear
            const auto axisB = checkAxis(desc.axisB);
            JPH::GearConstraintSettings s;
            s.mSpace = JPH::EConstraintSpace::WorldSpace;
            s.mHingeAxis1 = axis;
            s.mHingeAxis2 = axisB;
            s.mRatio = static_cast<float>(desc.ratio);
            auto* gear = static_cast<JPH::GearConstraint*>(s.Create(*bA, *bB));
            impl_->pendingGears.push_back({gear, bA, bB, axis, axisB, false});
            constraint = gear;
            break;
        }
        case 9: // RackAndPinion
        default: {
            const auto axisB = checkAxis(desc.axisB);
            JPH::RackAndPinionConstraintSettings s;
            s.mSpace = JPH::EConstraintSpace::WorldSpace;
            s.mHingeAxis = axis;
            s.mSliderAxis = axisB;
            s.mRatio = static_cast<float>(desc.ratio);
            auto* rack = static_cast<JPH::RackAndPinionConstraint*>(s.Create(*bA, *bB));
            impl_->pendingRacks.push_back({rack, bA, bB, axis, axisB, false});
            constraint = rack;
            break;
        }
    }

    constraint->SetNumVelocityStepsOverride(desc.velocityIterations);
    constraint->SetNumPositionStepsOverride(desc.positionIterations);
    if (desc.kind == 2 || desc.kind == 3) {
        const auto* tc = static_cast<const JPH::TwoBodyConstraint*>(constraint.GetPtr());
        const Impl::AxisConstraintRef ref{tc, axis, bA, bB};
        auto& table = (desc.kind == 2) ? impl_->hingesByBody : impl_->slidersByBody;
        table[bA->GetID().GetIndexAndSequenceNumber()].push_back(ref);
        table[bB->GetID().GetIndexAndSequenceNumber()].push_back(ref);
    }
    if (desc.kind == 2 || desc.kind == 3 || desc.kind == 8 || desc.kind == 9)
        impl_->bindingsDirty = true;

    impl_->physicsSystem.AddConstraint(constraint);
    impl_->constraints.push_back(constraint);
    return static_cast<std::uint32_t>(impl_->constraints.size());
}

std::uint32_t JoltWorldBackend::addForceField(const ScForceField3DDesc& desc) {
    for (double x : {desc.strength,desc.radiusMeters,desc.falloffPower,desc.turbulenceFrequency,desc.gustAmplitude,
                     desc.origin[0],desc.origin[1],desc.origin[2]})
        if (!std::isfinite(static_cast<float>(x))) throw std::invalid_argument("Jolt: field parameter out of range");
    if (desc.kind > 5 || !(desc.radiusMeters >= 0 && desc.falloffPower >= 0) ||
        !std::isfinite(desc.strength) || !std::isfinite(desc.radiusMeters+desc.falloffPower) ||
        !std::isfinite(desc.gustFrequencyHz+desc.gustAmplitude+desc.turbulenceFrequency) ||
        (desc.kind == 4 && desc.strength < 0))
        throw std::invalid_argument("Jolt: invalid force field");
    for (int k=0; k<3; ++k)
        if (!std::isfinite(desc.origin[k]) || !std::isfinite(desc.direction[k]))
            throw std::invalid_argument("Jolt: non-finite field position or direction");
    auto field = desc;
    if ((desc.kind == 0 || desc.kind == 1 || desc.kind == 5) && desc.strength != 0) {
        const double length = std::hypot(desc.direction[0], desc.direction[1], desc.direction[2]);
        if (!(length > 0) || !std::isfinite(length))
            throw std::invalid_argument("Jolt: wind, vortex and airflow require a nonzero direction");
        for (auto& component : field.direction) component /= length;
    }
    impl_->forceFields.push_back(field);
    if (desc.kind==5 && desc.affectSoftBodies) impl_->hasAirflow=true;
    return static_cast<std::uint32_t>(impl_->forceFields.size());
}

void JoltWorldBackend::applyForce(std::uint32_t bodyId, const double* forceN) {
    if (bodyId == 0U || bodyId > impl_->bodyIds.size()) {
        throw std::out_of_range("PhysicsWorld3D::applyForce: invalid body id");
    }
    impl_->physicsSystem.GetBodyInterface().AddForce(
        impl_->bodyIds[bodyId - 1U],
        JPH::Vec3(static_cast<float>(forceN[0]), static_cast<float>(forceN[1]), static_cast<float>(forceN[2])));
}

void JoltWorldBackend::applyTorque(std::uint32_t bodyId, const double* torqueNm) {
    if (bodyId == 0U || bodyId > impl_->bodyIds.size()) {
        throw std::out_of_range("PhysicsWorld3D::applyTorque: invalid body id");
    }
    impl_->physicsSystem.GetBodyInterface().AddTorque(
        impl_->bodyIds[bodyId - 1U],
        JPH::Vec3(static_cast<float>(torqueNm[0]), static_cast<float>(torqueNm[1]), static_cast<float>(torqueNm[2])));
}

ScRaycastHit3D JoltWorldBackend::raycast(const double* origin, const double* direction, double maxDistanceMeters) const {
    ScRaycastHit3D out{};
    if (origin == nullptr || direction == nullptr || maxDistanceMeters <= 0.0) {
        return out;
    }
    JPH::Vec3 dir(static_cast<float>(direction[0]), static_cast<float>(direction[1]), static_cast<float>(direction[2]));
    const float len = dir.Length();
    if (len < 1e-8f) return out;
    dir = (dir / len) * static_cast<float>(maxDistanceMeters);

    const JPH::RVec3 orig(static_cast<JPH::Real>(origin[0]),
                          static_cast<JPH::Real>(origin[1]),
                          static_cast<JPH::Real>(origin[2]));
    const JPH::RRayCast ray(orig, dir);
    JPH::RayCastResult hit{};
    if (!impl_->physicsSystem.GetNarrowPhaseQuery().CastRay(ray, hit)) {
        return out;
    }
    out.hit = true;
    out.fraction = static_cast<double>(hit.mFraction);
    const JPH::RVec3 hitPos = ray.GetPointOnRay(hit.mFraction);
    out.position[0] = hitPos.GetX();
    out.position[1] = hitPos.GetY();
    out.position[2] = hitPos.GetZ();
    for (std::size_t i = 0; i < impl_->bodyIds.size(); ++i) {
        if (impl_->bodyIds[i] == hit.mBodyID) {
            out.bodyId = static_cast<std::uint32_t>(i + 1U);
            break;
        }
    }
    JPH::BodyLockRead lock(impl_->physicsSystem.GetBodyLockInterface(), hit.mBodyID);
    if (lock.Succeeded()) {
        const JPH::Vec3 n = lock.GetBody().GetWorldSpaceSurfaceNormal(hit.mSubShapeID2, hitPos);
        out.normal[0] = n.GetX();
        out.normal[1] = n.GetY();
        out.normal[2] = n.GetZ();
    }
    return out;
}

void JoltWorldBackend::step(std::uint32_t iterations, double dt) {
    // Resolve pending transmissions once per assembly, not after every insertion.
    if (impl_->bindingsDirty) {
        auto findAxisSupport = [](const std::unordered_map<JPH::uint32, std::vector<Impl::AxisConstraintRef>>& table,
                                  const JPH::Body* targetBody,
                                  const JPH::Body* peerBody,
                                  const JPH::Vec3& expectedAxis) -> const JPH::TwoBodyConstraint* {
            const auto it = table.find(targetBody->GetID().GetIndexAndSequenceNumber());
            if (it == table.end()) return nullptr;
            for (const auto& entry : it->second) {
                // Reject a hinge/slider that directly joins the two gear/rack bodies together
                if ((entry.b1 == targetBody && entry.b2 == peerBody) ||
                    (entry.b2 == targetBody && entry.b1 == peerBody)) {
                    continue;
                }
                // A dynamic carrier has no absolute zero angle. Only bind a
                // stationary reference with matching signed relative coordinate.
                const bool second = entry.b2 == targetBody;
                if (!(second ? entry.b1 : entry.b2)->IsStatic()) continue;
                const float alignment = entry.worldAxis.Dot(expectedAxis) * (second ? 1.0f : -1.0f);
                if (alignment > 0.99999f) {
                    return entry.constraint;
                }
            }
            return nullptr;
        };
        if (!impl_->pendingGears.empty()) {
            for (auto& pg : impl_->pendingGears) {
                if (pg.bound) continue;
                const auto* hA = findAxisSupport(impl_->hingesByBody, pg.bA, pg.bB, pg.axisA);
                const auto* hB = findAxisSupport(impl_->hingesByBody, pg.bB, pg.bA, pg.axisB);
                if (hA != nullptr && hB != nullptr && hA != hB) {
                    pg.gear->SetConstraints(hA, hB);
                    pg.bound = true;
                }
            }
            std::erase_if(impl_->pendingGears, [](const auto& pg) { return pg.bound; });
        }
        if (!impl_->pendingRacks.empty()) {
            for (auto& pr : impl_->pendingRacks) {
                if (pr.bound) continue;
                const auto* hA = findAxisSupport(impl_->hingesByBody, pr.bA, pr.bB, pr.axisA);
                const auto* sB = findAxisSupport(impl_->slidersByBody, pr.bB, pr.bA, pr.axisB);
                if (hA != nullptr && sB != nullptr) {
                    pr.rack->SetConstraints(hA, sB);
                    pr.bound = true;
                }
            }
            std::erase_if(impl_->pendingRacks, [](const auto& pr) { return pr.bound; });
        }

        impl_->bindingsDirty = false;
    }
    if (impl_->dirtyOptimize) {
        impl_->physicsSystem.OptimizeBroadPhase();
        impl_->dirtyOptimize = false;
    }
    const double requestedDt = dt > 0.0 ? dt : impl_->config.fixedTimeStepSeconds;
    const float stepDt = static_cast<float>(requestedDt);
    const int subSteps = static_cast<int>(std::max<std::uint32_t>(1U, impl_->config.collisionSteps));
    std::vector<JPH::BodyID> movedKinematics;
    if (iterations != 0U && !impl_->pendingKinematicTargets.empty()) {
        const float totalKinDt = static_cast<float>(requestedDt * iterations);
        if (!std::isfinite(totalKinDt))
            throw std::invalid_argument("Jolt: kinematic interval exceeds solver range");
        auto& bi = impl_->physicsSystem.GetBodyInterface();
        movedKinematics.reserve(impl_->pendingKinematicTargets.size());
        for (const auto& kt : impl_->pendingKinematicTargets) {
            const JPH::BodyID bid = impl_->bodyIds[kt.bodyId - 1U];
            bi.MoveKinematic(bid, kt.pos, kt.quat, totalKinDt);
            movedKinematics.push_back(bid);
        }
        impl_->pendingKinematicTargets.clear();
    }
    auto evalDragRate = [](const ScForceField3DDesc& f, const JPH::Vec3& worldPos, double simTime) -> float {
        const JPH::Vec3 orig(static_cast<float>(f.origin[0]), static_cast<float>(f.origin[1]),
                             static_cast<float>(f.origin[2]));
        const JPH::Vec3 rel = worldPos - orig;
        float attenuation = 1.0f;
        if (f.radiusMeters > 0) {
            const float dist = rel.Length();
            if (dist >= static_cast<float>(f.radiusMeters)) return 0.0f;
            const float u = 1.0f - dist / static_cast<float>(f.radiusMeters);
            attenuation = std::pow(std::max(0.0f, u), static_cast<float>(f.falloffPower));
        }
        const float gust =
            1.0f + static_cast<float>(f.gustAmplitude * std::sin(6.283185307179586 * f.gustFrequencyHz * simTime));
        const float rate = static_cast<float>(f.strength) * attenuation * gust;
        if (!std::isfinite(rate)) throw std::runtime_error("Jolt: drag rate overflow");
        return std::max(0.0f, rate);
    };
    // Exact analytical integrator for dv/dt = a - k*v:
    // v(t+h) = v*exp(-k*h) + (a/k)*(1 - exp(-k*h)), preserving exact steady state v_inf = a/k.
    auto integrateAccelDrag = [](const JPH::Vec3& v, const JPH::Vec3& a, float k, float h, const JPH::Vec3& gravity) -> JPH::Vec3 {
        const float kd = k * h;
        if (kd == 0.0f) return v + a * h;
        // Jolt adds gravity*h later. Include gravity in the exponential
        // response but subtract that pending impulse exactly once.
        const float response = -std::expm1(-kd) / k;
        return v * std::exp(-kd) + a * response + gravity * (response - h);
    };
    for (std::uint32_t i = 0; i < iterations; ++i) {
        const bool ipc = impl_->config.ipc && !impl_->softBodyIds.empty();
        if (ipc)
            impl_->collectCloth(impl_->previous, !impl_->contact);
        if (!impl_->forceFields.empty()) {
            auto& bi = impl_->physicsSystem.GetBodyInterface();
            for (const auto& bid : impl_->bodyIds) {
                if (bi.GetMotionType(bid) != JPH::EMotionType::Dynamic) continue;
                // Field acceleration and drag act on the center of mass, independent of the mesh origin.
                const JPH::RVec3 p = bi.GetCenterOfMassPosition(bid);
                const JPH::Vec3 pf(static_cast<float>(p.GetX()), static_cast<float>(p.GetY()), static_cast<float>(p.GetZ()));
                const JPH::Vec3 v = bi.GetLinearVelocity(bid);
                JPH::Vec3 totalAccel = JPH::Vec3::sZero();
                float totalDragRate = 0.0f;
                for (const auto& ff : impl_->forceFields) {
                    if (ff.kind == 4 && ff.affectRigidBodies) {
                        totalDragRate += evalDragRate(ff, pf, impl_->simTimeSeconds);
                    } else if (ff.kind != 5 && ff.affectRigidBodies) {
                        totalAccel += evalField(ff, pf, v, impl_->simTimeSeconds);
                    }
                }
                checkFieldResult(totalAccel, totalDragRate);
                if (totalAccel.LengthSq() > 0 || totalDragRate > 0) {
                    if (totalDragRate == 0) {
                        const auto updated = v + totalAccel * stepDt;
                        checkFieldResult(updated);
                        bi.SetLinearVelocity(bid, updated);
                    } else {
                        // Supply the mean force across the outer step. An up-front
                        // gravity correction can launch a falling body upwards on
                        // the first collision substep. Jolt retains force until the last.
                        JPH::BodyLockWrite lock(impl_->physicsSystem.GetBodyLockInterface(), bid);
                        if (!lock.Succeeded()) throw std::runtime_error("Jolt: drag body unavailable");
                        auto& body = lock.GetBody();
                        const auto* mp = body.GetMotionProperties();
                        const float invMass = mp->GetInverseMass();
                        const auto external = impl_->physicsSystem.GetGravity() * mp->GetGravityFactor()
                                            + body.GetAccumulatedForce() * invMass;
                        const double k = totalDragRate;
                        const double response = -std::expm1(-k * stepDt) / (k * stepDt);
                        const auto correction = totalAccel * static_cast<float>(response)
                            - v * static_cast<float>(k * response)
                            + external * static_cast<float>(response - 1.0);
                        const auto force = correction / invMass;
                        checkFieldResult(body.GetAccumulatedForce() + force);
                        body.AddForce(force);
                    }
                    bi.ActivateBody(bid);
                }
            }
            auto &lockIf = impl_->physicsSystem.GetBodyLockInterface();
            for (std::size_t index = 0; index < impl_->softBodyIds.size(); ++index) {
                const auto sbid = impl_->softBodyIds[index];
                bool anyApplied = false;
                {
                    JPH::BodyLockWrite lock(lockIf, sbid);
                    if (!lock.Succeeded())
                        continue;
                    JPH::Body &body = lock.GetBody();
                    auto *mp = static_cast<JPH::SoftBodyMotionProperties *>(body.GetMotionProperties());
                    if (mp == nullptr)
                        continue;
                    const JPH::RMat44 com = body.GetCenterOfMassTransform();
                    const auto localGravity = com.Multiply3x3Transposed(
                        impl_->physicsSystem.GetGravity() * mp->GetGravityFactor());
                    if(impl_->hasAirflow)anyApplied=impl_->applyAirflow(index,*mp,com,stepDt);
                    auto& verts = mp->GetVertices();
                    for (auto& vert : verts) {
                        if (vert.mInvMass <= 0.0f) continue; // pinned vertex
                        const JPH::RVec3 wp = com * vert.mPosition;
                        const JPH::Vec3 wpf(static_cast<float>(wp.GetX()), static_cast<float>(wp.GetY()), static_cast<float>(wp.GetZ()));
                        JPH::Vec3 totalAccel = JPH::Vec3::sZero();
                        float totalDragRate = 0.0f;
                        for (const auto& ff : impl_->forceFields) {
                            if (ff.kind == 4 && ff.affectSoftBodies) {
                                totalDragRate += evalDragRate(ff, wpf, impl_->simTimeSeconds);
                            } else if (ff.kind != 5 && ff.affectSoftBodies) {
                                totalAccel += evalField(ff, wpf, vert.mVelocity, impl_->simTimeSeconds);
                            }
                        }
                        checkFieldResult(totalAccel, totalDragRate);
                        if (totalAccel.LengthSq() > 0 || totalDragRate > 0) {
                            vert.mVelocity = integrateAccelDrag(vert.mVelocity, com.Multiply3x3Transposed(totalAccel), totalDragRate, stepDt, localGravity);
                            checkFieldResult(vert.mVelocity);
                            anyApplied = true;
                        }
                    }
                }
                if (anyApplied) {
                    bi.ActivateBody(sbid);
                }
            }
        }
        if (impl_->physicsSystem.Update(stepDt, subSteps, impl_->tempAllocator.get(), impl_->jobSystem.get()) !=
            JPH::EPhysicsUpdateError::None)
            throw std::runtime_error("PhysicsWorld3D: Jolt contact capacity exhausted, discard incomplete world");
        if (ipc)
            impl_->resolveContacts(stepDt);
        // Match scene timestamps even when the float solver dt is rounded.
        const double increment = requestedDt - impl_->timeError;
        const double nextTime = impl_->simTimeSeconds + increment;
        impl_->timeError = (nextTime - impl_->simTimeSeconds) - increment;
        impl_->simTimeSeconds = nextTime;
        ++impl_->stepCount;
    }
    if (!movedKinematics.empty()) {
        auto& bi = impl_->physicsSystem.GetBodyInterface();
        for (const JPH::BodyID bid : movedKinematics) {
            bi.SetLinearAndAngularVelocity(bid, JPH::Vec3::sZero(), JPH::Vec3::sZero());
        }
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


} // namespace stucanvas::storm::detail
