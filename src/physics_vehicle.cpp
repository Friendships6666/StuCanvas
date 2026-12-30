#include "physics_vehicle.h"

#include <Jolt/Jolt.h>
#include "physics_solvers.h"
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Vehicle/VehicleAntiRollBar.h>
#include <Jolt/Physics/Vehicle/VehicleCollisionTester.h>
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>
#include <Jolt/Physics/Vehicle/WheeledVehicleController.h>

#include <algorithm>
#include <cmath>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

namespace stucanvas::storm::detail {

namespace {

constexpr float kDegToRad = 0.01745329251994329577f;

namespace VehLayers {
static constexpr JPH::ObjectLayer NON_MOVING = 0;
static constexpr JPH::ObjectLayer MOVING = 1;
static constexpr JPH::ObjectLayer NUM_LAYERS = 2;
} // namespace VehLayers

namespace VehBPLayers {
static constexpr JPH::BroadPhaseLayer NON_MOVING(0);
static constexpr JPH::BroadPhaseLayer MOVING(1);
static constexpr JPH::uint NUM_LAYERS(2);
} // namespace VehBPLayers

class VehBPLayerInterface final : public JPH::BroadPhaseLayerInterface {
public:
    VehBPLayerInterface() {
        map_[VehLayers::NON_MOVING] = VehBPLayers::NON_MOVING;
        map_[VehLayers::MOVING] = VehBPLayers::MOVING;
    }
    JPH::uint GetNumBroadPhaseLayers() const override { return VehBPLayers::NUM_LAYERS; }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer inLayer) const override { return map_[inLayer]; }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer inLayer) const override {
        return (static_cast<JPH::BroadPhaseLayer::Type>(inLayer) == 0) ? "NON_MOVING" : "MOVING";
    }
#endif
private:
    JPH::BroadPhaseLayer map_[VehLayers::NUM_LAYERS];
};

class VehObjVsBPFilter final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer inLayer1, JPH::BroadPhaseLayer inLayer2) const override {
        if (inLayer1 == VehLayers::NON_MOVING) return inLayer2 == VehBPLayers::MOVING;
        return true;
    }
};

class VehObjPairFilter final : public JPH::ObjectLayerPairFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer inObject1, JPH::ObjectLayer inObject2) const override {
        if (inObject1 == VehLayers::NON_MOVING) return inObject2 == VehLayers::MOVING;
        return true;
    }
};



} // namespace

std::vector<ScVehicleFrame> scSimulateVehicle3D(const ScVehicleSimConfig &cfg,
                                                std::uint32_t iterations,
                                                std::uint32_t sampleEveryNSteps) {
    for (double value : {cfg.timeStepSeconds, cfg.engineMaxRpm, cfg.chassisMassKg, cfg.wheelRadiusMeters,
                         cfg.wheelWidthMeters, cfg.wheelBaseHalfMeters, cfg.trackWidthHalfMeters,
                         cfg.chassisHalfExtentsMeters[0], cfg.chassisHalfExtentsMeters[1],
                         cfg.chassisHalfExtentsMeters[2]}) {
        if (!(static_cast<float>(value) > 0) || !std::isfinite(static_cast<float>(value)))
            throw std::invalid_argument("VehicleScene3D: expected finite positive time step, RPM, mass and dimensions");
    }
    if (!std::isfinite(cfg.maxSteerAngleDeg) || cfg.maxSteerAngleDeg < 0.0 || cfg.maxSteerAngleDeg >= 89.0 ||
        !std::isfinite(cfg.floorYMeters) ||
        !std::isfinite(cfg.initialPositionMeters[0] + cfg.initialPositionMeters[1] + cfg.initialPositionMeters[2]) ||
        !std::isfinite(cfg.gravityMps2[0] + cfg.gravityMps2[1] + cfg.gravityMps2[2])) {
        throw std::invalid_argument("VehicleScene3D: invalid steer angle, floor, initial position or gravity");
    }
    for (const auto& ev : cfg.controls) {
        if (!(std::abs(ev.forward) <= 1 && std::abs(ev.right) <= 1 &&
              ev.brake >= 0 && ev.brake <= 1 && ev.handBrake >= 0 && ev.handBrake <= 1)) {
            throw std::invalid_argument("VehicleScene3D: steering and throttle require [-1,1], brakes require [0,1]");
        }
    }
    if (!(cfg.suspensionMinLengthMeters >= 0 && cfg.suspensionMaxLengthMeters >= cfg.suspensionMinLengthMeters &&
          cfg.suspensionFrequencyHz > 0 && cfg.suspensionDamping >= 0 && cfg.engineMaxTorqueNm >= 0) ||
        !std::isfinite(cfg.suspensionMaxLengthMeters + cfg.suspensionFrequencyHz + cfg.suspensionDamping + cfg.engineMaxTorqueNm))
        throw std::invalid_argument("VehicleScene3D: invalid suspension or torque");
    for (double v : {cfg.floorYMeters, cfg.initialPositionMeters[0], cfg.initialPositionMeters[1],
                     cfg.initialPositionMeters[2], cfg.gravityMps2[0], cfg.gravityMps2[1], cfg.gravityMps2[2],
                     cfg.suspensionMinLengthMeters, cfg.suspensionMaxLengthMeters, cfg.suspensionFrequencyHz,
                     cfg.suspensionDamping, cfg.engineMaxTorqueNm})
        if (!std::isfinite(static_cast<float>(v)) || (v != 0 && static_cast<float>(v) == 0))
            throw std::invalid_argument("VehicleScene3D: parameter outside single-precision range");
    ensureJoltInitialized();
    const std::uint32_t stride = std::max(1U, sampleEveryNSteps);

    JPH::TempAllocatorImplWithMallocFallback tempAlloc(8U * 1024U * 1024U);
    const unsigned int hwThreads = std::max(1U, std::min(4U, std::thread::hardware_concurrency()));
    JPH::JobSystemThreadPool jobSystem(JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers,
                                       static_cast<int>(hwThreads > 1U ? hwThreads - 1U : 1U));

    VehBPLayerInterface bpLayer;
    VehObjVsBPFilter objVsBp;
    VehObjPairFilter objPair;

    JPH::PhysicsSystem physSys;
    physSys.Init(512U, 0U, 512U, 512U, bpLayer, objVsBp, objPair);
    physSys.SetGravity(JPH::Vec3(static_cast<float>(cfg.gravityMps2[0]),
                                 static_cast<float>(cfg.gravityMps2[1]),
                                 static_cast<float>(cfg.gravityMps2[2])));

    JPH::BodyInterface& bodyIface = physSys.GetBodyInterface();

    // Ground plane
    JPH::BodyCreationSettings groundSettings(
        new JPH::BoxShape(JPH::Vec3(500.0f, 0.5f, 500.0f)),
        JPH::RVec3(0.0f, static_cast<float>(cfg.floorYMeters - 0.5), 0.0f),
        JPH::Quat::sIdentity(),
        JPH::EMotionType::Static,
        VehLayers::NON_MOVING);
    groundSettings.mFriction = 1.0f;
    const JPH::BodyID groundId = bodyIface.CreateAndAddBody(groundSettings, JPH::EActivation::DontActivate);

    // Vehicle chassis body (with lowered center of mass for realistic handling)
    const JPH::Vec3 halfExt(static_cast<float>(cfg.chassisHalfExtentsMeters[0]),
                            static_cast<float>(cfg.chassisHalfExtentsMeters[1]),
                            static_cast<float>(cfg.chassisHalfExtentsMeters[2]));
    JPH::RefConst<JPH::Shape> chassisShape =
        JPH::OffsetCenterOfMassShapeSettings(JPH::Vec3(0.0f, -0.20f, 0.0f), new JPH::BoxShape(halfExt))
            .Create().Get();

    JPH::BodyCreationSettings carBodySettings(
        chassisShape,
        JPH::RVec3(static_cast<float>(cfg.initialPositionMeters[0]),
                   static_cast<float>(cfg.initialPositionMeters[1]),
                   static_cast<float>(cfg.initialPositionMeters[2])),
        JPH::Quat::sIdentity(),
        JPH::EMotionType::Dynamic,
        VehLayers::MOVING);
    carBodySettings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
    carBodySettings.mMassPropertiesOverride.mMass = static_cast<float>(cfg.chassisMassKg);
    JPH::Body* carBody = bodyIface.CreateBody(carBodySettings);
    if (carBody == nullptr) {
        throw std::runtime_error("VehicleScene3D: failed to create Jolt chassis body");
    }
    bodyIface.AddBody(carBody->GetID(), JPH::EActivation::Activate);

    // Jolt Native VehicleConstraint + WheeledVehicleController
    JPH::VehicleConstraintSettings vehSettings;
    vehSettings.mUp = JPH::Vec3::sAxisY();
    vehSettings.mForward = JPH::Vec3::sAxisZ();
    vehSettings.mMaxPitchRollAngle = 60.0f * kDegToRad;

    const float wb = static_cast<float>(cfg.wheelBaseHalfMeters);
    const float tr = static_cast<float>(cfg.trackWidthHalfMeters);
    const float attachY = -static_cast<float>(cfg.chassisHalfExtentsMeters[1]) * 0.45f;
    const std::array<JPH::Vec3, 4> wheelPos = {
        JPH::Vec3(-tr, attachY,  wb), // FL
        JPH::Vec3( tr, attachY,  wb), // FR
        JPH::Vec3(-tr, attachY, -wb), // RL
        JPH::Vec3( tr, attachY, -wb), // RR
    };

    for (std::size_t i = 0; i < 4U; ++i) {
        auto* w = new JPH::WheelSettingsWV();
        w->mPosition = wheelPos[i];
        w->mSuspensionMinLength = static_cast<float>(cfg.suspensionMinLengthMeters);
        w->mSuspensionMaxLength = static_cast<float>(cfg.suspensionMaxLengthMeters);
        w->mSuspensionSpring.mFrequency = static_cast<float>(cfg.suspensionFrequencyHz);
        w->mSuspensionSpring.mDamping = static_cast<float>(cfg.suspensionDamping);
        w->mRadius = static_cast<float>(cfg.wheelRadiusMeters);
        w->mWidth = static_cast<float>(cfg.wheelWidthMeters);
        w->mMaxSteerAngle = (i < 2U) ? (static_cast<float>(cfg.maxSteerAngleDeg) * kDegToRad) : 0.0f;
        w->mMaxHandBrakeTorque = (i >= 2U) ? 4000.0f : 0.0f;
        vehSettings.mWheels.push_back(w);
    }

    auto* controllerSettings = new JPH::WheeledVehicleControllerSettings();
    controllerSettings->mEngine.mMaxTorque = static_cast<float>(cfg.engineMaxTorqueNm);
    const float maxRpm = static_cast<float>(cfg.engineMaxRpm);
    controllerSettings->mEngine.mMaxRPM = maxRpm;
    controllerSettings->mEngine.mMinRPM = std::min(controllerSettings->mEngine.mMinRPM, maxRpm * 0.25f);
    controllerSettings->mTransmission.mMode = JPH::ETransmissionMode::Auto;
    controllerSettings->mTransmission.mShiftUpRPM = std::min(controllerSettings->mTransmission.mShiftUpRPM, maxRpm * 0.85f);
    controllerSettings->mTransmission.mShiftDownRPM =
        std::min(controllerSettings->mTransmission.mShiftDownRPM, controllerSettings->mTransmission.mShiftUpRPM * 0.55f);
    controllerSettings->mDifferentials.resize(cfg.fourWheelDrive ? 2U : 1U);
    if (cfg.fourWheelDrive) {
        controllerSettings->mDifferentials[0].mLeftWheel = 0;
        controllerSettings->mDifferentials[0].mRightWheel = 1;
        controllerSettings->mDifferentials[0].mEngineTorqueRatio = 0.45f;
        controllerSettings->mDifferentials[1].mLeftWheel = 2;
        controllerSettings->mDifferentials[1].mRightWheel = 3;
        controllerSettings->mDifferentials[1].mEngineTorqueRatio = 0.55f;
    } else {
        controllerSettings->mDifferentials[0].mLeftWheel = 2;
        controllerSettings->mDifferentials[0].mRightWheel = 3;
        controllerSettings->mDifferentials[0].mEngineTorqueRatio = 1.0f;
    }
    vehSettings.mController = controllerSettings;

    // Front & rear anti-roll bars
    vehSettings.mAntiRollBars.resize(2U);
    vehSettings.mAntiRollBars[0].mLeftWheel = 0;
    vehSettings.mAntiRollBars[0].mRightWheel = 1;
    vehSettings.mAntiRollBars[1].mLeftWheel = 2;
    vehSettings.mAntiRollBars[1].mRightWheel = 3;

    JPH::Ref<JPH::VehicleConstraint> constraint = new JPH::VehicleConstraint(*carBody, vehSettings);
    JPH::Ref<JPH::VehicleCollisionTester> tester = new JPH::VehicleCollisionTesterCastCylinder(VehLayers::MOVING);
    constraint->SetVehicleCollisionTester(tester);
    physSys.AddConstraint(constraint);
    physSys.AddStepListener(constraint);

    auto* controller = static_cast<JPH::WheeledVehicleController*>(constraint->GetController());

    float curForward = 0.0f;
    float curRight = 0.0f;
    float curBrake = 0.0f;
    float curHandBrake = 0.0f;

    const double dt = cfg.timeStepSeconds;
    std::vector<ScVehicleFrame> frames;

    // Pre-sort control events by stepIndex for O(T + E log E) scheduling instead of O(T * E)
    std::vector<const ScVehicleControlEvent*> sortedControls;
    sortedControls.reserve(cfg.controls.size());
    for (const auto& ev : cfg.controls) sortedControls.push_back(&ev);
    std::stable_sort(sortedControls.begin(), sortedControls.end(),
                     [](const ScVehicleControlEvent* a, const ScVehicleControlEvent* b) {
                         return a->stepIndex < b->stepIndex;
                     });
    std::size_t ctrlCursor = 0U;

    bool contactOverflow = false;
    for (std::uint32_t step = 0U; step < iterations; ++step) {
        while (ctrlCursor < sortedControls.size() && sortedControls[ctrlCursor]->stepIndex < step) {
            ++ctrlCursor;
        }
        while (ctrlCursor < sortedControls.size() && sortedControls[ctrlCursor]->stepIndex == step) {
            const auto& ev = *sortedControls[ctrlCursor++];
            curForward = static_cast<float>(ev.forward);
            curRight = static_cast<float>(ev.right);
            curBrake = static_cast<float>(ev.brake);
            curHandBrake = static_cast<float>(ev.handBrake);
        }
        controller->SetDriverInput(curForward, curRight, curBrake, curHandBrake);
        if (std::abs(curForward) > 1e-4f || std::abs(curRight) > 1e-4f) {
            bodyIface.ActivateBody(carBody->GetID());
        }

        if (physSys.Update(static_cast<float>(dt), 1, &tempAlloc, &jobSystem) != JPH::EPhysicsUpdateError::None) {
            contactOverflow = true;
            break;
        }

        const std::uint32_t stepNum = step + 1U;
        if ((stepNum % stride) == 0U || stepNum == iterations) {
            ScVehicleFrame frame{};
            frame.stepIndex = stepNum;
            frame.timeSeconds = static_cast<double>(stepNum) * dt;

            const JPH::RVec3 cp = bodyIface.GetPosition(carBody->GetID());
            const JPH::RVec3 comPos = bodyIface.GetCenterOfMassPosition(carBody->GetID());
            const JPH::Quat cq = bodyIface.GetRotation(carBody->GetID());
            const JPH::Vec3 cvCom = bodyIface.GetLinearVelocity(carBody->GetID());
            const JPH::Vec3 cw = bodyIface.GetAngularVelocity(carBody->GetID());
            // Exact rigid-body velocity at chassis origin cp: v(cp) = v(com) + omega x (cp - com)
            const JPH::Vec3 rOffset(static_cast<float>(cp.GetX() - comPos.GetX()),
                                    static_cast<float>(cp.GetY() - comPos.GetY()),
                                    static_cast<float>(cp.GetZ() - comPos.GetZ()));
            const JPH::Vec3 cvOrigin = cvCom + cw.Cross(rOffset);
            frame.chassisPositionMeters = {cp.GetX(), cp.GetY(), cp.GetZ()};
            frame.chassisRotationQuat = {cq.GetX(), cq.GetY(), cq.GetZ(), cq.GetW()};
            frame.chassisVelocityMps = {cvOrigin.GetX(), cvOrigin.GetY(), cvOrigin.GetZ()};
            frame.engineRpm = static_cast<double>(controller->GetEngine().GetCurrentRPM());
            frame.currentGear = controller->GetTransmission().GetCurrentGear();

            frame.wheels.resize(4U);
            for (JPH::uint wi = 0U; wi < 4U; ++wi) {
                const JPH::Wheel* w = constraint->GetWheel(wi);
                const JPH::RMat44 wMat = constraint->GetWheelWorldTransform(
                    wi, JPH::Vec3::sAxisY(), JPH::Vec3::sAxisX());
                const JPH::RVec3 wp = wMat.GetTranslation();
                const JPH::Quat wq = wMat.GetQuaternion();
                frame.wheels[wi] = {
                    .positionMeters = {wp.GetX(), wp.GetY(), wp.GetZ()},
                    .rotationQuat = {wq.GetX(), wq.GetY(), wq.GetZ(), wq.GetW()},
                    .steerAngleRad = static_cast<double>(w->GetSteerAngle()),
                    .suspensionLengthMeters = static_cast<double>(w->GetSuspensionLength()),
                    .hasContact = w->HasContact(),
                };
            }
            frames.push_back(std::move(frame));
        }
    }

    physSys.RemoveStepListener(constraint);
    physSys.RemoveConstraint(constraint);
    bodyIface.RemoveBody(carBody->GetID());
    bodyIface.DestroyBody(carBody->GetID());
    bodyIface.RemoveBody(groundId);
    bodyIface.DestroyBody(groundId);

    if (contactOverflow) throw std::runtime_error("VehicleScene3D: Jolt contact capacity exhausted");
    return frames;
}

} // namespace stucanvas::storm::detail
