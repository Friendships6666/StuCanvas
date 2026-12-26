#include "physics_plugin_abi.h"

#include <chrono/functions/ChFunctionConst.h>
#include <chrono/functions/ChFunctionSine.h>
#include <chrono/physics/ChBody.h>
#include <chrono/physics/ChLinkDistance.h>
#include <chrono/physics/ChLinkLock.h>
#include <chrono/physics/ChLinkLockGear.h>
#include <chrono/physics/ChLinkLockScrew.h>
#include <chrono/physics/ChLinkMotorLinearSpeed.h>
#include <chrono/physics/ChLinkMotorRotationAngle.h>
#include <chrono/physics/ChLinkMotorRotationSpeed.h>
#include <chrono/physics/ChLinkRSDA.h>
#include <chrono/physics/ChLinkTSDA.h>
#include <chrono/physics/ChLinkUniversal.h>
#include <chrono/physics/ChSystemNSC.h>
#include <chrono/physics/ChSystemSMC.h>

#include <cmath>
#include <memory>
#include <vector>

namespace {

chrono::ChFramed makeFrameFromAxis(const double anchor[3], const double axis[3]) {
    chrono::ChVector3d pos(anchor[0], anchor[1], anchor[2]);
    chrono::ChVector3d zAxis(axis[0], axis[1], axis[2]);
    const double len = zAxis.Length();
    if (len < 1e-9) {
        zAxis = chrono::ChVector3d(0.0, 0.0, 1.0);
    } else {
        zAxis /= len;
    }
    chrono::ChVector3d ref = (std::abs(zAxis.z()) < 0.9) ? chrono::ChVector3d(0.0, 0.0, 1.0)
                                                         : chrono::ChVector3d(1.0, 0.0, 0.0);
    chrono::ChVector3d xAxis = chrono::Vcross(ref, zAxis).GetNormalized();
    chrono::ChVector3d yAxis = chrono::Vcross(zAxis, xAxis).GetNormalized();
    chrono::ChMatrix33d rot(xAxis, yAxis, zAxis);
    return chrono::ChFramed(pos, rot);
}

int runSystem(chrono::ChSystem& sys,
              const ScChronoSimParamsC& params,
              const ScChronoBodyC* bodies,
              const ScChronoLinkC* links,
              ScChronoBodyStateC* outFramesFlat) {
    sys.SetGravitationalAcceleration(
        chrono::ChVector3d(params.gravityMps2[0], params.gravityMps2[1], params.gravityMps2[2]));

    auto ground = std::make_shared<chrono::ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);

    std::vector<std::shared_ptr<chrono::ChBody>> chBodies;
    chBodies.reserve(params.bodyCount);
    for (std::uint32_t i = 0; i < params.bodyCount; ++i) {
        const auto& b = bodies[i];
        auto body = std::make_shared<chrono::ChBody>();
        body->SetMass(b.massKg > 1e-6 ? b.massKg : 1.0);
        body->SetInertiaXX(chrono::ChVector3d(
            b.inertiaDiag[0] > 1e-6 ? b.inertiaDiag[0] : 0.1,
            b.inertiaDiag[1] > 1e-6 ? b.inertiaDiag[1] : 0.1,
            b.inertiaDiag[2] > 1e-6 ? b.inertiaDiag[2] : 0.1));
        body->SetPos(chrono::ChVector3d(b.position[0], b.position[1], b.position[2]));
        body->SetPosDt(chrono::ChVector3d(b.velocity[0], b.velocity[1], b.velocity[2]));
        body->SetFixed(b.fixed != 0U);
        sys.AddBody(body);
        chBodies.push_back(std::move(body));
    }

    auto getBody = [&](std::int32_t idx) -> std::shared_ptr<chrono::ChBody> {
        if (idx < 0 || static_cast<std::uint32_t>(idx) >= chBodies.size()) {
            return ground;
        }
        return chBodies[static_cast<std::size_t>(idx)];
    };

    for (std::uint32_t i = 0; i < params.linkCount; ++i) {
        const auto& l = links[i];
        auto bA = getBody(l.bodyA);
        auto bB = getBody(l.bodyB);
        if (l.kind == 0U) {
            auto rev = std::make_shared<chrono::ChLinkLockRevolute>();
            rev->Initialize(bA, bB, makeFrameFromAxis(l.anchorA, l.axis));
            sys.AddLink(rev);
        } else if (l.kind == 1U) {
            auto sph = std::make_shared<chrono::ChLinkLockSpherical>();
            sph->Initialize(bA, bB, chrono::ChFramed(chrono::ChVector3d(l.anchorA[0], l.anchorA[1], l.anchorA[2])));
            sys.AddLink(sph);
        } else if (l.kind == 2U) {
            auto pris = std::make_shared<chrono::ChLinkLockPrismatic>();
            pris->Initialize(bA, bB, makeFrameFromAxis(l.anchorA, l.axis));
            sys.AddLink(pris);
        } else if (l.kind == 3U) {
            auto tsda = std::make_shared<chrono::ChLinkTSDA>();
            tsda->Initialize(
                bA, bB, false,
                chrono::ChVector3d(l.anchorA[0], l.anchorA[1], l.anchorA[2]),
                chrono::ChVector3d(l.anchorB[0], l.anchorB[1], l.anchorB[2]));
            tsda->SetSpringCoefficient(l.stiffnessNpm);
            tsda->SetDampingCoefficient(l.dampingNsPm);
            if (l.restLengthMeters >= 0.0) {
                tsda->SetRestLength(l.restLengthMeters);
            }
            sys.AddLink(tsda);
        } else if (l.kind == 4U) { // Universal Joint (Cardan)
            auto univ = std::make_shared<chrono::ChLinkUniversal>();
            univ->Initialize(bA, bB, makeFrameFromAxis(l.anchorA, l.axis));
            sys.AddLink(univ);
        } else if (l.kind == 5U) { // Cylindrical Joint
            auto cyl = std::make_shared<chrono::ChLinkLockCylindrical>();
            cyl->Initialize(bA, bB, makeFrameFromAxis(l.anchorA, l.axis));
            sys.AddLink(cyl);
        } else if (l.kind == 6U) { // Planar Joint
            auto plan = std::make_shared<chrono::ChLinkLockPlanar>();
            plan->Initialize(bA, bB, makeFrameFromAxis(l.anchorA, l.axis));
            sys.AddLink(plan);
        } else if (l.kind == 7U) { // Fixed Lock
            auto lock = std::make_shared<chrono::ChLinkLockLock>();
            lock->Initialize(bA, bB, makeFrameFromAxis(l.anchorA, l.axis));
            sys.AddLink(lock);
        } else if (l.kind == 8U) { // Rigid Distance Rod
            auto dist = std::make_shared<chrono::ChLinkDistance>();
            dist->Initialize(
                bA, bB, false,
                chrono::ChVector3d(l.anchorA[0], l.anchorA[1], l.anchorA[2]),
                chrono::ChVector3d(l.anchorB[0], l.anchorB[1], l.anchorB[2]),
                true);
            sys.AddLink(dist);
        } else if (l.kind == 9U) { // Gear Transmission
            auto gear = std::make_shared<chrono::ChLinkLockGear>();
            gear->Initialize(bA, bB, makeFrameFromAxis(l.anchorA, l.axis));
            gear->SetFrameShaft1(chrono::ChFramed(
                bA->TransformPointParentToLocal(chrono::ChVector3d(l.anchorA[0], l.anchorA[1], l.anchorA[2])),
                makeFrameFromAxis(l.anchorA, l.axis).GetRot()));
            gear->SetFrameShaft2(chrono::ChFramed(
                bB->TransformPointParentToLocal(chrono::ChVector3d(l.anchorB[0], l.anchorB[1], l.anchorB[2])),
                makeFrameFromAxis(l.anchorB, l.axisB).GetRot()));
            gear->SetTransmissionRatio(std::abs(l.ratioOrPitch) > 1e-6 ? std::abs(l.ratioOrPitch) : 1.0);
            gear->SetEnforcePhase(true);
            sys.AddLink(gear);
        } else if (l.kind == 10U) { // Screw / Leadscrew Joint
            auto screw = std::make_shared<chrono::ChLinkLockScrew>();
            screw->Initialize(bA, bB, makeFrameFromAxis(l.anchorA, l.axis));
            screw->SetTransmissionRatio(std::abs(l.ratioOrPitch) > 1e-6 ? l.ratioOrPitch : 0.02);
            sys.AddLink(screw);
        } else if (l.kind == 11U) { // Rotary Motor (Constant Speed): drives bB relative to bA along +axis
            auto mot = std::make_shared<chrono::ChLinkMotorRotationSpeed>();
            mot->Initialize(bB, bA, makeFrameFromAxis(l.anchorA, l.axis));
            mot->SetSpeedFunction(std::make_shared<chrono::ChFunctionConst>(l.motorSpeedOrTarget));
            sys.AddLink(mot);
        } else if (l.kind == 12U) { // Rotary Motor (Angle / Sinusoidal Servo): drives bB relative to bA along +axis
            auto mot = std::make_shared<chrono::ChLinkMotorRotationAngle>();
            mot->Initialize(bB, bA, makeFrameFromAxis(l.anchorA, l.axis));
            if (std::abs(l.motorAmplitude) > 1e-6 && l.motorFrequencyHz > 1e-6) {
                mot->SetAngleFunction(std::make_shared<chrono::ChFunctionSine>(l.motorAmplitude, l.motorFrequencyHz));
            } else {
                mot->SetAngleFunction(std::make_shared<chrono::ChFunctionConst>(l.motorSpeedOrTarget));
            }
            sys.AddLink(mot);
        } else if (l.kind == 13U) { // Linear Motor (Speed / Hydraulic Actuator): drives bB relative to bA along +axis
            auto mot = std::make_shared<chrono::ChLinkMotorLinearSpeed>();
            mot->Initialize(bB, bA, makeFrameFromAxis(l.anchorA, l.axis));
            mot->SetSpeedFunction(std::make_shared<chrono::ChFunctionConst>(l.motorSpeedOrTarget));
            sys.AddLink(mot);
        } else if (l.kind == 14U) { // Rotational Spring-Damper (RSDA)
            auto rsda = std::make_shared<chrono::ChLinkRSDA>();
            rsda->Initialize(bA, bB, makeFrameFromAxis(l.anchorA, l.axis));
            rsda->SetSpringCoefficient(l.stiffnessNpm);
            rsda->SetDampingCoefficient(l.dampingNsPm);
            rsda->SetRestAngle(l.restLengthMeters);
            sys.AddLink(rsda);
        }
    }

    const double dt = (params.timeStepSeconds > 0.0) ? params.timeStepSeconds : (1.0 / 100.0);
    for (std::uint32_t step = 0; step < params.iterations; ++step) {
        sys.DoStepDynamics(dt);
        for (std::uint32_t i = 0; i < params.bodyCount; ++i) {
            const auto& body = chBodies[i];
            ScChronoBodyStateC& dst = outFramesFlat[static_cast<std::size_t>(step) * params.bodyCount + i];
            const auto pos = body->GetPos();
            const auto rot = body->GetRot();
            const auto vel = body->GetPosDt();
            const auto ang = body->GetAngVelParent();
            dst.position[0] = pos.x();
            dst.position[1] = pos.y();
            dst.position[2] = pos.z();
            dst.rotationQuat[0] = rot.e1();
            dst.rotationQuat[1] = rot.e2();
            dst.rotationQuat[2] = rot.e3();
            dst.rotationQuat[3] = rot.e0();
            dst.velocity[0] = vel.x();
            dst.velocity[1] = vel.y();
            dst.velocity[2] = vel.z();
            dst.angularVelocity[0] = ang.x();
            dst.angularVelocity[1] = ang.y();
            dst.angularVelocity[2] = ang.z();
        }
    }
    return 0;
}

} // namespace

extern "C" __attribute__((visibility("default")))
int sc_chrono_simulate_3d(const ScChronoSimParamsC* params,
                          const ScChronoBodyC* bodies,
                          const ScChronoLinkC* links,
                          ScChronoBodyStateC* outFramesFlat) {
    if (params == nullptr || (params->bodyCount > 0U && (bodies == nullptr || outFramesFlat == nullptr))) {
        return 1;
    }
    try {
        if (params->smoothContact != 0U) {
            chrono::ChSystemSMC sys;
            return runSystem(sys, *params, bodies, links, outFramesFlat);
        }
        chrono::ChSystemNSC sys;
        return runSystem(sys, *params, bodies, links, outFramesFlat);
    } catch (...) {
        return 2;
    }
}
