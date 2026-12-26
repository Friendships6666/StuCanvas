#pragma once

#include <array>
#include <cstdint>
#include <vector>

namespace stucanvas::storm::detail {

struct ScVehicleControlEvent {
    std::uint32_t stepIndex{0U};
    double forward{0.0};   // [-1, 1] throttle / reverse
    double right{0.0};     // [-1, 1] steering
    double brake{0.0};     // [0, 1]
    double handBrake{0.0}; // [0, 1]
};

struct ScVehicleSimConfig {
    std::array<double, 3> gravityMps2{0.0, -9.81, 0.0};
    double timeStepSeconds{1.0 / 60.0};
    double floorYMeters{0.0};

    // Chassis
    std::array<double, 3> initialPositionMeters{0.0, 0.9, 0.0};
    std::array<double, 3> chassisHalfExtentsMeters{0.95, 0.35, 2.15};
    double chassisMassKg{1500.0};

    // Wheels & Suspension (4-wheel symmetric layout)
    double wheelRadiusMeters{0.36};
    double wheelWidthMeters{0.24};
    double wheelBaseHalfMeters{1.35};
    double trackWidthHalfMeters{0.85};
    double suspensionMinLengthMeters{0.18};
    double suspensionMaxLengthMeters{0.48};
    double suspensionFrequencyHz{1.8};
    double suspensionDamping{0.55};
    double maxSteerAngleDeg{35.0};

    // Powertrain
    double engineMaxTorqueNm{520.0};
    double engineMaxRpm{6500.0};
    bool fourWheelDrive{true};

    // Controls
    std::vector<ScVehicleControlEvent> controls{};
};

struct ScVehicleWheelState {
    std::array<double, 3> positionMeters{0.0, 0.0, 0.0};
    std::array<double, 4> rotationQuat{0.0, 0.0, 0.0, 1.0};
    double steerAngleRad{0.0};
    double suspensionLengthMeters{0.0};
    bool hasContact{false};
};

struct ScVehicleFrame {
    std::uint32_t stepIndex{0U};
    double timeSeconds{0.0};
    std::array<double, 3> chassisPositionMeters{0.0, 0.0, 0.0};
    std::array<double, 4> chassisRotationQuat{0.0, 0.0, 0.0, 1.0};
    std::array<double, 3> chassisVelocityMps{0.0, 0.0, 0.0};
    double engineRpm{0.0};
    std::int32_t currentGear{1};
    std::vector<ScVehicleWheelState> wheels{};
};

std::vector<ScVehicleFrame> scSimulateVehicle3D(const ScVehicleSimConfig &cfg,
                                                std::uint32_t iterations,
                                                std::uint32_t sampleEveryNSteps);

} // namespace stucanvas::storm::detail
