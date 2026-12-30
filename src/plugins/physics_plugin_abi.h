#pragma once

#include <cstdint>

extern "C" {

struct ScChronoBodyC {
    double massKg;
    double position[3];
    double velocity[3];
    double inertiaDiag[3];
    std::uint8_t fixed;
    std::uint8_t pad[7];
};

struct ScChronoLinkC {
    std::uint8_t kind; // 0=Revolute, 1=Spherical, 2=Prismatic, 3=SpringDamper,
                       // 4=Universal, 5=Cylindrical, 6=Planar, 7=FixedLock, 8=DistanceRod,
                       // 9=Gear, 10=Screw, 11=RotaryMotorSpeed, 12=RotaryMotorAngle,
                       // 13=LinearMotorSpeed, 14=RotationalSpringDamper
    std::uint8_t pad[3];
    std::int32_t bodyA; // -1 = ground
    std::int32_t bodyB;
    double anchorA[3];
    double anchorB[3];
    double axis[3];
    double axisB[3];
    double stiffnessNpm;
    double dampingNsPm;
    double restLengthMeters;
    double ratioOrPitch;       // Gear transmission ratio or Screw pitch
    double motorSpeedOrTarget; // rad/s, rad, or m/s
    double motorAmplitude;     // optional sinusoidal amplitude
    double motorFrequencyHz;   // optional sinusoidal frequency
};

struct ScChronoBodyStateC {
    double position[3];
    double rotationQuat[4]; // x, y, z, w
    double velocity[3];
    double angularVelocity[3];
};

struct ScChronoSimParamsC {
    double gravityMps2[3];
    double timeStepSeconds;
    std::uint32_t iterations;
    std::uint32_t bodyCount;
    std::uint32_t linkCount;
    std::uint8_t smoothContact;
    std::uint8_t pad[3];
};

using ScChronoSimulateFn = int (*)(const ScChronoSimParamsC* params,
                                   const ScChronoBodyC* bodies,
                                   const ScChronoLinkC* links,
                                   ScChronoBodyStateC* outFramesFlat);

struct ScOlbObstacle2dC {
    std::uint8_t kind; // 0=Circle, 1=Box
    std::uint8_t pad[7];
    double a[4]; // Circle: (cx, cy, radius, 0); Box: (minX, minY, maxX, maxY)
};

struct ScOlbHeatSource2dC {
    double centerXMeters;
    double centerYMeters;
    double radiusMeters;
    double temperatureK;
};

struct ScOlbBlast2dC {
    std::uint32_t stepIndex;
    std::uint32_t pad0;
    double centerXMeters;
    double centerYMeters;
    double radiusMeters;
    double radialSpeedMps;
    double peakTemperatureK;
    double densityJump; // e.g., 0.12 for 12% overpressure shock wave
};

struct ScOlb2dParamsC {
    std::uint32_t nx;
    std::uint32_t ny;
    std::uint32_t iterations;
    std::uint8_t boundaryMode;    // 0=Periodic, 1=WindTunnel, 2=LidDrivenCavity, 3=ClosedBox
    std::uint8_t periodicX;
    std::uint8_t periodicY;
    std::uint8_t turbulenceModel; // 0=Laminar BGK, 1=Smagorinsky LES
    double dxMeters;
    double dtSeconds;
    double viscosityM2ps;
    double inletVelocityMps;      // WindTunnel inlet or Cavity top-lid speed
    double smagorinskyConstant;   // Typically 0.12 - 0.18
    std::uint8_t enableThermal;
    std::uint8_t pad0[3];
    std::uint32_t obstacleCount;
    std::uint32_t heatSourceCount;
    std::uint32_t blastCount;
    double ambientTempK;
    double thermalDiffusivityM2ps;
    double thermalExpansionPerK;
    double gravityMps2;
};

// v2 adds optional macroscopic fields, leaving the original entry point intact.
struct ScOlbInitial2dC {
    const double* gaugePressurePa;
    const double* temperatureK;
    const std::uint8_t* solidMask;
};

using ScOlbSimulate2dFn = int (*)(const ScOlb2dParamsC* params,
                                  const ScOlbObstacle2dC* obstacles,
                                  const ScOlbHeatSource2dC* heatSources,
                                  const ScOlbBlast2dC* blasts,
                                  const double* inUxMps,
                                  const double* inUyMps,
                                  double* outUxMps,
                                  double* outUyMps,
                                  double* outPressurePa,
                                  double* outTemperatureK,
                                  std::uint8_t* outSolidMask);

using ScOlbSimulate2dV2Fn = int (*)(const ScOlb2dParamsC* params,
                                  const ScOlbObstacle2dC* obstacles,
                                  const ScOlbHeatSource2dC* heatSources,
                                  const ScOlbBlast2dC* blasts,
                                  const double* inUxMps,
                                  const double* inUyMps,
                                  double* outUxMps,
                                  double* outUyMps,
                                  double* outPressurePa,
                                  double* outTemperatureK,
                                  std::uint8_t* outSolidMask,
                                  const ScOlbInitial2dC* initial);

} // extern "C"
