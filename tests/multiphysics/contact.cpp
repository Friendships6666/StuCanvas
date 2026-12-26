#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
import stucanvas;
using namespace stucanvas::storm;

namespace {
double travelMeters(SoftBodyContact backend, double velocityMps) {
  PhysicsWorld3D world({.gravityMps2 = {0, 0, 0},
                        .fixedTimeStepSeconds = .005,
                        .maxBodies = 32,
                        .workerThreads = 1,
                        .enableCache = false,
                        .softBodyContact = {.backend = backend,
                                            .activationDistanceMeters = .003,
                                            .minimumGapMeters = .001}});
  SoftBody3DDesc fixed;
  fixed.meshPositions = {.01, -1, -1, .01, 1, -1, .01, 0, 1};
  fixed.meshIndices = {0, 1, 2};
  fixed.vertexInvMasses = {0, 0, 0};
  world.addSoftBody(fixed);
  SoftBody3DDesc moving;
  moving.meshPositions = {0, -.1, -.1, 0, .1, -.1, 0, 0, .1};
  moving.meshIndices = {0, 1, 2};
  world.addSoftBody(moving);
  world.addForceField({.kind = ForceField3DKind::Airflow,
                       .direction = {1, 0, 0},
                       .strength = velocityMps});
  double peak = 0;
  for (int i = 0; i < 80; ++i) {
    world.step();
    const auto &p = world.softBodyStates()[1].vertexPositions;
    for (unsigned k : {0U, 3U, 6U}) {
      if (!std::isfinite(p[k]))
        throw std::runtime_error("invalid vertex");
      peak = std::max(peak, p[k]);
    }
  }
  return peak;
}
} // namespace

int main(int argc, char **argv) {
  if (argc != 2)
    return 1;
  const double inputMps = std::stod(argv[1]);
  FluidWorld3D flow({.cellSizeMeters = .05,
                     .maxBlocks = 256,
                     .gravityMps2 = {0, 0, 0},
                     .vorticityStrength = 0,
                     .combustionEnabled = false,
                     .readbackVelocity = true});
  if (flow.sampleVelocityMps({0, 0, 0}))
    return 2;
  flow.addSphereEmitter({.radius = .35,
                         .velocity = {inputMps, 0, 0},
                         .temperature = 0,
                         .fuel = 0,
                         .smoke = 1,
                         .coupleRateVelocity = 80});
  for (int i = 0; i < 16; ++i)
    flow.step();
  auto v = flow.sampleVelocityMps({0, 0, 0});
  if (flow.sampleVelocityMps({1e30, 0, 0}))
    return 5;
  if (!v)
    throw std::runtime_error("No Flow velocity snapshot at origin");
  std::cout << "Flow GPU=" << flow.usingGpuBackend() << " velocity=" << (*v)[0]
            << " m/s" << std::endl;
  if (!((*v)[0] > .25 && (*v)[0] < 1.5))
    return 3;
  double free = travelMeters(SoftBodyContact::Jolt, (*v)[0]);
  double limited = travelMeters(SoftBodyContact::JoltIPC, (*v)[0]);
  std::cout << "Jolt=" << free << " m Jolt+IPC=" << limited << " m\n";
  return free > .01 && limited > .004 && limited <= .009001 ? 0 : 4;
}
