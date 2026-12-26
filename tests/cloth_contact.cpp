#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>
import stucanvas;
using namespace stucanvas::storm;
using namespace stucanvas::modeling;

namespace {
SoftBody3DDesc triangle(double z, bool fixed) {
    SoftBody3DDesc d;
    d.meshPositions = {-.2, -.2, z, .2, -.2, z, 0, .2, z};
    d.meshIndices = {0, 1, 2};
    if (fixed) {
        d.meshPositions = {-1, -1, z, 1, -1, z, 0, 1, z};
        d.vertexInvMasses = {0, 0, 0};
    }
    return d;
}
double drop(SoftBodyContact mode, double stiffness = 1e7) {
    PhysicsWorld3D w({.gravityMps2 = {0, 0, -10},
                      .fixedTimeStepSeconds = .01,
                      .maxBodies = 32,
                      .workerThreads = 1,
                      .enableCache = false,
                      .softBodyContact = {.backend = mode,
                                          .activationDistanceMeters = .02,
                                          .minimumGapMeters = .002,
                                          .barrierStiffness = stiffness}});
    w.addSoftBody(triangle(0, true));
    w.addSoftBody(triangle(.05, false));
    double lowest = 1.;
    for (int i = 0; i < 20; i++) {
        w.step();
        const auto states = w.softBodyStates();
        for (unsigned j : {2U, 5U, 8U}) {
            assert(std::abs(states[0].vertexPositions[j]) < 1e-6);
            const auto z = states[1].vertexPositions[j];
            assert(std::isfinite(z));
            lowest = std::min(lowest, z);
        }
    }
    std::cout << "lowest z=" << lowest << std::endl;
    return lowest;
}
double air(double density, double speed, bool reverse = false, bool parallel = false) {
    auto d = triangle(0, false);
    d.aerodynamics.surfaceDensityKgPerM2 = density;
    d.aerodynamics.tangentialDrag = 0;
    if (reverse)
        std::swap(d.meshIndices[1], d.meshIndices[2]);
    PhysicsWorld3D w({.gravityMps2 = {0, 0, 0}, .maxBodies = 32, .workerThreads = 1, .enableCache = false});
    w.addSoftBody(d);
    w.addForceField({.kind = ForceField3DKind::Airflow,
                     .direction = parallel ? std::array{1., 0., 0.} : std::array{0., 0., 1.},
                     .strength = speed});
    w.step(1, .001);
    const auto &p = w.softBodyStates()[0].vertexPositions;
    if (parallel)
        assert(std::abs(p[0] + .2) < 1e-6);
    return p[2];
}
// Both layers are part of one mesh here, exercising self-contact rather than
// two separate Jolt bodies. A single step would pass right through the floor.
void fastFold() {
    auto sheet = triangle(0, true);
    const auto patch = triangle(.05, false);
    sheet.meshPositions.insert(sheet.meshPositions.end(), patch.meshPositions.begin(),
                               patch.meshPositions.end());
    sheet.meshIndices.insert(sheet.meshIndices.end(), {3, 4, 5});
    sheet.vertexInvMasses.resize(6, 1.);
    const PhysicsWorld3DConfig cfg{
        .gravityMps2 = {0, 0, -2500},
        .fixedTimeStepSeconds = .01,
        .maxBodies = 32,
        .workerThreads = 1,
        .enableCache = false,
        .softBodyContact = {.backend = SoftBodyContact::JoltIPC, .minimumGapMeters = .001}};
    PhysicsWorld3D w(cfg);
    w.addSoftBody(sheet);
    w.step();
    const auto states = w.softBodyStates();
    const auto &after = states.front().vertexPositions;
    assert(after[11] > .001 && after[11] < .05);
    assert(checkStepCollisionFreeIPC(sheet.meshPositions, after, sheet.meshIndices, .00099));
    for (auto i : {11, 14, 17})
        sheet.meshPositions[static_cast<std::size_t>(i)] = .0001;
    bool rejected = false;
    try {
        PhysicsWorld3D invalid(cfg);
        invalid.addSoftBody(sheet);
        invalid.step();
    } catch (const std::invalid_argument &) {
        rejected = true;
    }
    assert(rejected);
}

double flatSheet(int n) {
    auto d = makeSoftBodyFromMesh(Mesh3d::grid(1., 1., n, n));
    PhysicsWorld3D w({.gravityMps2 = {0, 0, 0}, .maxBodies = 32, .workerThreads = 1, .enableCache = false});
    w.addSoftBody(d);
    w.addForceField({.kind = ForceField3DKind::Airflow, .direction = {0, 1, 0}, .strength = 5});
    w.step(1, .001);
    return w.softBodyStates().front().vertexPositions[1];
}
} // namespace
int main() {
    fastFold();
    assert(std::abs(flatSheet(2) - flatSheet(10)) < 1e-6);
    const auto baseline = drop(SoftBodyContact::Jolt);
    const auto ipc = drop(SoftBodyContact::JoltIPC);
    assert(baseline < 0 && ipc >= .001999);
    assert(drop(SoftBodyContact::JoltIPC, 1e8) > ipc);
    const auto normal = air(.14, 5);
    assert(normal > 0 && air(.14, -5) < 0 && std::abs(air(.14, 5, true) - normal) < 1e-6);
    assert(std::abs(air(.14, 5, false, true)) < 1e-7);
    assert(air(.28, 5) < normal && air(.14, 10) > normal * 3);
    auto sheet = pinVerticesInBox(makeSoftBodyFromMesh(Mesh3d::grid(1, 1, 6, 6).rotate({90, 0, 0})),
                                  {-.51, -1, -1}, {-.49, 1, 1});
    auto scene = PhysicsScene3D{}
                     .withGravity({0, 0, 0})
                     .withCache({.enabled = false})
                     .withWorkerThreads(1)
                     .addSoftBody("sheet", sheet)
                     .withAirflow({0, 0, 1}, 3);
    auto hybrid = scene.withSoftBodyContact({.backend = SoftBodyContact::JoltIPC});
    assert(scene.contentHashHex(2) != hybrid.contentHashHex(2));
    assert(hybrid.contentHashHex(2) !=
           hybrid.withSoftBodyContact({.backend = SoftBodyContact::JoltIPC, .barrierStiffness = 3e6})
               .contentHashHex(2));
    auto dense = sheet;
    dense.aerodynamics.surfaceDensityKgPerM2 = .5;
    assert(PhysicsScene3D{}.addSoftBody("sheet", sheet).contentHashHex(1) !=
           PhysicsScene3D{}.addSoftBody("sheet", dense).contentHashHex(1));
    auto result = hybrid.simulate(2);
    const auto *st = result.findSoftBody(result.frameCount() - 1, "sheet");
    assert(st && std::abs(st->vertexPositions[2]) < 1e-6 && st->vertexPositions[5] > 0);
    std::cout << "cloth contact and airflow passed\n";
}
