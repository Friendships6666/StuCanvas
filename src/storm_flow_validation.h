#pragma once

namespace stucanvas::storm {
namespace {
void checkFlowScalar(double v) {
    if (!std::isfinite(static_cast<float>(v)) || (v != 0 && static_cast<float>(v) == 0))
        throw std::invalid_argument("Flow: parameter outside single-precision range");
}

void checkFlowStep(double dt) {
    if (!(dt >= 1e-4 && dt <= 0.1))
        throw std::invalid_argument("Flow: step must be in [0.0001, 0.1] seconds");
}

void checkFlowDim(std::uint32_t dim) {
    if (dim < 8 || dim > 512)
        throw std::invalid_argument("Flow: readback maxDim must be in [8, 512]");
}

void checkFlowConfig(const FluidWorld3DConfig& c) {
    if (!c.preferGpu)
        throw std::invalid_argument("Flow: this build requires Vulkan, CPU simulation is unavailable");
    if (c.maxBlocks < 256 || !(c.cellSizeMeters >= 0.001))
        throw std::invalid_argument("Flow: requires at least 256 blocks and 0.001 m cell size");
    for (double v : c.gravityMps2) checkFlowScalar(v);
    for (double v : {c.cellSizeMeters, c.buoyancyPerTemp, c.buoyancyPerSmoke, c.ignitionTemp,
                     c.tempPerBurn, c.divergencePerBurn})
        checkFlowScalar(v);
    for (double v : {c.coolingRate, c.vorticityStrength, c.burnPerTemp, c.fuelPerBurn, c.smokePerBurn}) {
        checkFlowScalar(v);
        if (v < 0) throw std::invalid_argument("Flow: negative rate or vorticity strength");
    }
}

void checkFlowEmitter(const auto& e) {
    for (double v : e.position) checkFlowScalar(v);
    for (double v : e.velocity) checkFlowScalar(v);
    checkFlowScalar(e.temperature);
    for (double v : {e.smoke, e.fuel, e.coupleRateVelocity, e.coupleRateTemperature,
                     e.coupleRateSmoke, e.coupleRateFuel}) {
        checkFlowScalar(v);
        if (v < 0) throw std::invalid_argument("Flow: negative smoke, fuel or coupling rate");
    }
    auto extent = [](double v) {
        checkFlowScalar(v);
        if (v < 1e-4) throw std::invalid_argument("Flow: emitter radius or half size below 0.0001 m");
    };
    if constexpr (requires { e.radius; }) extent(e.radius);
    else for (double v : e.halfSize) extent(v);
}
} // namespace
} // namespace stucanvas::storm
