module;

#include "detail_reflect_hash.h"
#include <zstd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <memory>
#include <pwd.h>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <sys/file.h>
#include <unistd.h>
#include <unordered_map>
#include <vector>

module stucanvas.storm;


#include "storm_fbip_internal.h"
#include "storm_flow_validation.h"

namespace stucanvas::storm {
// ============================================================================
// FluidTrajectory3D / FluidScene3D (FBIP + Zstd Cross-Process Cache)
// ============================================================================

const FluidFrame3D& FluidTrajectory3D::frame(std::size_t index) const {
    if (index >= frames.size()) {
        throw std::out_of_range("FluidTrajectory3D::frame: index out of range");
    }
    return frames[index];
}

const FluidFrame3D& FluidTrajectory3D::finalFrame() const {
    if (frames.empty()) {
        throw std::out_of_range("FluidTrajectory3D::finalFrame: empty trajectory");
    }
    return frames.back();
}

struct FluidScene3D::Data {
    FluidWorld3DConfig config{};
    PhysicsCachePolicy cachePolicy{};
    struct NamedSphereEmitter {
        std::string name{};
        FluidSphereEmitterDesc desc{};
    };
    struct NamedBoxEmitter {
        std::string name{};
        FluidBoxEmitterDesc desc{};
    };
    struct EmitterUpdateEvent {
        std::uint32_t stepIndex{0};
        std::string name{};
        FluidSphereEmitterDesc desc{};
    };
    std::vector<NamedSphereEmitter> sphereEmitters{};
    std::vector<NamedBoxEmitter> boxEmitters{};
    std::vector<EmitterUpdateEvent> sphereEvents{};

    [[nodiscard]] Hash128 computeHash(std::uint32_t iterations,
                                      double dtSeconds,
                                      std::uint32_t maxDim,
                                      std::uint32_t sampleEveryNSteps) const {
        stucanvas::reflect::ReflectHasher h;
        h.add(kScpcVersion);
        h.add(kBackendFluid3D);
        h.add(*this);
        h.add(iterations);
        h.add(dtSeconds);
        h.add(maxDim);
        h.add(sampleEveryNSteps);
        return h.finish128();
    }
};

FluidScene3D::FluidScene3D() : data_(std::make_shared<Data>()) {}

FluidScene3D FluidScene3D::firePlume(std::array<double, 3> originMeters, double radiusMeters, double intensity) {
    return FluidScene3D{}
        .withCellSize(0.05)
        .withCombustion(true)
        .withBuoyancy(1.8 * intensity, -0.1)
        .withVorticity(1.4)
        .addSphereEmitter("fire", {
            .position = originMeters,
            .radius = radiusMeters,
            .velocity = {0.0, 1.8 * intensity, 0.0},
            .temperature = 1.1 * intensity,
            .fuel = 1.0 * intensity,
            .smoke = 0.65,
        });
}

FluidScene3D FluidScene3D::smokeColumn(std::array<double, 3> originMeters, double radiusMeters, double riseVelocityMps) {
    return FluidScene3D{}
        .withCellSize(0.05)
        .withCombustion(false)
        .withBuoyancy(0.8, 0.45)
        .withVorticity(1.6)
        .addSphereEmitter("smoke", {
            .position = originMeters,
            .radius = radiusMeters,
            .velocity = {0.0, riseVelocityMps, 0.0},
            .temperature = 0.2,
            .fuel = 0.0,
            .smoke = 1.0,
        });
}

FluidScene3D FluidScene3D::explosionBurst(std::array<double, 3> originMeters, double radiusMeters, std::uint32_t cutoffStep) {
    FluidSphereEmitterDesc burst{
        .position = originMeters,
        .radius = radiusMeters,
        .velocity = {0.0, 4.5, 0.0},
        .temperature = 2.4,
        .fuel = 2.0,
        .smoke = 1.2,
        .coupleRateVelocity = 6.0,
        .coupleRateTemperature = 8.0,
        .coupleRateFuel = 8.0,
        .coupleRateSmoke = 6.0,
        .enabled = true,
    };
    FluidSphereEmitterDesc off = burst;
    off.enabled = false;
    return FluidScene3D{}
        .withCellSize(0.06)
        .withCombustion(true)
        .withBuoyancy(2.4, -0.15)
        .withVorticity(2.2)
        .addSphereEmitter("blast", burst)
        .updateSphereEmitterAt(cutoffStep, "blast", off);
}

FluidScene3D FluidScene3D::turbulentJet(std::array<double, 3> originMeters,
                                        std::array<double, 3> direction,
                                        double speedMps,
                                        double radiusMeters,
                                        double vorticityStrength) {
    const double len = std::hypot(direction[0], direction[1], direction[2]);
    if (!(len > 0) || !std::isfinite(len) || !(speedMps >= 0))
        throw std::invalid_argument("Flow: invalid jet speed or direction");
    checkFlowScalar(speedMps);
    return FluidScene3D{}
        .withCellSize(0.05)
        .withCombustion(false)
        .withBuoyancy(0.25, 0.10)
        .withVorticity(vorticityStrength)
        .addSphereEmitter("jet", {
            .position = originMeters,
            .radius = radiusMeters,
            .velocity = {direction[0] / len * speedMps, direction[1] / len * speedMps, direction[2] / len * speedMps},
            .temperature = 0.35,
            .fuel = 0.0,
            .smoke = 0.95,
            .coupleRateVelocity = 5.0,
        });
}

FluidScene3D FluidScene3D::thermalConvection(std::array<double, 3> originMeters,
                                             double radiusMeters,
                                             double temperature) {
    return FluidScene3D{}
        .withCellSize(0.05)
        .withCombustion(false)
        .withBuoyancy(2.6, -0.05)
        .withVorticity(1.5)
        .withCoolingRate(0.25)
        .addSphereEmitter("heater", {
            .position = originMeters,
            .radius = radiusMeters,
            .velocity = {0.0, 0.4, 0.0},
            .temperature = temperature,
            .fuel = 0.0,
            .smoke = 0.45,
        });
}

FluidScene3D FluidScene3D::shockwaveBlast(std::array<double, 3> originMeters,
                                          double radiusMeters,
                                          double blastSpeedMps,
                                          std::uint32_t cutoffStep) {
    FluidSphereEmitterDesc core{
        .position = originMeters,
        .radius = radiusMeters,
        .velocity = {0.0, blastSpeedMps * 0.6, 0.0},
        .temperature = 3.6,
        .fuel = 2.8,
        .smoke = 1.4,
        .coupleRateVelocity = 10.0,
        .coupleRateTemperature = 12.0,
        .coupleRateFuel = 10.0,
        .coupleRateSmoke = 8.0,
        .enabled = true,
    };
    FluidSphereEmitterDesc coreOff = core;
    coreOff.enabled = false;
    FluidSphereEmitterDesc ringL = core;
    ringL.position = {originMeters[0] - radiusMeters * 0.6, originMeters[1], originMeters[2]};
    ringL.velocity = {-blastSpeedMps, blastSpeedMps * 0.35, 0.0};
    FluidSphereEmitterDesc ringLOff = ringL;
    ringLOff.enabled = false;
    FluidSphereEmitterDesc ringR = core;
    ringR.position = {originMeters[0] + radiusMeters * 0.6, originMeters[1], originMeters[2]};
    ringR.velocity = {blastSpeedMps, blastSpeedMps * 0.35, 0.0};
    FluidSphereEmitterDesc ringROff = ringR;
    ringROff.enabled = false;
    return FluidScene3D{}
        .withCellSize(0.06)
        .withCombustion(true)
        .withBuoyancy(3.2, -0.20)
        .withVorticity(3.0)
        .withCoolingRate(0.55)
        .addSphereEmitter("core", core)
        .addSphereEmitter("ringL", ringL)
        .addSphereEmitter("ringR", ringR)
        .updateSphereEmitterAt(cutoffStep, "core", coreOff)
        .updateSphereEmitterAt(cutoffStep, "ringL", ringLOff)
        .updateSphereEmitterAt(cutoffStep, "ringR", ringROff);
}

FluidScene3D::Data& FluidScene3D::ensureUnique() {
    if (!data_) {
        data_ = std::make_shared<Data>();
    } else if (data_.use_count() > 1L) {
        data_ = std::make_shared<Data>(*data_);
    }
    return *const_cast<Data*>(data_.get());
}

FluidScene3D FluidScene3D::withConfig(this FluidScene3D self, FluidWorld3DConfig config) {
    self.ensureUnique().config = config;
    return self;
}

FluidScene3D FluidScene3D::withCellSize(this FluidScene3D self, double cellSizeMeters) {
    self.ensureUnique().config.cellSizeMeters = cellSizeMeters;
    return self;
}

FluidScene3D FluidScene3D::withGravity(this FluidScene3D self, std::array<double, 3> gravityMps2) {
    self.ensureUnique().config.gravityMps2 = gravityMps2;
    return self;
}

FluidScene3D FluidScene3D::withCombustion(this FluidScene3D self, bool enabled) {
    self.ensureUnique().config.combustionEnabled = enabled;
    return self;
}

FluidScene3D FluidScene3D::withBuoyancy(this FluidScene3D self, double perTemp, double perSmoke) {
    auto& cfg = self.ensureUnique().config;
    cfg.buoyancyPerTemp = perTemp;
    cfg.buoyancyPerSmoke = perSmoke;
    return self;
}

FluidScene3D FluidScene3D::withVorticity(this FluidScene3D self, double vorticityStrength) {
    self.ensureUnique().config.vorticityStrength = vorticityStrength;
    return self;
}

FluidScene3D FluidScene3D::withCoolingRate(this FluidScene3D self, double coolingRate) {
    self.ensureUnique().config.coolingRate = coolingRate;
    return self;
}

FluidScene3D FluidScene3D::withReadbackVelocity(this FluidScene3D self, bool enabled) {
    self.ensureUnique().config.readbackVelocity = enabled;
    return self;
}

FluidScene3D FluidScene3D::withCache(this FluidScene3D self, PhysicsCachePolicy policy) {
    self.ensureUnique().cachePolicy = std::move(policy);
    return self;
}

FluidScene3D FluidScene3D::addSphereEmitter(this FluidScene3D self, std::string name, FluidSphereEmitterDesc desc) {
    self.ensureUnique().sphereEmitters.push_back(Data::NamedSphereEmitter{.name = std::move(name), .desc = desc});
    return self;
}

FluidScene3D FluidScene3D::addBoxEmitter(this FluidScene3D self, std::string name, FluidBoxEmitterDesc desc) {
    self.ensureUnique().boxEmitters.push_back(Data::NamedBoxEmitter{.name = std::move(name), .desc = desc});
    return self;
}

FluidScene3D FluidScene3D::updateSphereEmitterAt(this FluidScene3D self,
                                                 std::uint32_t stepIndex,
                                                 std::string name,
                                                 FluidSphereEmitterDesc desc) {
    self.ensureUnique().sphereEvents.push_back(Data::EmitterUpdateEvent{
        .stepIndex = stepIndex,
        .name = std::move(name),
        .desc = desc,
    });
    return self;
}

std::uint32_t FluidScene3D::emitterCount() const noexcept {
    if (!data_) return 0U;
    return static_cast<std::uint32_t>(data_->sphereEmitters.size() + data_->boxEmitters.size());
}

namespace {

void serializeFluidTrajectory(const FluidTrajectory3D& t, ByteWriter& w) {
    const std::uint64_t fCount = static_cast<std::uint64_t>(t.frames.size());
    w.pod(fCount);
    for (const auto& f : t.frames) {
        w.pod(f.stepIndex);
        w.pod(f.timeSeconds);
        w.pod(f.grid.width);
        w.pod(f.grid.height);
        w.pod(f.grid.depth);
        w.pod(f.grid.boundsMin);
        w.pod(f.grid.boundsMax);
        w.pod(f.grid.cellSizeMeters);
        w.pod(f.grid.activeBlockCount);
        w.vec(f.grid.smoke);
        w.vec(f.grid.temperature);
        w.vec(f.grid.burn);
        w.vec(f.grid.fuel);
        const std::uint8_t hasOriginVel = f.originVelocityMps.has_value() ? 1U : 0U;
        w.pod(hasOriginVel);
        if (hasOriginVel != 0U) {
            w.pod(*f.originVelocityMps);
        }
    }
}

bool deserializeFluidTrajectory(std::span<const std::uint8_t> raw, FluidTrajectory3D& out) {
    ByteReader r(raw);
    std::uint64_t fCount = 0;
    if (!r.pod(fCount) || fCount > 100000ULL) return false;
    out.frames.resize(static_cast<std::size_t>(fCount));
    for (auto& f : out.frames) {
        if (!r.pod(f.stepIndex) || !r.pod(f.timeSeconds) ||
            !r.pod(f.grid.width) || !r.pod(f.grid.height) || !r.pod(f.grid.depth) ||
            !r.pod(f.grid.boundsMin) || !r.pod(f.grid.boundsMax) ||
            !r.pod(f.grid.cellSizeMeters) || !r.pod(f.grid.activeBlockCount) ||
            !r.vec(f.grid.smoke) || !r.vec(f.grid.temperature) ||
            !r.vec(f.grid.burn) || !r.vec(f.grid.fuel)) {
            return false;
        }
        std::uint8_t hasOriginVel = 0U;
        if (!r.pod(hasOriginVel)) return false;
        if (hasOriginVel != 0U) {
            std::array<double, 3> v{};
            if (!r.pod(v)) return false;
            f.originVelocityMps = v;
        } else {
            f.originVelocityMps.reset();
        }
    }
    return true;
}

} // namespace

std::string FluidScene3D::contentHashHex(std::uint32_t iterations,
                                         double dtSeconds,
                                         std::uint32_t maxDim,
                                         std::uint32_t sampleEveryNSteps) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    const std::uint32_t stride = std::max(1U, sampleEveryNSteps);
    return d.computeHash(iterations, dtSeconds, maxDim, stride).toHex();
}

FluidTrajectory3D FluidScene3D::simulate(std::uint32_t iterations,
                                         double dtSeconds,
                                         std::uint32_t maxDim,
                                         std::uint32_t sampleEveryNSteps) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    checkFlowStep(dtSeconds);
    checkFlowDim(maxDim);
    checkFlowConfig(d.config);
    if (!sampleEveryNSteps) throw std::invalid_argument("Flow: zero sample stride");
    const auto stride = sampleEveryNSteps;
    // Validate emitter names & event targets BEFORE spinning up NVIDIA Flow GPU context!
    {
        std::unordered_map<std::string_view, bool> seenNames;
        for (const auto& e : d.sphereEmitters) {
            checkFlowEmitter(e.desc);
            if (!e.name.empty() && !seenNames.emplace(e.name, true).second) {
                throw std::invalid_argument("FluidScene3D::simulate: duplicate sphere emitter name: " + e.name);
            }
        }
        for (const auto& ev : d.sphereEvents) {
            checkFlowEmitter(ev.desc);
            if (!seenNames.contains(ev.name)) {
                throw std::invalid_argument("FluidScene3D::simulate: updateSphereEmitterAt references unknown emitter: " + ev.name);
            }
        }
        for (const auto& e : d.boxEmitters) {
            checkFlowEmitter(e.desc);
            if (!e.name.empty() && !seenNames.emplace(e.name, true).second)
                throw std::invalid_argument("Flow: duplicate emitter name: " + e.name);
        }
    }

    const Hash128 hash = d.computeHash(iterations, dtSeconds, maxDim, stride);

    const auto root = resolveCacheRoot(d.cachePolicy.cacheDirectory);
    const auto cachePath = makeCacheBlobPath(root, "fluid3d", hash);

    if (d.cachePolicy.enabled) {
        std::vector<std::uint8_t> raw;
        if (readCacheBlob(cachePath, kBackendFluid3D, hash, raw)) {
            FluidTrajectory3D cached{};
            if (deserializeFluidTrajectory(raw, cached)) {
                cached.fromDiskCache = true;
                cached.cacheFilePath = cachePath.string();
                return cached;
            }
        }
    }

    FluidWorld3D world(d.config);
    std::unordered_map<std::string, std::uint32_t> sphereNameToId;
    for (const auto& e : d.sphereEmitters) {
        const std::uint32_t eid = world.addSphereEmitter(e.desc);
        if (!e.name.empty()) {
            sphereNameToId[e.name] = eid;
        }
    }
    for (const auto& e : d.boxEmitters) {
        (void)world.addBoxEmitter(e.desc);
    }

    using SphereEvT = decltype(d.sphereEvents)::value_type;
    std::vector<const SphereEvT*> sortedEvents;
    sortedEvents.reserve(d.sphereEvents.size());
    for (const auto& ev : d.sphereEvents) sortedEvents.push_back(&ev);
    std::stable_sort(sortedEvents.begin(), sortedEvents.end(),
                     [](const SphereEvT* a, const SphereEvT* b) { return a->stepIndex < b->stepIndex; });
    std::size_t evCursor = 0U;

    FluidTrajectory3D result{};
    result.cacheFilePath = cachePath.string();
    for (std::uint32_t step = 0; step < iterations; ++step) {
        while (evCursor < sortedEvents.size() && sortedEvents[evCursor]->stepIndex < step) ++evCursor;
        while (evCursor < sortedEvents.size() && sortedEvents[evCursor]->stepIndex == step) {
            const auto& ev = *sortedEvents[evCursor++];
            const auto it = sphereNameToId.find(ev.name);
            if (it != sphereNameToId.end()) {
                world.updateSphereEmitter(it->second, ev.desc);
            }
        }
        world.step(dtSeconds);
        const std::uint32_t stepNum = step + 1U;
        if ((stepNum % stride) == 0U || stepNum == iterations) {
            FluidFrame3D frame{};
            frame.stepIndex = stepNum;
            frame.timeSeconds = static_cast<double>(stepNum) * dtSeconds;
            frame.grid = world.readbackVoxelGrid(maxDim);
            if (d.config.readbackVelocity) {
                frame.originVelocityMps = world.sampleVelocityMps({0.0, 0.0, 0.0});
            }
            result.frames.push_back(std::move(frame));
        }
    }

    if (d.cachePolicy.enabled) {
        ByteWriter w;
        serializeFluidTrajectory(result, w);
        writeCacheBlob(cachePath, kBackendFluid3D, hash, w.data(), d.cachePolicy);
    }
    return result;
}

} // namespace stucanvas::storm
