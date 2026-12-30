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

namespace stucanvas::storm {
// ============================================================================
// PhysicsTrajectory2D / PhysicsScene2D (FBIP)
// ============================================================================

const PhysicsFrame2D& PhysicsTrajectory2D::frame(std::size_t index) const {
    if (index >= frames.size()) {
        throw std::out_of_range("PhysicsTrajectory2D::frame: index out of range");
    }
    return frames[index];
}

const PhysicsFrame2D& PhysicsTrajectory2D::finalFrame() const {
    if (frames.empty()) {
        throw std::out_of_range("PhysicsTrajectory2D::finalFrame: empty trajectory");
    }
    return frames.back();
}

const BodyState2D* PhysicsTrajectory2D::findBody(std::size_t frameIndex, std::string_view name) const noexcept {
    if (frameIndex >= frames.size()) return nullptr;
    for (std::size_t i = 0; i < bodyNames.size(); ++i) {
        if (bodyNames[i] == name && i < frames[frameIndex].bodies.size()) {
            return &frames[frameIndex].bodies[i];
        }
    }
    return nullptr;
}

struct PhysicsScene2D::Data {
    std::array<double, 2> gravityMps2{0.0, -9.81};
    double fixedTimeStepSeconds{1.0 / 60.0};
    std::uint32_t subStepCount{4U};
    PhysicsCachePolicy cachePolicy{};

    struct NamedBody {
        std::string name{};
        RigidBody2DDesc desc{};
    };
    struct NamedJoint2D {
        std::string bodyAName{};
        std::string bodyBName{};
        Joint2DDesc desc{};
    };
    std::vector<NamedBody> bodies{};
    std::vector<NamedJoint2D> joints{};
    std::vector<PhysicsEvent2D> events{};

    [[nodiscard]] Hash128 computeHash(std::uint32_t iterations, double effDt) const {
        stucanvas::reflect::ReflectHasher h;
        h.add(kScpcVersion);
        h.add(kBackendRigid2D);
        h.add(*this);
        h.add(iterations);
        h.add(effDt);
        return h.finish128();
    }
};

PhysicsScene2D::PhysicsScene2D() : data_(std::make_shared<Data>()) {}

PhysicsScene2D::Data& PhysicsScene2D::ensureUnique() {
    if (!data_) {
        data_ = std::make_shared<Data>();
    } else if (data_.use_count() > 1L) {
        data_ = std::make_shared<Data>(*data_);
    }
    return *const_cast<Data*>(data_.get());
}

PhysicsScene2D PhysicsScene2D::withGravity(this PhysicsScene2D self, std::array<double, 2> gravityMps2) {
    self.ensureUnique().gravityMps2 = gravityMps2;
    return self;
}

PhysicsScene2D PhysicsScene2D::withFixedTimeStep(this PhysicsScene2D self, double fixedTimeStepSeconds) {
    self.ensureUnique().fixedTimeStepSeconds = fixedTimeStepSeconds;
    return self;
}

PhysicsScene2D PhysicsScene2D::withSubSteps(this PhysicsScene2D self, std::uint32_t subStepCount) {
    self.ensureUnique().subStepCount = subStepCount;
    return self;
}

PhysicsScene2D PhysicsScene2D::withCache(this PhysicsScene2D self, PhysicsCachePolicy policy) {
    self.ensureUnique().cachePolicy = std::move(policy);
    return self;
}

PhysicsScene2D PhysicsScene2D::addBody(this PhysicsScene2D self, std::string name, RigidBody2DDesc desc) {
    self.ensureUnique().bodies.push_back(Data::NamedBody{.name = std::move(name), .desc = std::move(desc)});
    return self;
}

PhysicsScene2D PhysicsScene2D::addJoint(this PhysicsScene2D self,
                                        std::string bodyAName,
                                        std::string bodyBName,
                                        Joint2DDesc desc) {
    self.ensureUnique().joints.push_back(Data::NamedJoint2D{
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .desc = desc,
    });
    return self;
}

PhysicsScene2D PhysicsScene2D::setVelocityAt(this PhysicsScene2D self,
                                             std::uint32_t stepIndex,
                                             std::string bodyName,
                                             std::array<double, 2> linearMps,
                                             double angularRadPerSec) {
    PhysicsEvent2D ev{};
    ev.stepIndex = stepIndex;
    ev.bodyName = std::move(bodyName);
    ev.kind = PhysicsEvent2DKind::SetVelocity;
    ev.vectorA = linearMps;
    ev.scalarB = angularRadPerSec;
    return std::move(self).addEvent(std::move(ev));
}

PhysicsScene2D PhysicsScene2D::applyImpulseAt(this PhysicsScene2D self,
                                              std::uint32_t stepIndex,
                                              std::string bodyName,
                                              std::array<double, 2> impulseNs) {
    PhysicsEvent2D ev{};
    ev.stepIndex = stepIndex;
    ev.bodyName = std::move(bodyName);
    ev.kind = PhysicsEvent2DKind::ApplyImpulse;
    ev.vectorA = impulseNs;
    return std::move(self).addEvent(std::move(ev));
}

PhysicsScene2D PhysicsScene2D::setTransformAt(this PhysicsScene2D self,
                                              std::uint32_t stepIndex,
                                              std::string bodyName,
                                              std::array<double, 2> positionMeters,
                                              double angleRad) {
    PhysicsEvent2D ev{};
    ev.stepIndex = stepIndex;
    ev.bodyName = std::move(bodyName);
    ev.kind = PhysicsEvent2DKind::SetTransform;
    ev.vectorA = positionMeters;
    ev.scalarB = angleRad;
    return std::move(self).addEvent(std::move(ev));
}

PhysicsScene2D PhysicsScene2D::addEvent(this PhysicsScene2D self, PhysicsEvent2D event) {
    self.ensureUnique().events.push_back(std::move(event));
    return self;
}

std::uint32_t PhysicsScene2D::bodyCount() const noexcept {
    return data_ ? static_cast<std::uint32_t>(data_->bodies.size()) : 0U;
}

namespace {

void serializeTrajectory2D(const PhysicsTrajectory2D& t, ByteWriter& w) {
    const std::uint64_t bNames = static_cast<std::uint64_t>(t.bodyNames.size());
    w.pod(bNames);
    for (const auto& n : t.bodyNames) w.str(n);
    const std::uint64_t fCount = static_cast<std::uint64_t>(t.frames.size());
    w.pod(fCount);
    for (const auto& f : t.frames) {
        w.pod(f.stepIndex);
        w.pod(f.timeSeconds);
        w.vec(f.bodies);
    }
}

bool deserializeTrajectory2D(std::span<const std::uint8_t> raw, PhysicsTrajectory2D& out) {
    ByteReader r(raw);
    std::uint64_t bNames = 0, fCount = 0;
    if (!r.pod(bNames) || bNames > 1000000ULL) return false;
    out.bodyNames.resize(static_cast<std::size_t>(bNames));
    for (auto& n : out.bodyNames) {
        if (!r.str(n)) return false;
    }
    if (!r.pod(fCount) || fCount > 1000000ULL) return false;
    out.frames.resize(static_cast<std::size_t>(fCount));
    for (auto& f : out.frames) {
        if (!r.pod(f.stepIndex) || !r.pod(f.timeSeconds) || !r.vec(f.bodies)) return false;
    }
    return true;
}

} // namespace

std::string PhysicsScene2D::contentHashHex(std::uint32_t iterations, double dtSeconds) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    const double effDt = (dtSeconds > 0.0) ? dtSeconds : d.fixedTimeStepSeconds;
    return d.computeHash(iterations, effDt).toHex();
}

PhysicsTrajectory2D PhysicsScene2D::simulate(std::uint32_t iterations, double dtSeconds) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    const double effDt = (dtSeconds > 0.0) ? dtSeconds : d.fixedTimeStepSeconds;
    if (!std::isfinite(dtSeconds) || !(effDt > 0) ||
        !std::isfinite(static_cast<float>(effDt)) || static_cast<float>(effDt)==0)
        throw std::invalid_argument("Rigid scene: invalid time step");
    const Hash128 hash = d.computeHash(iterations, effDt);

    const auto root = resolveCacheRoot(d.cachePolicy.cacheDirectory);
    const auto cachePath = makeCacheBlobPath(root, "rigid2d", hash);

    if (d.cachePolicy.enabled) {
        std::vector<std::uint8_t> raw;
        if (readCacheBlob(cachePath, kBackendRigid2D, hash, raw)) {
            PhysicsTrajectory2D cached{};
            if (deserializeTrajectory2D(raw, cached)) {
                cached.fromDiskCache = true;
                cached.cacheFilePath = cachePath.string();
                return cached;
            }
        }
    }

    PhysicsWorld2DConfig cfg{};
    cfg.gravityMps2 = d.gravityMps2;
    cfg.fixedTimeStepSeconds = d.fixedTimeStepSeconds;
    cfg.subStepCount = d.subStepCount;
    cfg.enableCache = false;

    PhysicsWorld2D world(cfg);
    PhysicsTrajectory2D result{};
    result.cacheFilePath = cachePath.string();

    std::unordered_map<std::string, std::uint32_t> nameToBodyId;
    nameToBodyId.reserve(d.bodies.size());
    result.bodyNames.reserve(d.bodies.size());
    for (const auto& b : d.bodies) {
        const std::uint32_t id = world.addBody(b.desc);
        result.bodyNames.push_back(b.name);
        if (!b.name.empty()) {
            if (!nameToBodyId.emplace(b.name,id).second)
                throw std::invalid_argument("Duplicate rigid body: " + b.name);
        }
    }

    const auto resolveBody = [&](const std::string& name) -> std::uint32_t {
        const auto it = nameToBodyId.find(name);
        if (it == nameToBodyId.end())
            throw std::invalid_argument("Unknown rigid body: " + name);
        return it->second;
    };
    for (const auto& j : d.joints) {
        const auto idA = resolveBody(j.bodyAName);
        const auto idB = resolveBody(j.bodyBName);
        if (idA == idB) throw std::invalid_argument("Joint requires two distinct endpoints");
        (void)world.addJoint(idA, idB, j.desc);
    }
    std::vector<const PhysicsEvent2D*> sortedEvents;
    sortedEvents.reserve(d.events.size());
    for (const auto& ev : d.events) {
        (void)resolveBody(ev.bodyName);
        sortedEvents.push_back(&ev);
    }
    std::stable_sort(sortedEvents.begin(), sortedEvents.end(),
                     [](const PhysicsEvent2D* a, const PhysicsEvent2D* b) { return a->stepIndex < b->stepIndex; });
    std::size_t evCursor = 0U;

    result.frames.reserve(iterations);
    for (std::uint32_t step = 0; step < iterations; ++step) {
        while (evCursor < sortedEvents.size() && sortedEvents[evCursor]->stepIndex < step) ++evCursor;
        while (evCursor < sortedEvents.size() && sortedEvents[evCursor]->stepIndex == step) {
            const auto& ev = *sortedEvents[evCursor++];
            const auto bid = resolveBody(ev.bodyName);
            switch (ev.kind) {
                case PhysicsEvent2DKind::SetVelocity:
                    world.setVelocity(bid, ev.vectorA, ev.scalarB);
                    break;
                case PhysicsEvent2DKind::ApplyImpulse:
                    world.applyImpulse(bid, ev.vectorA);
                    break;
                case PhysicsEvent2DKind::SetTransform:
                    world.setTransform(bid, ev.vectorA, ev.scalarB);
                    break;
            }
        }
        const auto states = world.step(1U, effDt);
        PhysicsFrame2D frame{};
        frame.stepIndex = step + 1U;
        frame.timeSeconds = static_cast<double>(step + 1U) * effDt;
        frame.bodies.assign(states.begin(), states.end());
        result.frames.push_back(std::move(frame));
    }

    if (d.cachePolicy.enabled) {
        ByteWriter w;
        serializeTrajectory2D(result, w);
        writeCacheBlob(cachePath, kBackendRigid2D, hash, w.data(), d.cachePolicy);
    }
    return result;
}


} // namespace stucanvas::storm
