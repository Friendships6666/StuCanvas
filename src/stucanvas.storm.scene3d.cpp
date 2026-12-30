module;

#include "detail_reflect_hash.h"
#include "physics_solvers.h"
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
// Cross-Process Cache Management APIs
// ============================================================================

std::string defaultPhysicsCacheDir() {
    return resolveCacheRoot({}).string();
}

namespace {
void forEachPhysicsCacheEntry(const std::filesystem::path& root, auto visit) {
    std::error_code ec;
    auto scan = [&](std::string_view bucket) {
        const auto dir = bucket.empty() ? root : root / std::string(bucket);
        if (!bucket.empty() && std::filesystem::is_symlink(dir, ec)) return;
        for (std::filesystem::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
            const auto& entry = *it;
            if (entry.is_symlink(ec) || !entry.is_regular_file(ec)) continue;
            const auto name = entry.path().filename().string();
            std::string_view key(name);
            auto kind = bucket;
            if (bucket.empty()) {
                if (name.size()!=28 || !key.ends_with(".bin")) continue;
                if (key.starts_with("world3d_")) kind = "world3d";
                else if (key.starts_with("world2d_")) kind = "world2d";
                else continue;
                key = key.substr(8, 16);
                std::uint32_t magic{};
                std::ifstream in(entry.path(), std::ios::binary);
                if (!in.read(reinterpret_cast<char*>(&magic), sizeof(magic)) || magic!=0x53435048U) continue;
            } else {
                if (name.size()!=37 || !key.ends_with(".scpc")) continue;
                key = key.substr(0, 32);
            }
            if (key.find_first_not_of("0123456789abcdef") == std::string_view::npos) visit(entry, kind);
        }
    };
    for (const auto* bucket : {"", "rigid3d", "rigid2d", "fluid3d", "chrono3d", "lbm2d", "foam2d",
                               "fea3d", "liquid3d", "character3d", "vehicle3d"}) scan(bucket);
}
} // namespace

PhysicsCacheStats inspectPhysicsCache(std::string_view cacheDirectory) {
    PhysicsCacheStats stats{};
    const auto root = resolveCacheRoot(cacheDirectory);
    stats.cacheDirectory = root.string();
    forEachPhysicsCacheEntry(root, [&](const auto& entry, std::string_view kind) {
        std::error_code ec;
        const auto size = entry.file_size(ec);
        if (ec) return;
        ++stats.entryCount;
        stats.totalBytes += size;
        if (kind=="rigid3d" || kind=="world3d") ++stats.rigid3dEntries;
        else if (kind=="rigid2d" || kind=="world2d") ++stats.rigid2dEntries;
        else if (kind=="fluid3d") ++stats.fluid3dEntries;
        else if (kind=="chrono3d") ++stats.chrono3dEntries;
        else if (kind=="lbm2d") ++stats.lbm2dEntries;
        else if (kind=="foam2d") ++stats.foam2dEntries;
    });
    return stats;
}

std::uint64_t prunePhysicsCache(const PhysicsCachePolicy& policy) {
    const auto root = resolveCacheRoot(policy.cacheDirectory);
    std::error_code ec;
    if (!std::filesystem::exists(root, ec)) {
        return 0ULL;
    }

    // Cross-process non-blocking advisory lock so concurrent processes never block on GC.
    const std::filesystem::path lockPath = root / "gc.lock";
    const int lockFd = ::open(lockPath.c_str(), O_CREAT | O_RDWR, 0644);
    if (lockFd < 0) {
        return 0ULL;
    }
    if (::flock(lockFd, LOCK_EX | LOCK_NB) != 0) {
        ::close(lockFd);
        return 0ULL;
    }

    struct EntryInfo {
        std::filesystem::path path{};
        std::uint64_t size{0};
        std::filesystem::file_time_type mtime{};
    };
    std::vector<EntryInfo> entries;
    std::uint64_t totalBytes = 0;

    const auto now = std::filesystem::file_time_type::clock::now();
    const auto maxAge = std::chrono::hours(static_cast<std::int64_t>(policy.maxAgeDays) * 24LL);
    std::uint64_t removedCount = 0;

    forEachPhysicsCacheEntry(root, [&](const auto& entry, std::string_view) {
        const auto mtime = entry.last_write_time(ec);
        if (ec) return;
        const auto sz = entry.file_size(ec);
        if (ec) return;
        if (policy.maxAgeDays > 0U && (now - mtime) > maxAge) {
            if (std::filesystem::remove(entry.path(), ec)) ++removedCount;
            return;
        }
        totalBytes += sz;
        entries.push_back(EntryInfo{.path = entry.path(), .size = sz, .mtime = mtime});
    });

    if (policy.maxCacheBytes > 0U && totalBytes > policy.maxCacheBytes) {
        std::sort(entries.begin(), entries.end(), [](const EntryInfo& a, const EntryInfo& b) {
            return a.mtime < b.mtime; // oldest first (true cross-process LRU)
        });
        for (const auto& e : entries) {
            if (totalBytes <= policy.maxCacheBytes) break;
            std::filesystem::remove(e.path, ec);
            if (!ec) {
                totalBytes = (totalBytes > e.size) ? (totalBytes - e.size) : 0ULL;
                ++removedCount;
            }
        }
    }

    ::flock(lockFd, LOCK_UN);
    ::close(lockFd);
    return removedCount;
}

void clearPhysicsCache(std::string_view cacheDirectory) {
    const auto root = resolveCacheRoot(cacheDirectory);
    std::error_code ec;
    forEachPhysicsCacheEntry(root, [&](const auto& entry, std::string_view) {
        std::filesystem::remove(entry.path(), ec);
    });
}

SoftBody3DDesc applyClothPreset(SoftBody3DDesc desc, ClothMaterialPreset preset) {
    desc.facesDoubleSided = true;
    desc.restitution = 0.0;
    switch (preset) {
        case ClothMaterialPreset::Silk:
            desc.compliance = 2e-4;
            desc.bendCompliance = 6e-3;
            desc.friction = 0.18;
            desc.linearDamping = 0.22;
            desc.numIterations = 8U;
            break;
        case ClothMaterialPreset::Cotton:
            desc.compliance = 3e-4;
            desc.bendCompliance = 2.5e-3;
            desc.friction = 0.45;
            desc.linearDamping = 0.16;
            desc.numIterations = 7U;
            break;
        case ClothMaterialPreset::Denim:
            desc.compliance = 1e-4;
            desc.bendCompliance = 6e-4;
            desc.friction = 0.60;
            desc.linearDamping = 0.12;
            desc.numIterations = 8U;
            break;
        case ClothMaterialPreset::Chiffon:
            desc.compliance = 4e-4;
            desc.bendCompliance = 1.2e-2;
            desc.friction = 0.15;
            desc.linearDamping = 0.30;
            desc.numIterations = 8U;
            break;
        case ClothMaterialPreset::Rubber:
            desc.compliance = 3e-3;
            desc.bendCompliance = 2e-3;
            desc.friction = 0.85;
            desc.restitution = 0.35;
            desc.linearDamping = 0.08;
            desc.numIterations = 6U;
            break;
        case ClothMaterialPreset::Leather:
            desc.compliance = 8e-5;
            desc.bendCompliance = 4e-4;
            desc.friction = 0.55;
            desc.linearDamping = 0.14;
            desc.numIterations = 8U;
            break;
    }
    return desc;
}

SoftBody3DDesc pinVerticesByHeight(SoftBody3DDesc desc, double minYMeters, double maxYMeters) {
    const std::size_t vCount = desc.meshPositions.size() / 3U;
    if (desc.vertexInvMasses.size() != vCount) {
        desc.vertexInvMasses.assign(vCount, 1.0);
    }
    for (std::size_t i = 0; i < vCount; ++i) {
        const double y = desc.meshPositions[i * 3U + 1U];
        if (y >= minYMeters && y <= maxYMeters) {
            desc.vertexInvMasses[i] = 0.0;
        }
    }
    return desc;
}

SoftBody3DDesc pinVerticesInBox(SoftBody3DDesc desc,
                                std::array<double, 3> minMeters,
                                std::array<double, 3> maxMeters) {
    const std::size_t vCount = desc.meshPositions.size() / 3U;
    if (desc.vertexInvMasses.size() != vCount) {
        desc.vertexInvMasses.assign(vCount, 1.0);
    }
    for (std::size_t i = 0; i < vCount; ++i) {
        const double x = desc.meshPositions[i * 3U + 0U];
        const double y = desc.meshPositions[i * 3U + 1U];
        const double z = desc.meshPositions[i * 3U + 2U];
        if (x >= minMeters[0] && x <= maxMeters[0] &&
            y >= minMeters[1] && y <= maxMeters[1] &&
            z >= minMeters[2] && z <= maxMeters[2]) {
            desc.vertexInvMasses[i] = 0.0;
        }
    }
    return desc;
}

// ============================================================================
// PhysicsTrajectory3D / PhysicsScene3D (FBIP)
// ============================================================================

const PhysicsFrame3D& PhysicsTrajectory3D::frame(std::size_t index) const {
    if (index >= frames.size()) {
        throw std::out_of_range("PhysicsTrajectory3D::frame: index out of range");
    }
    return frames[index];
}

const PhysicsFrame3D& PhysicsTrajectory3D::finalFrame() const {
    if (frames.empty()) {
        throw std::out_of_range("PhysicsTrajectory3D::finalFrame: empty trajectory");
    }
    return frames.back();
}

const BodyState3D* PhysicsTrajectory3D::findBody(std::size_t frameIndex, std::string_view name) const noexcept {
    if (frameIndex >= frames.size()) return nullptr;
    for (std::size_t i = 0; i < bodyNames.size(); ++i) {
        if (bodyNames[i] == name && i < frames[frameIndex].bodies.size()) {
            return &frames[frameIndex].bodies[i];
        }
    }
    return nullptr;
}

const SoftBodyState3D* PhysicsTrajectory3D::findSoftBody(std::size_t frameIndex, std::string_view name) const noexcept {
    if (frameIndex >= frames.size()) return nullptr;
    for (std::size_t i = 0; i < softBodyNames.size(); ++i) {
        if (softBodyNames[i] == name && i < frames[frameIndex].softBodies.size()) {
            return &frames[frameIndex].softBodies[i];
        }
    }
    return nullptr;
}

struct PhysicsScene3D::Data {
    SoftBodyContactConfig contact{};
    std::array<double, 3> gravityMps2{0.0, -9.81, 0.0};
    double fixedTimeStepSeconds{1.0 / 60.0};
    std::uint32_t collisionSteps{1U};
    stucanvas::reflect::NoHash<std::uint32_t> workerThreads{0U};
    PhysicsCachePolicy cachePolicy{};

    struct NamedBody {
        std::string name{};
        RigidBody3DDesc desc{};
    };
    struct NamedSoftBody {
        std::string name{};
        SoftBody3DDesc desc{};
    };
    struct NamedJoint {
        std::string bodyAName{};
        std::string bodyBName{};
        Joint3DDesc desc{};
    };
    std::vector<NamedBody> bodies{};
    std::vector<NamedSoftBody> softBodies{};
    std::vector<NamedJoint> joints{};
    std::vector<ForceField3DDesc> forceFields{};
    std::vector<PhysicsEvent3D> events{};

    [[nodiscard]] Hash128 computeHash(std::uint32_t iterations, double effDt) const {
        stucanvas::reflect::ReflectHasher h;
        h.add(kScpcVersion);
        h.add(kBackendRigid3D);
        h.add(*this);
        h.add(iterations);
        h.add(effDt);
        return h.finish128();
    }
};

PhysicsScene3D::PhysicsScene3D() : data_(std::make_shared<Data>()) {}

PhysicsScene3D::Data& PhysicsScene3D::ensureUnique() {
    if (!data_) {
        data_ = std::make_shared<Data>();
    } else if (data_.use_count() > 1L) {
        data_ = std::make_shared<Data>(*data_);
    }
    return *const_cast<Data*>(data_.get());
}

PhysicsScene3D PhysicsScene3D::withGravity(this PhysicsScene3D self, std::array<double, 3> gravityMps2) {
    self.ensureUnique().gravityMps2 = gravityMps2;
    return self;
}

PhysicsScene3D PhysicsScene3D::withFixedTimeStep(this PhysicsScene3D self, double fixedTimeStepSeconds) {
    self.ensureUnique().fixedTimeStepSeconds = fixedTimeStepSeconds;
    return self;
}

PhysicsScene3D PhysicsScene3D::withCollisionSteps(this PhysicsScene3D self, std::uint32_t collisionSteps) {
    self.ensureUnique().collisionSteps = collisionSteps;
    return self;
}

PhysicsScene3D PhysicsScene3D::withWorkerThreads(this PhysicsScene3D self, std::uint32_t workerThreads) {
    self.ensureUnique().workerThreads.value = workerThreads;
    return self;
}

PhysicsScene3D PhysicsScene3D::withCache(this PhysicsScene3D self, PhysicsCachePolicy policy) {
    self.ensureUnique().cachePolicy = std::move(policy);
    return self;
}

PhysicsScene3D PhysicsScene3D::addBody(this PhysicsScene3D self, std::string name, RigidBody3DDesc desc) {
    self.ensureUnique().bodies.push_back(Data::NamedBody{.name = std::move(name), .desc = std::move(desc)});
    return self;
}

PhysicsScene3D PhysicsScene3D::addStaticMesh(this PhysicsScene3D self,
                                             std::string name,
                                             ColliderMeshView mesh,
                                             std::array<double, 3> positionMeters,
                                             double friction,
                                             double restitution) {
    RigidBody3DDesc desc{};
    desc.motionType = BodyMotionType::Static;
    desc.shape.kind = Shape3DKind::TriangleMesh;
    desc.shape.meshPositions.assign(mesh.positions.begin(), mesh.positions.end());
    desc.shape.meshIndices.assign(mesh.indices.begin(), mesh.indices.end());
    desc.shape.meshScale = mesh.scale;
    desc.position = positionMeters;
    desc.friction = friction;
    desc.restitution = restitution;
    return std::move(self).addBody(std::move(name), std::move(desc));
}

PhysicsScene3D PhysicsScene3D::addDynamicConvex(this PhysicsScene3D self,
                                                std::string name,
                                                ColliderMeshView mesh,
                                                std::array<double, 3> positionMeters,
                                                double massKg,
                                                double friction,
                                                double restitution) {
    RigidBody3DDesc desc{};
    desc.motionType = BodyMotionType::Dynamic;
    desc.shape.kind = Shape3DKind::ConvexHull;
    desc.shape.meshPositions.assign(mesh.positions.begin(), mesh.positions.end());
    desc.shape.convexRadius = mesh.convexRadiusMeters;
    desc.shape.meshScale = mesh.scale;
    desc.position = positionMeters;
    desc.massKg = massKg;
    desc.friction = friction;
    desc.restitution = restitution;
    return std::move(self).addBody(std::move(name), std::move(desc));
}

PhysicsScene3D PhysicsScene3D::addSoftBody(this PhysicsScene3D self, std::string name, SoftBody3DDesc desc) {
    self.ensureUnique().softBodies.push_back(Data::NamedSoftBody{.name = std::move(name), .desc = std::move(desc)});
    return self;
}

PhysicsScene3D PhysicsScene3D::addJoint(this PhysicsScene3D self,
                                        std::string bodyAName,
                                        std::string bodyBName,
                                        Joint3DDesc desc) {
    self.ensureUnique().joints.push_back(Data::NamedJoint{
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .desc = desc,
    });
    return self;
}

PhysicsScene3D PhysicsScene3D::addForceField(this PhysicsScene3D self, ForceField3DDesc desc) {
    self.ensureUnique().forceFields.push_back(desc);
    return self;
}

PhysicsScene3D PhysicsScene3D::withSoftBodyContact(this PhysicsScene3D self, SoftBodyContactConfig config) {
    self.ensureUnique().contact = config;
    return self;
}

PhysicsScene3D PhysicsScene3D::withAirflow(this PhysicsScene3D self, std::array<double, 3> direction,
                                           double speedMps, double gustAmplitude, double gustFrequencyHz) {
    return std::move(self).addForceField({.kind = ForceField3DKind::Airflow, .direction = direction,
        .strength = speedMps, .gustFrequencyHz = gustFrequencyHz, .gustAmplitude = gustAmplitude,
        .affectRigidBodies = false});
}

PhysicsScene3D PhysicsScene3D::withWind(this PhysicsScene3D self,
                                        std::array<double, 3> direction,
                                        double strengthMps2,
                                        double gustAmplitude,
                                        double gustFrequencyHz) {
    return std::move(self).addForceField(ForceField3DDesc{
        .kind = ForceField3DKind::Wind,
        .direction = direction,
        .strength = strengthMps2,
        .gustFrequencyHz = gustFrequencyHz,
        .gustAmplitude = gustAmplitude,
    });
}

PhysicsScene3D PhysicsScene3D::withVortexField(this PhysicsScene3D self,
                                               std::array<double, 3> originMeters,
                                               std::array<double, 3> axis,
                                               double strength,
                                               double radiusMeters) {
    return std::move(self).addForceField(ForceField3DDesc{
        .kind = ForceField3DKind::Vortex,
        .originMeters = originMeters,
        .direction = axis,
        .strength = strength,
        .radiusMeters = radiusMeters,
    });
}

PhysicsScene3D PhysicsScene3D::withTurbulenceField(this PhysicsScene3D self,
                                                   double strength,
                                                   double frequency) {
    return std::move(self).addForceField(ForceField3DDesc{
        .kind = ForceField3DKind::Turbulence,
        .strength = strength,
        .turbulenceFrequency = frequency,
    });
}

PhysicsScene3D PhysicsScene3D::applyForceAt(this PhysicsScene3D self,
                                            std::uint32_t stepIndex,
                                            std::string bodyName,
                                            std::array<double, 3> forceN) {
    PhysicsEvent3D ev{};
    ev.stepIndex = stepIndex;
    ev.bodyName = std::move(bodyName);
    ev.kind = PhysicsEvent3DKind::ApplyForce;
    ev.vectorA = forceN;
    return std::move(self).addEvent(std::move(ev));
}

PhysicsScene3D PhysicsScene3D::applyTorqueAt(this PhysicsScene3D self,
                                             std::uint32_t stepIndex,
                                             std::string bodyName,
                                             std::array<double, 3> torqueNm) {
    PhysicsEvent3D ev{};
    ev.stepIndex = stepIndex;
    ev.bodyName = std::move(bodyName);
    ev.kind = PhysicsEvent3DKind::ApplyTorque;
    ev.vectorA = torqueNm;
    return std::move(self).addEvent(std::move(ev));
}

PhysicsScene3D PhysicsScene3D::setVelocityAt(this PhysicsScene3D self,
                                             std::uint32_t stepIndex,
                                             std::string bodyName,
                                             std::array<double, 3> linearMps,
                                             std::array<double, 3> angularRadPerSec) {
    PhysicsEvent3D ev{};
    ev.stepIndex = stepIndex;
    ev.bodyName = std::move(bodyName);
    ev.kind = PhysicsEvent3DKind::SetVelocity;
    ev.vectorA = linearMps;
    ev.vectorB = {angularRadPerSec[0], angularRadPerSec[1], angularRadPerSec[2], 0.0};
    return std::move(self).addEvent(std::move(ev));
}

PhysicsScene3D PhysicsScene3D::applyImpulseAt(this PhysicsScene3D self,
                                              std::uint32_t stepIndex,
                                              std::string bodyName,
                                              std::array<double, 3> impulseNs) {
    PhysicsEvent3D ev{};
    ev.stepIndex = stepIndex;
    ev.bodyName = std::move(bodyName);
    ev.kind = PhysicsEvent3DKind::ApplyImpulse;
    ev.vectorA = impulseNs;
    return std::move(self).addEvent(std::move(ev));
}

PhysicsScene3D PhysicsScene3D::setKinematicTargetAt(this PhysicsScene3D self,
                                                    std::uint32_t stepIndex,
                                                    std::string bodyName,
                                                    std::array<double, 3> positionMeters,
                                                    std::array<double, 4> rotationQuat) {
    PhysicsEvent3D ev{};
    ev.stepIndex = stepIndex;
    ev.bodyName = std::move(bodyName);
    ev.kind = PhysicsEvent3DKind::SetKinematicTarget;
    ev.vectorA = positionMeters;
    ev.vectorB = rotationQuat;
    return std::move(self).addEvent(std::move(ev));
}

PhysicsScene3D PhysicsScene3D::addEvent(this PhysicsScene3D self, PhysicsEvent3D event) {
    self.ensureUnique().events.push_back(std::move(event));
    return self;
}

std::uint32_t PhysicsScene3D::bodyCount() const noexcept {
    return data_ ? static_cast<std::uint32_t>(data_->bodies.size()) : 0U;
}

std::uint32_t PhysicsScene3D::softBodyCount() const noexcept {
    return data_ ? static_cast<std::uint32_t>(data_->softBodies.size()) : 0U;
}

namespace {

void serializeTrajectory3D(const PhysicsTrajectory3D& t, ByteWriter& w) {
    const std::uint64_t bNames = static_cast<std::uint64_t>(t.bodyNames.size());
    w.pod(bNames);
    for (const auto& n : t.bodyNames) w.str(n);
    const std::uint64_t sNames = static_cast<std::uint64_t>(t.softBodyNames.size());
    w.pod(sNames);
    for (const auto& n : t.softBodyNames) w.str(n);
    const std::uint64_t fCount = static_cast<std::uint64_t>(t.frames.size());
    w.pod(fCount);
    for (const auto& f : t.frames) {
        w.pod(f.stepIndex);
        w.pod(f.timeSeconds);
        w.vec(f.bodies);
        const std::uint64_t sc = static_cast<std::uint64_t>(f.softBodies.size());
        w.pod(sc);
        for (const auto& sb : f.softBodies) {
            w.pod(sb.id);
            w.pod(sb.position);
            w.vec(sb.vertexPositions);
            w.vec(sb.indices);
            w.pod(sb.sleeping);
        }
    }
}

bool deserializeTrajectory3D(std::span<const std::uint8_t> raw, PhysicsTrajectory3D& out) {
    ByteReader r(raw);
    std::uint64_t bNames = 0, sNames = 0, fCount = 0;
    if (!r.pod(bNames) || bNames > 1000000ULL) return false;
    out.bodyNames.resize(static_cast<std::size_t>(bNames));
    for (auto& n : out.bodyNames) {
        if (!r.str(n)) return false;
    }
    if (!r.pod(sNames) || sNames > 1000000ULL) return false;
    out.softBodyNames.resize(static_cast<std::size_t>(sNames));
    for (auto& n : out.softBodyNames) {
        if (!r.str(n)) return false;
    }
    if (!r.pod(fCount) || fCount > 1000000ULL) return false;
    out.frames.resize(static_cast<std::size_t>(fCount));
    for (auto& f : out.frames) {
        if (!r.pod(f.stepIndex) || !r.pod(f.timeSeconds) || !r.vec(f.bodies)) return false;
        std::uint64_t sc = 0;
        if (!r.pod(sc) || sc > 1000000ULL) return false;
        f.softBodies.resize(static_cast<std::size_t>(sc));
        for (auto& sb : f.softBodies) {
            if (!r.pod(sb.id) || !r.pod(sb.position) || !r.vec(sb.vertexPositions) ||
                !r.vec(sb.indices) || !r.pod(sb.sleeping)) {
                return false;
            }
        }
    }
    return true;
}

} // namespace

std::string PhysicsScene3D::contentHashHex(std::uint32_t iterations, double dtSeconds) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    const double effDt = (dtSeconds > 0.0) ? dtSeconds : d.fixedTimeStepSeconds;
    return d.computeHash(iterations, effDt).toHex();
}

PhysicsTrajectory3D PhysicsScene3D::simulate(std::uint32_t iterations, double dtSeconds) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    const double effDt = (dtSeconds > 0.0) ? dtSeconds : d.fixedTimeStepSeconds;
    if (!std::isfinite(dtSeconds) || !(effDt > 0) ||
        !std::isfinite(static_cast<float>(effDt)) || static_cast<float>(effDt)==0)
        throw std::invalid_argument("Rigid scene: invalid time step");
    // Worker count is deliberately excluded from the physical cache key.
    detail::JoltWorldBackend::validateWorkerCount(d.workerThreads.value);
    const Hash128 hash = d.computeHash(iterations, effDt);

    const auto root = resolveCacheRoot(d.cachePolicy.cacheDirectory);
    const auto cachePath = makeCacheBlobPath(root, "rigid3d", hash);

    if (d.cachePolicy.enabled) {
        std::vector<std::uint8_t> raw;
        if (readCacheBlob(cachePath, kBackendRigid3D, hash, raw)) {
            PhysicsTrajectory3D cached{};
            if (deserializeTrajectory3D(raw, cached)) {
                cached.fromDiskCache = true;
                cached.cacheFilePath = cachePath.string();
                return cached;
            }
        }
    }

    // Cache miss -> instantiate Jolt world only when needed
    PhysicsWorld3DConfig cfg{};
    cfg.gravityMps2 = d.gravityMps2;
    cfg.softBodyContact = d.contact;
    cfg.fixedTimeStepSeconds = d.fixedTimeStepSeconds;
    cfg.collisionSteps = d.collisionSteps;
    cfg.workerThreads = d.workerThreads.value;
    cfg.enableCache = false; // managed by trajectory-level Zstd cache

    PhysicsWorld3D world(cfg);
    PhysicsTrajectory3D result{};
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

    result.softBodyNames.reserve(d.softBodies.size());
    for (const auto& sb : d.softBodies) {
        (void)world.addSoftBody(sb.desc);
        result.softBodyNames.push_back(sb.name);
    }

    const auto resolveBody = [&](const std::string& name) -> std::uint32_t {
        const auto it = nameToBodyId.find(name);
        if (it == nameToBodyId.end())
            throw std::invalid_argument("Unknown rigid body: " + name);
        return it->second;
    };
    for (const auto& j : d.joints) {
        const auto idA = j.bodyAName.empty() ? 0U : resolveBody(j.bodyAName);
        const auto idB = j.bodyBName.empty() ? 0U : resolveBody(j.bodyBName);
        if (idA == idB) throw std::invalid_argument("Joint requires two distinct endpoints");
        (void)world.addJoint(idA, idB, j.desc);
    }
    for (const auto& ff : d.forceFields) {
        (void)world.addForceField(ff);
    }

    std::vector<const PhysicsEvent3D*> sortedEvents;
    sortedEvents.reserve(d.events.size());
    for (const auto& ev : d.events) {
        (void)resolveBody(ev.bodyName);
        sortedEvents.push_back(&ev);
    }
    std::stable_sort(sortedEvents.begin(), sortedEvents.end(),
                     [](const PhysicsEvent3D* a, const PhysicsEvent3D* b) { return a->stepIndex < b->stepIndex; });
    std::size_t evCursor = 0U;

    result.frames.reserve(iterations);
    for (std::uint32_t step = 0; step < iterations; ++step) {
        while (evCursor < sortedEvents.size() && sortedEvents[evCursor]->stepIndex < step) ++evCursor;
        while (evCursor < sortedEvents.size() && sortedEvents[evCursor]->stepIndex == step) {
            const auto& ev = *sortedEvents[evCursor++];
            const auto bid = resolveBody(ev.bodyName);
            switch (ev.kind) {
                case PhysicsEvent3DKind::SetVelocity:
                    world.setVelocity(bid, ev.vectorA, {ev.vectorB[0], ev.vectorB[1], ev.vectorB[2]});
                    break;
                case PhysicsEvent3DKind::ApplyImpulse:
                    world.applyImpulse(bid, ev.vectorA);
                    break;
                case PhysicsEvent3DKind::SetKinematicTarget:
                    world.setKinematicTarget(bid, ev.vectorA, ev.vectorB);
                    break;
                case PhysicsEvent3DKind::ApplyForce:
                    world.applyForce(bid, ev.vectorA);
                    break;
                case PhysicsEvent3DKind::ApplyTorque:
                    world.applyTorque(bid, ev.vectorA);
                    break;
            }
        }
        const auto states = world.step(1U, effDt);
        const auto softStates = world.softBodyStates();
        PhysicsFrame3D frame{};
        frame.stepIndex = step + 1U;
        frame.timeSeconds = static_cast<double>(step + 1U) * effDt;
        frame.bodies.assign(states.begin(), states.end());
        frame.softBodies.assign(softStates.begin(), softStates.end());
        result.frames.push_back(std::move(frame));
    }

    if (d.cachePolicy.enabled) {
        ByteWriter w;
        serializeTrajectory3D(result, w);
        writeCacheBlob(cachePath, kBackendRigid3D, hash, w.data(), d.cachePolicy);
    }
    return result;
}


} // namespace stucanvas::storm
