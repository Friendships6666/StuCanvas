module;

#include "physics_backends.h"

#include <array>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <pwd.h>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unistd.h>
#include <vector>

module stucanvas.physics;

namespace stucanvas::physics {

namespace {

constexpr std::uint32_t kPhysicsCacheMagic = 0x53435048U; // "SCPH"
constexpr std::uint32_t kPhysicsCacheVersion = 3U;
constexpr std::uint32_t kPhysicsBackendJolt3D = 1U;
constexpr std::uint32_t kPhysicsBackendBox2D = 2U;

struct PhysicsCacheHeader {
    std::uint32_t magic{kPhysicsCacheMagic};
    std::uint32_t formatVersion{kPhysicsCacheVersion};
    std::uint32_t backendId{0};
    std::uint32_t scalarBytes{sizeof(double)};
    std::uint64_t simHash{0};
    std::uint32_t bodyCount{0};
    std::uint32_t softBodyCount{0};
    std::uint64_t stepCount{0};
    std::uint64_t payloadBytes{0};
};

void fnv1a64Update(std::uint64_t& h, const void* ptr, std::size_t n) noexcept {
    const auto* p = static_cast<const std::uint8_t*>(ptr);
    for (std::size_t i = 0; i < n; ++i) {
        h ^= static_cast<std::uint64_t>(p[i]);
        h *= 1099511628211ULL;
    }
}

template <class T>
void fnv1a64Pod(std::uint64_t& h, const T& v) noexcept {
    fnv1a64Update(h, &v, sizeof(T));
}

template <class T>
void fnv1a64Vec(std::uint64_t& h, const std::vector<T>& v) noexcept {
    const std::uint64_t sz = v.size();
    fnv1a64Pod(h, sz);
    if (!v.empty()) {
        fnv1a64Update(h, v.data(), v.size() * sizeof(T));
    }
}

std::string resolvePhysicsCacheDir() {
    std::filesystem::path base;
    struct passwd pw{};
    struct passwd* pwPtr = nullptr;
    std::array<char, 4096> pwBuf{};
    if (::getpwuid_r(::getuid(), &pw, pwBuf.data(), pwBuf.size(), &pwPtr) == 0 &&
        pwPtr != nullptr && pwPtr->pw_dir != nullptr && pwPtr->pw_dir[0] != '\0') {
        base = std::filesystem::path(pwPtr->pw_dir) / ".StuCanvas" / "cache" / "physics";
    } else {
        base = std::filesystem::current_path() / ".StuCanvas" / "cache" / "physics";
    }
    return base.string();
}

std::filesystem::path makePhysicsCachePath(std::string_view dir, std::string_view prefix, std::uint64_t hash) {
    char hexBuf[32];
    std::snprintf(hexBuf, sizeof(hexBuf), "%016llx", static_cast<unsigned long long>(hash));
    return std::filesystem::path(dir) / (std::string(prefix) + "_" + hexBuf + ".bin");
}

bool isValidHeader(const PhysicsCacheHeader& hdr,
                   std::uint32_t backendId,
                   std::uint64_t expectedHash,
                   std::uint32_t bodyCount,
                   std::uint32_t softBodyCount,
                   std::uint64_t stepCount) noexcept {
    return hdr.magic == kPhysicsCacheMagic &&
           hdr.formatVersion == kPhysicsCacheVersion &&
           hdr.backendId == backendId &&
           hdr.scalarBytes == sizeof(double) &&
           hdr.simHash == expectedHash &&
           hdr.bodyCount == bodyCount &&
           hdr.softBodyCount == softBodyCount &&
           hdr.stepCount == stepCount &&
           hdr.payloadBytes < (512ULL * 1024ULL * 1024ULL);
}

void writeCacheFile(const std::filesystem::path& path,
                    const PhysicsCacheHeader& hdr,
                    const std::vector<std::uint8_t>& payload) {
    static std::atomic<std::uint64_t> tmpSeq{0};
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);
    const std::filesystem::path tmpPath =
        path.string() + ".tmp." + std::to_string(static_cast<unsigned long long>(::getpid())) +
        "." + std::to_string(tmpSeq.fetch_add(1, std::memory_order_relaxed));
    {
        std::ofstream out(tmpPath, std::ios::binary | std::ios::trunc);
        if (!out) return;
        out.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));
        if (!payload.empty()) {
            out.write(reinterpret_cast<const char*>(payload.data()),
                      static_cast<std::streamsize>(payload.size()));
        }
        if (!out) return;
    }
    std::filesystem::rename(tmpPath, path, ec);
    if (ec) {
        std::filesystem::remove(tmpPath, ec);
    }
}

} // namespace

// ============================================================================
// PhysicsWorld3D
// ============================================================================

struct PhysicsWorld3D::Impl {
    struct DeferredCmd {
        enum class Kind : std::uint8_t { SetVel, ApplyImp, SetKin, Step };
        Kind kind{Kind::Step};
        std::uint32_t bodyId{0};
        double a[4]{};
        double b[4]{};
        std::uint32_t iters{0};
        double dt{0.0};
    };

    std::unique_ptr<detail::JoltWorldBackend> backend{};
    std::vector<BodyMotionType> bodyMotionTypes{};
    std::vector<BodyState3D> outStates{};
    std::vector<SoftBodyState3D> outSoftStates{};
    double fixedTimeStepSeconds{1.0 / 60.0};
    bool enableCache{true};
    std::string cacheDirStr{};
    std::uint64_t simHash{14695981039346656037ULL};
    std::uint64_t virtualStepCount{0};
    std::uint64_t cacheHits{0};
    std::uint64_t cacheMisses{0};
    bool backendSynced{true};
    std::vector<DeferredCmd> pendingCmds{};

    void syncOut() {
        const std::uint32_t n = backend->bodyCount();
        const detail::ScBodyState3D* src = backend->statesData();
        outStates.resize(n);
        for (std::uint32_t i = 0; i < n; ++i) {
            BodyState3D& d = outStates[i];
            const detail::ScBodyState3D& s = src[i];
            d.id = s.id;
            std::memcpy(d.position.data(), s.position, sizeof(s.position));
            std::memcpy(d.rotationQuat.data(), s.rotationQuat, sizeof(s.rotationQuat));
            std::memcpy(d.matrixCols.data(), s.matrixCols, sizeof(s.matrixCols));
            std::memcpy(d.linearVelocity.data(), s.linearVelocity, sizeof(s.linearVelocity));
            std::memcpy(d.angularVelocity.data(), s.angularVelocity, sizeof(s.angularVelocity));
            d.sleeping = s.sleeping;
        }

        const std::uint32_t sn = backend->softBodyCount();
        const detail::ScSoftBodyState3D* ssrc = backend->softBodyStatesData();
        outSoftStates.resize(sn);
        for (std::uint32_t i = 0; i < sn; ++i) {
            SoftBodyState3D& d = outSoftStates[i];
            const detail::ScSoftBodyState3D& s = ssrc[i];
            d.id = s.id;
            std::memcpy(d.position.data(), s.position, sizeof(s.position));
            d.vertexPositions.assign(s.vertexPositions, s.vertexPositions + s.vertexCount * 3U);
            if (d.indices.size() != s.triangleCount * 3U) {
                d.indices.assign(s.indices, s.indices + s.triangleCount * 3U);
            }
            d.sleeping = s.sleeping;
        }
    }

    void replayPending() {
        if (backendSynced) return;
        std::size_t executed = 0U;
        try {
            for (; executed < pendingCmds.size(); ++executed) {
                const auto& cmd = pendingCmds[executed];
                switch (cmd.kind) {
                case DeferredCmd::Kind::SetVel:
                    backend->setVelocity(cmd.bodyId, cmd.a, cmd.b);
                    break;
                case DeferredCmd::Kind::ApplyImp:
                    backend->applyImpulse(cmd.bodyId, cmd.a);
                    break;
                case DeferredCmd::Kind::SetKin:
                    backend->setKinematicTarget(cmd.bodyId, cmd.a, cmd.b);
                    break;
                case DeferredCmd::Kind::Step:
                    backend->step(cmd.iters, cmd.dt);
                    break;
                }
            }
            pendingCmds.clear();
            backendSynced = true;
        } catch (...) {
            if (executed > 0U) {
                pendingCmds.erase(pendingCmds.begin(),
                                  pendingCmds.begin() + static_cast<std::ptrdiff_t>(executed));
            }
            throw;
        }
    }

    bool tryLoadStepCache(std::uint64_t nextHash, std::uint64_t nextStepCount) {
        if (!enableCache) return false;
        const auto path = makePhysicsCachePath(cacheDirStr, "world3d", nextHash);
        if (!std::filesystem::exists(path)) return false;

        std::ifstream in(path, std::ios::binary);
        PhysicsCacheHeader hdr{};
        if (!in.read(reinterpret_cast<char*>(&hdr), sizeof(hdr)) ||
            !isValidHeader(hdr, kPhysicsBackendJolt3D, nextHash,
                           backend->bodyCount(), backend->softBodyCount(), nextStepCount)) {
            return false;
        }

        const std::size_t rigidBytes = static_cast<std::size_t>(hdr.bodyCount) * sizeof(BodyState3D);
        if (hdr.payloadBytes < rigidBytes) return false;

        std::vector<BodyState3D> loadedRigid(hdr.bodyCount);
        if (rigidBytes > 0 &&
            !in.read(reinterpret_cast<char*>(loadedRigid.data()), static_cast<std::streamsize>(rigidBytes))) {
            return false;
        }

        std::vector<SoftBodyState3D> loadedSoft = outSoftStates;
        if (loadedSoft.size() != hdr.softBodyCount) {
            loadedSoft.resize(hdr.softBodyCount);
        }
        for (std::uint32_t i = 0; i < hdr.softBodyCount; ++i) {
            std::uint32_t id = 0;
            double pos[3]{};
            std::uint64_t vCoords = 0;
            std::uint8_t sleeping = 0;
            if (!in.read(reinterpret_cast<char*>(&id), sizeof(id)) ||
                !in.read(reinterpret_cast<char*>(pos), sizeof(pos)) ||
                !in.read(reinterpret_cast<char*>(&vCoords), sizeof(vCoords)) ||
                !in.read(reinterpret_cast<char*>(&sleeping), sizeof(sleeping))) {
                return false;
            }
            if (vCoords > 10'000'000ULL) return false;
            loadedSoft[i].id = id;
            std::memcpy(loadedSoft[i].position.data(), pos, sizeof(pos));
            loadedSoft[i].sleeping = (sleeping != 0);
            loadedSoft[i].vertexPositions.resize(static_cast<std::size_t>(vCoords));
            if (vCoords > 0 &&
                !in.read(reinterpret_cast<char*>(loadedSoft[i].vertexPositions.data()),
                         static_cast<std::streamsize>(vCoords * sizeof(double)))) {
                return false;
            }
        }

        outStates = std::move(loadedRigid);
        outSoftStates = std::move(loadedSoft);
        return true;
    }

    void saveStepCache(std::uint64_t stepHash, std::uint64_t curStepCount) const {
        if (!enableCache) return;
        std::vector<std::uint8_t> payload;
        const std::size_t rigidBytes = outStates.size() * sizeof(BodyState3D);
        payload.reserve(rigidBytes + outSoftStates.size() * 64U);
        if (rigidBytes > 0) {
            const auto* p = reinterpret_cast<const std::uint8_t*>(outStates.data());
            payload.insert(payload.end(), p, p + rigidBytes);
        }
        auto appendBytes = [&](const void* ptr, std::size_t n) {
            const auto* p = static_cast<const std::uint8_t*>(ptr);
            payload.insert(payload.end(), p, p + n);
        };
        for (const auto& sb : outSoftStates) {
            appendBytes(&sb.id, sizeof(sb.id));
            appendBytes(sb.position.data(), sizeof(double) * 3U);
            const std::uint64_t vCoords = sb.vertexPositions.size();
            appendBytes(&vCoords, sizeof(vCoords));
            const std::uint8_t sl = sb.sleeping ? 1U : 0U;
            appendBytes(&sl, sizeof(sl));
            if (vCoords > 0) {
                appendBytes(sb.vertexPositions.data(), vCoords * sizeof(double));
            }
        }

        PhysicsCacheHeader hdr{};
        hdr.backendId = kPhysicsBackendJolt3D;
        hdr.simHash = stepHash;
        hdr.bodyCount = static_cast<std::uint32_t>(outStates.size());
        hdr.softBodyCount = static_cast<std::uint32_t>(outSoftStates.size());
        hdr.stepCount = curStepCount;
        hdr.payloadBytes = payload.size();
        writeCacheFile(makePhysicsCachePath(cacheDirStr, "world3d", stepHash), hdr, payload);
    }
};

PhysicsWorld3D::PhysicsWorld3D(const PhysicsWorld3DConfig& config) {
    auto ownedImpl = std::make_unique<Impl>();
    detail::ScWorld3DConfig cfg{};
    std::memcpy(cfg.gravityMps2, config.gravityMps2.data(), sizeof(cfg.gravityMps2));
    cfg.fixedTimeStepSeconds = config.fixedTimeStepSeconds;
    cfg.collisionSteps = config.collisionSteps;
    cfg.maxBodies = config.maxBodies;
    cfg.workerThreads = config.workerThreads;
    ownedImpl->backend = std::make_unique<detail::JoltWorldBackend>(cfg);
    ownedImpl->fixedTimeStepSeconds = config.fixedTimeStepSeconds;
    ownedImpl->enableCache = config.enableCache;
    ownedImpl->cacheDirStr = !config.cacheDirectory.empty() ? config.cacheDirectory : resolvePhysicsCacheDir();

    fnv1a64Pod(ownedImpl->simHash, kPhysicsBackendJolt3D);
    fnv1a64Pod(ownedImpl->simHash, config.gravityMps2);
    fnv1a64Pod(ownedImpl->simHash, config.fixedTimeStepSeconds);
    fnv1a64Pod(ownedImpl->simHash, config.collisionSteps);
    fnv1a64Pod(ownedImpl->simHash, config.maxBodies);
    impl_ = ownedImpl.release();
}

PhysicsWorld3D::~PhysicsWorld3D() {
    delete impl_;
    impl_ = nullptr;
}

PhysicsWorld3D::PhysicsWorld3D(PhysicsWorld3D&& other) noexcept
    : impl_(other.impl_) {
    other.impl_ = nullptr;
}

PhysicsWorld3D& PhysicsWorld3D::operator=(PhysicsWorld3D&& other) noexcept {
    if (this != &other) {
        delete impl_;
        impl_ = other.impl_;
        other.impl_ = nullptr;
    }
    return *this;
}

std::uint32_t PhysicsWorld3D::addBody(const RigidBody3DDesc& desc) {
    if (impl_ == nullptr) {
        throw std::runtime_error("PhysicsWorld3D::addBody: null world");
    }
    impl_->replayPending();

    detail::ScBody3DDesc d{};
    d.motionType = static_cast<std::uint8_t>(desc.motionType);
    d.shapeKind = static_cast<std::uint8_t>(desc.shape.kind);
    std::memcpy(d.halfExtents, desc.shape.halfExtents.data(), sizeof(d.halfExtents));
    d.radius = desc.shape.radius;
    d.halfHeight = desc.shape.halfHeight;
    d.meshPositions = desc.shape.meshPositions.empty() ? nullptr : desc.shape.meshPositions.data();
    d.meshVertexCount = desc.shape.meshPositions.size() / 3U;
    d.meshIndices = desc.shape.meshIndices.empty() ? nullptr : desc.shape.meshIndices.data();
    d.meshTriangleCount = desc.shape.meshIndices.size() / 3U;
    d.convexRadius = desc.shape.convexRadius;
    std::memcpy(d.meshScale, desc.shape.meshScale.data(), sizeof(d.meshScale));
    std::memcpy(d.position, desc.position.data(), sizeof(d.position));
    std::memcpy(d.rotationQuat, desc.rotationQuat.data(), sizeof(d.rotationQuat));
    std::memcpy(d.linearVelocity, desc.linearVelocity.data(), sizeof(d.linearVelocity));
    std::memcpy(d.angularVelocity, desc.angularVelocity.data(), sizeof(d.angularVelocity));
    d.massKg = desc.massKg;
    d.friction = desc.friction;
    d.restitution = desc.restitution;
    d.linearDamping = desc.linearDamping;
    d.angularDamping = desc.angularDamping;
    d.gravityFactor = desc.gravityFactor;

    const std::uint8_t tag = 0xB1U;
    fnv1a64Pod(impl_->simHash, tag);
    fnv1a64Pod(impl_->simHash, d.motionType);
    fnv1a64Pod(impl_->simHash, d.shapeKind);
    fnv1a64Pod(impl_->simHash, desc.shape.halfExtents);
    fnv1a64Pod(impl_->simHash, desc.shape.radius);
    fnv1a64Pod(impl_->simHash, desc.shape.halfHeight);
    fnv1a64Vec(impl_->simHash, desc.shape.meshPositions);
    fnv1a64Vec(impl_->simHash, desc.shape.meshIndices);
    fnv1a64Pod(impl_->simHash, desc.shape.convexRadius);
    fnv1a64Pod(impl_->simHash, desc.shape.meshScale);
    fnv1a64Pod(impl_->simHash, desc.position);
    fnv1a64Pod(impl_->simHash, desc.rotationQuat);
    fnv1a64Pod(impl_->simHash, desc.linearVelocity);
    fnv1a64Pod(impl_->simHash, desc.angularVelocity);
    fnv1a64Pod(impl_->simHash, desc.massKg);
    fnv1a64Pod(impl_->simHash, desc.friction);
    fnv1a64Pod(impl_->simHash, desc.restitution);
    fnv1a64Pod(impl_->simHash, desc.linearDamping);
    fnv1a64Pod(impl_->simHash, desc.angularDamping);
    fnv1a64Pod(impl_->simHash, desc.gravityFactor);

    const std::uint32_t id = impl_->backend->addBody(d);
    if (id > impl_->bodyMotionTypes.size()) {
        impl_->bodyMotionTypes.resize(id, BodyMotionType::Static);
    }
    impl_->bodyMotionTypes[id - 1U] = desc.motionType;
    impl_->syncOut();
    return id;
}

std::uint32_t PhysicsWorld3D::addSoftBody(const SoftBody3DDesc& desc) {
    if (impl_ == nullptr) {
        throw std::runtime_error("PhysicsWorld3D::addSoftBody: null world");
    }
    impl_->replayPending();

    detail::ScSoftBody3DDesc d{};
    d.meshPositions = desc.meshPositions.empty() ? nullptr : desc.meshPositions.data();
    d.meshVertexCount = desc.meshPositions.size() / 3U;
    d.meshIndices = desc.meshIndices.empty() ? nullptr : desc.meshIndices.data();
    d.meshTriangleCount = desc.meshIndices.size() / 3U;
    d.vertexInvMasses = desc.vertexInvMasses.empty() ? nullptr : desc.vertexInvMasses.data();
    d.vertexInvMassCount = desc.vertexInvMasses.size();
    std::memcpy(d.position, desc.position.data(), sizeof(d.position));
    std::memcpy(d.rotationQuat, desc.rotationQuat.data(), sizeof(d.rotationQuat));
    d.compliance = desc.compliance;
    d.bendCompliance = desc.bendCompliance;
    d.pressure = desc.pressure;
    d.friction = desc.friction;
    d.restitution = desc.restitution;
    d.linearDamping = desc.linearDamping;
    d.gravityFactor = desc.gravityFactor;
    d.vertexRadius = desc.vertexRadius;
    d.numIterations = desc.numIterations;
    d.facesDoubleSided = desc.facesDoubleSided;

    const std::uint8_t tag = 0x5BU;
    fnv1a64Pod(impl_->simHash, tag);
    fnv1a64Vec(impl_->simHash, desc.meshPositions);
    fnv1a64Vec(impl_->simHash, desc.meshIndices);
    fnv1a64Vec(impl_->simHash, desc.vertexInvMasses);
    fnv1a64Pod(impl_->simHash, desc.position);
    fnv1a64Pod(impl_->simHash, desc.rotationQuat);
    fnv1a64Pod(impl_->simHash, desc.compliance);
    fnv1a64Pod(impl_->simHash, desc.bendCompliance);
    fnv1a64Pod(impl_->simHash, desc.pressure);
    fnv1a64Pod(impl_->simHash, desc.friction);
    fnv1a64Pod(impl_->simHash, desc.restitution);
    fnv1a64Pod(impl_->simHash, desc.linearDamping);
    fnv1a64Pod(impl_->simHash, desc.gravityFactor);
    fnv1a64Pod(impl_->simHash, desc.vertexRadius);
    fnv1a64Pod(impl_->simHash, desc.numIterations);
    fnv1a64Pod(impl_->simHash, desc.facesDoubleSided);

    const std::uint32_t id = impl_->backend->addSoftBody(d);
    impl_->syncOut();
    return id;
}

void PhysicsWorld3D::setVelocity(std::uint32_t bodyId,
                                 std::array<double, 3> linear,
                                 std::array<double, 3> angular) {
    if (bodyId == 0U || bodyId > impl_->backend->bodyCount()) {
        throw std::out_of_range("PhysicsWorld3D::setVelocity: invalid body id");
    }
    const std::uint8_t tag = 0xC1U;
    fnv1a64Pod(impl_->simHash, tag);
    fnv1a64Pod(impl_->simHash, bodyId);
    fnv1a64Pod(impl_->simHash, linear);
    fnv1a64Pod(impl_->simHash, angular);
    if (impl_->backendSynced) {
        impl_->backend->setVelocity(bodyId, linear.data(), angular.data());
    } else {
        Impl::DeferredCmd cmd{};
        cmd.kind = Impl::DeferredCmd::Kind::SetVel;
        cmd.bodyId = bodyId;
        std::memcpy(cmd.a, linear.data(), sizeof(double) * 3U);
        std::memcpy(cmd.b, angular.data(), sizeof(double) * 3U);
        impl_->pendingCmds.push_back(cmd);
    }
}

void PhysicsWorld3D::applyImpulse(std::uint32_t bodyId, std::array<double, 3> impulse) {
    if (bodyId == 0U || bodyId > impl_->backend->bodyCount()) {
        throw std::out_of_range("PhysicsWorld3D::applyImpulse: invalid body id");
    }
    const std::uint8_t tag = 0xC2U;
    fnv1a64Pod(impl_->simHash, tag);
    fnv1a64Pod(impl_->simHash, bodyId);
    fnv1a64Pod(impl_->simHash, impulse);
    if (impl_->backendSynced) {
        impl_->backend->applyImpulse(bodyId, impulse.data());
    } else {
        Impl::DeferredCmd cmd{};
        cmd.kind = Impl::DeferredCmd::Kind::ApplyImp;
        cmd.bodyId = bodyId;
        std::memcpy(cmd.a, impulse.data(), sizeof(double) * 3U);
        impl_->pendingCmds.push_back(cmd);
    }
}

void PhysicsWorld3D::setKinematicTarget(std::uint32_t bodyId,
                                        std::array<double, 3> position,
                                        std::array<double, 4> rotationQuat) {
    if (bodyId == 0U || bodyId > impl_->backend->bodyCount()) {
        throw std::out_of_range("PhysicsWorld3D::setKinematicTarget: invalid body id");
    }
    if (bodyId > impl_->bodyMotionTypes.size() ||
        impl_->bodyMotionTypes[bodyId - 1U] != BodyMotionType::Kinematic) {
        throw std::invalid_argument("PhysicsWorld3D::setKinematicTarget: body is not Kinematic");
    }
    const std::uint8_t tag = 0xC3U;
    fnv1a64Pod(impl_->simHash, tag);
    fnv1a64Pod(impl_->simHash, bodyId);
    fnv1a64Pod(impl_->simHash, position);
    fnv1a64Pod(impl_->simHash, rotationQuat);
    if (impl_->backendSynced) {
        impl_->backend->setKinematicTarget(bodyId, position.data(), rotationQuat.data());
    } else {
        Impl::DeferredCmd cmd{};
        cmd.kind = Impl::DeferredCmd::Kind::SetKin;
        cmd.bodyId = bodyId;
        std::memcpy(cmd.a, position.data(), sizeof(double) * 3U);
        std::memcpy(cmd.b, rotationQuat.data(), sizeof(double) * 4U);
        impl_->pendingCmds.push_back(cmd);
    }
}

std::span<const BodyState3D> PhysicsWorld3D::step(std::uint32_t iterations, double dt) {
    if (impl_ == nullptr) {
        return {};
    }
    const double effDt = (dt > 0.0) ? dt : impl_->fixedTimeStepSeconds;
    std::uint64_t nextHash = impl_->simHash;
    const std::uint8_t tag = 0xD0U;
    fnv1a64Pod(nextHash, tag);
    fnv1a64Pod(nextHash, iterations);
    fnv1a64Pod(nextHash, effDt);
    const std::uint64_t nextStepCount = impl_->virtualStepCount + iterations;

    if (impl_->tryLoadStepCache(nextHash, nextStepCount)) {
        impl_->simHash = nextHash;
        impl_->virtualStepCount = nextStepCount;
        impl_->backendSynced = false;
        ++impl_->cacheHits;
        Impl::DeferredCmd cmd{};
        cmd.kind = Impl::DeferredCmd::Kind::Step;
        cmd.iters = iterations;
        cmd.dt = effDt;
        impl_->pendingCmds.push_back(cmd);
        return impl_->outStates;
    }

    impl_->replayPending();
    impl_->backend->step(iterations, dt);
    impl_->syncOut();
    impl_->simHash = nextHash;
    impl_->virtualStepCount = nextStepCount;
    ++impl_->cacheMisses;
    impl_->saveStepCache(nextHash, nextStepCount);
    return impl_->outStates;
}

std::vector<std::vector<BodyState3D>> PhysicsWorld3D::simulateTrajectory(std::uint32_t iterations,
                                                                           double dt) {
    std::vector<std::vector<BodyState3D>> out;
    out.reserve(iterations);
    for (std::uint32_t i = 0; i < iterations; ++i) {
        const auto s = step(1U, dt);
        out.emplace_back(s.begin(), s.end());
    }
    return out;
}

std::span<const BodyState3D> PhysicsWorld3D::states() const noexcept {
    return impl_ == nullptr ? std::span<const BodyState3D>{} : std::span<const BodyState3D>{impl_->outStates};
}

std::uint32_t PhysicsWorld3D::bodyCount() const noexcept {
    return impl_ == nullptr ? 0U : impl_->backend->bodyCount();
}

std::span<const SoftBodyState3D> PhysicsWorld3D::softBodyStates() const noexcept {
    return impl_ == nullptr ? std::span<const SoftBodyState3D>{} : std::span<const SoftBodyState3D>{impl_->outSoftStates};
}

std::uint32_t PhysicsWorld3D::softBodyCount() const noexcept {
    return impl_ == nullptr ? 0U : impl_->backend->softBodyCount();
}

std::uint64_t PhysicsWorld3D::stepCount() const noexcept {
    return impl_ == nullptr ? 0ULL : impl_->virtualStepCount;
}

std::string_view PhysicsWorld3D::cacheDir() const noexcept {
    return impl_ == nullptr ? std::string_view{} : std::string_view{impl_->cacheDirStr};
}

std::uint64_t PhysicsWorld3D::cacheHits() const noexcept {
    return impl_ == nullptr ? 0ULL : impl_->cacheHits;
}

std::uint64_t PhysicsWorld3D::cacheMisses() const noexcept {
    return impl_ == nullptr ? 0ULL : impl_->cacheMisses;
}

// ============================================================================
// PhysicsWorld2D
// ============================================================================

struct PhysicsWorld2D::Impl {
    struct DeferredCmd {
        enum class Kind : std::uint8_t { SetVel, ApplyImp, SetXform, Step };
        Kind kind{Kind::Step};
        std::uint32_t bodyId{0};
        double a[2]{};
        double b{0.0};
        std::uint32_t iters{0};
        double dt{0.0};
    };

    std::unique_ptr<detail::Box2dWorldBackend> backend{};
    std::vector<BodyState2D> outStates{};
    double fixedTimeStepSeconds{1.0 / 60.0};
    bool enableCache{true};
    std::string cacheDirStr{};
    std::uint64_t simHash{14695981039346656037ULL};
    std::uint64_t virtualStepCount{0};
    std::uint64_t cacheHits{0};
    std::uint64_t cacheMisses{0};
    bool backendSynced{true};
    std::vector<DeferredCmd> pendingCmds{};

    void syncOut() {
        const std::uint32_t n = backend->bodyCount();
        const detail::ScBodyState2D* src = backend->statesData();
        outStates.resize(n);
        for (std::uint32_t i = 0; i < n; ++i) {
            BodyState2D& d = outStates[i];
            const detail::ScBodyState2D& s = src[i];
            d.id = s.id;
            std::memcpy(d.position.data(), s.position, sizeof(s.position));
            d.angleRad = s.angleRad;
            d.cosAngle = s.cosAngle;
            d.sinAngle = s.sinAngle;
            std::memcpy(d.linearVelocity.data(), s.linearVelocity, sizeof(s.linearVelocity));
            d.angularVelocity = s.angularVelocity;
            d.awake = s.awake;
        }
    }

    void replayPending() {
        if (backendSynced) return;
        std::size_t idx = 0;
        try {
            for (; idx < pendingCmds.size(); ++idx) {
                const auto& cmd = pendingCmds[idx];
                switch (cmd.kind) {
                case DeferredCmd::Kind::SetVel:
                    backend->setVelocity(cmd.bodyId, cmd.a, cmd.b);
                    break;
                case DeferredCmd::Kind::ApplyImp:
                    backend->applyImpulse(cmd.bodyId, cmd.a);
                    break;
                case DeferredCmd::Kind::SetXform:
                    backend->setTransform(cmd.bodyId, cmd.a, cmd.b);
                    break;
                case DeferredCmd::Kind::Step:
                    backend->step(cmd.iters, cmd.dt);
                    break;
                }
            }
            pendingCmds.clear();
            backendSynced = true;
        } catch (...) {
            if (idx > 0) {
                pendingCmds.erase(
                    pendingCmds.begin(),
                    pendingCmds.begin() + static_cast<std::ptrdiff_t>(idx));
            }
            throw;
        }
    }

    bool tryLoadStepCache(std::uint64_t nextHash, std::uint64_t nextStepCount) {
        if (!enableCache) return false;
        const auto path = makePhysicsCachePath(cacheDirStr, "world2d", nextHash);
        if (!std::filesystem::exists(path)) return false;

        std::ifstream in(path, std::ios::binary);
        PhysicsCacheHeader hdr{};
        if (!in.read(reinterpret_cast<char*>(&hdr), sizeof(hdr)) ||
            !isValidHeader(hdr, kPhysicsBackendBox2D, nextHash, backend->bodyCount(), 0U, nextStepCount)) {
            return false;
        }

        const std::size_t expectedBytes = static_cast<std::size_t>(hdr.bodyCount) * sizeof(BodyState2D);
        if (hdr.payloadBytes != expectedBytes) return false;

        std::vector<BodyState2D> loaded(hdr.bodyCount);
        if (expectedBytes > 0 &&
            !in.read(reinterpret_cast<char*>(loaded.data()), static_cast<std::streamsize>(expectedBytes))) {
            return false;
        }
        outStates = std::move(loaded);
        return true;
    }

    void saveStepCache(std::uint64_t stepHash, std::uint64_t curStepCount) const {
        if (!enableCache) return;
        const std::size_t bytes = outStates.size() * sizeof(BodyState2D);
        std::vector<std::uint8_t> payload(bytes);
        if (bytes > 0) {
            std::memcpy(payload.data(), outStates.data(), bytes);
        }
        PhysicsCacheHeader hdr{};
        hdr.backendId = kPhysicsBackendBox2D;
        hdr.simHash = stepHash;
        hdr.bodyCount = static_cast<std::uint32_t>(outStates.size());
        hdr.softBodyCount = 0U;
        hdr.stepCount = curStepCount;
        hdr.payloadBytes = bytes;
        writeCacheFile(makePhysicsCachePath(cacheDirStr, "world2d", stepHash), hdr, payload);
    }
};

PhysicsWorld2D::PhysicsWorld2D(const PhysicsWorld2DConfig& config) {
    auto ownedImpl = std::make_unique<Impl>();
    detail::ScWorld2DConfig cfg{};
    std::memcpy(cfg.gravityMps2, config.gravityMps2.data(), sizeof(cfg.gravityMps2));
    cfg.fixedTimeStepSeconds = config.fixedTimeStepSeconds;
    cfg.subStepCount = config.subStepCount;
    ownedImpl->backend = std::make_unique<detail::Box2dWorldBackend>(cfg);
    ownedImpl->fixedTimeStepSeconds = config.fixedTimeStepSeconds;
    ownedImpl->enableCache = config.enableCache;
    ownedImpl->cacheDirStr = !config.cacheDirectory.empty() ? config.cacheDirectory : resolvePhysicsCacheDir();

    fnv1a64Pod(ownedImpl->simHash, kPhysicsBackendBox2D);
    fnv1a64Pod(ownedImpl->simHash, config.gravityMps2);
    fnv1a64Pod(ownedImpl->simHash, config.fixedTimeStepSeconds);
    fnv1a64Pod(ownedImpl->simHash, config.subStepCount);
    impl_ = ownedImpl.release();
}

PhysicsWorld2D::~PhysicsWorld2D() {
    delete impl_;
    impl_ = nullptr;
}

PhysicsWorld2D::PhysicsWorld2D(PhysicsWorld2D&& other) noexcept
    : impl_(other.impl_) {
    other.impl_ = nullptr;
}

PhysicsWorld2D& PhysicsWorld2D::operator=(PhysicsWorld2D&& other) noexcept {
    if (this != &other) {
        delete impl_;
        impl_ = other.impl_;
        other.impl_ = nullptr;
    }
    return *this;
}

std::uint32_t PhysicsWorld2D::addBody(const RigidBody2DDesc& desc) {
    if (impl_ == nullptr) {
        throw std::runtime_error("PhysicsWorld2D::addBody: null world");
    }
    impl_->replayPending();

    detail::ScBody2DDesc d{};
    d.motionType = static_cast<std::uint8_t>(desc.motionType);
    d.shapeKind = static_cast<std::uint8_t>(desc.shape.kind);
    d.halfWidth = desc.shape.halfWidth;
    d.halfHeight = desc.shape.halfHeight;
    d.radius = desc.shape.radius;
    std::memcpy(d.pointA, desc.shape.pointA.data(), sizeof(d.pointA));
    std::memcpy(d.pointB, desc.shape.pointB.data(), sizeof(d.pointB));
    std::memcpy(d.position, desc.position.data(), sizeof(d.position));
    d.angleRad = desc.angleRad;
    std::memcpy(d.linearVelocity, desc.linearVelocity.data(), sizeof(d.linearVelocity));
    d.angularVelocity = desc.angularVelocity;
    d.density = desc.density;
    d.friction = desc.friction;
    d.restitution = desc.restitution;
    d.linearDamping = desc.linearDamping;
    d.angularDamping = desc.angularDamping;
    d.gravityScale = desc.gravityScale;

    const std::uint8_t tag = 0x2DU;
    fnv1a64Pod(impl_->simHash, tag);
    fnv1a64Pod(impl_->simHash, d.motionType);
    fnv1a64Pod(impl_->simHash, d.shapeKind);
    fnv1a64Pod(impl_->simHash, d.halfWidth);
    fnv1a64Pod(impl_->simHash, d.halfHeight);
    fnv1a64Pod(impl_->simHash, d.radius);
    fnv1a64Pod(impl_->simHash, desc.shape.pointA);
    fnv1a64Pod(impl_->simHash, desc.shape.pointB);
    fnv1a64Pod(impl_->simHash, desc.position);
    fnv1a64Pod(impl_->simHash, desc.angleRad);
    fnv1a64Pod(impl_->simHash, desc.linearVelocity);
    fnv1a64Pod(impl_->simHash, desc.angularVelocity);
    fnv1a64Pod(impl_->simHash, desc.density);
    fnv1a64Pod(impl_->simHash, desc.friction);
    fnv1a64Pod(impl_->simHash, desc.restitution);
    fnv1a64Pod(impl_->simHash, desc.linearDamping);
    fnv1a64Pod(impl_->simHash, desc.angularDamping);
    fnv1a64Pod(impl_->simHash, desc.gravityScale);

    const std::uint32_t id = impl_->backend->addBody(d);
    impl_->syncOut();
    return id;
}

void PhysicsWorld2D::setVelocity(std::uint32_t bodyId,
                                 std::array<double, 2> linear,
                                 double angular) {
    if (impl_ == nullptr || bodyId == 0 || bodyId > impl_->backend->bodyCount()) {
        throw std::out_of_range("PhysicsWorld2D::setVelocity: invalid bodyId");
    }
    const std::uint8_t tag = 0xE1U;
    fnv1a64Pod(impl_->simHash, tag);
    fnv1a64Pod(impl_->simHash, bodyId);
    fnv1a64Pod(impl_->simHash, linear);
    fnv1a64Pod(impl_->simHash, angular);
    if (impl_->backendSynced) {
        impl_->backend->setVelocity(bodyId, linear.data(), angular);
    } else {
        Impl::DeferredCmd cmd{};
        cmd.kind = Impl::DeferredCmd::Kind::SetVel;
        cmd.bodyId = bodyId;
        std::memcpy(cmd.a, linear.data(), sizeof(double) * 2U);
        cmd.b = angular;
        impl_->pendingCmds.push_back(cmd);
    }
}

void PhysicsWorld2D::applyImpulse(std::uint32_t bodyId, std::array<double, 2> impulse) {
    if (impl_ == nullptr || bodyId == 0 || bodyId > impl_->backend->bodyCount()) {
        throw std::out_of_range("PhysicsWorld2D::applyImpulse: invalid bodyId");
    }
    const std::uint8_t tag = 0xE2U;
    fnv1a64Pod(impl_->simHash, tag);
    fnv1a64Pod(impl_->simHash, bodyId);
    fnv1a64Pod(impl_->simHash, impulse);
    if (impl_->backendSynced) {
        impl_->backend->applyImpulse(bodyId, impulse.data());
    } else {
        Impl::DeferredCmd cmd{};
        cmd.kind = Impl::DeferredCmd::Kind::ApplyImp;
        cmd.bodyId = bodyId;
        std::memcpy(cmd.a, impulse.data(), sizeof(double) * 2U);
        impl_->pendingCmds.push_back(cmd);
    }
}

void PhysicsWorld2D::setTransform(std::uint32_t bodyId,
                                  std::array<double, 2> position,
                                  double angleRad) {
    if (impl_ == nullptr || bodyId == 0 || bodyId > impl_->backend->bodyCount()) {
        throw std::out_of_range("PhysicsWorld2D::setTransform: invalid bodyId");
    }
    const std::uint8_t tag = 0xE3U;
    fnv1a64Pod(impl_->simHash, tag);
    fnv1a64Pod(impl_->simHash, bodyId);
    fnv1a64Pod(impl_->simHash, position);
    fnv1a64Pod(impl_->simHash, angleRad);
    if (impl_->backendSynced) {
        impl_->backend->setTransform(bodyId, position.data(), angleRad);
    } else {
        Impl::DeferredCmd cmd{};
        cmd.kind = Impl::DeferredCmd::Kind::SetXform;
        cmd.bodyId = bodyId;
        std::memcpy(cmd.a, position.data(), sizeof(double) * 2U);
        cmd.b = angleRad;
        impl_->pendingCmds.push_back(cmd);
    }
}

std::span<const BodyState2D> PhysicsWorld2D::step(std::uint32_t iterations, double dt) {
    if (impl_ == nullptr) {
        return {};
    }
    const double effDt = (dt > 0.0) ? dt : impl_->fixedTimeStepSeconds;
    std::uint64_t nextHash = impl_->simHash;
    const std::uint8_t tag = 0xF0U;
    fnv1a64Pod(nextHash, tag);
    fnv1a64Pod(nextHash, iterations);
    fnv1a64Pod(nextHash, effDt);
    const std::uint64_t nextStepCount = impl_->virtualStepCount + iterations;

    if (impl_->tryLoadStepCache(nextHash, nextStepCount)) {
        impl_->simHash = nextHash;
        impl_->virtualStepCount = nextStepCount;
        impl_->backendSynced = false;
        ++impl_->cacheHits;
        Impl::DeferredCmd cmd{};
        cmd.kind = Impl::DeferredCmd::Kind::Step;
        cmd.iters = iterations;
        cmd.dt = effDt;
        impl_->pendingCmds.push_back(cmd);
        return impl_->outStates;
    }

    impl_->replayPending();
    impl_->backend->step(iterations, dt);
    impl_->syncOut();
    impl_->simHash = nextHash;
    impl_->virtualStepCount = nextStepCount;
    ++impl_->cacheMisses;
    impl_->saveStepCache(nextHash, nextStepCount);
    return impl_->outStates;
}

std::vector<std::vector<BodyState2D>> PhysicsWorld2D::simulateTrajectory(std::uint32_t iterations,
                                                                           double dt) {
    std::vector<std::vector<BodyState2D>> out;
    out.reserve(iterations);
    for (std::uint32_t i = 0; i < iterations; ++i) {
        const auto s = step(1U, dt);
        out.emplace_back(s.begin(), s.end());
    }
    return out;
}

std::span<const BodyState2D> PhysicsWorld2D::states() const noexcept {
    return impl_ == nullptr ? std::span<const BodyState2D>{} : std::span<const BodyState2D>{impl_->outStates};
}

std::uint32_t PhysicsWorld2D::bodyCount() const noexcept {
    return impl_ == nullptr ? 0U : impl_->backend->bodyCount();
}

std::uint64_t PhysicsWorld2D::stepCount() const noexcept {
    return impl_ == nullptr ? 0ULL : impl_->virtualStepCount;
}

std::string_view PhysicsWorld2D::cacheDir() const noexcept {
    return impl_ == nullptr ? std::string_view{} : std::string_view{impl_->cacheDirStr};
}

std::uint64_t PhysicsWorld2D::cacheHits() const noexcept {
    return impl_ == nullptr ? 0ULL : impl_->cacheHits;
}

std::uint64_t PhysicsWorld2D::cacheMisses() const noexcept {
    return impl_ == nullptr ? 0ULL : impl_->cacheMisses;
}

bool checkStepCollisionFreeIPC(std::span<const double> verticesT0,
                               std::span<const double> verticesT1,
                               std::span<const std::uint32_t> triangleIndices,
                               double minDistance) {
    if (verticesT0.size() != verticesT1.size() || (verticesT0.size() % 3U) != 0U ||
        (triangleIndices.size() % 3U) != 0U) {
        throw std::invalid_argument("checkStepCollisionFreeIPC: invalid vertex/index buffer sizes");
    }
    return detail::scIpcIsStepCollisionFree(
        verticesT0.data(), verticesT1.data(), verticesT0.size() / 3U,
        triangleIndices.data(), triangleIndices.size() / 3U, minDistance);
}

struct FluidWorld3D::Impl {
    detail::NvFlowWorldBackend backend;
    explicit Impl(const detail::ScFluidWorld3DConfig& cfg) : backend(cfg) {}
};

FluidWorld3D::FluidWorld3D(const FluidWorld3DConfig& config) {
    detail::ScFluidWorld3DConfig cfg{};
    cfg.cellSizeMeters = config.cellSizeMeters;
    cfg.maxBlocks = config.maxBlocks;
    cfg.preferGpu = config.preferGpu;
    for (std::size_t i = 0; i < 3; ++i) cfg.gravityMps2[i] = config.gravityMps2[i];
    cfg.buoyancyPerTemp = config.buoyancyPerTemp;
    cfg.buoyancyPerSmoke = config.buoyancyPerSmoke;
    cfg.coolingRate = config.coolingRate;
    cfg.vorticityStrength = config.vorticityStrength;
    cfg.ignitionTemp = config.ignitionTemp;
    cfg.burnPerTemp = config.burnPerTemp;
    cfg.fuelPerBurn = config.fuelPerBurn;
    cfg.tempPerBurn = config.tempPerBurn;
    cfg.smokePerBurn = config.smokePerBurn;
    cfg.divergencePerBurn = config.divergencePerBurn;
    cfg.combustionEnabled = config.combustionEnabled;
    impl_ = new Impl(cfg);
}

FluidWorld3D::~FluidWorld3D() {
    delete impl_;
    impl_ = nullptr;
}

FluidWorld3D::FluidWorld3D(FluidWorld3D&& other) noexcept : impl_(other.impl_) {
    other.impl_ = nullptr;
}

FluidWorld3D& FluidWorld3D::operator=(FluidWorld3D&& other) noexcept {
    if (this != &other) {
        delete impl_;
        impl_ = other.impl_;
        other.impl_ = nullptr;
    }
    return *this;
}

static detail::ScFluidSphereEmitterDesc toBackendSphere(const FluidSphereEmitterDesc& d) {
    detail::ScFluidSphereEmitterDesc out{};
    for (std::size_t i = 0; i < 3; ++i) {
        out.position[i] = d.position[i];
        out.velocity[i] = d.velocity[i];
    }
    out.radius = d.radius;
    out.temperature = d.temperature;
    out.fuel = d.fuel;
    out.smoke = d.smoke;
    out.coupleRateVelocity = d.coupleRateVelocity;
    out.coupleRateTemperature = d.coupleRateTemperature;
    out.coupleRateFuel = d.coupleRateFuel;
    out.coupleRateSmoke = d.coupleRateSmoke;
    out.enabled = d.enabled;
    return out;
}

static detail::ScFluidBoxEmitterDesc toBackendBox(const FluidBoxEmitterDesc& d) {
    detail::ScFluidBoxEmitterDesc out{};
    for (std::size_t i = 0; i < 3; ++i) {
        out.position[i] = d.position[i];
        out.halfSize[i] = d.halfSize[i];
        out.velocity[i] = d.velocity[i];
    }
    out.temperature = d.temperature;
    out.fuel = d.fuel;
    out.smoke = d.smoke;
    out.coupleRateVelocity = d.coupleRateVelocity;
    out.coupleRateTemperature = d.coupleRateTemperature;
    out.coupleRateFuel = d.coupleRateFuel;
    out.coupleRateSmoke = d.coupleRateSmoke;
    out.enabled = d.enabled;
    return out;
}

std::uint32_t FluidWorld3D::addSphereEmitter(const FluidSphereEmitterDesc& desc) {
    return impl_->backend.addSphereEmitter(toBackendSphere(desc));
}

std::uint32_t FluidWorld3D::addBoxEmitter(const FluidBoxEmitterDesc& desc) {
    return impl_->backend.addBoxEmitter(toBackendBox(desc));
}

void FluidWorld3D::updateSphereEmitter(std::uint32_t emitterId, const FluidSphereEmitterDesc& desc) {
    impl_->backend.updateSphereEmitter(emitterId, toBackendSphere(desc));
}

void FluidWorld3D::updateBoxEmitter(std::uint32_t emitterId, const FluidBoxEmitterDesc& desc) {
    impl_->backend.updateBoxEmitter(emitterId, toBackendBox(desc));
}

void FluidWorld3D::step(double dt) {
    impl_->backend.step(dt);
}

FluidVoxelGrid FluidWorld3D::readbackVoxelGrid(std::uint32_t maxDim) const {
    const auto raw = impl_->backend.readbackVoxelGrid(maxDim);
    FluidVoxelGrid out{};
    out.width = raw.width;
    out.height = raw.height;
    out.depth = raw.depth;
    for (std::size_t i = 0; i < 3; ++i) {
        out.boundsMin[i] = raw.boundsMin[i];
        out.boundsMax[i] = raw.boundsMax[i];
    }
    out.cellSizeMeters = raw.cellSizeMeters;
    out.activeBlockCount = raw.activeBlockCount;
    if (raw.voxelCount > 0) {
        if (raw.smoke) out.smoke.assign(raw.smoke, raw.smoke + raw.voxelCount);
        if (raw.temperature) out.temperature.assign(raw.temperature, raw.temperature + raw.voxelCount);
        if (raw.burn) out.burn.assign(raw.burn, raw.burn + raw.voxelCount);
        if (raw.fuel) out.fuel.assign(raw.fuel, raw.fuel + raw.voxelCount);
    }
    return out;
}

std::uint32_t FluidWorld3D::activeBlockCount() const noexcept {
    return impl_ == nullptr ? 0U : impl_->backend.activeBlockCount();
}

bool FluidWorld3D::usingGpuBackend() const noexcept {
    return impl_ != nullptr && impl_->backend.usingGpuBackend();
}

} // namespace stucanvas::physics
