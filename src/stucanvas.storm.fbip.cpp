module;

#define XXH_INLINE_ALL
#include <xxhash.h>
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

namespace stucanvas::storm {

namespace {

constexpr std::uint32_t kScpcMagic = 0x53435043U; // "SCPC" (StuCanvas Physics Cache)
constexpr std::uint32_t kScpcVersion = 3U;
constexpr std::uint32_t kBackendRigid3D = 1U;
constexpr std::uint32_t kBackendRigid2D = 2U;
constexpr std::uint32_t kBackendFluid3D = 3U;

struct ScpcHeader {
    std::uint32_t magic{kScpcMagic};
    std::uint32_t version{kScpcVersion};
    std::uint32_t backendId{0};
    std::uint32_t flags{0}; // bit 0 = zstd compressed
    std::uint64_t hashLo{0};
    std::uint64_t hashHi{0};
    std::uint64_t rawBytes{0};
    std::uint64_t compressedBytes{0};
};

struct Hash128 {
    std::uint64_t lo{0};
    std::uint64_t hi{0};

    [[nodiscard]] std::string toHex() const {
        char buf[33]{};
        std::snprintf(buf, sizeof(buf), "%016llx%016llx",
                      static_cast<unsigned long long>(hi),
                      static_cast<unsigned long long>(lo));
        return std::string(buf);
    }
};

class Hasher128 {
public:
    Hasher128() : state_(XXH3_createState()) {
        if (state_ == nullptr) {
            throw std::runtime_error("stucanvas.storm: XXH3_createState failed");
        }
        XXH3_128bits_reset(state_);
    }
    ~Hasher128() {
        if (state_ != nullptr) {
            XXH3_freeState(state_);
        }
    }
    Hasher128(const Hasher128&) = delete;
    Hasher128& operator=(const Hasher128&) = delete;

    void bytes(const void* data, std::size_t size) noexcept {
        if (data != nullptr && size > 0U) {
            XXH3_128bits_update(state_, data, size);
        }
    }

    template <typename T>
    void pod(const T& v) noexcept {
        bytes(&v, sizeof(T));
    }

    void str(std::string_view s) noexcept {
        const std::uint64_t len = static_cast<std::uint64_t>(s.size());
        pod(len);
        bytes(s.data(), s.size());
    }

    template <typename T>
    void vec(const std::vector<T>& v) noexcept {
        const std::uint64_t len = static_cast<std::uint64_t>(v.size());
        pod(len);
        if (!v.empty()) {
            bytes(v.data(), v.size() * sizeof(T));
        }
    }

    [[nodiscard]] Hash128 finish() const noexcept {
        const XXH128_hash_t d = XXH3_128bits_digest(state_);
        return Hash128{.lo = d.low64, .hi = d.high64};
    }

private:
    XXH3_state_t* state_{nullptr};
};

class ByteWriter {
public:
    template <typename T>
    void pod(const T& v) {
        const auto* p = reinterpret_cast<const std::uint8_t*>(&v);
        buf_.insert(buf_.end(), p, p + sizeof(T));
    }

    void str(std::string_view s) {
        const std::uint64_t len = static_cast<std::uint64_t>(s.size());
        pod(len);
        const auto* p = reinterpret_cast<const std::uint8_t*>(s.data());
        buf_.insert(buf_.end(), p, p + s.size());
    }

    template <typename T>
    void vec(const std::vector<T>& v) {
        const std::uint64_t len = static_cast<std::uint64_t>(v.size());
        pod(len);
        if (!v.empty()) {
            const auto* p = reinterpret_cast<const std::uint8_t*>(v.data());
            buf_.insert(buf_.end(), p, p + v.size() * sizeof(T));
        }
    }

    [[nodiscard]] const std::vector<std::uint8_t>& data() const noexcept { return buf_; }

private:
    std::vector<std::uint8_t> buf_{};
};

class ByteReader {
public:
    explicit ByteReader(std::span<const std::uint8_t> data) noexcept : data_(data) {}

    template <typename T>
    [[nodiscard]] bool pod(T& out) noexcept {
        if (offset_ + sizeof(T) > data_.size()) return false;
        std::memcpy(&out, data_.data() + offset_, sizeof(T));
        offset_ += sizeof(T);
        return true;
    }

    [[nodiscard]] bool str(std::string& out) {
        std::uint64_t len = 0;
        if (!pod(len) || len > (64ULL * 1024ULL * 1024ULL) || offset_ + len > data_.size()) return false;
        out.assign(reinterpret_cast<const char*>(data_.data() + offset_), static_cast<std::size_t>(len));
        offset_ += static_cast<std::size_t>(len);
        return true;
    }

    template <typename T>
    [[nodiscard]] bool vec(std::vector<T>& out) {
        std::uint64_t len = 0;
        if (!pod(len)) return false;
        if (len > (256ULL * 1024ULL * 1024ULL)) return false;
        const std::size_t byteCount = static_cast<std::size_t>(len) * sizeof(T);
        if (offset_ + byteCount > data_.size()) return false;
        out.resize(static_cast<std::size_t>(len));
        if (byteCount > 0U) {
            std::memcpy(out.data(), data_.data() + offset_, byteCount);
            offset_ += byteCount;
        }
        return true;
    }

private:
    std::span<const std::uint8_t> data_{};
    std::size_t offset_{0};
};

std::filesystem::path resolveCacheRoot(std::string_view overrideDir) {
    if (!overrideDir.empty()) {
        return std::filesystem::path(overrideDir);
    }
    struct passwd pw{};
    struct passwd* pwPtr = nullptr;
    std::array<char, 4096> pwBuf{};
    if (::getpwuid_r(::getuid(), &pw, pwBuf.data(), pwBuf.size(), &pwPtr) == 0 &&
        pwPtr != nullptr && pwPtr->pw_dir != nullptr && pwPtr->pw_dir[0] != '\0') {
        return std::filesystem::path(pwPtr->pw_dir) / ".StuCanvas" / "cache" / "storm";
    }
    return std::filesystem::current_path() / ".StuCanvas" / "cache" / "storm";
}

std::filesystem::path makeCacheBlobPath(const std::filesystem::path& root,
                                        std::string_view bucket,
                                        const Hash128& hash) {
    return root / std::string(bucket) / (hash.toHex() + ".scpc");
}

void touchCacheMtime(const std::filesystem::path& path) noexcept {
    std::error_code ec;
    std::filesystem::last_write_time(path, std::filesystem::file_time_type::clock::now(), ec);
}

bool readCacheBlob(const std::filesystem::path& path,
                   std::uint32_t expectedBackend,
                   const Hash128& expectedHash,
                   std::vector<std::uint8_t>& outRaw) {
    std::error_code ec;
    if (!std::filesystem::is_regular_file(path, ec)) return false;

    std::ifstream in(path, std::ios::binary);
    if (!in) return false;

    ScpcHeader hdr{};
    if (!in.read(reinterpret_cast<char*>(&hdr), sizeof(hdr))) return false;
    if (hdr.magic != kScpcMagic || hdr.version != kScpcVersion ||
        hdr.backendId != expectedBackend ||
        hdr.hashLo != expectedHash.lo || hdr.hashHi != expectedHash.hi ||
        hdr.rawBytes > (1024ULL * 1024ULL * 1024ULL) ||
        hdr.compressedBytes > (1024ULL * 1024ULL * 1024ULL)) {
        return false;
    }

    std::vector<std::uint8_t> comp(static_cast<std::size_t>(hdr.compressedBytes));
    if (hdr.compressedBytes > 0U &&
        !in.read(reinterpret_cast<char*>(comp.data()), static_cast<std::streamsize>(comp.size()))) {
        return false;
    }

    if ((hdr.flags & 1U) != 0U) {
        outRaw.resize(static_cast<std::size_t>(hdr.rawBytes));
        const std::size_t dec = ZSTD_decompress(outRaw.data(), outRaw.size(), comp.data(), comp.size());
        if (ZSTD_isError(dec) || dec != outRaw.size()) {
            return false;
        }
    } else {
        if (comp.size() != hdr.rawBytes) return false;
        outRaw = std::move(comp);
    }

    touchCacheMtime(path);
    return true;
}

void writeCacheBlob(const std::filesystem::path& path,
                    std::uint32_t backendId,
                    const Hash128& hash,
                    const std::vector<std::uint8_t>& raw,
                    const PhysicsCachePolicy& policy) {
    static std::atomic<std::uint64_t> tmpSeq{0};
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);

    const std::size_t bound = ZSTD_compressBound(raw.size());
    std::vector<std::uint8_t> compressed(bound);
    const int level = std::clamp(policy.zstdCompressionLevel, 1, 19);
    const std::size_t cSize = ZSTD_compress(compressed.data(), compressed.size(), raw.data(), raw.size(), level);

    ScpcHeader hdr{};
    hdr.backendId = backendId;
    hdr.hashLo = hash.lo;
    hdr.hashHi = hash.hi;
    hdr.rawBytes = static_cast<std::uint64_t>(raw.size());

    const std::uint8_t* payloadPtr = raw.data();
    std::size_t payloadSize = raw.size();
    if (!ZSTD_isError(cSize) && cSize < raw.size()) {
        hdr.flags = 1U;
        hdr.compressedBytes = static_cast<std::uint64_t>(cSize);
        payloadPtr = compressed.data();
        payloadSize = cSize;
    } else {
        hdr.flags = 0U;
        hdr.compressedBytes = static_cast<std::uint64_t>(raw.size());
    }

    const std::filesystem::path tmpPath =
        path.string() + ".tmp." + std::to_string(static_cast<unsigned long long>(::getpid())) +
        "." + std::to_string(tmpSeq.fetch_add(1U, std::memory_order_relaxed));
    {
        std::ofstream out(tmpPath, std::ios::binary | std::ios::trunc);
        if (!out) return;
        out.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));
        if (payloadSize > 0U) {
            out.write(reinterpret_cast<const char*>(payloadPtr), static_cast<std::streamsize>(payloadSize));
        }
        out.flush();
        if (!out) {
            std::filesystem::remove(tmpPath, ec);
            return;
        }
    }

    std::filesystem::rename(tmpPath, path, ec);
    if (ec) {
        std::filesystem::remove(tmpPath, ec);
    }

    if (policy.autoPruneOnWrite) {
        (void)prunePhysicsCache(policy);
    }
}

void hashRigidBody3D(Hasher128& h, std::string_view name, const RigidBody3DDesc& d) {
    h.str(name);
    h.pod(d.motionType);
    h.pod(d.shape.kind);
    h.pod(d.shape.halfExtents);
    h.pod(d.shape.radius);
    h.pod(d.shape.halfHeight);
    h.vec(d.shape.meshPositions);
    h.vec(d.shape.meshIndices);
    h.pod(d.shape.convexRadius);
    h.pod(d.shape.meshScale);
    h.pod(d.position);
    h.pod(d.rotationQuat);
    h.pod(d.linearVelocity);
    h.pod(d.angularVelocity);
    h.pod(d.massKg);
    h.pod(d.friction);
    h.pod(d.restitution);
    h.pod(d.linearDamping);
    h.pod(d.angularDamping);
    h.pod(d.gravityFactor);
}

void hashSoftBody3D(Hasher128& h, std::string_view name, const SoftBody3DDesc& d) {
    h.str(name);
    h.vec(d.meshPositions);
    h.vec(d.meshIndices);
    h.vec(d.vertexInvMasses);
    h.pod(d.position);
    h.pod(d.rotationQuat);
    h.pod(d.compliance);
    h.pod(d.bendCompliance);
    h.pod(d.pressure);
    h.pod(d.friction);
    h.pod(d.restitution);
    h.pod(d.linearDamping);
    h.pod(d.gravityFactor);
    h.pod(d.vertexRadius);
    h.pod(d.numIterations);
    h.pod(d.facesDoubleSided);
    h.pod(d.aerodynamics.surfaceDensityKgPerM2);
    h.pod(d.aerodynamics.airDensityKgPerM3);
    h.pod(d.aerodynamics.normalDrag);
    h.pod(d.aerodynamics.tangentialDrag);
}

void hashRigidBody2D(Hasher128& h, std::string_view name, const RigidBody2DDesc& d) {
    h.str(name);
    h.pod(d.motionType);
    h.pod(d.shape.kind);
    h.pod(d.shape.halfWidth);
    h.pod(d.shape.halfHeight);
    h.pod(d.shape.radius);
    h.pod(d.shape.pointA);
    h.pod(d.shape.pointB);
    h.pod(d.position);
    h.pod(d.angleRad);
    h.pod(d.linearVelocity);
    h.pod(d.angularVelocity);
    h.pod(d.density);
    h.pod(d.friction);
    h.pod(d.restitution);
    h.pod(d.linearDamping);
    h.pod(d.angularDamping);
    h.pod(d.gravityScale);
}

} // namespace

// ============================================================================
// Cross-Process Cache Management APIs
// ============================================================================

std::string defaultPhysicsCacheDir() {
    return resolveCacheRoot({}).string();
}

PhysicsCacheStats inspectPhysicsCache(std::string_view cacheDirectory) {
    PhysicsCacheStats stats{};
    const auto root = resolveCacheRoot(cacheDirectory);
    stats.cacheDirectory = root.string();

    std::error_code ec;
    if (!std::filesystem::exists(root, ec)) {
        return stats;
    }

    auto scanBucket = [&](std::string_view sub, std::uint64_t& bucketCount) {
        const auto dir = root / std::string(sub);
        if (!std::filesystem::exists(dir, ec)) return;
        for (const auto& entry : std::filesystem::directory_iterator(dir, ec)) {
            if (!entry.is_regular_file(ec)) continue;
            if (entry.path().extension() != ".scpc") continue;
            const std::uint64_t sz = entry.file_size(ec);
            if (!ec) {
                ++stats.entryCount;
                ++bucketCount;
                stats.totalBytes += sz;
            }
        }
    };

    scanBucket("rigid3d", stats.rigid3dEntries);
    scanBucket("rigid2d", stats.rigid2dEntries);
    scanBucket("fluid3d", stats.fluid3dEntries);
    scanBucket("chrono3d", stats.chrono3dEntries);
    scanBucket("lbm2d", stats.lbm2dEntries);
    scanBucket("foam2d", stats.foam2dEntries);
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

    for (std::string_view sub : {std::string_view("rigid3d"), std::string_view("rigid2d"), std::string_view("fluid3d"),
                                 std::string_view("chrono3d"), std::string_view("lbm2d"), std::string_view("foam2d"),
                                 std::string_view("fea3d"), std::string_view("liquid3d"), std::string_view("character3d"),
                                 std::string_view("vehicle3d")}) {
        const auto dir = root / std::string(sub);
        if (!std::filesystem::exists(dir, ec)) continue;
        for (const auto& entry : std::filesystem::directory_iterator(dir, ec)) {
            if (!entry.is_regular_file(ec)) continue;
            const auto ext = entry.path().extension();
            if (ext != ".scpc") continue;
            const auto mtime = entry.last_write_time(ec);
            const std::uint64_t sz = entry.file_size(ec);
            if (ec) continue;

            if (policy.maxAgeDays > 0U && (now - mtime) > maxAge) {
                std::filesystem::remove(entry.path(), ec);
                if (!ec) ++removedCount;
                continue;
            }
            totalBytes += sz;
            entries.push_back(EntryInfo{.path = entry.path(), .size = sz, .mtime = mtime});
        }
    }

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
    for (std::string_view sub : {std::string_view("rigid3d"), std::string_view("rigid2d"), std::string_view("fluid3d"),
                                 std::string_view("chrono3d"), std::string_view("lbm2d"), std::string_view("foam2d"),
                                 std::string_view("fea3d"), std::string_view("liquid3d"), std::string_view("character3d"),
                                 std::string_view("vehicle3d")}) {
        std::filesystem::remove_all(root / std::string(sub), ec);
    }
}

SoftBody3DDesc applyClothPreset(SoftBody3DDesc desc, ClothMaterialPreset preset) {
    desc.facesDoubleSided = true;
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
    std::uint32_t workerThreads{0U};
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
        Hasher128 h;
        h.pod(kScpcVersion);
        h.pod(kBackendRigid3D);
        h.pod(contact.backend);
        h.pod(contact.activationDistanceMeters);
        h.pod(contact.minimumGapMeters);
        h.pod(contact.barrierStiffness);
        h.pod(contact.maxIterations);
        h.pod(gravityMps2);
        h.pod(fixedTimeStepSeconds);
        h.pod(collisionSteps);
        h.pod(iterations);
        h.pod(effDt);
        const std::uint64_t bCount = static_cast<std::uint64_t>(bodies.size());
        h.pod(bCount);
        for (const auto& b : bodies) hashRigidBody3D(h, b.name, b.desc);
        const std::uint64_t sCount = static_cast<std::uint64_t>(softBodies.size());
        h.pod(sCount);
        for (const auto& s : softBodies) hashSoftBody3D(h, s.name, s.desc);
        const std::uint64_t jCount = static_cast<std::uint64_t>(joints.size());
        h.pod(jCount);
        for (const auto& j : joints) {
            h.str(j.bodyAName);
            h.str(j.bodyBName);
            h.pod(j.desc.kind);
            h.pod(j.desc.anchorAMeters);
            h.pod(j.desc.anchorBMeters);
            h.pod(j.desc.axis);
            h.pod(j.desc.axisB);
            h.pod(j.desc.fixedPointAMeters);
            h.pod(j.desc.fixedPointBMeters);
            h.pod(j.desc.ratio);
            h.pod(j.desc.swingHalfConeRad);
            h.pod(j.desc.enableLimits);
            h.pod(j.desc.limitMin);
            h.pod(j.desc.limitMax);
            h.pod(j.desc.springFrequencyHz);
            h.pod(j.desc.springDampingRatio);
            h.pod(j.desc.enableMotor);
            h.pod(j.desc.motorTargetVelocity);
            h.pod(j.desc.motorMaxForceOrTorque);
        }
        const std::uint64_t fCount = static_cast<std::uint64_t>(forceFields.size());
        h.pod(fCount);
        for (const auto& f : forceFields) {
            h.pod(f.kind);
            h.pod(f.originMeters);
            h.pod(f.direction);
            h.pod(f.strength);
            h.pod(f.radiusMeters);
            h.pod(f.falloffPower);
            h.pod(f.turbulenceFrequency);
            h.pod(f.gustFrequencyHz);
            h.pod(f.gustAmplitude);
            h.pod(f.affectRigidBodies);
            h.pod(f.affectSoftBodies);
        }
        const std::uint64_t eCount = static_cast<std::uint64_t>(events.size());
        h.pod(eCount);
        for (const auto& e : events) {
            h.pod(e.stepIndex);
            h.str(e.bodyName);
            h.pod(e.kind);
            h.pod(e.vectorA);
            h.pod(e.vectorB);
        }
        return h.finish();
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
    self.ensureUnique().workerThreads = workerThreads;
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
    cfg.workerThreads = d.workerThreads;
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
            nameToBodyId[b.name] = id;
        }
    }

    for (const auto& j : d.joints) {
        const auto itA = nameToBodyId.find(j.bodyAName);
        const auto itB = nameToBodyId.find(j.bodyBName);
        if (itA != nameToBodyId.end() && itB != nameToBodyId.end()) {
            (void)world.addJoint(itA->second, itB->second, j.desc);
        }
    }

    result.softBodyNames.reserve(d.softBodies.size());
    for (const auto& sb : d.softBodies) {
        (void)world.addSoftBody(sb.desc);
        result.softBodyNames.push_back(sb.name);
    }

    for (const auto& j : d.joints) {
        const std::uint32_t idA = j.bodyAName.empty() ? 0U : (nameToBodyId.contains(j.bodyAName) ? nameToBodyId[j.bodyAName] : 0U);
        const std::uint32_t idB = j.bodyBName.empty() ? 0U : (nameToBodyId.contains(j.bodyBName) ? nameToBodyId[j.bodyBName] : 0U);
        if (idA != 0U || idB != 0U) {
            (void)world.addJoint(idA, idB, j.desc);
        }
    }
    for (const auto& ff : d.forceFields) {
        (void)world.addForceField(ff);
    }

    result.frames.reserve(iterations);
    for (std::uint32_t step = 0; step < iterations; ++step) {
        for (const auto& ev : d.events) {
            if (ev.stepIndex != step) continue;
            const auto it = nameToBodyId.find(ev.bodyName);
            if (it == nameToBodyId.end()) continue;
            const std::uint32_t bid = it->second;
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
        Hasher128 h;
        h.pod(kScpcVersion);
        h.pod(kBackendRigid2D);
        h.pod(gravityMps2);
        h.pod(fixedTimeStepSeconds);
        h.pod(subStepCount);
        h.pod(iterations);
        h.pod(effDt);
        const std::uint64_t bCount = static_cast<std::uint64_t>(bodies.size());
        h.pod(bCount);
        for (const auto& b : bodies) hashRigidBody2D(h, b.name, b.desc);
        const std::uint64_t jCount = static_cast<std::uint64_t>(joints.size());
        h.pod(jCount);
        for (const auto& j : joints) {
            h.str(j.bodyAName);
            h.str(j.bodyBName);
            h.pod(j.desc.kind);
            h.pod(j.desc.anchorAMeters);
            h.pod(j.desc.anchorBMeters);
            h.pod(j.desc.axis);
            h.pod(j.desc.enableLimits);
            h.pod(j.desc.limitMin);
            h.pod(j.desc.limitMax);
            h.pod(j.desc.springFrequencyHz);
            h.pod(j.desc.springDampingRatio);
            h.pod(j.desc.enableMotor);
            h.pod(j.desc.motorSpeed);
            h.pod(j.desc.motorMaxForceOrTorque);
        }
        const std::uint64_t eCount = static_cast<std::uint64_t>(events.size());
        h.pod(eCount);
        for (const auto& e : events) {
            h.pod(e.stepIndex);
            h.str(e.bodyName);
            h.pod(e.kind);
            h.pod(e.vectorA);
            h.pod(e.scalarB);
        }
        return h.finish();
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
            nameToBodyId[b.name] = id;
        }
    }

    for (const auto& j : d.joints) {
        const auto itA = nameToBodyId.find(j.bodyAName);
        const auto itB = nameToBodyId.find(j.bodyBName);
        if (itA != nameToBodyId.end() && itB != nameToBodyId.end()) {
            (void)world.addJoint(itA->second, itB->second, j.desc);
        }
    }

    result.frames.reserve(iterations);
    for (std::uint32_t step = 0; step < iterations; ++step) {
        for (const auto& ev : d.events) {
            if (ev.stepIndex != step) continue;
            const auto it = nameToBodyId.find(ev.bodyName);
            if (it == nameToBodyId.end()) continue;
            const std::uint32_t bid = it->second;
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
        Hasher128 h;
        h.pod(kScpcVersion);
        h.pod(kBackendFluid3D);
        h.pod(config.cellSizeMeters);
        h.pod(config.maxBlocks);
        h.pod(config.preferGpu);
        h.pod(config.gravityMps2);
        h.pod(config.buoyancyPerTemp);
        h.pod(config.buoyancyPerSmoke);
        h.pod(config.coolingRate);
        h.pod(config.vorticityStrength);
        h.pod(config.ignitionTemp);
        h.pod(config.burnPerTemp);
        h.pod(config.fuelPerBurn);
        h.pod(config.tempPerBurn);
        h.pod(config.smokePerBurn);
        h.pod(config.divergencePerBurn);
        h.pod(config.combustionEnabled);
        h.pod(config.readbackVelocity);
        h.pod(iterations);
        h.pod(dtSeconds);
        h.pod(maxDim);
        h.pod(sampleEveryNSteps);

        const std::uint64_t sc = static_cast<std::uint64_t>(sphereEmitters.size());
        h.pod(sc);
        for (const auto& e : sphereEmitters) {
            h.str(e.name);
            h.pod(e.desc.position);
            h.pod(e.desc.radius);
            h.pod(e.desc.velocity);
            h.pod(e.desc.temperature);
            h.pod(e.desc.fuel);
            h.pod(e.desc.smoke);
            h.pod(e.desc.coupleRateVelocity);
            h.pod(e.desc.coupleRateTemperature);
            h.pod(e.desc.coupleRateFuel);
            h.pod(e.desc.coupleRateSmoke);
            h.pod(e.desc.enabled);
        }
        const std::uint64_t bc = static_cast<std::uint64_t>(boxEmitters.size());
        h.pod(bc);
        for (const auto& e : boxEmitters) {
            h.str(e.name);
            h.pod(e.desc.position);
            h.pod(e.desc.halfSize);
            h.pod(e.desc.velocity);
            h.pod(e.desc.temperature);
            h.pod(e.desc.fuel);
            h.pod(e.desc.smoke);
            h.pod(e.desc.coupleRateVelocity);
            h.pod(e.desc.coupleRateTemperature);
            h.pod(e.desc.coupleRateFuel);
            h.pod(e.desc.coupleRateSmoke);
            h.pod(e.desc.enabled);
        }
        const std::uint64_t ec = static_cast<std::uint64_t>(sphereEvents.size());
        h.pod(ec);
        for (const auto& ev : sphereEvents) {
            h.pod(ev.stepIndex);
            h.str(ev.name);
            h.pod(ev.desc.position);
            h.pod(ev.desc.radius);
            h.pod(ev.desc.velocity);
            h.pod(ev.desc.temperature);
            h.pod(ev.desc.fuel);
            h.pod(ev.desc.smoke);
            h.pod(ev.desc.enabled);
        }
        return h.finish();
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
    const double len = std::sqrt(direction[0] * direction[0] + direction[1] * direction[1] + direction[2] * direction[2]);
    const double inv = (len > 1e-9) ? (1.0 / len) : 1.0;
    return FluidScene3D{}
        .withCellSize(0.05)
        .withCombustion(false)
        .withBuoyancy(0.25, 0.10)
        .withVorticity(vorticityStrength)
        .addSphereEmitter("jet", {
            .position = originMeters,
            .radius = radiusMeters,
            .velocity = {direction[0] * inv * speedMps, direction[1] * inv * speedMps, direction[2] * inv * speedMps},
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
    const std::uint32_t stride = std::max(1U, sampleEveryNSteps);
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
        if (!e.name.empty()) sphereNameToId[e.name] = eid;
    }
    for (const auto& e : d.boxEmitters) {
        (void)world.addBoxEmitter(e.desc);
    }

    FluidTrajectory3D result{};
    result.cacheFilePath = cachePath.string();
    for (std::uint32_t step = 0; step < iterations; ++step) {
        for (const auto& ev : d.sphereEvents) {
            if (ev.stepIndex == step) {
                const auto it = sphereNameToId.find(ev.name);
                if (it != sphereNameToId.end()) {
                    world.updateSphereEmitter(it->second, ev.desc);
                }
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
