module;

#define XXH_INLINE_ALL
#include <xxhash.h>
#include <zstd.h>

#include "physics_character.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unistd.h>
#include <vector>

module stucanvas.storm;

namespace stucanvas::storm {

namespace {

constexpr std::uint32_t kCharMagic = 0x53435043U; // "SCPC"
constexpr std::uint32_t kCharVersion = 1U;
constexpr std::uint32_t kBackendCharacter3D = 9U;
constexpr double kPi = 3.14159265358979323846;

struct CharCacheHeader {
    std::uint32_t magic{kCharMagic};
    std::uint32_t version{kCharVersion};
    std::uint32_t backendId{0};
    std::uint32_t flags{0};
    std::uint64_t hashLo{0};
    std::uint64_t hashHi{0};
    std::uint64_t rawBytes{0};
    std::uint64_t compressedBytes{0};
};

struct CharHash128 {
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

class CharHasher {
public:
    CharHasher() : state_(XXH3_createState()) {
        if (state_ == nullptr) throw std::runtime_error("stucanvas.storm: XXH3_createState failed");
        XXH3_128bits_reset(state_);
    }
    ~CharHasher() { if (state_ != nullptr) XXH3_freeState(state_); }
    CharHasher(const CharHasher&) = delete;
    CharHasher& operator=(const CharHasher&) = delete;

    void bytes(const void* data, std::size_t size) noexcept {
        if (data != nullptr && size > 0U) XXH3_128bits_update(state_, data, size);
    }
    template <typename T>
    void pod(const T& v) noexcept { bytes(&v, sizeof(T)); }
    void str(std::string_view s) noexcept {
        const std::uint64_t len = static_cast<std::uint64_t>(s.size());
        pod(len);
        bytes(s.data(), s.size());
    }
    template <typename T>
    void vec(const std::vector<T>& v) noexcept {
        const std::uint64_t len = static_cast<std::uint64_t>(v.size());
        pod(len);
        if (!v.empty()) bytes(v.data(), v.size() * sizeof(T));
    }
    [[nodiscard]] CharHash128 finish() const noexcept {
        const XXH128_hash_t d = XXH3_128bits_digest(state_);
        return {.lo = d.low64, .hi = d.high64};
    }
private:
    XXH3_state_t* state_{nullptr};
};

class CharWriter {
public:
    template <typename T>
    void pod(const T& v) {
        const auto* p = reinterpret_cast<const std::uint8_t*>(&v);
        buf_.insert(buf_.end(), p, p + sizeof(T));
    }
    void str(std::string_view s) {
        const std::uint64_t n = static_cast<std::uint64_t>(s.size());
        pod(n);
        if (!s.empty()) {
            const auto* p = reinterpret_cast<const std::uint8_t*>(s.data());
            buf_.insert(buf_.end(), p, p + s.size());
        }
    }
    template <typename T>
    void vec(const std::vector<T>& v) {
        const std::uint64_t n = static_cast<std::uint64_t>(v.size());
        pod(n);
        if (!v.empty()) {
            const auto* p = reinterpret_cast<const std::uint8_t*>(v.data());
            buf_.insert(buf_.end(), p, p + v.size() * sizeof(T));
        }
    }
    [[nodiscard]] const std::vector<std::uint8_t>& data() const noexcept { return buf_; }
private:
    std::vector<std::uint8_t> buf_{};
};

class CharReader {
public:
    explicit CharReader(std::span<const std::uint8_t> raw) : raw_(raw) {}
    template <typename T>
    bool pod(T& out) noexcept {
        if (pos_ + sizeof(T) > raw_.size()) return false;
        std::memcpy(&out, raw_.data() + pos_, sizeof(T));
        pos_ += sizeof(T);
        return true;
    }
    bool str(std::string& out) {
        std::uint64_t n = 0;
        if (!pod(n) || n > 1000000ULL || pos_ + static_cast<std::size_t>(n) > raw_.size()) return false;
        out.assign(reinterpret_cast<const char*>(raw_.data() + pos_), static_cast<std::size_t>(n));
        pos_ += static_cast<std::size_t>(n);
        return true;
    }
    template <typename T>
    bool vec(std::vector<T>& out) {
        std::uint64_t n = 0;
        if (!pod(n) || n > 100000000ULL) return false;
        const std::size_t bytes = static_cast<std::size_t>(n) * sizeof(T);
        if (pos_ + bytes > raw_.size()) return false;
        out.resize(static_cast<std::size_t>(n));
        if (bytes > 0U) {
            std::memcpy(out.data(), raw_.data() + pos_, bytes);
            pos_ += bytes;
        }
        return true;
    }
private:
    std::span<const std::uint8_t> raw_;
    std::size_t pos_{0};
};

std::filesystem::path resolveCharCacheRoot(std::string_view overrideDir) {
    if (!overrideDir.empty()) return std::filesystem::path(overrideDir);
    return std::filesystem::path(defaultPhysicsCacheDir());
}

bool readCharBlob(const std::filesystem::path& path,
                  const CharHash128& expectedHash,
                  std::vector<std::uint8_t>& outRaw) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    CharCacheHeader hdr{};
    in.read(reinterpret_cast<char*>(&hdr), sizeof(hdr));
    if (!in || hdr.magic != kCharMagic || hdr.version != kCharVersion ||
        hdr.backendId != kBackendCharacter3D ||
        hdr.hashLo != expectedHash.lo || hdr.hashHi != expectedHash.hi ||
        hdr.rawBytes > 512ULL * 1024ULL * 1024ULL) {
        return false;
    }
    std::vector<std::uint8_t> payload(static_cast<std::size_t>(hdr.compressedBytes));
    if (!payload.empty()) {
        in.read(reinterpret_cast<char*>(payload.data()), static_cast<std::streamsize>(payload.size()));
        if (!in) return false;
    }
    if ((hdr.flags & 1U) != 0U) {
        outRaw.resize(static_cast<std::size_t>(hdr.rawBytes));
        const std::size_t dec = ZSTD_decompress(outRaw.data(), outRaw.size(), payload.data(), payload.size());
        if (ZSTD_isError(dec) != 0U || dec != outRaw.size()) return false;
    } else {
        outRaw = std::move(payload);
    }
    return true;
}

void writeCharBlob(const std::filesystem::path& path,
                   const CharHash128& hash,
                   const std::vector<std::uint8_t>& raw,
                   const PhysicsCachePolicy& policy) {
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);
    if (ec) return;

    std::vector<std::uint8_t> compressed;
    bool useZstd = false;
    if (!raw.empty()) {
        const std::size_t bound = ZSTD_compressBound(raw.size());
        compressed.resize(bound);
        const std::size_t csz = ZSTD_compress(compressed.data(), compressed.size(),
                                              raw.data(), raw.size(),
                                              std::clamp(policy.zstdCompressionLevel, 1, 9));
        if (ZSTD_isError(csz) == 0U && csz < raw.size()) {
            compressed.resize(csz);
            useZstd = true;
        }
    }

    CharCacheHeader hdr{};
    hdr.backendId = kBackendCharacter3D;
    hdr.flags = useZstd ? 1U : 0U;
    hdr.hashLo = hash.lo;
    hdr.hashHi = hash.hi;
    hdr.rawBytes = static_cast<std::uint64_t>(raw.size());
    hdr.compressedBytes = static_cast<std::uint64_t>(useZstd ? compressed.size() : raw.size());

    static std::atomic<std::uint64_t> tmpSeq{0};
    const std::string tmpName = path.filename().string() + ".tmp." +
        std::to_string(static_cast<long long>(::getpid())) + "." +
        std::to_string(tmpSeq.fetch_add(1U, std::memory_order_relaxed));
    const auto tmp = path.parent_path() / tmpName;

    const auto* ptr = useZstd ? compressed.data() : raw.data();
    const std::size_t sz = useZstd ? compressed.size() : raw.size();
    {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        if (!out) return;
        out.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));
        if (sz > 0U) out.write(reinterpret_cast<const char*>(ptr), static_cast<std::streamsize>(sz));
        out.flush();
        if (!out) {
            std::filesystem::remove(tmp, ec);
            return;
        }
    }
    std::filesystem::rename(tmp, path, ec);
    if (ec) std::filesystem::remove(tmp, ec);
    if (policy.autoPruneOnWrite) {
        (void)prunePhysicsCache(policy);
    }
}

void serializeCharacterTrajectory(const CharacterTrajectory3D& t, CharWriter& w) {
    const std::uint64_t bn = static_cast<std::uint64_t>(t.boneNames.size());
    w.pod(bn);
    for (const auto& name : t.boneNames) w.str(name);
    w.vec(t.boneParents);
    const std::uint64_t fn = static_cast<std::uint64_t>(t.frames.size());
    w.pod(fn);
    for (const auto& f : t.frames) {
        w.pod(f.stepIndex);
        w.pod(f.timeSeconds);
        w.vec(f.bonePositionsXyz);
        w.vec(f.boneRotationsQuat);
        w.vec(f.skinnedPositionsXyz);
        w.vec(f.skinnedTriIndices);
        w.vec(f.hairPositionsXyz);
        w.vec(f.hairEdgeIndices);
        const std::uint8_t cf = f.ipcCollisionFree ? 1U : 0U;
        w.pod(cf);
        w.pod(f.minHairBodyDistanceMeters);
    }
}

bool deserializeCharacterTrajectory(std::span<const std::uint8_t> raw, CharacterTrajectory3D& out) {
    CharReader r(raw);
    std::uint64_t bn = 0;
    if (!r.pod(bn) || bn > 4096ULL) return false;
    out.boneNames.resize(static_cast<std::size_t>(bn));
    for (auto& name : out.boneNames) {
        if (!r.str(name)) return false;
    }
    if (!r.vec(out.boneParents)) return false;
    std::uint64_t fn = 0;
    if (!r.pod(fn) || fn > 100000ULL) return false;
    out.frames.resize(static_cast<std::size_t>(fn));
    for (auto& f : out.frames) {
        std::uint8_t cf = 1U;
        if (!r.pod(f.stepIndex) || !r.pod(f.timeSeconds) ||
            !r.vec(f.bonePositionsXyz) || !r.vec(f.boneRotationsQuat) ||
            !r.vec(f.skinnedPositionsXyz) || !r.vec(f.skinnedTriIndices) ||
            !r.vec(f.hairPositionsXyz) || !r.vec(f.hairEdgeIndices) ||
            !r.pod(cf) || !r.pod(f.minHairBodyDistanceMeters)) {
            return false;
        }
        f.ipcCollisionFree = (cf != 0U);
    }
    return true;
}

// Helper to append a watertight UV sphere shell (e.g., head/skull collider) bound to a bone
void appendSkinnedSphere(std::vector<double>& pos,
                         std::vector<std::uint32_t>& tris,
                         std::vector<SkinVertexWeight>& weights,
                         std::array<double, 3> center,
                         double radius,
                         std::uint32_t boneIndex,
                         float maxSoftDist,
                         std::uint32_t rings = 8U,
                         std::uint32_t segs = 12U) {
    const std::uint32_t base = static_cast<std::uint32_t>(pos.size() / 3U);
    // Top pole
    pos.insert(pos.end(), {center[0], center[1] + radius, center[2]});
    weights.push_back({.boneIndices = {boneIndex, 0U, 0U, 0U}, .weights = {1.0f, 0.0f, 0.0f, 0.0f}, .maxDistanceMeters = maxSoftDist});
    for (std::uint32_t r = 1U; r < rings; ++r) {
        const double phi = kPi * static_cast<double>(r) / static_cast<double>(rings);
        const double sinP = std::sin(phi);
        const double cosP = std::cos(phi);
        for (std::uint32_t s = 0U; s < segs; ++s) {
            const double theta = 2.0 * kPi * static_cast<double>(s) / static_cast<double>(segs);
            pos.push_back(center[0] + radius * sinP * std::cos(theta));
            pos.push_back(center[1] + radius * cosP);
            pos.push_back(center[2] + radius * sinP * std::sin(theta));
            weights.push_back({.boneIndices = {boneIndex, 0U, 0U, 0U}, .weights = {1.0f, 0.0f, 0.0f, 0.0f}, .maxDistanceMeters = maxSoftDist});
        }
    }
    // Bottom pole
    const std::uint32_t bot = static_cast<std::uint32_t>(pos.size() / 3U);
    pos.insert(pos.end(), {center[0], center[1] - radius, center[2]});
    weights.push_back({.boneIndices = {boneIndex, 0U, 0U, 0U}, .weights = {1.0f, 0.0f, 0.0f, 0.0f}, .maxDistanceMeters = maxSoftDist});

    // Top cap
    for (std::uint32_t s = 0U; s < segs; ++s) {
        const std::uint32_t sNext = (s + 1U) % segs;
        tris.insert(tris.end(), {base, base + 1U + sNext, base + 1U + s});
    }
    // Middle quads
    for (std::uint32_t r = 0U; r + 2U < rings; ++r) {
        const std::uint32_t row0 = base + 1U + r * segs;
        const std::uint32_t row1 = row0 + segs;
        for (std::uint32_t s = 0U; s < segs; ++s) {
            const std::uint32_t sNext = (s + 1U) % segs;
            tris.insert(tris.end(), {row0 + s, row0 + sNext, row1 + sNext});
            tris.insert(tris.end(), {row0 + s, row1 + sNext, row1 + s});
        }
    }
    // Bottom cap
    const std::uint32_t lastRow = base + 1U + (rings - 2U) * segs;
    for (std::uint32_t s = 0U; s < segs; ++s) {
        const std::uint32_t sNext = (s + 1U) % segs;
        tris.insert(tris.end(), {lastRow + s, lastRow + sNext, bot});
    }
}

} // namespace

const CharacterFrame3D& CharacterTrajectory3D::frame(std::size_t index) const {
    if (index >= frames.size()) throw std::out_of_range("CharacterTrajectory3D::frame: out of range");
    return frames[index];
}

const CharacterFrame3D& CharacterTrajectory3D::finalFrame() const {
    if (frames.empty()) throw std::out_of_range("CharacterTrajectory3D::finalFrame: empty trajectory");
    return frames.back();
}

struct CharacterScene3D::Data {
    detail::ScCharacterSimConfig cfg{};
    PhysicsCachePolicy cachePolicy{};

    [[nodiscard]] CharHash128 computeHash(std::uint32_t iterations, std::uint32_t stride) const {
        CharHasher h;
        h.pod(kCharVersion);
        h.pod(kBackendCharacter3D);
        h.pod(cfg.gravityMps2);
        h.pod(cfg.windVelocityMps);
        h.pod(cfg.timeStepSeconds);
        h.pod(cfg.floorYMeters);
        h.pod(cfg.enableFloor);
        h.pod(cfg.activeRagdollMotors);
        h.pod(cfg.motorFrequencyHz);
        h.pod(cfg.motorDamping);
        h.pod(cfg.pinRootBone);
        h.pod(cfg.skinCompliance);
        h.pod(cfg.skinBendCompliance);
        h.pod(cfg.skinBackStopDistance);
        h.pod(cfg.hairStretchCompliance);
        h.pod(cfg.hairBendTwistCompliance);
        h.pod(cfg.hairLinearDamping);
        h.pod(cfg.hairEnableLRA);
        h.pod(cfg.enableIpcContact);
        h.pod(cfg.ipcActivationDistance);
        h.pod(cfg.ipcMinimumGap);
        h.pod(cfg.ipcStiffness);
        h.pod(cfg.ipcFrictionCoeff);
        h.pod(cfg.ipcMaxNewtonIterations);
        h.pod(iterations);
        h.pod(stride);
        const std::uint64_t bc = static_cast<std::uint64_t>(cfg.bones.size());
        h.pod(bc);
        for (const auto& b : cfg.bones) {
            h.str(b.name);
            h.pod(b.parentIndex);
            h.pod(b.positionMeters);
            h.pod(b.rotationQuat);
            h.pod(b.halfHeightMeters);
            h.pod(b.radiusMeters);
            h.pod(b.massKg);
            h.pod(b.twistMinDeg);
            h.pod(b.twistMaxDeg);
            h.pod(b.swingHalfConeDeg);
        }
        h.vec(cfg.skinBindPositionsXyz);
        h.vec(cfg.skinTriIndices);
        h.vec(cfg.skinWeights);
        const std::uint64_t hc = static_cast<std::uint64_t>(cfg.hairStrands.size());
        h.pod(hc);
        for (const auto& s : cfg.hairStrands) {
            h.pod(s.rootBoneIndex);
            h.vec(s.positionsXyz);
        }
        h.vec(cfg.poseTargets);
        return h.finish();
    }
};

CharacterScene3D::CharacterScene3D() : data_(std::make_shared<Data>()) {}

CharacterScene3D::Data& CharacterScene3D::ensureUnique() {
    if (!data_) data_ = std::make_shared<Data>();
    else if (data_.use_count() > 1L) data_ = std::make_shared<Data>(*data_);
    return *const_cast<Data*>(data_.get());
}

CharacterScene3D CharacterScene3D::humanoidWithHair(std::uint32_t hairStrandCount,
                                                    std::uint32_t pointsPerStrand) {
    // 10-bone articulated humanoid ragdoll (Pelvis=0, Spine=1, Chest=2, Neck=3, Head=4,
    // UpperArmL=5, ForearmL=6, UpperArmR=7, ForearmR=8, ThighL=9, ThighR=10)
    CharacterScene3D scene = CharacterScene3D{}
        .withGravity({0.0, -9.81, 0.0})
        .withTimeStep(1.0 / 60.0)
        .withFloor(true, 0.0)
        .withPinRootBone(true)
        .withActiveRagdollMotors(true, 8.0, 0.85)
        .withIpcContact(true, 0.012, 0.0, 0.25)
        .addBone({.name = "Pelvis", .parentIndex = -1, .positionMeters = {0.0, 0.96, 0.0}, .halfHeightMeters = 0.08, .radiusMeters = 0.11, .massKg = 12.0})
        .addBone({.name = "Spine", .parentIndex = 0, .positionMeters = {0.0, 1.15, 0.0}, .halfHeightMeters = 0.10, .radiusMeters = 0.10, .massKg = 10.0, .twistMinDeg = -25.0, .twistMaxDeg = 25.0, .swingHalfConeDeg = 25.0})
        .addBone({.name = "Chest", .parentIndex = 1, .positionMeters = {0.0, 1.36, 0.0}, .halfHeightMeters = 0.11, .radiusMeters = 0.12, .massKg = 12.0, .twistMinDeg = -25.0, .twistMaxDeg = 25.0, .swingHalfConeDeg = 25.0})
        .addBone({.name = "Neck", .parentIndex = 2, .positionMeters = {0.0, 1.54, 0.0}, .halfHeightMeters = 0.05, .radiusMeters = 0.055, .massKg = 2.0, .twistMinDeg = -40.0, .twistMaxDeg = 40.0, .swingHalfConeDeg = 30.0})
        .addBone({.name = "Head", .parentIndex = 3, .positionMeters = {0.0, 1.69, 0.0}, .halfHeightMeters = 0.06, .radiusMeters = 0.105, .massKg = 4.5, .twistMinDeg = -45.0, .twistMaxDeg = 45.0, .swingHalfConeDeg = 35.0})
        .addBone({.name = "UpperArmL", .parentIndex = 2, .positionMeters = {-0.24, 1.38, 0.0}, .halfHeightMeters = 0.11, .radiusMeters = 0.045, .massKg = 2.5, .swingHalfConeDeg = 75.0})
        .addBone({.name = "ForearmL", .parentIndex = 5, .positionMeters = {-0.46, 1.24, 0.0}, .halfHeightMeters = 0.11, .radiusMeters = 0.038, .massKg = 1.8, .swingHalfConeDeg = 60.0})
        .addBone({.name = "UpperArmR", .parentIndex = 2, .positionMeters = {0.24, 1.38, 0.0}, .halfHeightMeters = 0.11, .radiusMeters = 0.045, .massKg = 2.5, .swingHalfConeDeg = 75.0})
        .addBone({.name = "ForearmR", .parentIndex = 7, .positionMeters = {0.46, 1.24, 0.0}, .halfHeightMeters = 0.11, .radiusMeters = 0.038, .massKg = 1.8, .swingHalfConeDeg = 60.0})
        .addBone({.name = "ThighL", .parentIndex = 0, .positionMeters = {-0.10, 0.68, 0.0}, .halfHeightMeters = 0.18, .radiusMeters = 0.065, .massKg = 7.0, .swingHalfConeDeg = 55.0})
        .addBone({.name = "ThighR", .parentIndex = 0, .positionMeters = {0.10, 0.68, 0.0}, .halfHeightMeters = 0.18, .radiusMeters = 0.065, .massKg = 7.0, .swingHalfConeDeg = 55.0});

    // Skinned Head & Chest shells bound via Jolt native SkinWeight + InvBind + Skinned
    std::vector<double> skinPos;
    std::vector<std::uint32_t> skinTris;
    std::vector<SkinVertexWeight> skinWeights;
    const std::array<double, 3> headCenter{0.0, 1.69, 0.0};
    constexpr double headRadius = 0.108;
    appendSkinnedSphere(skinPos, skinTris, skinWeights, headCenter, headRadius, 4U, 0.0f, 8U, 12U);
    appendSkinnedSphere(skinPos, skinTris, skinWeights, {0.0, 1.36, 0.0}, 0.145, 2U, 0.008f, 6U, 10U);

    scene = std::move(scene).withSkinnedMesh({
        .bindPositionsXyz = std::move(skinPos),
        .triangleIndices = std::move(skinTris),
        .vertexWeights = std::move(skinWeights),
        .compliance = 2e-4,
        .bendCompliance = 2e-3,
        .backStopDistanceMeters = 0.015,
    });

    // Crown of Cosserat-rod hair strands pinned to Head bone (index 4), starting cleanly outside headRadius + clearance
    const std::uint32_t nStrands = std::max(4U, hairStrandCount);
    const std::uint32_t nPts = std::max(3U, pointsPerStrand);
    constexpr double segLen = 0.048;
    constexpr double rootClearance = 0.016;
    std::vector<HairStrandDesc> strands;
    strands.reserve(nStrands);

    for (std::uint32_t s = 0U; s < nStrands; ++s) {
        // Golden-angle spiral distribution on upper hemisphere of scalp
        const double frac = (static_cast<double>(s) + 0.5) / static_cast<double>(nStrands);
        const double polar = 0.20 + 0.62 * frac; // radians from top of skull
        const double azim = static_cast<double>(s) * 2.399963229728653;
        const double nx = std::sin(polar) * std::cos(azim);
        const double ny = std::cos(polar);
        const double nz = std::sin(polar) * std::sin(azim);

        // Outward tangent draping smoothly down & away from skull so initial state is strictly IPC collision-free
        const double horiz = std::hypot(nx, nz);
        const double tx = (horiz > 1e-6) ? (nx / horiz) : 1.0;
        const double tz = (horiz > 1e-6) ? (nz / horiz) : 0.0;

        HairStrandDesc strand{};
        strand.rootBoneIndex = 4U; // Head
        strand.positionsXyz.reserve(static_cast<std::size_t>(nPts) * 3U);
        const double r0 = headRadius + rootClearance;
        double px = headCenter[0] + nx * r0;
        double py = headCenter[1] + ny * r0;
        double pz = headCenter[2] + nz * r0;
        strand.positionsXyz.insert(strand.positionsXyz.end(), {px, py, pz});

        for (std::uint32_t p = 1U; p < nPts; ++p) {
            const double blend = std::min(1.0, static_cast<double>(p) / static_cast<double>(nPts - 1U));
            const double dx = tx * (0.65 - 0.35 * blend);
            const double dy = -0.35 - 0.55 * blend;
            const double dz = tz * (0.65 - 0.35 * blend);
            const double dLen = std::sqrt(dx * dx + dy * dy + dz * dz);
            px += (dx / dLen) * segLen;
            py += (dy / dLen) * segLen;
            pz += (dz / dLen) * segLen;
            strand.positionsXyz.insert(strand.positionsXyz.end(), {px, py, pz});
        }
        strands.push_back(std::move(strand));
    }

    return std::move(scene).withHair({
        .strands = std::move(strands),
        .stretchCompliance = 1e-5,
        .bendTwistCompliance = 4e-3,
        .linearDamping = 0.35,
        .enableLRA = true,
    });
}

CharacterScene3D CharacterScene3D::withGravity(this CharacterScene3D self, std::array<double, 3> gravityMps2) {
    self.ensureUnique().cfg.gravityMps2 = gravityMps2;
    return self;
}

CharacterScene3D CharacterScene3D::withTimeStep(this CharacterScene3D self, double dtSeconds) {
    self.ensureUnique().cfg.timeStepSeconds = dtSeconds;
    return self;
}

CharacterScene3D CharacterScene3D::withWind(this CharacterScene3D self, std::array<double, 3> windVelocityMps) {
    self.ensureUnique().cfg.windVelocityMps = windVelocityMps;
    return self;
}

CharacterScene3D CharacterScene3D::withFloor(this CharacterScene3D self, bool enabled, double yMeters) {
    auto& c = self.ensureUnique().cfg;
    c.enableFloor = enabled;
    c.floorYMeters = yMeters;
    return self;
}

CharacterScene3D CharacterScene3D::withPinRootBone(this CharacterScene3D self, bool pinned) {
    self.ensureUnique().cfg.pinRootBone = pinned;
    return self;
}

CharacterScene3D CharacterScene3D::withActiveRagdollMotors(this CharacterScene3D self,
                                                           bool enabled,
                                                           double frequencyHz,
                                                           double damping) {
    auto& c = self.ensureUnique().cfg;
    c.activeRagdollMotors = enabled;
    c.motorFrequencyHz = frequencyHz;
    c.motorDamping = damping;
    return self;
}

CharacterScene3D CharacterScene3D::withIpcContact(this CharacterScene3D self,
                                                  bool enabled,
                                                  double activationDistanceMeters,
                                                  double minimumGapMeters,
                                                  double frictionCoeff) {
    auto& c = self.ensureUnique().cfg;
    c.enableIpcContact = enabled;
    c.ipcActivationDistance = activationDistanceMeters;
    c.ipcMinimumGap = minimumGapMeters;
    c.ipcFrictionCoeff = frictionCoeff;
    return self;
}

CharacterScene3D CharacterScene3D::addBone(this CharacterScene3D self, BoneDesc desc) {
    self.ensureUnique().cfg.bones.push_back({
        .name = std::move(desc.name),
        .parentIndex = desc.parentIndex,
        .positionMeters = desc.positionMeters,
        .rotationQuat = desc.rotationQuat,
        .halfHeightMeters = desc.halfHeightMeters,
        .radiusMeters = desc.radiusMeters,
        .massKg = desc.massKg,
        .twistMinDeg = desc.twistMinDeg,
        .twistMaxDeg = desc.twistMaxDeg,
        .swingHalfConeDeg = desc.swingHalfConeDeg,
    });
    return self;
}

CharacterScene3D CharacterScene3D::withSkinnedMesh(this CharacterScene3D self, SkinnedMeshDesc desc) {
    auto& c = self.ensureUnique().cfg;
    c.skinBindPositionsXyz = std::move(desc.bindPositionsXyz);
    c.skinTriIndices = std::move(desc.triangleIndices);
    c.skinWeights.clear();
    c.skinWeights.reserve(desc.vertexWeights.size());
    for (const auto& w : desc.vertexWeights) {
        c.skinWeights.push_back({
            .boneIndices = w.boneIndices,
            .weights = w.weights,
            .maxDistanceMeters = w.maxDistanceMeters,
        });
    }
    c.skinCompliance = desc.compliance;
    c.skinBendCompliance = desc.bendCompliance;
    c.skinBackStopDistance = desc.backStopDistanceMeters;
    return self;
}

CharacterScene3D CharacterScene3D::withHair(this CharacterScene3D self, HairSystemDesc desc) {
    auto& c = self.ensureUnique().cfg;
    c.hairStrands.clear();
    c.hairStrands.reserve(desc.strands.size());
    for (auto& s : desc.strands) {
        c.hairStrands.push_back({
            .rootBoneIndex = s.rootBoneIndex,
            .positionsXyz = std::move(s.positionsXyz),
        });
    }
    c.hairStretchCompliance = desc.stretchCompliance;
    c.hairBendTwistCompliance = desc.bendTwistCompliance;
    c.hairLinearDamping = desc.linearDamping;
    c.hairEnableLRA = desc.enableLRA;
    return self;
}

CharacterScene3D CharacterScene3D::withTargetPoseAt(this CharacterScene3D self,
                                                    std::uint32_t stepIndex,
                                                    std::uint32_t boneIndex,
                                                    std::array<double, 4> targetQuat) {
    self.ensureUnique().cfg.poseTargets.push_back({
        .stepIndex = stepIndex,
        .boneIndex = boneIndex,
        .targetQuat = targetQuat,
    });
    return self;
}

CharacterScene3D CharacterScene3D::withCache(this CharacterScene3D self, PhysicsCachePolicy policy) {
    self.ensureUnique().cachePolicy = std::move(policy);
    return self;
}

std::uint32_t CharacterScene3D::boneCount() const noexcept {
    if (!data_) return 0U;
    return static_cast<std::uint32_t>(data_->cfg.bones.size());
}

std::string CharacterScene3D::contentHashHex(std::uint32_t iterations, std::uint32_t sampleEveryNSteps) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    return d.computeHash(iterations, std::max(1U, sampleEveryNSteps)).toHex();
}

CharacterTrajectory3D CharacterScene3D::simulate(std::uint32_t iterations, std::uint32_t sampleEveryNSteps) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    const std::uint32_t stride = std::max(1U, sampleEveryNSteps);
    const CharHash128 hash = d.computeHash(iterations, stride);
    const auto cachePath = resolveCharCacheRoot(d.cachePolicy.cacheDirectory) / "character3d" / (hash.toHex() + ".scpc");

    if (d.cachePolicy.enabled) {
        std::vector<std::uint8_t> raw;
        if (readCharBlob(cachePath, hash, raw)) {
            CharacterTrajectory3D cached{};
            if (deserializeCharacterTrajectory(raw, cached)) {
                cached.fromDiskCache = true;
                cached.cacheFilePath = cachePath.string();
                return cached;
            }
        }
    }

    auto rawFrames = detail::scSimulateCharacter3D(d.cfg, iterations, stride);

    CharacterTrajectory3D result{};
    result.cacheFilePath = cachePath.string();
    result.boneNames.reserve(d.cfg.bones.size());
    result.boneParents.reserve(d.cfg.bones.size());
    for (const auto& b : d.cfg.bones) {
        result.boneNames.push_back(b.name);
        result.boneParents.push_back(b.parentIndex);
    }
    result.frames.reserve(rawFrames.size());
    for (auto& rf : rawFrames) {
        result.frames.push_back({
            .stepIndex = rf.stepIndex,
            .timeSeconds = rf.timeSeconds,
            .bonePositionsXyz = std::move(rf.bonePositionsXyz),
            .boneRotationsQuat = std::move(rf.boneRotationsQuat),
            .skinnedPositionsXyz = std::move(rf.skinnedPositionsXyz),
            .skinnedTriIndices = std::move(rf.skinnedTriIndices),
            .hairPositionsXyz = std::move(rf.hairPositionsXyz),
            .hairEdgeIndices = std::move(rf.hairEdgeIndices),
            .ipcCollisionFree = rf.ipcCollisionFree,
            .minHairBodyDistanceMeters = rf.minHairBodyDistanceMeters,
        });
    }

    if (d.cachePolicy.enabled) {
        CharWriter w;
        serializeCharacterTrajectory(result, w);
        writeCharBlob(cachePath, hash, w.data(), d.cachePolicy);
    }
    return result;
}

} // namespace stucanvas::storm
