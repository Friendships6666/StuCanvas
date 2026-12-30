module;

#include "detail_reflect_hash.h"
#include <zstd.h>

#include "physics_vehicle.h"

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

#include "storm_cache_payload.h"

template <>
struct stucanvas::reflect::SkipHash<stucanvas::storm::PhysicsCachePolicy> : std::true_type {};

namespace stucanvas::storm {

namespace {

constexpr std::uint32_t kVehMagic = 0x53435043U;
constexpr std::uint32_t kVehVersion = 6U; // strict controller limits
constexpr std::uint32_t kBackendVehicle3D = 10U;

using VehHash128 = stucanvas::reflect::Hash128;

struct VehCacheHeader {
    std::uint32_t magic{kVehMagic};
    std::uint32_t version{kVehVersion};
    std::uint32_t backendId{0};
    std::uint32_t flags{0};
    std::uint64_t hashLo{0};
    std::uint64_t hashHi{0};
    std::uint64_t rawBytes{0};
    std::uint64_t compressedBytes{0};
    std::uint64_t payloadHash{0};
};

class VehWriter {
public:
    template <typename T>
    void pod(const T& v) {
        const auto* p = reinterpret_cast<const std::uint8_t*>(&v);
        buf_.insert(buf_.end(), p, p + sizeof(T));
    }
    [[nodiscard]] const std::vector<std::uint8_t>& data() const noexcept { return buf_; }
private:
    std::vector<std::uint8_t> buf_{};
};

class VehReader {
public:
    explicit VehReader(std::span<const std::uint8_t> raw) : raw_(raw) {}
    template <typename T>
    bool pod(T& out) noexcept {
        if (pos_ + sizeof(T) > raw_.size()) return false;
        std::memcpy(&out, raw_.data() + pos_, sizeof(T));
        pos_ += sizeof(T);
        return true;
    }
private:
    std::span<const std::uint8_t> raw_;
    std::size_t pos_{0};
};

std::filesystem::path resolveVehCacheRoot(std::string_view overrideDir) {
    if (!overrideDir.empty()) return std::filesystem::path(overrideDir);
    return std::filesystem::path(defaultPhysicsCacheDir());
}

bool readVehBlob(const std::filesystem::path& path,
                 const VehHash128& expectedHash,
                 std::vector<std::uint8_t>& outRaw) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    VehCacheHeader hdr{};
    in.read(reinterpret_cast<char*>(&hdr), sizeof(hdr));
    if (!in || hdr.magic != kVehMagic || hdr.version != kVehVersion ||
        hdr.backendId != kBackendVehicle3D ||
        hdr.hashLo != expectedHash.lo || hdr.hashHi != expectedHash.hi ||
        hdr.rawBytes > 256ULL * 1024ULL * 1024ULL) {
        return false;
    }
    if (!readStoredPayload(in, hdr, outRaw)) return false;
    std::error_code touchError;
    std::filesystem::last_write_time(path, std::filesystem::file_time_type::clock::now(), touchError);
    return true;
}

void writeVehBlob(const std::filesystem::path& path,
                  const VehHash128& hash,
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

    VehCacheHeader hdr{};
    hdr.backendId = kBackendVehicle3D;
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
        hdr.payloadHash = storedPayloadHash(hdr, ptr);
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

void serializeVehicleTrajectory(const VehicleTrajectory3D& t, VehWriter& w) {
    const std::uint64_t fc = static_cast<std::uint64_t>(t.frames.size());
    w.pod(fc);
    for (const auto& f : t.frames) {
        w.pod(f.stepIndex);
        w.pod(f.timeSeconds);
        w.pod(f.chassisPositionMeters);
        w.pod(f.chassisRotationQuat);
        w.pod(f.chassisVelocityMps);
        w.pod(f.engineRpm);
        w.pod(f.currentGear);
        const std::uint64_t wc = static_cast<std::uint64_t>(f.wheels.size());
        w.pod(wc);
        for (const auto& wh : f.wheels) {
            w.pod(wh.positionMeters);
            w.pod(wh.rotationQuat);
            w.pod(wh.steerAngleRad);
            w.pod(wh.suspensionLengthMeters);
            const std::uint8_t hc = wh.hasContact ? 1U : 0U;
            w.pod(hc);
        }
    }
}

bool deserializeVehicleTrajectory(std::span<const std::uint8_t> raw, VehicleTrajectory3D& out) {
    VehReader r(raw);
    std::uint64_t fc = 0;
    if (!r.pod(fc) || fc > 100000ULL) return false;
    out.frames.resize(static_cast<std::size_t>(fc));
    for (auto& f : out.frames) {
        std::uint64_t wc = 0;
        if (!r.pod(f.stepIndex) || !r.pod(f.timeSeconds) ||
            !r.pod(f.chassisPositionMeters) || !r.pod(f.chassisRotationQuat) ||
            !r.pod(f.chassisVelocityMps) || !r.pod(f.engineRpm) ||
            !r.pod(f.currentGear) || !r.pod(wc) || wc > 32ULL) {
            return false;
        }
        f.wheels.resize(static_cast<std::size_t>(wc));
        for (auto& wh : f.wheels) {
            std::uint8_t hc = 0U;
            if (!r.pod(wh.positionMeters) || !r.pod(wh.rotationQuat) ||
                !r.pod(wh.steerAngleRad) || !r.pod(wh.suspensionLengthMeters) || !r.pod(hc)) {
                return false;
            }
            wh.hasContact = (hc != 0U);
        }
    }
    return true;
}

} // namespace

double VehicleFrame3D::speedMps() const noexcept {
    return std::sqrt(chassisVelocityMps[0] * chassisVelocityMps[0] +
                     chassisVelocityMps[1] * chassisVelocityMps[1] +
                     chassisVelocityMps[2] * chassisVelocityMps[2]);
}

const VehicleFrame3D& VehicleTrajectory3D::frame(std::size_t index) const {
    if (index >= frames.size()) throw std::out_of_range("VehicleTrajectory3D::frame: out of range");
    return frames[index];
}

const VehicleFrame3D& VehicleTrajectory3D::finalFrame() const {
    if (frames.empty()) throw std::out_of_range("VehicleTrajectory3D::finalFrame: empty trajectory");
    return frames.back();
}

struct VehicleScene3D::Data {
    detail::ScVehicleSimConfig cfg{};
    PhysicsCachePolicy cachePolicy{};

    [[nodiscard]] stucanvas::reflect::Hash128 computeHash(std::uint32_t iterations, std::uint32_t stride) const {
        stucanvas::reflect::ReflectHasher h;
        h.add(kVehVersion);
        h.add(kBackendVehicle3D);
        h.add(*this);
        h.add(iterations);
        h.add(stride);
        return h.finish128();
    }
};

VehicleScene3D::VehicleScene3D() : data_(std::make_shared<Data>()) {}

VehicleScene3D::Data& VehicleScene3D::ensureUnique() {
    if (!data_) data_ = std::make_shared<Data>();
    else if (data_.use_count() > 1L) data_ = std::make_shared<Data>(*data_);
    return *const_cast<Data*>(data_.get());
}

VehicleScene3D VehicleScene3D::sportsCar(std::array<double, 3> startPositionMeters) {
    VehicleScene3D v{};
    auto& c = v.ensureUnique().cfg;
    c.initialPositionMeters = startPositionMeters;
    c.chassisHalfExtentsMeters = {0.94, 0.30, 2.15};
    c.chassisMassKg = 1420.0;
    c.wheelRadiusMeters = 0.34;
    c.wheelWidthMeters = 0.26;
    c.wheelBaseHalfMeters = 1.38;
    c.trackWidthHalfMeters = 0.86;
    c.suspensionMinLengthMeters = 0.14;
    c.suspensionMaxLengthMeters = 0.38;
    c.suspensionFrequencyHz = 2.2;
    c.suspensionDamping = 0.65;
    c.engineMaxTorqueNm = 680.0;
    c.engineMaxRpm = 7800.0;
    c.fourWheelDrive = true;
    return v;
}

VehicleScene3D VehicleScene3D::offroadSuv(std::array<double, 3> startPositionMeters) {
    VehicleScene3D v{};
    auto& c = v.ensureUnique().cfg;
    c.initialPositionMeters = startPositionMeters;
    c.chassisHalfExtentsMeters = {1.02, 0.44, 2.25};
    c.chassisMassKg = 2250.0;
    c.wheelRadiusMeters = 0.44;
    c.wheelWidthMeters = 0.30;
    c.wheelBaseHalfMeters = 1.48;
    c.trackWidthHalfMeters = 0.94;
    c.suspensionMinLengthMeters = 0.22;
    c.suspensionMaxLengthMeters = 0.62;
    c.suspensionFrequencyHz = 1.4;
    c.suspensionDamping = 0.50;
    c.engineMaxTorqueNm = 580.0;
    c.engineMaxRpm = 5800.0;
    c.fourWheelDrive = true;
    return v;
}

VehicleScene3D VehicleScene3D::withGravity(this VehicleScene3D self, std::array<double, 3> gravityMps2) {
    self.ensureUnique().cfg.gravityMps2 = gravityMps2;
    return self;
}

VehicleScene3D VehicleScene3D::withTimeStep(this VehicleScene3D self, double dtSeconds) {
    self.ensureUnique().cfg.timeStepSeconds = dtSeconds;
    return self;
}

VehicleScene3D VehicleScene3D::withChassis(this VehicleScene3D self,
                                           std::array<double, 3> halfExtentsMeters,
                                           double massKg) {
    auto& c = self.ensureUnique().cfg;
    c.chassisHalfExtentsMeters = halfExtentsMeters;
    c.chassisMassKg = massKg;
    return self;
}

VehicleScene3D VehicleScene3D::withPowertrain(this VehicleScene3D self,
                                              double maxTorqueNm,
                                              double maxRpm,
                                              bool fourWheelDrive) {
    auto& c = self.ensureUnique().cfg;
    c.engineMaxTorqueNm = maxTorqueNm;
    c.engineMaxRpm = maxRpm;
    c.fourWheelDrive = fourWheelDrive;
    return self;
}

VehicleScene3D VehicleScene3D::withSuspension(this VehicleScene3D self,
                                              double wheelRadiusMeters,
                                              double minLengthMeters,
                                              double maxLengthMeters,
                                              double frequencyHz,
                                              double damping) {
    auto& c = self.ensureUnique().cfg;
    c.wheelRadiusMeters = wheelRadiusMeters;
    c.suspensionMinLengthMeters = minLengthMeters;
    c.suspensionMaxLengthMeters = maxLengthMeters;
    c.suspensionFrequencyHz = frequencyHz;
    c.suspensionDamping = damping;
    return self;
}

VehicleScene3D VehicleScene3D::withControlAt(this VehicleScene3D self,
                                             std::uint32_t stepIndex,
                                             double forward,
                                             double right,
                                             double brake,
                                             double handBrake) {
    self.ensureUnique().cfg.controls.push_back({
        .stepIndex = stepIndex,
        .forward = forward,
        .right = right,
        .brake = brake,
        .handBrake = handBrake,
    });
    return self;
}

VehicleScene3D VehicleScene3D::withCache(this VehicleScene3D self, PhysicsCachePolicy policy) {
    self.ensureUnique().cachePolicy = std::move(policy);
    return self;
}

std::string VehicleScene3D::contentHashHex(std::uint32_t iterations, std::uint32_t sampleEveryNSteps) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    return d.computeHash(iterations, std::max(1U, sampleEveryNSteps)).toHex();
}

VehicleTrajectory3D VehicleScene3D::simulate(std::uint32_t iterations, std::uint32_t sampleEveryNSteps) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    if (!sampleEveryNSteps) throw std::invalid_argument("STORM: zero sample stride");
    const auto stride = sampleEveryNSteps;
    const VehHash128 hash = d.computeHash(iterations, stride);
    const auto cachePath = resolveVehCacheRoot(d.cachePolicy.cacheDirectory) / "vehicle3d" / (hash.toHex() + ".scpc");

    if (d.cachePolicy.enabled) {
        std::vector<std::uint8_t> raw;
        if (readVehBlob(cachePath, hash, raw)) {
            VehicleTrajectory3D cached{};
            if (deserializeVehicleTrajectory(raw, cached)) {
                cached.fromDiskCache = true;
                cached.cacheFilePath = cachePath.string();
                return cached;
            }
        }
    }

    auto rawFrames = detail::scSimulateVehicle3D(d.cfg, iterations, stride);
    VehicleTrajectory3D result{};
    result.cacheFilePath = cachePath.string();
    result.frames.reserve(rawFrames.size());
    for (auto& rf : rawFrames) {
        VehicleFrame3D f{};
        f.stepIndex = rf.stepIndex;
        f.timeSeconds = rf.timeSeconds;
        f.chassisPositionMeters = rf.chassisPositionMeters;
        f.chassisRotationQuat = rf.chassisRotationQuat;
        f.chassisVelocityMps = rf.chassisVelocityMps;
        f.engineRpm = rf.engineRpm;
        f.currentGear = rf.currentGear;
        f.wheels.reserve(rf.wheels.size());
        for (const auto& w : rf.wheels) {
            f.wheels.push_back({
                .positionMeters = w.positionMeters,
                .rotationQuat = w.rotationQuat,
                .steerAngleRad = w.steerAngleRad,
                .suspensionLengthMeters = w.suspensionLengthMeters,
                .hasContact = w.hasContact,
            });
        }
        result.frames.push_back(std::move(f));
    }

    if (d.cachePolicy.enabled) {
        VehWriter w;
        serializeVehicleTrajectory(result, w);
        writeVehBlob(cachePath, hash, w.data(), d.cachePolicy);
    }
    return result;
}

} // namespace stucanvas::storm
