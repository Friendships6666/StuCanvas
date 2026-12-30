module;

#include "detail_reflect_hash.h"
#include <zstd.h>

#include <algorithm>
#include <map>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <numeric>
#include <sstream>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <cerrno>
#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

module stucanvas.storm;

#include "storm_solver_process.h"

#include "storm_cache_payload.h"

template <>
struct stucanvas::reflect::SkipHash<stucanvas::storm::PhysicsCachePolicy> : std::true_type {};

#include "storm_foam_field.h"

namespace stucanvas::storm {

namespace {

constexpr std::uint32_t kLiqMagic = 0x53435043U; // "SCPC"
constexpr std::uint32_t kLiqVersion = 13U; // velocity patch and phase transport
constexpr std::uint32_t kBackendLiquid3D = 8U;

using LiqHash128 = stucanvas::reflect::Hash128;

struct LiqCacheHeader {
    std::uint32_t magic{kLiqMagic};
    std::uint32_t version{kLiqVersion};
    std::uint32_t backendId{0};
    std::uint32_t flags{0};
    std::uint64_t hashLo{0};
    std::uint64_t hashHi{0};
    std::uint64_t rawBytes{0};
    std::uint64_t compressedBytes{0};
    std::uint64_t payloadHash{0};
};

class LiqWriter {
public:
    template <typename T>
    void pod(const T& v) {
        const auto* p = reinterpret_cast<const std::uint8_t*>(&v);
        buf_.insert(buf_.end(), p, p + sizeof(T));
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

class LiqReader {
public:
    explicit LiqReader(std::span<const std::uint8_t> raw) : raw_(raw) {}
    template <typename T>
    bool pod(T& out) noexcept {
        if (pos_ + sizeof(T) > raw_.size()) return false;
        std::memcpy(&out, raw_.data() + pos_, sizeof(T));
        pos_ += sizeof(T);
        return true;
    }
    template <typename T>
    bool vec(std::vector<T>& out) {
        std::uint64_t n = 0;
        if (!pod(n) || n > 100000000ULL) return false;
        const std::size_t byteCount = static_cast<std::size_t>(n) * sizeof(T);
        if (pos_ + byteCount > raw_.size()) return false;
        out.resize(static_cast<std::size_t>(n));
        if (byteCount > 0U) {
            std::memcpy(out.data(), raw_.data() + pos_, byteCount);
            pos_ += byteCount;
        }
        return true;
    }
private:
    std::span<const std::uint8_t> raw_;
    std::size_t pos_{0};
};

std::filesystem::path resolveLiqCacheRoot(std::string_view overrideDir) {
    if (!overrideDir.empty()) return std::filesystem::path(overrideDir);
    return std::filesystem::path(defaultPhysicsCacheDir());
}

std::filesystem::path findOpenFoamInterPrefix() {
    std::error_code ec;
#ifdef STUCANVAS_OPENFOAM_PREFIX
    const std::filesystem::path p(STUCANVAS_OPENFOAM_PREFIX);
    if (std::filesystem::is_regular_file(p / "bin" / "blockMesh", ec) &&
        std::filesystem::is_regular_file(p / "bin" / "interFoam", ec)) {
        return p;
    }
#endif
#ifdef STUCANVAS_SOURCE_DIR
    const std::filesystem::path p2 = std::filesystem::path(STUCANVAS_SOURCE_DIR) / "third_party" / "physics_deps" / "foam" / "usr";
    if (std::filesystem::is_regular_file(p2 / "bin" / "blockMesh", ec) &&
        std::filesystem::is_regular_file(p2 / "bin" / "interFoam", ec)) {
        return p2;
    }
#endif
    return {};
}

bool readLiqBlob(const std::filesystem::path& path,
                 const LiqHash128& expectedHash,
                 std::vector<std::uint8_t>& outRaw) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    LiqCacheHeader hdr{};
    in.read(reinterpret_cast<char*>(&hdr), sizeof(hdr));
    if (!in || hdr.magic != kLiqMagic || hdr.version != kLiqVersion ||
        hdr.backendId != kBackendLiquid3D ||
        hdr.hashLo != expectedHash.lo || hdr.hashHi != expectedHash.hi ||
        hdr.rawBytes > 512ULL * 1024ULL * 1024ULL) {
        return false;
    }
    if (!readStoredPayload(in, hdr, outRaw)) return false;
    std::error_code touchError;
    std::filesystem::last_write_time(path, std::filesystem::file_time_type::clock::now(), touchError);
    return true;
}

void writeLiqBlob(const std::filesystem::path& path,
                  const LiqHash128& hash,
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

    LiqCacheHeader hdr{};
    hdr.backendId = kBackendLiquid3D;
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

} // namespace

// ============================================================================
// LiquidFrame3D / LiquidTrajectory3D
// ============================================================================

double LiquidFrame3D::peakSpeedMps() const noexcept {
    double best = 0.0;
    const std::size_t n = velocitiesXyz.size() / 3U;
    for (std::size_t i = 0; i < n; ++i) {
        const double vx = velocitiesXyz[i * 3U + 0U];
        const double vy = velocitiesXyz[i * 3U + 1U];
        const double vz = velocitiesXyz[i * 3U + 2U];
        best = std::max(best, std::hypot(vx,vy,vz));
    }
    return best;
}

double LiquidFrame3D::minTemperatureK() const noexcept {
    if (temperaturesK.empty()) return 0.0;
    double best = temperaturesK[0];
    for (double t : temperaturesK) best = std::min(best, t);
    return best;
}

double LiquidFrame3D::maxTemperatureK() const noexcept {
    if (temperaturesK.empty()) return 0.0;
    double best = temperaturesK[0];
    for (double t : temperaturesK) best = std::max(best, t);
    return best;
}

const LiquidFrame3D& LiquidTrajectory3D::frame(std::size_t index) const {
    if (index >= frames.size()) throw std::out_of_range("LiquidTrajectory3D::frame: out of range");
    return frames[index];
}

const LiquidFrame3D& LiquidTrajectory3D::finalFrame() const {
    if (frames.empty()) throw std::out_of_range("LiquidTrajectory3D::finalFrame: empty trajectory");
    return frames.back();
}

// ============================================================================
// LiquidScene3D (100% OpenFOAM interFoam 3D VOF Free-Surface Liquid Solver + Zstd Cache)
// Zero hand-written fluid physics algorithms!
// ============================================================================

struct LiquidScene3D::Data {
    std::array<double, 3> domainMin{-0.75, 0.0, -0.35};
    std::array<double, 3> domainMax{0.75, 1.05, 0.35};
    std::array<double, 3> gravityMps2{0.0, -9.81, 0.0};
    double spacingMeters{0.065};
    double dtSeconds{0.004};
    double restDensityKgPerM3{1000.0};
    double viscosity{1.0e-6};
    double surfaceTension{0.072};
    double ambientTempK{293.15};
    double thermalDiffusivity{0.6 / (1000.0 * 4184.0)};
    double buoyancyPerK{2.1e-4};
    double turbulenceStrength{0.0};
    double turbulenceFreq{2.5};

    struct LiquidRegion {
        std::uint8_t kind{0}; // 0=Box, 1=Sphere
        std::array<double, 3> a{};
        std::array<double, 3> b{};
        double radius{0.0};
        double initialTempK{293.15};
        std::array<double, 3> initialVel{0.0, 0.0, 0.0};
    };
    struct SolidObstacle {
        std::uint8_t kind{0};
        std::array<double, 3> a{};
        std::array<double, 3> b{};
        double radius{0.0};
    };
    struct BlastEvent {
        std::uint32_t stepIndex{0};
        std::array<double, 3> origin{0.0, 0.0, 0.0};
        double radius{0.25};
        double peakSpeedMps{8.0};
        double heatDeltaK{500.0};
    };

    std::vector<LiquidRegion> regions{};
    std::vector<SolidObstacle> obstacles{};
    struct VelocityBoundarySpec {
        bool active{false};
        LiquidBoundaryFace face{LiquidBoundaryFace::MinY};
        std::array<double, 3> velocityMps{0.0, 0.0, 0.0};
        double frequencyHz{0.0};
        double spanMinU{0.0};
        double spanMaxU{1.0};
        double alphaWater{1.0};
    };
    VelocityBoundarySpec velBoundary{};
    std::vector<BlastEvent> blasts{};
    PhysicsCachePolicy cachePolicy{};

    [[nodiscard]] LiqHash128 computeHash(std::uint32_t iterations, std::uint32_t stride) const {
        stucanvas::reflect::ReflectHasher h;
        h.add(kLiqVersion);
        h.add(kBackendLiquid3D);
        h.add(*this);
        h.add(iterations);
        h.add(stride);
        return h.finish128();
    }
};

LiquidScene3D::LiquidScene3D() : data_(std::make_shared<Data>()) {}

LiquidScene3D::Data& LiquidScene3D::ensureUnique() {
    if (!data_) data_ = std::make_shared<Data>();
    else if (data_.use_count() > 1L) data_ = std::make_shared<Data>(*data_);
    return *const_cast<Data*>(data_.get());
}

LiquidScene3D LiquidScene3D::damBreak(double spacingMeters, LiquidMaterialPreset preset) {
    auto scene = LiquidScene3D{}
        .withDomainBounds({-0.75, 0.0, -0.35}, {0.75, 1.05, 0.35})
        .withParticleSpacing(spacingMeters)
        .withTimeStep(0.005)
        .withMaterialPreset(preset);
    const double initTempK = scene.data_ ? scene.data_->ambientTempK : 293.15;
    return std::move(scene).addLiquidBox({-0.75, 0.0, -0.35}, {-0.15, 0.72, 0.35}, initTempK);
}

LiquidScene3D LiquidScene3D::thermalMixingTank(double spacingMeters, double hotTempK, double coldTempK) {
    return LiquidScene3D{}
        .withDomainBounds({-0.60, 0.0, -0.30}, {0.60, 0.85, 0.30})
        .withParticleSpacing(spacingMeters)
        .withTimeStep(0.005)
        .withMaterialPreset(LiquidMaterialPreset::Water)
        .withThermal(0.5 * (hotTempK + coldTempK), 0.025, 0.002)
        .addLiquidBox({-0.60, 0.0, -0.30}, {-0.02, 0.50, 0.30}, hotTempK, {0.6, 0.0, 0.0})
        .addLiquidBox({0.02, 0.0, -0.30}, {0.60, 0.50, 0.30}, coldTempK, {-0.6, 0.0, 0.0});
}

LiquidScene3D LiquidScene3D::liquidBlastSplash(double spacingMeters, double blastSpeedMps, double heatDeltaK) {
    return LiquidScene3D{}
        .withDomainBounds({-0.75, 0.0, -0.45}, {0.75, 1.25, 0.45})
        .withParticleSpacing(spacingMeters)
        .withTimeStep(0.004)
        .withMaterialPreset(LiquidMaterialPreset::Water)
        .withThermal(293.15, 0.015, 2.1e-4)
        .addLiquidBox({-0.75, 0.0, -0.45}, {0.75, 0.38, 0.45}, 293.15)
        .addBlastImpulse(0U, {0.0, 0.12, 0.0}, 0.28, blastSpeedMps, heatDeltaK);
}

LiquidScene3D LiquidScene3D::withDomainBounds(this LiquidScene3D self,
                                              std::array<double, 3> minMeters,
                                              std::array<double, 3> maxMeters) {
    auto& d = self.ensureUnique();
    d.domainMin = minMeters;
    d.domainMax = maxMeters;
    return self;
}

LiquidScene3D LiquidScene3D::withGravity(this LiquidScene3D self, std::array<double, 3> gravityMps2) {
    self.ensureUnique().gravityMps2 = gravityMps2;
    return self;
}

LiquidScene3D LiquidScene3D::withParticleSpacing(this LiquidScene3D self, double spacingMeters) {
    if (!(spacingMeters > 0) || !std::isfinite(spacingMeters))
        throw std::invalid_argument("LiquidScene3D: spacing must be finite and positive");
    self.ensureUnique().spacingMeters = spacingMeters;
    return self;
}

LiquidScene3D LiquidScene3D::withTimeStep(this LiquidScene3D self, double dtSeconds) {
    if (!(dtSeconds > 0) || !std::isfinite(dtSeconds))
        throw std::invalid_argument("LiquidScene3D: time step must be finite and positive");
    self.ensureUnique().dtSeconds = dtSeconds;
    return self;
}

LiquidScene3D LiquidScene3D::withMaterialPreset(this LiquidScene3D self, LiquidMaterialPreset preset) {
    auto& d = self.ensureUnique();
    switch (preset) {
        case LiquidMaterialPreset::Water:
            d.restDensityKgPerM3 = 1000.0;
            d.viscosity = 1.0e-6;
            d.surfaceTension = 0.072;
            d.ambientTempK = 293.15;
            break;
        case LiquidMaterialPreset::Oil:
            d.restDensityKgPerM3 = 860.0;
            d.viscosity = 3.5e-5;
            d.surfaceTension = 0.032;
            d.ambientTempK = 293.15;
            break;
        case LiquidMaterialPreset::Honey:
            d.restDensityKgPerM3 = 1420.0;
            d.viscosity = 5.0e-3;
            d.surfaceTension = 0.060;
            d.ambientTempK = 293.15;
            break;
        case LiquidMaterialPreset::Mercury:
            d.restDensityKgPerM3 = 13534.0;
            d.viscosity = 1.15e-7;
            d.surfaceTension = 0.486;
            d.ambientTempK = 293.15;
            break;
        case LiquidMaterialPreset::Lava:
            d.restDensityKgPerM3 = 2700.0;
            d.viscosity = 2.0e-2;
            d.surfaceTension = 0.35;
            d.ambientTempK = 1280.0;
            break;
        case LiquidMaterialPreset::LiquidNitrogen:
            d.restDensityKgPerM3 = 808.0;
            d.viscosity = 2.0e-7;
            d.surfaceTension = 0.0089;
            d.ambientTempK = 77.0;
            break;
        default:
            throw std::invalid_argument("LiquidScene3D: unknown material preset");
    }
    return self;
}

LiquidScene3D LiquidScene3D::withDensityViscosity(this LiquidScene3D self,
                                                  double restDensityKgPerM3,
                                                  double viscosity,
                                                  double surfaceTension) {
    if (!(restDensityKgPerM3 > 0 && viscosity > 0 && surfaceTension >= 0) ||
        !std::isfinite(restDensityKgPerM3 + viscosity + surfaceTension) || !std::isfinite(restDensityKgPerM3 * viscosity))
        throw std::invalid_argument("LiquidScene3D: invalid density, kinematic viscosity or surface tension");
    auto& d = self.ensureUnique();
    d.restDensityKgPerM3 = restDensityKgPerM3;
    d.viscosity = viscosity;
    d.surfaceTension = surfaceTension;
    return self;
}

LiquidScene3D LiquidScene3D::withThermal(this LiquidScene3D self,
                                         double ambientTempK,
                                         double thermalDiffusivity,
                                         double buoyancyPerK) {
    auto& d = self.ensureUnique();
    if (!(ambientTempK > 0 && thermalDiffusivity >= 0 && buoyancyPerK >= 0) ||
        !std::isfinite(ambientTempK + thermalDiffusivity + buoyancyPerK))
        throw std::invalid_argument("LiquidScene3D: invalid absolute temperature, diffusivity or expansion coefficient");
    d.ambientTempK = ambientTempK;
    d.thermalDiffusivity = thermalDiffusivity;
    d.buoyancyPerK = buoyancyPerK;
    return self;
}

LiquidScene3D LiquidScene3D::withTurbulence(this LiquidScene3D self,
                                            double strengthMps2,
                                            double frequencyPerMeter) {
    auto& d = self.ensureUnique();
    if (!(strengthMps2 >= 0 && frequencyPerMeter > 0) || !std::isfinite(strengthMps2 + frequencyPerMeter))
        throw std::invalid_argument("LiquidScene3D: invalid turbulence strength or spatial frequency");
    d.turbulenceStrength = strengthMps2;
    d.turbulenceFreq = frequencyPerMeter;
    return self;
}

LiquidScene3D LiquidScene3D::addLiquidBox(this LiquidScene3D self,
                                          std::array<double, 3> minMeters,
                                          std::array<double, 3> maxMeters,
                                          double initialTempK,
                                          std::array<double, 3> initialVelocityMps) {
    self.ensureUnique().regions.push_back({
        .kind = 0U, .a = minMeters, .b = maxMeters, .radius = 0.0,
        .initialTempK = initialTempK, .initialVel = initialVelocityMps,
    });
    return self;
}

LiquidScene3D LiquidScene3D::addLiquidSphere(this LiquidScene3D self,
                                             std::array<double, 3> centerMeters,
                                             double radiusMeters,
                                             double initialTempK,
                                             std::array<double, 3> initialVelocityMps) {
    self.ensureUnique().regions.push_back({
        .kind = 1U, .a = centerMeters, .b = {0.0, 0.0, 0.0}, .radius = radiusMeters,
        .initialTempK = initialTempK, .initialVel = initialVelocityMps,
    });
    return self;
}

LiquidScene3D LiquidScene3D::addBoxObstacle(this LiquidScene3D self,
                                            std::array<double, 3> minMeters,
                                            std::array<double, 3> maxMeters) {
    self.ensureUnique().obstacles.push_back({.kind = 0U, .a = minMeters, .b = maxMeters, .radius = 0.0});
    return self;
}

LiquidScene3D LiquidScene3D::addSphereObstacle(this LiquidScene3D self,
                                               std::array<double, 3> centerMeters,
                                               double radiusMeters) {
    self.ensureUnique().obstacles.push_back({.kind = 1U, .a = centerMeters, .b = {0.0, 0.0, 0.0}, .radius = radiusMeters});
    return self;
}

LiquidScene3D LiquidScene3D::addBlastImpulse(this LiquidScene3D self,
                                             std::uint32_t stepIndex,
                                             std::array<double, 3> originMeters,
                                             double radiusMeters,
                                             double peakSpeedMps,
                                             double heatDeltaK) {
    if (!(radiusMeters > 0 && peakSpeedMps >= 0) || !std::isfinite(radiusMeters + peakSpeedMps) ||
        !std::isfinite(heatDeltaK) || !std::ranges::all_of(originMeters, [](double v) { return std::isfinite(v); }))
        throw std::invalid_argument("LiquidScene3D: invalid blast parameters");
    if (peakSpeedMps==0 && heatDeltaK==0) return self;
    self.ensureUnique().blasts.push_back({
        .stepIndex = stepIndex,
        .origin = originMeters,
        .radius = radiusMeters,
        .peakSpeedMps = peakSpeedMps,
        .heatDeltaK = heatDeltaK,
    });
    return self;
}

LiquidScene3D LiquidScene3D::withCache(this LiquidScene3D self, PhysicsCachePolicy policy) {
    self.ensureUnique().cachePolicy = std::move(policy);
    return self;
}

LiquidScene3D LiquidScene3D::withVelocityBoundary(this LiquidScene3D self,
                                                  LiquidVelocityBoundary boundary) {
    auto& d = self.ensureUnique();
    const double vMag = std::sqrt(boundary.velocityMps[0] * boundary.velocityMps[0] +
                                  boundary.velocityMps[1] * boundary.velocityMps[1] +
                                  boundary.velocityMps[2] * boundary.velocityMps[2]);
    if (boundary.face > LiquidBoundaryFace::MaxZ || !std::isfinite(vMag + boundary.frequencyHz) || !(boundary.frequencyHz >= 0) ||
        !(boundary.spanMinU >= 0 && boundary.spanMinU < boundary.spanMaxU && boundary.spanMaxU <= 1) ||
        !(boundary.alphaWater >= 0 && boundary.alphaWater <= 1))
        throw std::invalid_argument("LiquidScene3D: invalid velocity boundary");
    const bool partial = boundary.spanMinU != 0 || boundary.spanMaxU != 1;
    if (vMag > 0 && partial && (boundary.face == LiquidBoundaryFace::MinX || boundary.face == LiquidBoundaryFace::MaxX))
        throw std::invalid_argument("LiquidScene3D: partial spans on X faces are unsupported");
    if (!partial && boundary.face == LiquidBoundaryFace::MaxY && boundary.velocityMps[1] != 0)
        throw std::invalid_argument("LiquidScene3D: full top inlet leaves no outlet for nonzero normal flux");
    d.velBoundary.active = vMag > 0;
    d.velBoundary.face = boundary.face;
    d.velBoundary.velocityMps = boundary.velocityMps;
    d.velBoundary.frequencyHz = boundary.frequencyHz;
    d.velBoundary.spanMinU = boundary.spanMinU;
    d.velBoundary.spanMaxU = boundary.spanMaxU;
    d.velBoundary.alphaWater = boundary.alphaWater;
    return self;
}

std::string LiquidScene3D::contentHashHex(std::uint32_t iterations, std::uint32_t sampleEveryNSteps) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    return d.computeHash(iterations, std::max(1U, sampleEveryNSteps)).toHex();
}

namespace {

void serializeLiquidTrajectory(const LiquidTrajectory3D& t, LiqWriter& w) {
    const std::uint64_t fc = static_cast<std::uint64_t>(t.frames.size());
    w.pod(fc);
    for (const auto& f : t.frames) {
        w.pod(f.stepIndex);
        w.pod(f.timeSeconds);
        w.vec(f.positionsXyz);
        w.vec(f.velocitiesXyz);
        w.vec(f.densitiesKgPerM3);
        w.vec(f.temperaturesK);
        w.vec(f.vorticityMag);
        w.pod(f.gridNx);
        w.pod(f.gridNy);
        w.pod(f.gridNz);
        w.pod(f.domainMinMeters);
        w.pod(f.domainMaxMeters);
        w.vec(f.alphaWaterGrid);
    }
}

bool deserializeLiquidTrajectory(std::span<const std::uint8_t> raw, LiquidTrajectory3D& out) {
    LiqReader r(raw);
    std::uint64_t fc = 0;
    if (!r.pod(fc) || fc > 100000ULL) return false;
    out.frames.resize(static_cast<std::size_t>(fc));
    for (auto& f : out.frames) {
        if (!r.pod(f.stepIndex) || !r.pod(f.timeSeconds) ||
            !r.vec(f.positionsXyz) || !r.vec(f.velocitiesXyz) ||
            !r.vec(f.densitiesKgPerM3) || !r.vec(f.temperaturesK) ||
            !r.vec(f.vorticityMag) ||
            !r.pod(f.gridNx) || !r.pod(f.gridNy) || !r.pod(f.gridNz) ||
            !r.pod(f.domainMinMeters) || !r.pod(f.domainMaxMeters) ||
            !r.vec(f.alphaWaterGrid)) {
            return false;
        }
    }
    return true;
}

} // namespace

LiquidTrajectory3D LiquidScene3D::simulate(std::uint32_t iterations, std::uint32_t sampleEveryNSteps) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    if (!sampleEveryNSteps) throw std::invalid_argument("STORM: zero sample stride");
    const auto stride = sampleEveryNSteps;
    if (iterations == 0) return {};
    for (std::size_t j = 0; j < 3; ++j) {
        const double size = d.domainMax[j] - d.domainMin[j];
        if (!(size > 0) || !std::isfinite(size) || !std::isfinite(d.gravityMps2[j]))
            throw std::invalid_argument("LiquidScene3D: invalid domain bounds or gravity");
    }
    auto validateShape = [](const auto& shape) {
        if (shape.kind == 1U && (!(shape.radius > 0) || !std::isfinite(shape.radius)))
            throw std::invalid_argument("LiquidScene3D: invalid sphere radius");
        for (std::size_t axis = 0; axis < 3; ++axis)
            if (!std::isfinite(shape.a[axis]) ||
                (shape.kind == 0U && (!std::isfinite(shape.b[axis]) || shape.b[axis] <= shape.a[axis])))
                throw std::invalid_argument("LiquidScene3D: invalid region or obstacle geometry");
    };
    for (const auto& obs : d.obstacles) validateShape(obs);
    for (const auto& reg : d.regions) {
        validateShape(reg);
        if (!(reg.initialTempK > 0) || !std::isfinite(reg.initialTempK) ||
            !std::ranges::all_of(reg.initialVel, [](double v) { return std::isfinite(v); }))
            throw std::invalid_argument("LiquidScene3D: invalid region temperature or velocity");
    }
    if (!std::isfinite(d.dtSeconds * std::max(stride, iterations)) || d.dtSeconds * 0.5 == 0 ||
        !std::isfinite(d.turbulenceStrength * d.dtSeconds))
        throw std::invalid_argument("LiquidScene3D: invalid duration or perturbation");
    const double lx = d.domainMax[0] - d.domainMin[0];
    const double ly = d.domainMax[1] - d.domainMin[1];
    const double lz = d.domainMax[2] - d.domainMin[2];
    if (d.turbulenceStrength > 0 && !std::isfinite(6.283185307179586 * d.turbulenceFreq * std::max({lx, ly, lz})))
        throw std::invalid_argument("LiquidScene3D: unrepresentable turbulence phase");
    const auto count = [&](double length, unsigned low, unsigned high) {
        const double cells = std::round(length / d.spacingMeters);
        if (!(cells >= low && cells <= high))
            throw std::invalid_argument("LiquidScene3D: spacing requires grid outside X[8,96] Y[8,72] Z[4,48]");
        return static_cast<std::uint32_t>(cells);
    };
    const auto nx = count(lx,8,96), ny = count(ly,8,72), nz = count(lz,4,48);
    const auto validTrajectory=[&](const LiquidTrajectory3D& trajectory) {
        if (trajectory.frames.size()!=1U+(iterations-1U)/stride) return false;
        const auto cells=static_cast<std::size_t>(nx)*ny*nz;
        const auto finite=[](double x){return std::isfinite(x);};
        const auto positive=[&](double x){return x>0 && finite(x);};
        std::uint32_t step=0;
        for (const auto& f : trajectory.frames) {
            step+=std::min(stride,iterations-step);
            const auto n=f.densitiesKgPerM3.size();
            if (f.stepIndex!=step || !(std::abs(f.timeSeconds/d.dtSeconds-step)<=1e-4) ||
                f.gridNx!=nx || f.gridNy!=ny || f.gridNz!=nz || f.domainMinMeters!=d.domainMin ||
                f.domainMaxMeters!=d.domainMax || f.alphaWaterGrid.size()!=cells || n>cells ||
                f.positionsXyz.size()!=3*n || f.velocitiesXyz.size()!=3*n ||
                f.temperaturesK.size()!=n || f.vorticityMag.size()!=n ||
                !std::ranges::all_of(f.alphaWaterGrid,[](float a){return a>=0 && a<=1;}) ||
                !std::ranges::all_of(f.positionsXyz,finite) || !std::ranges::all_of(f.velocitiesXyz,finite) ||
                !std::ranges::all_of(f.densitiesKgPerM3,positive) || !std::ranges::all_of(f.temperaturesK,positive) ||
                !std::ranges::all_of(f.vorticityMag,[&](double w){return w>=0 && finite(w);})) return false;
        }
        return true;
    };
    const LiqHash128 hash = d.computeHash(iterations, stride);
    const auto cachePath = resolveLiqCacheRoot(d.cachePolicy.cacheDirectory) / "liquid3d" / (hash.toHex() + ".scpc");

    if (d.cachePolicy.enabled) {
        std::vector<std::uint8_t> raw;
        if (readLiqBlob(cachePath, hash, raw)) {
            LiquidTrajectory3D cached{};
            if (deserializeLiquidTrajectory(raw, cached) && validTrajectory(cached)) {
                cached.fromDiskCache = true;
                cached.cacheFilePath = cachePath.string();
                return cached;
            }
        }
    }

    const auto foamPrefix = findOpenFoamInterPrefix();
    if (foamPrefix.empty()) {
        throw std::runtime_error("LiquidScene3D::simulate: OpenFOAM interFoam not available (run scripts/bootstrap_multiphysics.sh)");
    }

    static std::atomic<std::uint64_t> caseSeq{0};
    const auto caseDir = std::filesystem::temp_directory_path() /
        ("stucanvas_interfoam_" + std::to_string(static_cast<long long>(::getpid())) + "_" +
         std::to_string(caseSeq.fetch_add(1U, std::memory_order_relaxed)));
    if (!std::filesystem::create_directory(caseDir))
        throw std::runtime_error("LiquidScene3D: case directory already exists");
    struct DirGuard {
        std::filesystem::path p;
        ~DirGuard() {
            std::error_code ec;
            std::filesystem::remove_all(p, ec);
        }
    } guard{caseDir};

    auto writeFoamFile = [&](std::string_view rel, std::string_view kind, std::string_view body) {
        const auto dest = caseDir / std::string(rel);
        std::filesystem::create_directories(dest.parent_path());
        std::ofstream out(dest);
        out.exceptions(std::ios::badbit | std::ios::failbit);
        out << "FoamFile\n{ version 2.0; format ascii; class " << kind << "; object " << dest.filename().string() << "; }\n"
            << body << "\n";
        out.close();
    };

    const std::size_t cells = static_cast<std::size_t>(nx) * ny * nz;
    const double dx = lx / static_cast<double>(nx);
    const double dy = ly / static_cast<double>(ny);
    const double dz = lz / static_cast<double>(nz);

    const bool useSplitX = d.velBoundary.active &&
                           (d.velBoundary.face == LiquidBoundaryFace::MinY ||
                            d.velBoundary.face == LiquidBoundaryFace::MaxY ||
                            d.velBoundary.face == LiquidBoundaryFace::MinZ ||
                            d.velBoundary.face == LiquidBoundaryFace::MaxZ) &&
                           (d.velBoundary.spanMinU > 0 || d.velBoundary.spanMaxU < 1);
    std::uint32_t nx0 = 0U, nx1 = nx, nx2 = 0U;
    if (useSplitX) {
        nx0 = static_cast<std::uint32_t>(std::lround(d.velBoundary.spanMinU * nx));
        nx2 = static_cast<std::uint32_t>(std::lround((1.0 - d.velBoundary.spanMaxU) * nx));
        if (!nx0 || !nx2 || nx0 + nx2 >= nx)
            throw std::invalid_argument("LiquidScene3D: split inlet needs one grid cell in the span and on each side");
        nx1 = nx - nx0 - nx2;
    }
    // A tangential drive is a moving wall. A nonzero normal component
    // transports phases through an open patch, including on flow reversal.
    const auto normalAxis=static_cast<unsigned>(d.velBoundary.face)/2;
    const bool permeable=d.velBoundary.active && d.velBoundary.velocityMps[normalAxis]!=0;
    const char* velocityPatch=permeable ? "patch" : "wall";
    auto foamCellIndex = [&](std::uint32_t i, std::uint32_t j, std::uint32_t k) -> std::size_t {
        if (!useSplitX) {
            return (static_cast<std::size_t>(k) * ny + j) * nx + i;
        }
        if (i < nx0) {
            return (static_cast<std::size_t>(k) * ny + j) * nx0 + i;
        }
        if (i < nx0 + nx1) {
            const std::size_t base = static_cast<std::size_t>(nx0) * ny * nz;
            return base + (static_cast<std::size_t>(k) * ny + j) * nx1 + (i - nx0);
        }
        const std::size_t base = static_cast<std::size_t>(nx0 + nx1) * ny * nz;
        return base + (static_cast<std::size_t>(k) * ny + j) * nx2 + (i - nx0 - nx1);
    };

    // Build initial alpha.water, U, obstacle mask, and per-cell initial temperature from regions & t=0 blasts
    std::vector<double> alphaInit(cells, 0.0);
    std::vector<std::array<double, 3>> uInit(cells, {0.0, 0.0, 0.0});
    std::vector<double> tempInit(cells, d.ambientTempK);
    std::vector<std::uint8_t> obstacleMask(cells, 0U);

    // OpenFOAM blockMesh hex cell ordering mapped via foamCellIndex
    for (std::uint32_t k = 0U; k < nz; ++k) {
        const double cz = d.domainMin[2] + (static_cast<double>(k) + 0.5) * dz;
        for (std::uint32_t j = 0U; j < ny; ++j) {
            const double cy = d.domainMin[1] + (static_cast<double>(j) + 0.5) * dy;
            for (std::uint32_t i = 0U; i < nx; ++i) {
                const double cx = d.domainMin[0] + (static_cast<double>(i) + 0.5) * dx;
                const std::size_t idx = foamCellIndex(i, j, k);
                bool blocked = false;
                for (const auto& obs : d.obstacles) {
                    if (obs.kind == 0U) {
                        if (cx >= obs.a[0] && cx <= obs.b[0] &&
                            cy >= obs.a[1] && cy <= obs.b[1] &&
                            cz >= obs.a[2] && cz <= obs.b[2]) {
                            blocked = true;
                            break;
                        }
                    } else {
                        const double rx = cx - obs.a[0], ry = cy - obs.a[1], rz = cz - obs.a[2];
                        if (rx * rx + ry * ry + rz * rz <= obs.radius * obs.radius) {
                            blocked = true;
                            break;
                        }
                    }
                }
                if (blocked) {
                    obstacleMask[idx] = 1U;
                    continue;
                }
                for (const auto& reg : d.regions) {
                    bool inside = false;
                    if (reg.kind == 0U) {
                        inside = (cx >= reg.a[0] && cx <= reg.b[0] &&
                                  cy >= reg.a[1] && cy <= reg.b[1] &&
                                  cz >= reg.a[2] && cz <= reg.b[2]);
                    } else {
                        const double rx = cx - reg.a[0];
                        const double ry = cy - reg.a[1];
                        const double rz = cz - reg.a[2];
                        inside = (rx * rx + ry * ry + rz * rz <= reg.radius * reg.radius);
                    }
                    if (inside) {
                        alphaInit[idx] = 1.0;
                        uInit[idx] = reg.initialVel;
                        tempInit[idx] = reg.initialTempK;
                    }
                }
                // Divergence-free seed in the liquid, integrated over one input step.
                if (d.turbulenceStrength > 0 && alphaInit[idx] > 0) {
                    const double waveNumber = 6.283185307179586 * d.turbulenceFreq;
                    const double du = d.turbulenceStrength * d.dtSeconds;
                    uInit[idx][0] += du * std::sin(waveNumber * (cy - d.domainMin[1]));
                    uInit[idx][1] += du * std::sin(waveNumber * (cz - d.domainMin[2]));
                    uInit[idx][2] += du * std::sin(waveNumber * (cx - d.domainMin[0]));
                }
            }
        }
    }

    std::map<std::uint32_t, std::vector<const Data::BlastEvent*>> events;
    bool scheduledHeat = false;
    for (const auto& bl : d.blasts) {
        if (bl.stepIndex >= iterations) continue;
        events[bl.stepIndex].push_back(&bl);
        if (bl.stepIndex && bl.heatDeltaK != 0) scheduledHeat = true;
    }
    auto inject = [&](const auto& group) {
        for (const auto* bl : group) {
            for (std::uint32_t k = 0; k < nz; ++k)
                for (std::uint32_t j = 0; j < ny; ++j)
                    for (std::uint32_t i = 0; i < nx; ++i) {
                        const auto idx = foamCellIndex(i,j,k);
                        if (obstacleMask[idx]) continue;
                        const double rx = d.domainMin[0] + (i + 0.5) * dx - bl->origin[0];
                        const double ry = d.domainMin[1] + (j + 0.5) * dy - bl->origin[1];
                        const double rz = d.domainMin[2] + (k + 0.5) * dz - bl->origin[2];
                        const double dist = std::hypot(rx, ry, rz);
                        const double r = dist / bl->radius;
                        if (r > 2.2) continue;
                        const double weight = std::exp(-r*r);
                        const double speed = bl->peakSpeedMps * weight;
                        if (dist > 1e-12) {
                            uInit[idx][0] += (rx / dist) * speed;
                            uInit[idx][1] += (ry / dist) * speed;
                            uInit[idx][2] += (rz / dist) * speed;
                        }
                        tempInit[idx] += bl->heatDeltaK * weight;
                    }
        }
        for (double t : tempInit)
            if (!(t > 0) || !std::isfinite(t) || d.buoyancyPerK * (t - d.ambientTempK) >= 0.90)
                throw std::invalid_argument("LiquidScene3D: impulse exceeds temperature or density bounds");
    };
    if (events.contains(0)) {
        inject(events.at(0));
        events.erase(0);
    }
    // Resolve actual initial temperatures and any heat scheduled during this run.
    double maxPosDT = 0.0;
    double maxAbsDT = 0.0;
    for (double t : tempInit) {
        if (!(t > 0) || !std::isfinite(t)) throw std::invalid_argument("LiquidScene3D: invalid initial absolute temperature");
        maxAbsDT = std::max(maxAbsDT, std::abs(t - d.ambientTempK));
        maxPosDT = std::max(maxPosDT, t - d.ambientTempK);
    }
    const bool useThermalSolver = scheduledHeat || maxAbsDT > 0;
    if (useThermalSolver && d.buoyancyPerK > 0.0 && (d.buoyancyPerK * maxPosDT >= 0.90)) {
        throw std::invalid_argument(
            "LiquidScene3D::simulate: buoyancyPerK * max(T - ambientTempK) >= 0.90 violates positive Boussinesq density rho = rho0*(1 - beta*dT)");
    }
    const char* foamSolverBin = useThermalSolver ? "compressibleInterFoam" : "interFoam";

    if (!std::filesystem::is_regular_file(foamPrefix / "bin" / foamSolverBin))
        throw std::runtime_error(std::string("LiquidScene3D: missing solver ") + foamSolverBin);
    const std::uint32_t alignedSteps = (iterations / stride) * stride;
    const double endTime = static_cast<double>(iterations) * d.dtSeconds;
    const double alignedTime = static_cast<double>(alignedSteps) * d.dtSeconds;
    const double strideSec = static_cast<double>(stride) * d.dtSeconds;
    auto writeControlDict = [&](const char* startFromStr, double stopTimeSec, double writeIntSec) {
        std::ostringstream ss;
        ss << std::setprecision(16)
           << "application " << foamSolverBin << ";\nstartFrom " << startFromStr
           << "; startTime 0; stopAt endTime; endTime " << stopTimeSec
           << ";\ndeltaT " << (d.dtSeconds * 0.5)
           << "; writeControl adjustableRunTime; writeInterval " << writeIntSec
           << "; purgeWrite 0; writeFormat ascii; writePrecision 16; timePrecision 14; adjustTimeStep yes; maxCo 0.6; maxAlphaCo 0.5; maxDeltaT "
           << d.dtSeconds << ";\n";
        writeFoamFile("system/controlDict", "dictionary", ss.str());
    };
    writeControlDict("startTime", (alignedSteps > 0U ? alignedTime : endTime),
                     (alignedSteps > 0U ? strideSec : endTime));
    {
        std::ostringstream ss;
        ss << std::setprecision(16) << "scale 1;\n";
        if (useSplitX) {
            const double x0 = d.domainMin[0];
            const double x1 = d.domainMin[0] + static_cast<double>(nx0) * dx;
            const double x2 = d.domainMin[0] + static_cast<double>(nx0 + nx1) * dx;
            const double x3 = d.domainMax[0];
            const double y0 = d.domainMin[1], y1 = d.domainMax[1];
            const double z0 = d.domainMin[2], z1 = d.domainMax[2];
            const double xs[4]{x0, x1, x2, x3};
            const double ys[2]{y0, y1};
            const double zs[2]{z0, z1};
            ss << "vertices (\n";
            for (int iz = 0; iz < 2; ++iz)
                for (int iy = 0; iy < 2; ++iy)
                    for (int ix = 0; ix < 4; ++ix)
                        ss << " (" << xs[ix] << " " << ys[iy] << " " << zs[iz] << ")\n";
            ss << ");\nblocks (\n"
               << " hex (0 1 5 4 8 9 13 12) (" << nx0 << " " << ny << " " << nz << ") simpleGrading (1 1 1)\n"
               << " hex (1 2 6 5 9 10 14 13) (" << nx1 << " " << ny << " " << nz << ") simpleGrading (1 1 1)\n"
               << " hex (2 3 7 6 10 11 15 14) (" << nx2 << " " << ny << " " << nz << ") simpleGrading (1 1 1)\n"
               << ");\nedges ();\nboundary (\n";
            if (d.velBoundary.face == LiquidBoundaryFace::MaxY) {
                ss << " atmosphere { type patch; faces ((4 12 13 5) (6 14 15 7)); }\n"
                   << " velInlet { type " << velocityPatch << "; faces ((5 13 14 6)); }\n"
                   << " walls { type wall; faces ((0 8 12 4) (3 7 15 11) (0 8 9 1) (1 9 10 2) (2 10 11 3) (0 4 5 1) (1 5 6 2) (2 6 7 3) (8 9 13 12) (9 10 14 13) (10 11 15 14)); }\n";
            } else if (d.velBoundary.face == LiquidBoundaryFace::MinZ) {
                ss << " atmosphere { type patch; faces ((4 12 13 5) (5 13 14 6) (6 14 15 7)); }\n"
                   << " velInlet { type " << velocityPatch << "; faces ((1 5 6 2)); }\n"
                   << " walls { type wall; faces ((0 8 12 4) (3 7 15 11) (0 8 9 1) (1 9 10 2) (2 10 11 3) (0 4 5 1) (2 6 7 3) (8 9 13 12) (9 10 14 13) (10 11 15 14)); }\n";
            } else if (d.velBoundary.face == LiquidBoundaryFace::MaxZ) {
                ss << " atmosphere { type patch; faces ((4 12 13 5) (5 13 14 6) (6 14 15 7)); }\n"
                   << " velInlet { type " << velocityPatch << "; faces ((9 10 14 13)); }\n"
                   << " walls { type wall; faces ((0 8 12 4) (3 7 15 11) (0 8 9 1) (1 9 10 2) (2 10 11 3) (0 4 5 1) (1 5 6 2) (2 6 7 3) (8 9 13 12) (10 11 15 14)); }\n";
            } else { // MinY
                ss << " atmosphere { type patch; faces ((4 12 13 5) (5 13 14 6) (6 14 15 7)); }\n"
                   << " velInlet { type " << velocityPatch << "; faces ((1 9 10 2)); }\n"
                   << " walls { type wall; faces ((0 8 12 4) (3 7 15 11) (0 8 9 1) (2 10 11 3) (0 4 5 1) (1 5 6 2) (2 6 7 3) (8 9 13 12) (9 10 14 13) (10 11 15 14)); }\n";
            }
            ss << ");\n";
        } else {
            ss << "vertices (\n"
               << " (" << d.domainMin[0] << " " << d.domainMin[1] << " " << d.domainMin[2] << ")\n"
               << " (" << d.domainMax[0] << " " << d.domainMin[1] << " " << d.domainMin[2] << ")\n"
               << " (" << d.domainMax[0] << " " << d.domainMax[1] << " " << d.domainMin[2] << ")\n"
               << " (" << d.domainMin[0] << " " << d.domainMax[1] << " " << d.domainMin[2] << ")\n"
               << " (" << d.domainMin[0] << " " << d.domainMin[1] << " " << d.domainMax[2] << ")\n"
               << " (" << d.domainMax[0] << " " << d.domainMin[1] << " " << d.domainMax[2] << ")\n"
               << " (" << d.domainMax[0] << " " << d.domainMax[1] << " " << d.domainMax[2] << ")\n"
               << " (" << d.domainMin[0] << " " << d.domainMax[1] << " " << d.domainMax[2] << ")\n"
               << ");\n"
               << "blocks (hex (0 1 2 3 4 5 6 7) (" << nx << " " << ny << " " << nz << ") simpleGrading (1 1 1));\n"
               << "edges ();\n"
               << "boundary (\n";
            if (!d.velBoundary.active) {
                ss << " atmosphere { type patch; faces ((3 7 6 2)); }\n"
                   << " walls { type wall; faces ((0 4 7 3) (2 6 5 1) (1 5 4 0) (0 3 2 1) (4 5 6 7)); }\n";
            } else {
                const char* faceStr = "(1 5 4 0)"; // MinY
                std::string wallFaces = "(0 4 7 3) (2 6 5 1) (0 3 2 1) (4 5 6 7)";
                std::string atmFaces = "(3 7 6 2)";
                switch (d.velBoundary.face) {
                    case LiquidBoundaryFace::MinX: faceStr = "(0 4 7 3)"; wallFaces = "(2 6 5 1) (1 5 4 0) (0 3 2 1) (4 5 6 7)"; break;
                    case LiquidBoundaryFace::MaxX: faceStr = "(2 6 5 1)"; wallFaces = "(0 4 7 3) (1 5 4 0) (0 3 2 1) (4 5 6 7)"; break;
                    case LiquidBoundaryFace::MinY: faceStr = "(1 5 4 0)"; wallFaces = "(0 4 7 3) (2 6 5 1) (0 3 2 1) (4 5 6 7)"; break;
                    case LiquidBoundaryFace::MaxY: faceStr = "(3 7 6 2)"; wallFaces = "(0 4 7 3) (2 6 5 1) (1 5 4 0) (0 3 2 1) (4 5 6 7)"; atmFaces.clear(); break;
                    case LiquidBoundaryFace::MinZ: faceStr = "(0 3 2 1)"; wallFaces = "(0 4 7 3) (2 6 5 1) (1 5 4 0) (4 5 6 7)"; break;
                    case LiquidBoundaryFace::MaxZ: faceStr = "(4 5 6 7)"; wallFaces = "(0 4 7 3) (2 6 5 1) (1 5 4 0) (0 3 2 1)"; break;
                }
                if (!atmFaces.empty()) {
                    ss << " atmosphere { type patch; faces (" << atmFaces << "); }\n";
                }
                ss << " velInlet { type " << velocityPatch << "; faces (" << faceStr << "); }\n"
                   << " walls { type wall; faces (" << wallFaces << "); }\n";
            }
            ss << ");\n";
        }
        writeFoamFile("system/blockMeshDict", "dictionary", ss.str());
    }
    writeFoamFile("system/fvSchemes", "dictionary",
                  "ddtSchemes { default Euler; }\n"
                  "gradSchemes { default Gauss linear; }\n"
                  "divSchemes {\n"
                  "  div(rhoPhi,U) Gauss limitedLinearV 1;\n"
                  "  div(phi,alpha) Gauss vanLeer;\n"
                  "  div(phirb,alpha) Gauss linear;\n"
                  "  div(rhoPhi,T) Gauss upwind;\n"
                  "  div(rhoPhi,K) Gauss upwind;\n"
                  "  div(phi,p) Gauss upwind;\n"
                  "  div(((rho*nuEff)*dev2(T(grad(U))))) Gauss linear;\n"
                  "}\n"
                  "laplacianSchemes { default Gauss linear orthogonal; }\n"
                  "interpolationSchemes { default linear; }\n"
                  "snGradSchemes { default orthogonal; }\n");
    writeFoamFile("system/fvSolution", "dictionary",
                  "solvers {\n"
                  "  \"alpha.water.*\" { nAlphaCorr 3; nAlphaSubCycles 3; cAlpha 1.5; }\n"
                  "  pcorr { solver PCG; preconditioner DIC; tolerance 1e-5; relTol 0; }\n"
                  "  pcorrFinal { $pcorr; }\n"
                  "  p_rgh { solver PCG; preconditioner DIC; tolerance 1e-6; relTol 0.05; }\n"
                  "  p_rghFinal { $p_rgh; relTol 0; }\n"
                  "  U { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-6; relTol 0; }\n"
                  "  UFinal { $U; }\n"
                  "  T { solver PBiCGStab; preconditioner DILU; tolerance 1e-6; relTol 0; }\n"
                  "  TFinal { $T; }\n"
                  "}\n"
                  "PIMPLE { momentumPredictor yes; nOuterCorrectors 1; nCorrectors 2; nNonOrthogonalCorrectors 0; pRefCell 0; pRefValue " +
                  std::string(useThermalSolver ? "101325" : "0") + "; }\n");
    {
        std::ostringstream ss;
        ss << std::setprecision(16)
           << "dimensions [0 1 -2 0 0 0 0];\n"
           << "value (" << d.gravityMps2[0] << " " << d.gravityMps2[1] << " " << d.gravityMps2[2] << ");\n";
        writeFoamFile("constant/g", "uniformDimensionedVectorField", ss.str());
    }
    if (useThermalSolver) {
        // Native OpenFOAM compressibleInterFoam coupled VOF + Energy + Boussinesq EOS:
        // rho(x,t) = rho0 * (1 - beta * (T(x,t) - T0)) and thermal diffusivity alpha = nu / Pr
        {
            std::ostringstream ss;
            ss << std::setprecision(16)
               << "phases (water air);\npMin 10000;\nsigma " << d.surfaceTension << ";\n";
            writeFoamFile("constant/thermophysicalProperties", "dictionary", ss.str());
        }
        {
            const double muWater = d.restDensityKgPerM3 * d.viscosity;
            const double prWater = (d.thermalDiffusivity > 0)
                                       ? d.viscosity / d.thermalDiffusivity
                                       : 1.0e12;
            if (!(prWater > 0) || !std::isfinite(prWater))
                throw std::invalid_argument("LiquidScene3D: unrepresentable Prandtl number");
            const double betaWater = d.buoyancyPerK;
            std::ostringstream ss;
            ss << std::setprecision(16)
               << "thermoType { type heRhoThermo; mixture pureMixture; transport const; thermo hConst; equationOfState Boussinesq; specie specie; energy sensibleInternalEnergy; }\n"
               << "mixture {\n"
               << "  specie { molWeight 18.0; }\n"
               << "  equationOfState { rho0 " << d.restDensityKgPerM3 << "; T0 " << d.ambientTempK
               << "; beta " << betaWater << "; }\n"
               << "  thermodynamics { Cp 4184; Hf 0; }\n"
               << "  transport { mu " << muWater << "; Pr " << prWater << "; }\n"
               << "}\n";
            writeFoamFile("constant/thermophysicalProperties.water", "dictionary", ss.str());
        }
        {
            const double prAir = (d.thermalDiffusivity > 0) ? 0.71 : 1.0e12;
            const double betaAir = (d.buoyancyPerK > 0.0) ? std::min(d.buoyancyPerK, 3.3e-3) : 0.0;
            std::ostringstream ss;
            ss << std::setprecision(16)
               << "thermoType { type heRhoThermo; mixture pureMixture; transport const; thermo hConst; equationOfState Boussinesq; specie specie; energy sensibleInternalEnergy; }\n"
               << "mixture {\n"
               << "  specie { molWeight 28.9; }\n"
               << "  equationOfState { rho0 1.2; T0 " << d.ambientTempK << "; beta " << betaAir << "; }\n"
               << "  thermodynamics { Cp 1005; Hf 0; }\n"
               << "  transport { mu 1.8e-5; Pr " << prAir << "; }\n"
               << "}\n";
            writeFoamFile("constant/thermophysicalProperties.air", "dictionary", ss.str());
        }
    } else {
        std::ostringstream ss;
        ss << std::setprecision(16)
           << "phases (water air);\n"
           << "water { transportModel Newtonian; nu [0 2 -1 0 0 0 0] " << d.viscosity
           << "; rho [1 -3 0 0 0 0 0] " << d.restDensityKgPerM3 << "; }\n"
           << "air { transportModel Newtonian; nu [0 2 -1 0 0 0 0] 1.48e-05; rho [1 -3 0 0 0 0 0] 1.2; }\n"
           << "sigma [1 0 -2 0 0 0 0] " << d.surfaceTension << ";\n";
        writeFoamFile("constant/transportProperties", "dictionary", ss.str());
    }
    if (d.turbulenceStrength > 0) {
        const auto transportField = [&](const char* name, const char* dims) {
            std::ostringstream field;
            field << "dimensions " << dims << ";\ninternalField uniform 0;\nboundaryField {\n"
                  << " walls { type fixedValue; value uniform 0; }\n"
                  << " \".*\" { type calculated; value uniform 0; }\n}\n";
            writeFoamFile(name, "volScalarField", field.str());
        };
        transportField("0/nut", "[0 2 -1 0 0 0 0]");
        if (useThermalSolver) transportField("0/alphat", "[1 -1 -1 0 0 0 0]");
    }
    writeFoamFile("constant/turbulenceProperties", "dictionary",
                  (d.turbulenceStrength > 0.0)
                      ? "simulationType LES;\nLES { LESModel Smagorinsky; turbulence on; printCoeffs off; delta cubeRootVol; cubeRootVolCoeffs { deltaCoeff 1; } }\n"
                      : "simulationType laminar;\n");

    {
        std::ostringstream ss;
        ss << std::setprecision(10)
           << "dimensions [0 0 0 0 0 0 0];\n"
           << "internalField nonuniform List<scalar> " << cells << "\n(\n";
        for (std::size_t i = 0; i < cells; ++i) ss << alphaInit[i] << "\n";
        const bool hasAtmosphere = !d.velBoundary.active || useSplitX || (d.velBoundary.face != LiquidBoundaryFace::MaxY);
        ss << ");\nboundaryField {\n";
        if (hasAtmosphere) {
            ss << " atmosphere { type inletOutlet; inletValue uniform 0; value uniform 0; }\n";
        }
        ss << " walls { type zeroGradient; }\n";
        if (d.velBoundary.active) {
            ss << " velInlet { ";
            if (permeable)
                ss << "type inletOutlet; inletValue uniform " << d.velBoundary.alphaWater
                   << "; value uniform " << d.velBoundary.alphaWater << "; }\n";
            else
                ss << "type zeroGradient; }\n";
        }
        ss << "}\n";
        writeFoamFile("0/alpha.water", "volScalarField", ss.str());
    }
    auto writeU = [&](const std::string& dir) {
        const bool hasAtmosphere = !d.velBoundary.active || useSplitX || (d.velBoundary.face != LiquidBoundaryFace::MaxY);
        std::ostringstream ss;
        ss << std::setprecision(16)
           << "dimensions [0 1 -1 0 0 0 0];\n"
           << "internalField nonuniform List<vector> " << cells << "\n(\n";
        for (std::size_t i = 0; i < cells; ++i) {
            if (!std::ranges::all_of(uInit[i],[](double v){return std::isfinite(v);}))
                throw std::invalid_argument("LiquidScene3D: velocity overflow after forcing");
            ss << "(" << uInit[i][0] << " " << uInit[i][1] << " " << uInit[i][2] << ")\n";
        }
        ss << ");\nboundaryField {\n";
        if (hasAtmosphere) {
            ss << " atmosphere { type pressureInletOutletVelocity; value uniform (0 0 0); }\n";
        }
        ss << " walls { type noSlip; }\n";
        if (d.velBoundary.active) {
            const auto& v = d.velBoundary.velocityMps;
            if (d.velBoundary.frequencyHz > 0) {
                ss << " velInlet {\n"
                   << "   type uniformFixedValue;\n"
                   << "   uniformValue {\n"
                   << "     type sine;\n"
                   << "     frequency " << d.velBoundary.frequencyHz << ";\n"
                   << "     amplitude 1.0;\n"
                   << "     scale (" << v[0] << " " << v[1] << " " << v[2] << ");\n"
                   << "     level (0 0 0);\n"
                   << "   }\n"
                   << "   value uniform (0 0 0);\n"
                   << " }\n";
            } else {
                ss << " velInlet { type fixedValue; value uniform (" << v[0] << " " << v[1] << " " << v[2] << "); }\n";
            }
        }
        ss << "}\n";
        writeFoamFile(dir + "/U", "volVectorField", ss.str());
    };
    writeU("0");
    {
        const bool hasAtmosphere = !d.velBoundary.active || useSplitX || (d.velBoundary.face != LiquidBoundaryFace::MaxY);
        const char* pRef = useThermalSolver ? "101325" : "0";
        std::ostringstream ss;
        ss << "dimensions [1 -1 -2 0 0 0 0];\ninternalField uniform " << pRef << ";\nboundaryField {\n";
        if (hasAtmosphere) {
            ss << " atmosphere { type totalPressure; p0 uniform " << pRef << "; value uniform " << pRef << "; }\n";
        }
        if (d.velBoundary.active) {
            ss << " velInlet { type fixedFluxPressure; value uniform " << pRef << "; }\n";
        }
        ss << " walls { type fixedFluxPressure; value uniform " << pRef << "; }\n}\n";
        writeFoamFile("0/p_rgh", "volScalarField", ss.str());
        if (useThermalSolver) {
            std::ostringstream pss;
            pss << "dimensions [1 -1 -2 0 0 0 0];\ninternalField uniform 101325;\nboundaryField {\n";
            if (hasAtmosphere) pss << " atmosphere { type calculated; value uniform 101325; }\n";
            if (d.velBoundary.active) pss << " velInlet { type calculated; value uniform 101325; }\n";
            pss << " walls { type calculated; value uniform 101325; }\n}\n";
            writeFoamFile("0/p", "volScalarField", pss.str());
        }
    }
    auto writeT = [&](const std::string& dir) {
        const bool hasAtmosphere = !d.velBoundary.active || useSplitX || (d.velBoundary.face != LiquidBoundaryFace::MaxY);
        std::ostringstream ss;
        ss << std::setprecision(16)
           << "dimensions [0 0 0 1 0 0 0];\n"
           << "internalField nonuniform List<scalar> " << cells << "\n(\n";
        for (std::size_t i = 0; i < cells; ++i) ss << tempInit[i] << "\n";
        ss << ");\nboundaryField {\n";
        if (hasAtmosphere) {
            ss << " atmosphere { type zeroGradient; }\n";
        }
        if (d.velBoundary.active) {
            ss << " velInlet { type zeroGradient; }\n";
        }
        ss << " walls { type zeroGradient; }\n}\n";
        writeFoamFile(dir + "/T", "volScalarField", ss.str());
    };
    if (useThermalSolver) writeT("0");

    const bool needTopoSet = !d.obstacles.empty();
    if (needTopoSet) {
        std::ostringstream topo;
        topo << std::setprecision(16) << "actions (\n";
        for (std::size_t oi = 0; oi < d.obstacles.size(); ++oi) {
            const auto& obs = d.obstacles[oi];
            topo << "  { name obstacleSet; type cellSet; action " << (oi == 0U ? "new" : "add") << "; source "
                 << (obs.kind == 0U ? "boxToCell" : "sphereToCell") << "; sourceInfo { ";
            if (obs.kind == 0U) {
                topo << "box (" << obs.a[0] << " " << obs.a[1] << " " << obs.a[2] << ") ("
                     << obs.b[0] << " " << obs.b[1] << " " << obs.b[2] << ");";
            } else {
                topo << "centre (" << obs.a[0] << " " << obs.a[1] << " " << obs.a[2] << "); radius " << obs.radius << ";";
            }
            topo << " } }\n";
        }
        topo << "  { name obstacleZone; type cellZoneSet; action new; source setToCellZone; sourceInfo { set obstacleSet; } }\n";
        topo << ");\n";
        writeFoamFile("system/topoSetDict", "dictionary", topo.str());

        std::ostringstream fvo;
        fvo << "obstacleWall {\n"
            << "  type vectorFixedValueConstraint;\n"
            << "  active true;\n"
            << "  selectionMode cellZone;\n"
            << "  cellZone obstacleZone;\n"
            << "  fieldValues { U (0 0 0); }\n"
            << "}\n";
        writeFoamFile("constant/fvOptions", "dictionary", fvo.str());
    }

    std::string errMsg;
    if (runFoamChild(foamPrefix / "bin" / "blockMesh", caseDir, foamPrefix, &errMsg) != 0) {
        throw std::runtime_error("LiquidScene3D::simulate: OpenFOAM blockMesh failed: " + errMsg);
    }
    if (needTopoSet) {
        if (runFoamChild(foamPrefix / "bin" / "topoSet", caseDir, foamPrefix, &errMsg) != 0) {
            throw std::runtime_error("LiquidScene3D::simulate: OpenFOAM topoSet failed: " + errMsg);
        }
    }
    // Stop only at events or stride boundaries. A step-n impulse acts on
    // [n, n+1), so retain the unmodified sample when n is also a write time.
    std::uint32_t cursor = 0;
    auto advance = [&](std::uint32_t stop) {
        auto runUntil = [&](std::uint32_t last, std::uint32_t interval) {
            writeControlDict(cursor ? "latestTime" : "startTime", last * d.dtSeconds, interval * d.dtSeconds);
            if (runFoamChild(foamPrefix / "bin" / foamSolverBin, caseDir, foamPrefix, &errMsg) != 0)
                throw std::runtime_error(std::string("LiquidScene3D: ") + foamSolverBin + " failed: " + errMsg);
            cursor = last;
        };
        if (cursor % stride) {
            const auto distance = std::min(stop - cursor, stride - cursor % stride);
            runUntil(cursor + distance, distance);
        }
        const auto aligned = stop - stop % stride;
        if (aligned > cursor) runUntil(aligned, stride);
        if (stop > cursor) runUntil(stop, stop - cursor);
    };
    for (const auto& [step, group] : events) {
        advance(step);
        std::filesystem::path checkpoint;
        for (const auto& entry : std::filesystem::directory_iterator(caseDir)) {
            if (!entry.is_directory()) continue;
            const auto name = entry.path().filename().string();
            char* end = nullptr;
            const double t = std::strtod(name.c_str(), &end);
            if (*end == 0 && std::abs(t / d.dtSeconds - step) < 1e-4) checkpoint = entry.path();
        }
        if (checkpoint.empty() || !parseFoamField(checkpoint / "U", cells, uInit) ||
            (useThermalSolver && !parseFoamField(checkpoint / "T", cells, tempInit)))
            throw std::runtime_error("LiquidScene3D: missing impulse checkpoint fields");
        inject(group);
        if (step % stride == 0) {
            const auto sample = caseDir / ("sample_" + std::to_string(step));
            std::filesystem::create_directory(sample);
            for (const char* name : {"U", "T", "alpha.water", "rho"})
                if (std::filesystem::is_regular_file(checkpoint / name))
                    std::filesystem::copy_file(checkpoint / name, sample / name);
        }
        const auto dir = checkpoint.filename().string();
        writeU(dir);
        if (useThermalSolver) writeT(dir);
        // Discard derived fields so the restart recomputes flux and density.
        for (const char* name : {"phi", "rho", "rhoPhi", "alphaPhi0.water"})
            std::filesystem::remove(checkpoint / name);
    }
    advance(iterations);

    // Collect output time directories > 0 sorted chronologically and stream directly into LiquidFrame3D (O(1) RAM)
    std::vector<std::pair<double, std::filesystem::path>> timeDirs;
    for (const auto& entry : std::filesystem::directory_iterator(caseDir)) {
        if (!entry.is_directory()) continue;
        const std::string name = entry.path().filename().string();
        char* endPtr = nullptr;
        const double tVal = std::strtod(name.c_str(), &endPtr);
        if (endPtr != name.c_str() && *endPtr == '\0' && tVal > 0.0) {
            if (std::filesystem::is_regular_file(entry.path() / "alpha.water") &&
                std::filesystem::is_regular_file(entry.path() / "U")) {
                const auto step = std::llround(tVal / d.dtSeconds);
                if (step > 0 && step < iterations && events.contains(static_cast<std::uint32_t>(step))) {
                    if (step % stride != 0) continue;
                    timeDirs.emplace_back(tVal, caseDir / ("sample_" + std::to_string(step)));
                } else {
                    timeDirs.emplace_back(tVal, entry.path());
                }
            }
        }
    }
    std::sort(timeDirs.begin(), timeDirs.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
    if (timeDirs.empty()) {
        throw std::runtime_error(std::string("LiquidScene3D::simulate: ") + foamSolverBin + " produced no output time directories");
    }

    LiquidTrajectory3D result{};
    result.cacheFilePath = cachePath.string();
    std::vector<double> alphaOut;
    std::vector<std::array<double, 3>> uOut;
    std::vector<double> tOut;
    std::vector<double> rhoOut;

    for (const auto& [tSec, dir] : timeDirs) {
        const auto previous = result.frames.empty() ? 0U : result.frames.back().stepIndex;
        const auto expected = previous + std::min(stride, iterations - previous);
        if (previous >= iterations || std::abs(tSec / d.dtSeconds - expected) > 1e-4)
            throw std::runtime_error("LiquidScene3D: unexpected output time " + dir.filename().string());
        if (!parseFoamField(dir / "alpha.water", cells, alphaOut) || !parseFoamField(dir / "U", cells, uOut) ||
            (useThermalSolver && !parseFoamField(dir / "T", cells, tOut)))
            throw std::runtime_error("LiquidScene3D: missing or invalid field at " + dir.filename().string());
        const bool hasRhoField = useThermalSolver && std::filesystem::is_regular_file(dir / "rho");
        if (hasRhoField && !parseFoamField(dir / "rho", cells, rhoOut))
            throw std::runtime_error("LiquidScene3D: invalid density at " + dir.filename().string());
        // Validate both phases before filtering cells for the liquid point cloud.
        if (useThermalSolver && (std::ranges::any_of(tOut,[&](double t){
                return t<=0 || !(1-d.buoyancyPerK*(t-d.ambientTempK)>0);
            }) || (hasRhoField && std::ranges::any_of(rhoOut,[](double rho){return rho<=0;}))))
            throw std::runtime_error("LiquidScene3D: invalid thermal field at " + dir.filename().string());
        LiquidFrame3D frame{};
        frame.stepIndex = expected;
        frame.timeSeconds = tSec;
        frame.gridNx = nx;
        frame.gridNy = ny;
        frame.gridNz = nz;
        frame.domainMinMeters = d.domainMin;
        frame.domainMaxMeters = d.domainMax;
        frame.alphaWaterGrid.resize(cells, 0.0F);

        auto uAt = [&](std::uint32_t ii, std::uint32_t jj, std::uint32_t kk) -> const std::array<double, 3>& {
            return uOut[foamCellIndex(ii, jj, kk)];
        };

        for (std::uint32_t k = 0U; k < nz; ++k) {
            const double cz = d.domainMin[2] + (static_cast<double>(k) + 0.5) * dz;
            const std::uint32_t km = (k > 0U) ? (k - 1U) : 0U;
            const std::uint32_t kp = (k + 1U < nz) ? (k + 1U) : (nz - 1U);
            const double dzSpan = static_cast<double>(kp - km) * dz;
            for (std::uint32_t j = 0U; j < ny; ++j) {
                const double cy = d.domainMin[1] + (static_cast<double>(j) + 0.5) * dy;
                const std::uint32_t jm = (j > 0U) ? (j - 1U) : 0U;
                const std::uint32_t jp = (j + 1U < ny) ? (j + 1U) : (ny - 1U);
                const double dySpan = static_cast<double>(jp - jm) * dy;
                for (std::uint32_t i = 0U; i < nx; ++i) {
                    const double cx = d.domainMin[0] + (static_cast<double>(i) + 0.5) * dx;
                    const std::uint32_t im = (i > 0U) ? (i - 1U) : 0U;
                    const std::uint32_t ip = (i + 1U < nx) ? (i + 1U) : (nx - 1U);
                    const double dxSpan = static_cast<double>(ip - im) * dx;
                    const std::size_t idx = foamCellIndex(i, j, k);
                    const double a = obstacleMask[idx] ? 0.0 : alphaOut[idx];
                    frame.alphaWaterGrid[(static_cast<std::size_t>(k) * ny + j) * nx + i] =
                        static_cast<float>(std::clamp(a, 0.0, 1.0));
                    if (a < 0.45) continue;
                    frame.positionsXyz.insert(frame.positionsXyz.end(), {cx, cy, cz});
                    frame.velocitiesXyz.insert(frame.velocitiesXyz.end(), {uOut[idx][0], uOut[idx][1], uOut[idx][2]});
                    const double temperature = useThermalSolver ? tOut[idx] : tempInit[idx];
                    const double deltaT = temperature - d.ambientTempK;
                    const double fraction = std::clamp(a, 0.0, 1.0);
                    const double rho = hasRhoField ? rhoOut[idx] :
                        fraction * d.restDensityKgPerM3 * (1 - d.buoyancyPerK * deltaT) +
                        (1 - fraction) * 1.2 * (1 - std::min(d.buoyancyPerK, 3.3e-3) * deltaT);
                    if (!(temperature > 0 && rho > 0 && std::isfinite(rho)))
                        throw std::runtime_error("LiquidScene3D: invalid thermodynamic state");
                    frame.densitiesKgPerM3.push_back(rho);
                    frame.temperaturesK.push_back(temperature);
                    // Exact 3D vorticity magnitude |curl(u)| = |nabla x u|
                    const double duz_dy = (uAt(i, jp, k)[2] - uAt(i, jm, k)[2]) / dySpan;
                    const double duy_dz = (uAt(i, j, kp)[1] - uAt(i, j, km)[1]) / dzSpan;
                    const double dux_dz = (uAt(i, j, kp)[0] - uAt(i, j, km)[0]) / dzSpan;
                    const double duz_dx = (uAt(ip, j, k)[2] - uAt(im, j, k)[2]) / dxSpan;
                    const double duy_dx = (uAt(ip, j, k)[1] - uAt(im, j, k)[1]) / dxSpan;
                    const double dux_dy = (uAt(i, jp, k)[0] - uAt(i, jm, k)[0]) / dySpan;
                    const double wx = duz_dy - duy_dz;
                    const double wy = dux_dz - duz_dx;
                    const double wz = duy_dx - dux_dy;
                    frame.vorticityMag.push_back(std::hypot(wx,wy,wz));
                }
            }
        }
        result.frames.push_back(std::move(frame));
    }

    if (!validTrajectory(result))
        throw std::runtime_error("LiquidScene3D: incomplete or invalid output trajectory");
    if (d.cachePolicy.enabled) {
        LiqWriter w;
        serializeLiquidTrajectory(result, w);
        writeLiqBlob(cachePath, hash, w.data(), d.cachePolicy);
    }
    return result;
}

} // namespace stucanvas::storm
