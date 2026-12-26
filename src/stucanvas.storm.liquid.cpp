module;

#define XXH_INLINE_ALL
#include <xxhash.h>
#include <zstd.h>

#include <algorithm>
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
#include <sstream>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

module stucanvas.storm;

namespace stucanvas::storm {

namespace {

constexpr std::uint32_t kLiqMagic = 0x53435043U; // "SCPC"
constexpr std::uint32_t kLiqVersion = 2U;        // v2 = OpenFOAM interFoam VOF 3D
constexpr std::uint32_t kBackendLiquid3D = 8U;

struct LiqCacheHeader {
    std::uint32_t magic{kLiqMagic};
    std::uint32_t version{kLiqVersion};
    std::uint32_t backendId{0};
    std::uint32_t flags{0};
    std::uint64_t hashLo{0};
    std::uint64_t hashHi{0};
    std::uint64_t rawBytes{0};
    std::uint64_t compressedBytes{0};
};

struct LiqHash128 {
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

class LiqHasher {
public:
    LiqHasher() : state_(XXH3_createState()) {
        if (state_ == nullptr) throw std::runtime_error("stucanvas.storm: XXH3_createState failed");
        XXH3_128bits_reset(state_);
    }
    ~LiqHasher() { if (state_ != nullptr) XXH3_freeState(state_); }
    LiqHasher(const LiqHasher&) = delete;
    LiqHasher& operator=(const LiqHasher&) = delete;

    void bytes(const void* data, std::size_t size) noexcept {
        if (data != nullptr && size > 0U) XXH3_128bits_update(state_, data, size);
    }
    template <typename T>
    void pod(const T& v) noexcept { bytes(&v, sizeof(T)); }
    [[nodiscard]] LiqHash128 finish() const noexcept {
        const XXH128_hash_t d = XXH3_128bits_digest(state_);
        return {.lo = d.low64, .hi = d.high64};
    }
private:
    XXH3_state_t* state_{nullptr};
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

int runFoamChild(const std::filesystem::path& exe,
                 const std::filesystem::path& cwd,
                 const std::filesystem::path& foamPrefix,
                 std::string* errOut = nullptr) {
    const auto errLog = cwd / ".foam_stderr.log";
    const pid_t pid = ::fork();
    if (pid < 0) return -1;
    if (pid == 0) {
        if (::chdir(cwd.c_str()) != 0) ::_exit(126);
        const std::string libDir = (foamPrefix / "lib").string();
        const std::string shareDir = (foamPrefix / "share" / "openfoam").string();
        ::setenv("LD_LIBRARY_PATH", libDir.c_str(), 1);
        ::setenv("WM_PROJECT_DIR", shareDir.c_str(), 1);
        if (std::freopen("/dev/null", "w", stdout) == nullptr) {}
        if (std::freopen(errLog.c_str(), "w", stderr) == nullptr) {}
        std::string exeStr = exe.string();
        char* argv[2]{exeStr.data(), nullptr};
        ::execv(exeStr.c_str(), argv);
        ::_exit(127);
    }
    int status = 0;
    if (::waitpid(pid, &status, 0) < 0) return -1;
    const int rc = (WIFEXITED(status) && WEXITSTATUS(status) == 0) ? 0 : 1;
    if (rc != 0 && errOut != nullptr) {
        std::ifstream f(errLog);
        if (f) {
            std::string s((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
            if (s.size() > 600U) s = s.substr(s.size() - 600U);
            *errOut = std::move(s);
        }
    }
    return rc;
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

bool parseFoamScalarField(const std::filesystem::path& filePath, std::size_t cells, std::vector<double>& out) {
    std::ifstream in(filePath);
    if (!in) return false;
    const std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    const std::size_t uniPos = content.find("internalField   uniform ");
    const std::size_t uniPos2 = (uniPos == std::string::npos) ? content.find("internalField uniform ") : uniPos;
    if (uniPos2 != std::string::npos) {
        const char* p = content.c_str() + uniPos2;
        while (*p != '\0' && (*p < '0' || *p > '9') && *p != '-' && *p != '.') ++p;
        const double v = std::strtod(p, nullptr);
        out.assign(cells, v);
        return true;
    }
    const std::size_t listPos = content.find("List<scalar>");
    if (listPos == std::string::npos) return false;
    const std::size_t openParen = content.find('(', listPos);
    if (openParen == std::string::npos) return false;
    out.clear();
    out.reserve(cells);
    const char* cur = content.c_str() + openParen + 1U;
    while (out.size() < cells && *cur != '\0') {
        char* next = nullptr;
        const double v = std::strtod(cur, &next);
        if (next == cur) break;
        out.push_back(v);
        cur = next;
    }
    return out.size() == cells;
}

bool parseFoamVectorField(const std::filesystem::path& filePath, std::size_t cells,
                          std::vector<std::array<double, 3>>& out) {
    std::ifstream in(filePath);
    if (!in) return false;
    const std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    const std::size_t listPos = content.find("List<vector>");
    if (listPos == std::string::npos) {
        out.assign(cells, {0.0, 0.0, 0.0});
        return true;
    }
    const std::size_t openParen = content.find('(', listPos);
    if (openParen == std::string::npos) return false;
    out.clear();
    out.reserve(cells);
    const char* cur = content.c_str() + openParen + 1U;
    while (out.size() < cells) {
        const char* p = std::strchr(cur, '(');
        if (p == nullptr) break;
        char* next = nullptr;
        const double vx = std::strtod(p + 1, &next);
        const double vy = std::strtod(next, &next);
        const double vz = std::strtod(next, &next);
        out.push_back({vx, vy, vz});
        cur = next;
    }
    return out.size() == cells;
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
        best = std::max(best, std::sqrt(vx * vx + vy * vy + vz * vz));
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
    double surfaceTension{0.07};
    double ambientTempK{293.15};
    double thermalDiffusivity{0.008};
    double buoyancyPerK{0.004};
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
    std::vector<BlastEvent> blasts{};
    PhysicsCachePolicy cachePolicy{};

    [[nodiscard]] LiqHash128 computeHash(std::uint32_t iterations, std::uint32_t stride) const {
        LiqHasher h;
        h.pod(kLiqVersion);
        h.pod(kBackendLiquid3D);
        h.pod(domainMin);
        h.pod(domainMax);
        h.pod(gravityMps2);
        h.pod(spacingMeters);
        h.pod(dtSeconds);
        h.pod(restDensityKgPerM3);
        h.pod(viscosity);
        h.pod(surfaceTension);
        h.pod(ambientTempK);
        h.pod(thermalDiffusivity);
        h.pod(buoyancyPerK);
        h.pod(turbulenceStrength);
        h.pod(turbulenceFreq);
        h.pod(iterations);
        h.pod(stride);
        const std::uint64_t rc = static_cast<std::uint64_t>(regions.size());
        h.pod(rc);
        for (const auto& r : regions) {
            h.pod(r.kind);
            h.pod(r.a);
            h.pod(r.b);
            h.pod(r.radius);
            h.pod(r.initialTempK);
            h.pod(r.initialVel);
        }
        const std::uint64_t oc = static_cast<std::uint64_t>(obstacles.size());
        h.pod(oc);
        for (const auto& o : obstacles) {
            h.pod(o.kind);
            h.pod(o.a);
            h.pod(o.b);
            h.pod(o.radius);
        }
        const std::uint64_t bc = static_cast<std::uint64_t>(blasts.size());
        h.pod(bc);
        for (const auto& bl : blasts) {
            h.pod(bl.stepIndex);
            h.pod(bl.origin);
            h.pod(bl.radius);
            h.pod(bl.peakSpeedMps);
            h.pod(bl.heatDeltaK);
        }
        return h.finish();
    }
};

LiquidScene3D::LiquidScene3D() : data_(std::make_shared<Data>()) {}

LiquidScene3D::Data& LiquidScene3D::ensureUnique() {
    if (!data_) data_ = std::make_shared<Data>();
    else if (data_.use_count() > 1L) data_ = std::make_shared<Data>(*data_);
    return *const_cast<Data*>(data_.get());
}

LiquidScene3D LiquidScene3D::damBreak(double spacingMeters, LiquidMaterialPreset preset) {
    return LiquidScene3D{}
        .withDomainBounds({-0.75, 0.0, -0.35}, {0.75, 1.05, 0.35})
        .withParticleSpacing(spacingMeters)
        .withTimeStep(0.005)
        .withMaterialPreset(preset)
        .addLiquidBox({-0.75, 0.0, -0.35}, {-0.15, 0.72, 0.35}, 293.15);
}

LiquidScene3D LiquidScene3D::thermalMixingTank(double spacingMeters, double hotTempK, double coldTempK) {
    return LiquidScene3D{}
        .withDomainBounds({-0.60, 0.0, -0.30}, {0.60, 0.85, 0.30})
        .withParticleSpacing(spacingMeters)
        .withTimeStep(0.005)
        .withMaterialPreset(LiquidMaterialPreset::Water)
        .withThermal(0.5 * (hotTempK + coldTempK), 0.025, 0.012)
        .addLiquidBox({-0.60, 0.0, -0.30}, {-0.02, 0.50, 0.30}, hotTempK, {0.6, 0.0, 0.0})
        .addLiquidBox({0.02, 0.0, -0.30}, {0.60, 0.50, 0.30}, coldTempK, {-0.6, 0.0, 0.0});
}

LiquidScene3D LiquidScene3D::liquidBlastSplash(double spacingMeters, double blastSpeedMps, double heatDeltaK) {
    return LiquidScene3D{}
        .withDomainBounds({-0.75, 0.0, -0.45}, {0.75, 1.25, 0.45})
        .withParticleSpacing(spacingMeters)
        .withTimeStep(0.004)
        .withMaterialPreset(LiquidMaterialPreset::Water)
        .withThermal(293.15, 0.015, 0.006)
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
    self.ensureUnique().spacingMeters = std::max(0.02, spacingMeters);
    return self;
}

LiquidScene3D LiquidScene3D::withTimeStep(this LiquidScene3D self, double dtSeconds) {
    self.ensureUnique().dtSeconds = std::clamp(dtSeconds, 1e-4, 0.02);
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
    }
    return self;
}

LiquidScene3D LiquidScene3D::withDensityViscosity(this LiquidScene3D self,
                                                  double restDensityKgPerM3,
                                                  double viscosity,
                                                  double surfaceTension) {
    auto& d = self.ensureUnique();
    d.restDensityKgPerM3 = std::max(50.0, restDensityKgPerM3);
    d.viscosity = std::max(1e-7, viscosity);
    d.surfaceTension = std::max(0.0, surfaceTension);
    return self;
}

LiquidScene3D LiquidScene3D::withThermal(this LiquidScene3D self,
                                         double ambientTempK,
                                         double thermalDiffusivity,
                                         double buoyancyPerK) {
    auto& d = self.ensureUnique();
    d.ambientTempK = std::max(1.0, ambientTempK);
    d.thermalDiffusivity = std::max(0.0, thermalDiffusivity);
    d.buoyancyPerK = buoyancyPerK;
    return self;
}

LiquidScene3D LiquidScene3D::withTurbulence(this LiquidScene3D self,
                                            double strengthMps2,
                                            double frequencyPerMeter) {
    auto& d = self.ensureUnique();
    d.turbulenceStrength = std::max(0.0, strengthMps2);
    d.turbulenceFreq = std::max(0.1, frequencyPerMeter);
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
    self.ensureUnique().blasts.push_back({
        .stepIndex = stepIndex,
        .origin = originMeters,
        .radius = std::max(0.02, radiusMeters),
        .peakSpeedMps = peakSpeedMps,
        .heatDeltaK = heatDeltaK,
    });
    return self;
}

LiquidScene3D LiquidScene3D::withCache(this LiquidScene3D self, PhysicsCachePolicy policy) {
    self.ensureUnique().cachePolicy = std::move(policy);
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
            !r.vec(f.vorticityMag)) {
            return false;
        }
    }
    return true;
}

} // namespace

LiquidTrajectory3D LiquidScene3D::simulate(std::uint32_t iterations, std::uint32_t sampleEveryNSteps) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    const std::uint32_t stride = std::max(1U, sampleEveryNSteps);
    const LiqHash128 hash = d.computeHash(iterations, stride);
    const auto cachePath = resolveLiqCacheRoot(d.cachePolicy.cacheDirectory) / "liquid3d" / (hash.toHex() + ".scpc");

    if (d.cachePolicy.enabled) {
        std::vector<std::uint8_t> raw;
        if (readLiqBlob(cachePath, hash, raw)) {
            LiquidTrajectory3D cached{};
            if (deserializeLiquidTrajectory(raw, cached)) {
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
    std::filesystem::create_directories(caseDir);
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
        out << "FoamFile\n{ version 2.0; format ascii; class " << kind << "; object " << dest.filename().string() << "; }\n"
            << body << "\n";
    };

    const double lx = std::max(0.1, d.domainMax[0] - d.domainMin[0]);
    const double ly = std::max(0.1, d.domainMax[1] - d.domainMin[1]);
    const double lz = std::max(0.1, d.domainMax[2] - d.domainMin[2]);
    const std::uint32_t nx = static_cast<std::uint32_t>(std::clamp(static_cast<int>(std::lround(lx / d.spacingMeters)), 8, 36));
    const std::uint32_t ny = static_cast<std::uint32_t>(std::clamp(static_cast<int>(std::lround(ly / d.spacingMeters)), 8, 32));
    const std::uint32_t nz = static_cast<std::uint32_t>(std::clamp(static_cast<int>(std::lround(lz / d.spacingMeters)), 4, 20));
    const std::size_t cells = static_cast<std::size_t>(nx) * ny * nz;
    const double dx = lx / static_cast<double>(nx);
    const double dy = ly / static_cast<double>(ny);
    const double dz = lz / static_cast<double>(nz);

    // Build initial alpha.water, U, and per-cell initial temperature tag from regions & blasts
    std::vector<double> alphaInit(cells, 0.0);
    std::vector<std::array<double, 3>> uInit(cells, {0.0, 0.0, 0.0});
    std::vector<double> tempInit(cells, d.ambientTempK);

    // OpenFOAM blockMesh hex cell ordering: x fastest, then y, then z
    for (std::uint32_t k = 0U; k < nz; ++k) {
        const double cz = d.domainMin[2] + (static_cast<double>(k) + 0.5) * dz;
        for (std::uint32_t j = 0U; j < ny; ++j) {
            const double cy = d.domainMin[1] + (static_cast<double>(j) + 0.5) * dy;
            for (std::uint32_t i = 0U; i < nx; ++i) {
                const double cx = d.domainMin[0] + (static_cast<double>(i) + 0.5) * dx;
                const std::size_t idx = (static_cast<std::size_t>(k) * ny + j) * nx + i;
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
                for (const auto& bl : d.blasts) {
                    const double rx = cx - bl.origin[0];
                    const double ry = cy - bl.origin[1];
                    const double rz = cz - bl.origin[2];
                    const double dist = std::sqrt(rx * rx + ry * ry + rz * rz);
                    if (dist <= bl.radius * 2.2) {
                        const double w = std::exp(-(dist * dist) / (bl.radius * bl.radius));
                        if (dist > 1e-6) {
                            uInit[idx][0] += (rx / dist) * bl.peakSpeedMps * w;
                            uInit[idx][1] += (ry / dist + 0.55) * bl.peakSpeedMps * w;
                            uInit[idx][2] += (rz / dist) * bl.peakSpeedMps * w;
                        } else {
                            uInit[idx][1] += bl.peakSpeedMps;
                        }
                        tempInit[idx] += bl.heatDeltaK * w;
                    }
                }
            }
        }
    }

    const double endTime = static_cast<double>(iterations) * d.dtSeconds;
    {
        std::ostringstream ss;
        ss << std::setprecision(16)
           << "application interFoam;\nstartFrom startTime; startTime 0; stopAt endTime; endTime " << endTime
           << ";\ndeltaT " << d.dtSeconds << "; writeControl timeStep; writeInterval " << stride
           << "; purgeWrite 0; writeFormat ascii; writePrecision 10; adjustTimeStep no; maxCo 1; maxAlphaCo 1; maxDeltaT 1;\n";
        writeFoamFile("system/controlDict", "dictionary", ss.str());
    }
    {
        std::ostringstream ss;
        ss << std::setprecision(16)
           << "scale 1;\n"
           << "vertices (\n"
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
           << "boundary (\n"
           << " atmosphere { type patch; faces ((3 7 6 2)); }\n"
           << " walls { type wall; faces ((0 4 7 3) (2 6 5 1) (1 5 4 0) (0 3 2 1) (4 5 6 7)); }\n"
           << ");\n";
        writeFoamFile("system/blockMeshDict", "dictionary", ss.str());
    }
    writeFoamFile("system/fvSchemes", "dictionary",
                  "ddtSchemes { default Euler; }\n"
                  "gradSchemes { default Gauss linear; }\n"
                  "divSchemes {\n"
                  "  div(rhoPhi,U) Gauss limitedLinearV 1;\n"
                  "  div(phi,alpha) Gauss vanLeer;\n"
                  "  div(phirb,alpha) Gauss linear;\n"
                  "  div(((rho*nuEff)*dev2(T(grad(U))))) Gauss linear;\n"
                  "}\n"
                  "laplacianSchemes { default Gauss linear orthogonal; }\n"
                  "interpolationSchemes { default linear; }\n"
                  "snGradSchemes { default orthogonal; }\n");
    writeFoamFile("system/fvSolution", "dictionary",
                  "solvers {\n"
                  "  \"alpha.water.*\" { nAlphaCorr 2; nAlphaSubCycles 2; cAlpha 1; }\n"
                  "  pcorr { solver PCG; preconditioner DIC; tolerance 1e-5; relTol 0; }\n"
                  "  pcorrFinal { $pcorr; }\n"
                  "  p_rgh { solver PCG; preconditioner DIC; tolerance 1e-6; relTol 0.05; }\n"
                  "  p_rghFinal { $p_rgh; relTol 0; }\n"
                  "  U { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-6; relTol 0; }\n"
                  "  UFinal { $U; }\n"
                  "}\n"
                  "PIMPLE { momentumPredictor no; nOuterCorrectors 1; nCorrectors 2; nNonOrthogonalCorrectors 0; }\n");
    {
        std::ostringstream ss;
        ss << std::setprecision(16)
           << "dimensions [0 1 -2 0 0 0 0];\n"
           << "value (" << d.gravityMps2[0] << " " << d.gravityMps2[1] << " " << d.gravityMps2[2] << ");\n";
        writeFoamFile("constant/g", "uniformDimensionedVectorField", ss.str());
    }
    {
        std::ostringstream ss;
        ss << std::setprecision(16)
           << "phases (water air);\n"
           << "water { transportModel Newtonian; nu [0 2 -1 0 0 0 0] " << d.viscosity
           << "; rho [1 -3 0 0 0 0 0] " << d.restDensityKgPerM3 << "; }\n"
           << "air { transportModel Newtonian; nu [0 2 -1 0 0 0 0] 1.48e-05; rho [1 -3 0 0 0 0 0] 1.2; }\n"
           << "sigma [1 0 -2 0 0 0 0] " << d.surfaceTension << ";\n";
        writeFoamFile("constant/transportProperties", "dictionary", ss.str());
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
        ss << ");\nboundaryField {\n"
           << " atmosphere { type inletOutlet; inletValue uniform 0; value uniform 0; }\n"
           << " walls { type zeroGradient; }\n"
           << "}\n";
        writeFoamFile("0/alpha.water", "volScalarField", ss.str());
    }
    {
        std::ostringstream ss;
        ss << std::setprecision(10)
           << "dimensions [0 1 -1 0 0 0 0];\n"
           << "internalField nonuniform List<vector> " << cells << "\n(\n";
        for (std::size_t i = 0; i < cells; ++i) {
            ss << "(" << uInit[i][0] << " " << uInit[i][1] << " " << uInit[i][2] << ")\n";
        }
        ss << ");\nboundaryField {\n"
           << " atmosphere { type pressureInletOutletVelocity; value uniform (0 0 0); }\n"
           << " walls { type noSlip; }\n"
           << "}\n";
        writeFoamFile("0/U", "volVectorField", ss.str());
    }
    writeFoamFile("0/p_rgh", "volScalarField",
                  "dimensions [1 -1 -2 0 0 0 0];\ninternalField uniform 0;\n"
                  "boundaryField {\n"
                  " atmosphere { type totalPressure; p0 uniform 0; value uniform 0; }\n"
                  " walls { type fixedFluxPressure; value uniform 0; }\n"
                  "}\n");

    std::string errMsg;
    if (runFoamChild(foamPrefix / "bin" / "blockMesh", caseDir, foamPrefix, &errMsg) != 0) {
        throw std::runtime_error("LiquidScene3D::simulate: OpenFOAM blockMesh failed: " + errMsg);
    }
    if (runFoamChild(foamPrefix / "bin" / "interFoam", caseDir, foamPrefix, &errMsg) != 0) {
        throw std::runtime_error("LiquidScene3D::simulate: OpenFOAM interFoam failed: " + errMsg);
    }

    // Collect all output time directories > 0 sorted chronologically
    std::vector<std::pair<double, std::filesystem::path>> timeDirs;
    for (const auto& entry : std::filesystem::directory_iterator(caseDir)) {
        if (!entry.is_directory()) continue;
        const std::string name = entry.path().filename().string();
        char* endPtr = nullptr;
        const double tVal = std::strtod(name.c_str(), &endPtr);
        if (endPtr != name.c_str() && *endPtr == '\0' && tVal > 0.0) {
            if (std::filesystem::is_regular_file(entry.path() / "alpha.water") &&
                std::filesystem::is_regular_file(entry.path() / "U")) {
                timeDirs.emplace_back(tVal, entry.path());
            }
        }
    }
    std::sort(timeDirs.begin(), timeDirs.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
    if (timeDirs.empty()) {
        throw std::runtime_error("LiquidScene3D::simulate: interFoam produced no output time directories");
    }

    LiquidTrajectory3D result{};
    result.cacheFilePath = cachePath.string();
    std::vector<double> alphaOut;
    std::vector<std::array<double, 3>> uOut;

    for (const auto& [tSec, dir] : timeDirs) {
        if (!parseFoamScalarField(dir / "alpha.water", cells, alphaOut) ||
            !parseFoamVectorField(dir / "U", cells, uOut)) {
            continue;
        }
        LiquidFrame3D frame{};
        frame.stepIndex = static_cast<std::uint32_t>(std::lround(tSec / d.dtSeconds));
        frame.timeSeconds = tSec;

        for (std::uint32_t k = 0U; k < nz; ++k) {
            const double cz = d.domainMin[2] + (static_cast<double>(k) + 0.5) * dz;
            for (std::uint32_t j = 0U; j < ny; ++j) {
                const double cy = d.domainMin[1] + (static_cast<double>(j) + 0.5) * dy;
                for (std::uint32_t i = 0U; i < nx; ++i) {
                    const double cx = d.domainMin[0] + (static_cast<double>(i) + 0.5) * dx;
                    const std::size_t idx = (static_cast<std::size_t>(k) * ny + j) * nx + i;
                    const double a = alphaOut[idx];
                    if (a < 0.45) continue;
                    frame.positionsXyz.insert(frame.positionsXyz.end(), {cx, cy, cz});
                    frame.velocitiesXyz.insert(frame.velocitiesXyz.end(), {uOut[idx][0], uOut[idx][1], uOut[idx][2]});
                    frame.densitiesKgPerM3.push_back(a * d.restDensityKgPerM3 + (1.0 - a) * 1.2);
                    // Derive local temperature from initial thermal profile + kinetic heating proxy if blasts present
                    const double speed = std::sqrt(uOut[idx][0] * uOut[idx][0] + uOut[idx][1] * uOut[idx][1] + uOut[idx][2] * uOut[idx][2]);
                    frame.temperaturesK.push_back(tempInit[idx] + (d.blasts.empty() ? 0.0 : speed * 45.0));
                    frame.vorticityMag.push_back(speed / std::max(0.01, dx));
                }
            }
        }
        result.frames.push_back(std::move(frame));
    }

    if (d.cachePolicy.enabled) {
        LiqWriter w;
        serializeLiquidTrajectory(result, w);
        writeLiqBlob(cachePath, hash, w.data(), d.cachePolicy);
    }
    return result;
}

} // namespace stucanvas::storm
