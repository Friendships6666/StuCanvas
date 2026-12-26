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
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <sys/wait.h>
#include <unistd.h>
#include <unordered_map>
#include <vector>

module stucanvas.storm;

namespace stucanvas::storm {

namespace {

constexpr std::uint32_t kFeaMagic = 0x53434645U; // "SCFE"
constexpr std::uint32_t kFeaVersion = 2U;

struct FeaCacheHeader {
    std::uint32_t magic{kFeaMagic};
    std::uint32_t version{kFeaVersion};
    std::uint32_t flags{0};
    std::uint32_t reserved{0};
    std::uint64_t hashLo{0};
    std::uint64_t hashHi{0};
    std::uint64_t rawBytes{0};
    std::uint64_t compressedBytes{0};
};

struct FeaHash128 {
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

class FeaHasher {
public:
    FeaHasher() : state_(XXH3_createState()) {
        if (state_ == nullptr) throw std::runtime_error("stucanvas.storm: XXH3_createState failed");
        XXH3_128bits_reset(state_);
    }
    ~FeaHasher() {
        if (state_ != nullptr) XXH3_freeState(state_);
    }
    FeaHasher(const FeaHasher&) = delete;
    FeaHasher& operator=(const FeaHasher&) = delete;

    void bytes(const void* data, std::size_t n) noexcept {
        if (data != nullptr && n > 0U) XXH3_128bits_update(state_, data, n);
    }
    template <typename T>
    void pod(const T& v) noexcept { bytes(&v, sizeof(T)); }
    template <typename T>
    void vec(const std::vector<T>& v) noexcept {
        const std::uint64_t n = static_cast<std::uint64_t>(v.size());
        pod(n);
        if (!v.empty()) bytes(v.data(), v.size() * sizeof(T));
    }
    [[nodiscard]] FeaHash128 finish() const noexcept {
        const XXH128_hash_t d = XXH3_128bits_digest(state_);
        return {.lo = d.low64, .hi = d.high64};
    }

private:
    XXH3_state_t* state_{nullptr};
};

class FeaWriter {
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

class FeaReader {
public:
    explicit FeaReader(std::span<const std::uint8_t> d) noexcept : data_(d) {}
    template <typename T>
    [[nodiscard]] bool pod(T& out) noexcept {
        if (off_ + sizeof(T) > data_.size()) return false;
        std::memcpy(&out, data_.data() + off_, sizeof(T));
        off_ += sizeof(T);
        return true;
    }
    template <typename T>
    [[nodiscard]] bool vec(std::vector<T>& out) {
        std::uint64_t n = 0;
        if (!pod(n) || n > (256ULL * 1024ULL * 1024ULL)) return false;
        const std::size_t bytes = static_cast<std::size_t>(n) * sizeof(T);
        if (off_ + bytes > data_.size()) return false;
        out.resize(static_cast<std::size_t>(n));
        if (bytes > 0U) {
            std::memcpy(out.data(), data_.data() + off_, bytes);
            off_ += bytes;
        }
        return true;
    }

private:
    std::span<const std::uint8_t> data_{};
    std::size_t off_{0};
};

std::filesystem::path findCalculixPrefix() {
    std::error_code ec;
#ifdef STUCANVAS_CALCULIX_PREFIX
    const std::filesystem::path p(STUCANVAS_CALCULIX_PREFIX);
    if (std::filesystem::is_regular_file(p / "bin" / "ccx", ec)) return p;
#endif
#ifdef STUCANVAS_SOURCE_DIR
    const std::filesystem::path p2 =
        std::filesystem::path(STUCANVAS_SOURCE_DIR) / "third_party" / "physics_deps" / "calculix" / "usr";
    if (std::filesystem::is_regular_file(p2 / "bin" / "ccx", ec)) return p2;
#endif
    return {};
}

int runCalculixChild(const std::filesystem::path& ccxPrefix,
                     const std::filesystem::path& workDir,
                     const std::string& jobName) {
    const pid_t pid = ::fork();
    if (pid < 0) return -1;
    if (pid == 0) {
        if (::chdir(workDir.c_str()) != 0) ::_exit(126);
        const std::string libDir =
            (ccxPrefix / "lib" / "x86_64-linux-gnu").string() + ":" + (ccxPrefix / "lib").string();
        ::setenv("LD_LIBRARY_PATH", libDir.c_str(), 1);
        ::setenv("OMP_NUM_THREADS", "4", 1);
        if (std::freopen("/dev/null", "w", stdout) == nullptr) {}
        if (std::freopen("/dev/null", "w", stderr) == nullptr) {}
        std::string exeStr = (ccxPrefix / "bin" / "ccx").string();
        std::string flagStr = "-i";
        std::string jobCopy = jobName;
        char* argv[4]{exeStr.data(), flagStr.data(), jobCopy.data(), nullptr};
        ::execv(exeStr.c_str(), argv);
        ::_exit(127);
    }
    int status = 0;
    if (::waitpid(pid, &status, 0) < 0) return -1;
    return (WIFEXITED(status) && WEXITSTATUS(status) == 0) ? 0 : 1;
}

double parseFixedFloat(const std::string& line, std::size_t pos, std::size_t width) noexcept {
    if (pos >= line.size()) return 0.0;
    const std::string sub = line.substr(pos, std::min(width, line.size() - pos));
    char* endPtr = nullptr;
    const double val = std::strtod(sub.c_str(), &endPtr);
    return (endPtr != sub.c_str() && std::isfinite(val)) ? val : 0.0;
}

bool readFeaBlob(const std::filesystem::path& path, const FeaHash128& hash, std::vector<std::uint8_t>& outRaw) {
    std::error_code ec;
    if (!std::filesystem::is_regular_file(path, ec)) return false;
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    FeaCacheHeader hdr{};
    if (!in.read(reinterpret_cast<char*>(&hdr), sizeof(hdr))) return false;
    if (hdr.magic != kFeaMagic || hdr.version != kFeaVersion ||
        hdr.hashLo != hash.lo || hdr.hashHi != hash.hi ||
        hdr.rawBytes > (512ULL * 1024ULL * 1024ULL) ||
        hdr.compressedBytes > (512ULL * 1024ULL * 1024ULL)) {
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
        if (ZSTD_isError(dec) || dec != outRaw.size()) return false;
    } else {
        outRaw = std::move(comp);
    }
    std::filesystem::last_write_time(path, std::filesystem::file_time_type::clock::now(), ec);
    return true;
}

void writeFeaBlob(const std::filesystem::path& path,
                  const FeaHash128& hash,
                  const std::vector<std::uint8_t>& raw,
                  const PhysicsCachePolicy& policy) {
    static std::atomic<std::uint64_t> tmpSeq{0};
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);

    const std::size_t bound = ZSTD_compressBound(raw.size());
    std::vector<std::uint8_t> comp(bound);
    const int lvl = std::clamp(policy.zstdCompressionLevel, 1, 19);
    const std::size_t cSize = ZSTD_compress(comp.data(), comp.size(), raw.data(), raw.size(), lvl);

    FeaCacheHeader hdr{};
    hdr.hashLo = hash.lo;
    hdr.hashHi = hash.hi;
    hdr.rawBytes = static_cast<std::uint64_t>(raw.size());
    const std::uint8_t* ptr = raw.data();
    std::size_t sz = raw.size();
    if (!ZSTD_isError(cSize) && cSize < raw.size()) {
        hdr.flags = 1U;
        hdr.compressedBytes = static_cast<std::uint64_t>(cSize);
        ptr = comp.data();
        sz = cSize;
    } else {
        hdr.flags = 0U;
        hdr.compressedBytes = static_cast<std::uint64_t>(raw.size());
    }

    const std::filesystem::path tmp =
        path.string() + ".tmp." + std::to_string(static_cast<unsigned long long>(::getpid())) +
        "." + std::to_string(tmpSeq.fetch_add(1U, std::memory_order_relaxed));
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
    if (policy.autoPruneOnWrite) (void)prunePhysicsCache(policy);
}

void serializeFeaResult(const FeaResult3D& r, FeaWriter& w) {
    w.vec(r.restPositionsXyz);
    w.vec(r.displacementsMeters);
    w.vec(r.vonMisesPa);
    w.vec(r.stressTensorPa);
    w.vec(r.surfaceTriIndices);
    w.vec(r.tetIndices);
    w.vec(r.eigenFrequenciesHz);
    w.vec(r.bucklingLoadFactors);
    w.pod(r.maxDisplacementMeters);
    w.pod(r.maxVonMisesPa);
    w.pod(r.minSafetyFactor);
}

bool deserializeFeaResult(std::span<const std::uint8_t> raw, FeaResult3D& r) {
    FeaReader rd(raw);
    return rd.vec(r.restPositionsXyz) && rd.vec(r.displacementsMeters) &&
           rd.vec(r.vonMisesPa) && rd.vec(r.stressTensorPa) &&
           rd.vec(r.surfaceTriIndices) && rd.vec(r.tetIndices) &&
           rd.vec(r.eigenFrequenciesHz) && rd.vec(r.bucklingLoadFactors) &&
           rd.pod(r.maxDisplacementMeters) && rd.pod(r.maxVonMisesPa) &&
           rd.pod(r.minSafetyFactor);
}

} // namespace

// ============================================================================
// Public Storm FEA APIs
// ============================================================================

bool calculixBackendAvailable() noexcept {
    return !findCalculixPrefix().empty();
}

TetMesh3D TetMesh3D::boxGrid(std::uint32_t nx,
                             std::uint32_t ny,
                             std::uint32_t nz,
                             std::array<double, 3> minMeters,
                             std::array<double, 3> maxMeters) {
    const std::uint32_t cx = std::max(1U, nx);
    const std::uint32_t cy = std::max(1U, ny);
    const std::uint32_t cz = std::max(1U, nz);
    const std::uint32_t vx = cx + 1U;
    const std::uint32_t vy = cy + 1U;
    const std::uint32_t vz = cz + 1U;

    TetMesh3D mesh{};
    mesh.nodePositionsXyz.reserve(static_cast<std::size_t>(vx) * vy * vz * 3U);
    for (std::uint32_t k = 0; k < vz; ++k) {
        const double z = minMeters[2] + (maxMeters[2] - minMeters[2]) * (static_cast<double>(k) / cz);
        for (std::uint32_t j = 0; j < vy; ++j) {
            const double y = minMeters[1] + (maxMeters[1] - minMeters[1]) * (static_cast<double>(j) / cy);
            for (std::uint32_t i = 0; i < vx; ++i) {
                const double x = minMeters[0] + (maxMeters[0] - minMeters[0]) * (static_cast<double>(i) / cx);
                mesh.nodePositionsXyz.push_back(x);
                mesh.nodePositionsXyz.push_back(y);
                mesh.nodePositionsXyz.push_back(z);
            }
        }
    }

    auto nid = [&](std::uint32_t i, std::uint32_t j, std::uint32_t k) -> std::uint32_t {
        return (k * vy + j) * vx + i;
    };

    auto addPositiveTet = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c, std::uint32_t d) {
        const auto& p = mesh.nodePositionsXyz;
        const double ax = p[a * 3U], ay = p[a * 3U + 1U], az = p[a * 3U + 2U];
        const double e1x = p[b * 3U] - ax, e1y = p[b * 3U + 1U] - ay, e1z = p[b * 3U + 2U] - az;
        const double e2x = p[c * 3U] - ax, e2y = p[c * 3U + 1U] - ay, e2z = p[c * 3U + 2U] - az;
        const double e3x = p[d * 3U] - ax, e3y = p[d * 3U + 1U] - ay, e3z = p[d * 3U + 2U] - az;
        const double cx_ = e1y * e2z - e1z * e2y;
        const double cy_ = e1z * e2x - e1x * e2z;
        const double cz_ = e1x * e2y - e1y * e2x;
        const double vol6 = cx_ * e3x + cy_ * e3y + cz_ * e3z;
        if (vol6 < 0.0) std::swap(c, d);
        mesh.tetIndices.insert(mesh.tetIndices.end(), {a, b, c, d});
    };

    // 5-tetrahedra alternating parity decomposition guarantees conforming faces across cells
    mesh.tetIndices.reserve(static_cast<std::size_t>(cx) * cy * cz * 5U * 4U);
    for (std::uint32_t k = 0; k < cz; ++k) {
        for (std::uint32_t j = 0; j < cy; ++j) {
            for (std::uint32_t i = 0; i < cx; ++i) {
                const std::uint32_t v000 = nid(i, j, k);
                const std::uint32_t v100 = nid(i + 1U, j, k);
                const std::uint32_t v010 = nid(i, j + 1U, k);
                const std::uint32_t v110 = nid(i + 1U, j + 1U, k);
                const std::uint32_t v001 = nid(i, j, k + 1U);
                const std::uint32_t v101 = nid(i + 1U, j, k + 1U);
                const std::uint32_t v011 = nid(i, j + 1U, k + 1U);
                const std::uint32_t v111 = nid(i + 1U, j + 1U, k + 1U);

                if (((i + j + k) & 1U) == 0U) {
                    addPositiveTet(v000, v100, v110, v101);
                    addPositiveTet(v000, v110, v010, v011);
                    addPositiveTet(v000, v011, v001, v101);
                    addPositiveTet(v111, v110, v101, v011);
                    addPositiveTet(v000, v110, v101, v011);
                } else {
                    addPositiveTet(v100, v110, v010, v111);
                    addPositiveTet(v000, v100, v010, v001);
                    addPositiveTet(v100, v101, v001, v111);
                    addPositiveTet(v010, v001, v011, v111);
                    addPositiveTet(v100, v010, v001, v111);
                }
            }
        }
    }

    auto addQuad = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c, std::uint32_t d) {
        mesh.surfaceTriIndices.insert(mesh.surfaceTriIndices.end(), {a, b, c, a, c, d});
    };
    for (std::uint32_t j = 0; j < cy; ++j) {
        for (std::uint32_t i = 0; i < cx; ++i) {
            addQuad(nid(i, j, 0U), nid(i, j + 1U, 0U), nid(i + 1U, j + 1U, 0U), nid(i + 1U, j, 0U));
            addQuad(nid(i, j, cz), nid(i + 1U, j, cz), nid(i + 1U, j + 1U, cz), nid(i, j + 1U, cz));
        }
    }
    for (std::uint32_t k = 0; k < cz; ++k) {
        for (std::uint32_t i = 0; i < cx; ++i) {
            addQuad(nid(i, 0U, k), nid(i + 1U, 0U, k), nid(i + 1U, 0U, k + 1U), nid(i, 0U, k + 1U));
            addQuad(nid(i, cy, k), nid(i, cy, k + 1U), nid(i + 1U, cy, k + 1U), nid(i + 1U, cy, k));
        }
    }
    for (std::uint32_t k = 0; k < cz; ++k) {
        for (std::uint32_t j = 0; j < cy; ++j) {
            addQuad(nid(0U, j, k), nid(0U, j, k + 1U), nid(0U, j + 1U, k + 1U), nid(0U, j + 1U, k));
            addQuad(nid(cx, j, k), nid(cx, j + 1U, k), nid(cx, j + 1U, k + 1U), nid(cx, j, k + 1U));
        }
    }
    return mesh;
}

FeaMaterialDesc makeFeaMaterial(FeaMaterialPreset preset) noexcept {
    switch (preset) {
        case FeaMaterialPreset::SteelA36:
            return {.kind = FeaMaterialKind::ElastoplasticJ2, .youngsModulusPa = 200.0e9, .poissonsRatio = 0.26, .densityKgPerM3 = 7850.0, .yieldStressPa = 250.0e6, .hardeningModulusPa = 1.5e9, .thermalExpansionPerK = 12.0e-6};
        case FeaMaterialPreset::Aluminum6061:
            return {.kind = FeaMaterialKind::ElastoplasticJ2, .youngsModulusPa = 68.9e9, .poissonsRatio = 0.33, .densityKgPerM3 = 2700.0, .yieldStressPa = 276.0e6, .hardeningModulusPa = 8.0e8, .thermalExpansionPerK = 23.6e-6};
        case FeaMaterialPreset::TitaniumTi6Al4V:
            return {.kind = FeaMaterialKind::ElastoplasticJ2, .youngsModulusPa = 113.8e9, .poissonsRatio = 0.342, .densityKgPerM3 = 4430.0, .yieldStressPa = 880.0e6, .hardeningModulusPa = 2.0e9, .thermalExpansionPerK = 8.6e-6};
        case FeaMaterialPreset::ConcreteC30:
            return {.kind = FeaMaterialKind::LinearElastic, .youngsModulusPa = 33.0e9, .poissonsRatio = 0.20, .densityKgPerM3 = 2400.0, .yieldStressPa = 30.0e6, .thermalExpansionPerK = 10.0e-6};
        case FeaMaterialPreset::AbsPlastic:
            return {.kind = FeaMaterialKind::ElastoplasticJ2, .youngsModulusPa = 2.3e9, .poissonsRatio = 0.35, .densityKgPerM3 = 1040.0, .yieldStressPa = 42.0e6, .hardeningModulusPa = 1.2e8, .thermalExpansionPerK = 80.0e-6};
        case FeaMaterialPreset::SiliconeRubber:
            return {.kind = FeaMaterialKind::HyperelasticNeoHookean, .youngsModulusPa = 3.0e6, .poissonsRatio = 0.48, .densityKgPerM3 = 1150.0, .yieldStressPa = 6.0e6, .mooneyC10Pa = 0.5e6, .mooneyC01Pa = 0.1e6, .mooneyD1PerPa = 8.0e-8, .thermalExpansionPerK = 250.0e-6};
    }
    return {};
}

std::vector<double> FeaResult3D::deformedPositionsXyz(double deformationScale) const {
    std::vector<double> out = restPositionsXyz;
    const std::size_t n = std::min(out.size(), displacementsMeters.size());
    for (std::size_t i = 0; i < n; ++i) {
        out[i] += displacementsMeters[i] * deformationScale;
    }
    return out;
}

struct FeaScene3D::Data {
    TetMesh3D mesh{};
    FeaMaterialDesc material{};
    FeaAnalysisKind analysis{FeaAnalysisKind::StaticLinear};
    std::array<double, 3> gravityMps2{0.0, 0.0, 0.0};
    struct BoxRegion {
        std::array<double, 3> minMeters{};
        std::array<double, 3> maxMeters{};
    };
    struct ForceRegion {
        std::array<double, 3> minMeters{};
        std::array<double, 3> maxMeters{};
        std::array<double, 3> totalForceN{};
    };
    struct DispRegion {
        std::array<double, 3> minMeters{};
        std::array<double, 3> maxMeters{};
        std::array<double, 3> displacementMeters{};
    };
    std::vector<BoxRegion> fixedBoxes{};
    std::vector<ForceRegion> forceBoxes{};
    std::vector<DispRegion> dispBoxes{};
    double temperatureDeltaK{0.0};
    bool quadraticElements{true}; // C3D10 quadratic tets eliminate C3D4 shear locking!
    std::uint32_t modalCount{6U};
    PhysicsCachePolicy cachePolicy{};

    [[nodiscard]] FeaHash128 computeHash() const {
        FeaHasher h;
        h.pod(kFeaVersion);
        h.vec(mesh.nodePositionsXyz);
        h.vec(mesh.tetIndices);
        h.pod(material.kind);
        h.pod(material.youngsModulusPa);
        h.pod(material.poissonsRatio);
        h.pod(material.densityKgPerM3);
        h.pod(material.yieldStressPa);
        h.pod(material.hardeningModulusPa);
        h.pod(material.mooneyC10Pa);
        h.pod(material.mooneyC01Pa);
        h.pod(material.mooneyD1PerPa);
        h.pod(material.thermalExpansionPerK);
        h.pod(analysis);
        h.pod(gravityMps2);
        h.pod(temperatureDeltaK);
        h.pod(quadraticElements);
        h.pod(modalCount);
        const std::uint64_t fb = static_cast<std::uint64_t>(fixedBoxes.size());
        h.pod(fb);
        for (const auto& b : fixedBoxes) {
            h.pod(b.minMeters);
            h.pod(b.maxMeters);
        }
        const std::uint64_t lb = static_cast<std::uint64_t>(forceBoxes.size());
        h.pod(lb);
        for (const auto& f : forceBoxes) {
            h.pod(f.minMeters);
            h.pod(f.maxMeters);
            h.pod(f.totalForceN);
        }
        const std::uint64_t db = static_cast<std::uint64_t>(dispBoxes.size());
        h.pod(db);
        for (const auto& dr : dispBoxes) {
            h.pod(dr.minMeters);
            h.pod(dr.maxMeters);
            h.pod(dr.displacementMeters);
        }
        return h.finish();
    }
};

FeaScene3D::FeaScene3D() : data_(std::make_shared<Data>()) {}

FeaScene3D::Data& FeaScene3D::ensureUnique() {
    if (!data_) data_ = std::make_shared<Data>();
    else if (data_.use_count() > 1L) data_ = std::make_shared<Data>(*data_);
    return *const_cast<Data*>(data_.get());
}

FeaScene3D FeaScene3D::withTetMesh(this FeaScene3D self, TetMesh3D mesh) {
    self.ensureUnique().mesh = std::move(mesh);
    return self;
}

FeaScene3D FeaScene3D::withBoxMesh(this FeaScene3D self,
                                   std::uint32_t nx,
                                   std::uint32_t ny,
                                   std::uint32_t nz,
                                   std::array<double, 3> minMeters,
                                   std::array<double, 3> maxMeters) {
    self.ensureUnique().mesh = TetMesh3D::boxGrid(nx, ny, nz, minMeters, maxMeters);
    return self;
}

FeaScene3D FeaScene3D::withMaterial(this FeaScene3D self, FeaMaterialDesc material) {
    self.ensureUnique().material = material;
    return self;
}

FeaScene3D FeaScene3D::withMaterialPreset(this FeaScene3D self, FeaMaterialPreset preset) {
    self.ensureUnique().material = makeFeaMaterial(preset);
    return self;
}

FeaScene3D FeaScene3D::withAnalysis(this FeaScene3D self, FeaAnalysisKind kind) {
    self.ensureUnique().analysis = kind;
    return self;
}

FeaScene3D FeaScene3D::withGravity(this FeaScene3D self, std::array<double, 3> gravityMps2) {
    self.ensureUnique().gravityMps2 = gravityMps2;
    return self;
}

FeaScene3D FeaScene3D::withFixedBox(this FeaScene3D self,
                                    std::array<double, 3> minMeters,
                                    std::array<double, 3> maxMeters) {
    self.ensureUnique().fixedBoxes.push_back({.minMeters = minMeters, .maxMeters = maxMeters});
    return self;
}

FeaScene3D FeaScene3D::withForceBox(this FeaScene3D self,
                                    std::array<double, 3> minMeters,
                                    std::array<double, 3> maxMeters,
                                    std::array<double, 3> totalForceN) {
    self.ensureUnique().forceBoxes.push_back({
        .minMeters = minMeters,
        .maxMeters = maxMeters,
        .totalForceN = totalForceN,
    });
    return self;
}

FeaScene3D FeaScene3D::withDisplacementBox(this FeaScene3D self,
                                           std::array<double, 3> minMeters,
                                           std::array<double, 3> maxMeters,
                                           std::array<double, 3> displacementMeters) {
    self.ensureUnique().dispBoxes.push_back({
        .minMeters = minMeters,
        .maxMeters = maxMeters,
        .displacementMeters = displacementMeters,
    });
    return self;
}

FeaScene3D FeaScene3D::withTemperatureDelta(this FeaScene3D self, double deltaTKelvin) {
    self.ensureUnique().temperatureDeltaK = deltaTKelvin;
    return self;
}

FeaScene3D FeaScene3D::withQuadraticElements(this FeaScene3D self, bool enabled) {
    self.ensureUnique().quadraticElements = enabled;
    return self;
}

FeaScene3D FeaScene3D::withModalCount(this FeaScene3D self, std::uint32_t numModes) {
    self.ensureUnique().modalCount = std::max(1U, numModes);
    return self;
}

FeaScene3D FeaScene3D::withCache(this FeaScene3D self, PhysicsCachePolicy policy) {
    self.ensureUnique().cachePolicy = std::move(policy);
    return self;
}

std::string FeaScene3D::contentHashHex() const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    return d.computeHash().toHex();
}

FeaResult3D FeaScene3D::solve() const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    if (d.mesh.empty()) {
        throw std::invalid_argument("FeaScene3D::solve: empty tetrahedral mesh");
    }

    const FeaHash128 hash = d.computeHash();
    const std::filesystem::path cacheRoot = d.cachePolicy.cacheDirectory.empty()
                                                ? std::filesystem::path(defaultPhysicsCacheDir())
                                                : std::filesystem::path(d.cachePolicy.cacheDirectory);
    const std::filesystem::path cachePath = cacheRoot / "fea3d" / (hash.toHex() + ".scpc");

    if (d.cachePolicy.enabled) {
        std::vector<std::uint8_t> raw;
        if (readFeaBlob(cachePath, hash, raw)) {
            FeaResult3D cached{};
            if (deserializeFeaResult(raw, cached)) {
                cached.fromDiskCache = true;
                cached.cacheFilePath = cachePath.string();
                return cached;
            }
        }
    }

    const auto ccxPrefix = findCalculixPrefix();
    if (ccxPrefix.empty()) {
        throw std::runtime_error("FeaScene3D::solve: CalculiX 2.23 not found under third_party/physics_deps/calculix/usr");
    }

    static std::atomic<std::uint64_t> jobSeq{0};
    const std::filesystem::path workDir =
        std::filesystem::temp_directory_path() /
        ("stucanvas_fea_" + std::to_string(static_cast<unsigned long long>(::getpid())) + "_" +
         std::to_string(jobSeq.fetch_add(1U, std::memory_order_relaxed)));
    std::filesystem::create_directories(workDir);

    struct DirGuard {
        std::filesystem::path p;
        ~DirGuard() {
            std::error_code ec;
            std::filesystem::remove_all(p, ec);
        }
    } guard{workDir};

    const std::string jobName = "storm_fea";
    const std::size_t nCornerNodes = d.mesh.nodeCount();
    const std::size_t nTets = d.mesh.tetCount();

    // Optionally promote C3D4 -> C3D10 quadratic 10-node tetrahedra (eliminates shear locking!)
    std::vector<double> allNodePos = d.mesh.nodePositionsXyz;
    std::vector<std::array<std::uint32_t, 10>> c3d10Elems;
    if (d.quadraticElements) {
        std::unordered_map<std::uint64_t, std::uint32_t> edgeMid;
        edgeMid.reserve(nTets * 6U);
        auto getMid = [&](std::uint32_t a, std::uint32_t b) -> std::uint32_t {
            const std::uint32_t lo = std::min(a, b);
            const std::uint32_t hi = std::max(a, b);
            const std::uint64_t key = (static_cast<std::uint64_t>(lo) << 32U) | static_cast<std::uint64_t>(hi);
            const auto it = edgeMid.find(key);
            if (it != edgeMid.end()) return it->second;
            const std::uint32_t id = static_cast<std::uint32_t>(allNodePos.size() / 3U);
            allNodePos.push_back(0.5 * (allNodePos[lo * 3U + 0U] + allNodePos[hi * 3U + 0U]));
            allNodePos.push_back(0.5 * (allNodePos[lo * 3U + 1U] + allNodePos[hi * 3U + 1U]));
            allNodePos.push_back(0.5 * (allNodePos[lo * 3U + 2U] + allNodePos[hi * 3U + 2U]));
            edgeMid.emplace(key, id);
            return id;
        };
        c3d10Elems.reserve(nTets);
        for (std::size_t e = 0; e < nTets; ++e) {
            const std::uint32_t n0 = d.mesh.tetIndices[e * 4U + 0U];
            const std::uint32_t n1 = d.mesh.tetIndices[e * 4U + 1U];
            const std::uint32_t n2 = d.mesh.tetIndices[e * 4U + 2U];
            const std::uint32_t n3 = d.mesh.tetIndices[e * 4U + 3U];
            // CalculiX C3D10 ordering: 1,2,3,4 (corners), 5=(1-2), 6=(2-3), 7=(3-1), 8=(1-4), 9=(2-4), 10=(3-4)
            c3d10Elems.push_back({n0, n1, n2, n3, getMid(n0, n1), getMid(n1, n2), getMid(n2, n0), getMid(n0, n3), getMid(n1, n3), getMid(n2, n3)});
        }
    }
    const std::size_t nAllNodes = allNodePos.size() / 3U;

    // Write Abaqus/CalculiX .inp deck
    {
        std::ofstream inp(workDir / (jobName + ".inp"));
        inp << std::setprecision(12);
        inp << "*HEADING\nStuCanvas Storm Industrial FEA\n";
        inp << "*NODE, NSET=NALL\n";
        for (std::size_t i = 0; i < nAllNodes; ++i) {
            inp << (i + 1U) << ", "
                << allNodePos[i * 3U + 0U] << ", "
                << allNodePos[i * 3U + 1U] << ", "
                << allNodePos[i * 3U + 2U] << "\n";
        }
        if (d.quadraticElements) {
            inp << "*ELEMENT, TYPE=C3D10, ELSET=EALL\n";
            for (std::size_t e = 0; e < nTets; ++e) {
                const auto& el = c3d10Elems[e];
                inp << (e + 1U) << ", "
                    << (el[0] + 1U) << ", " << (el[1] + 1U) << ", " << (el[2] + 1U) << ", " << (el[3] + 1U) << ", "
                    << (el[4] + 1U) << ", " << (el[5] + 1U) << ", " << (el[6] + 1U) << ", " << (el[7] + 1U) << ", "
                    << (el[8] + 1U) << ", " << (el[9] + 1U) << "\n";
            }
        } else {
            inp << "*ELEMENT, TYPE=C3D4, ELSET=EALL\n";
            for (std::size_t e = 0; e < nTets; ++e) {
                inp << (e + 1U) << ", "
                    << (d.mesh.tetIndices[e * 4U + 0U] + 1U) << ", "
                    << (d.mesh.tetIndices[e * 4U + 1U] + 1U) << ", "
                    << (d.mesh.tetIndices[e * 4U + 2U] + 1U) << ", "
                    << (d.mesh.tetIndices[e * 4U + 3U] + 1U) << "\n";
            }
        }

        // Fixed boundary nodes (including midpoint nodes in C3D10!)
        std::vector<std::size_t> fixedNodes;
        for (std::size_t i = 0; i < nAllNodes; ++i) {
            const double x = allNodePos[i * 3U + 0U];
            const double y = allNodePos[i * 3U + 1U];
            const double z = allNodePos[i * 3U + 2U];
            for (const auto& fb : d.fixedBoxes) {
                if (x >= fb.minMeters[0] && x <= fb.maxMeters[0] &&
                    y >= fb.minMeters[1] && y <= fb.maxMeters[1] &&
                    z >= fb.minMeters[2] && z <= fb.maxMeters[2]) {
                    fixedNodes.push_back(i + 1U);
                    break;
                }
            }
        }
        if (!fixedNodes.empty()) {
            inp << "*NSET, NSET=NFIX\n";
            for (std::size_t idx = 0; idx < fixedNodes.size(); ++idx) {
                inp << fixedNodes[idx] << ((idx + 1U) % 10U == 0U || idx + 1U == fixedNodes.size() ? "\n" : ", ");
            }
        }

        // Material constitutive law
        inp << "*MATERIAL, NAME=MAT1\n";
        inp << "*DENSITY\n" << d.material.densityKgPerM3 << "\n";
        if (d.analysis == FeaAnalysisKind::ThermalMechanical || std::abs(d.temperatureDeltaK) > 1e-9) {
            inp << "*EXPANSION, ZERO=0.0\n" << d.material.thermalExpansionPerK << "\n";
        }
        switch (d.material.kind) {
            case FeaMaterialKind::LinearElastic:
                inp << "*ELASTIC\n" << d.material.youngsModulusPa << ", " << d.material.poissonsRatio << "\n";
                break;
            case FeaMaterialKind::ElastoplasticJ2:
                inp << "*ELASTIC\n" << d.material.youngsModulusPa << ", " << d.material.poissonsRatio << "\n";
                inp << "*PLASTIC\n"
                    << d.material.yieldStressPa << ", 0.0\n"
                    << (d.material.yieldStressPa + d.material.hardeningModulusPa * 0.2) << ", 0.2\n";
                break;
            case FeaMaterialKind::HyperelasticNeoHookean:
                inp << "*HYPERELASTIC, NEO HOOKE\n"
                    << d.material.mooneyC10Pa << ", " << d.material.mooneyD1PerPa << "\n";
                break;
            case FeaMaterialKind::HyperelasticMooneyRivlin:
                inp << "*HYPERELASTIC, MOONEY-RIVLIN\n"
                    << d.material.mooneyC10Pa << ", " << d.material.mooneyC01Pa << ", " << d.material.mooneyD1PerPa << "\n";
                break;
        }
        inp << "*SOLID SECTION, ELSET=EALL, MATERIAL=MAT1\n";

        if (d.analysis == FeaAnalysisKind::ThermalMechanical || std::abs(d.temperatureDeltaK) > 1e-9) {
            inp << "*INITIAL CONDITIONS, TYPE=TEMPERATURE\nNALL, 0.0\n";
        }
        if (!fixedNodes.empty()) {
            inp << "*BOUNDARY\nNFIX, 1, 3, 0.0\n";
        }

        const bool useNlgeom = (d.analysis == FeaAnalysisKind::StaticNonlinear) ||
                               (d.material.kind == FeaMaterialKind::HyperelasticNeoHookean) ||
                               (d.material.kind == FeaMaterialKind::HyperelasticMooneyRivlin);

        auto emitCloads = [&]() {
            for (const auto& lb : d.forceBoxes) {
                std::vector<std::size_t> loadNodes;
                for (std::size_t i = 0; i < nAllNodes; ++i) {
                    const double x = allNodePos[i * 3U + 0U];
                    const double y = allNodePos[i * 3U + 1U];
                    const double z = allNodePos[i * 3U + 2U];
                    if (x >= lb.minMeters[0] && x <= lb.maxMeters[0] &&
                        y >= lb.minMeters[1] && y <= lb.maxMeters[1] &&
                        z >= lb.minMeters[2] && z <= lb.maxMeters[2]) {
                        loadNodes.push_back(i + 1U);
                    }
                }
                if (!loadNodes.empty()) {
                    const double invN = 1.0 / static_cast<double>(loadNodes.size());
                    inp << "*CLOAD\n";
                    for (std::size_t nid : loadNodes) {
                        for (int dof = 0; dof < 3; ++dof) {
                            if (std::abs(lb.totalForceN[static_cast<std::size_t>(dof)]) > 0.0) {
                                inp << nid << ", " << (dof + 1) << ", " << (lb.totalForceN[static_cast<std::size_t>(dof)] * invN) << "\n";
                            }
                        }
                    }
                }
            }
        };

        auto emitDispBcs = [&]() {
            for (const auto& dr : d.dispBoxes) {
                std::vector<std::size_t> dispNodes;
                for (std::size_t i = 0; i < nAllNodes; ++i) {
                    const double x = allNodePos[i * 3U + 0U];
                    const double y = allNodePos[i * 3U + 1U];
                    const double z = allNodePos[i * 3U + 2U];
                    if (x >= dr.minMeters[0] && x <= dr.maxMeters[0] &&
                        y >= dr.minMeters[1] && y <= dr.maxMeters[1] &&
                        z >= dr.minMeters[2] && z <= dr.maxMeters[2]) {
                        dispNodes.push_back(i + 1U);
                    }
                }
                if (!dispNodes.empty()) {
                    inp << "*BOUNDARY\n";
                    for (std::size_t nid : dispNodes) {
                        for (int dof = 0; dof < 3; ++dof) {
                            inp << nid << ", " << (dof + 1) << ", " << (dof + 1) << ", "
                                << dr.displacementMeters[static_cast<std::size_t>(dof)] << "\n";
                        }
                    }
                }
            }
        };

        if (d.analysis == FeaAnalysisKind::ModalFrequencies) {
            inp << "*STEP\n*FREQUENCY\n" << d.modalCount << "\n";
            inp << "*NODE FILE\nU\n*END STEP\n";
        } else if (d.analysis == FeaAnalysisKind::Buckling) {
            inp << "*STEP\n*STATIC\n";
            emitCloads();
            inp << "*END STEP\n";
            inp << "*STEP\n*BUCKLE\n" << d.modalCount << "\n*NODE FILE\nU\n*END STEP\n";
        } else {
            inp << (useNlgeom ? "*STEP, NLGEOM\n*STATIC\n0.2, 1.0, 1e-5, 1.0\n" : "*STEP\n*STATIC\n");
            const double gMag = std::sqrt(d.gravityMps2[0] * d.gravityMps2[0] +
                                          d.gravityMps2[1] * d.gravityMps2[1] +
                                          d.gravityMps2[2] * d.gravityMps2[2]);
            if (gMag > 1e-9) {
                inp << "*DLOAD\nEALL, GRAV, " << gMag << ", "
                    << (d.gravityMps2[0] / gMag) << ", "
                    << (d.gravityMps2[1] / gMag) << ", "
                    << (d.gravityMps2[2] / gMag) << "\n";
            }
            if (d.analysis == FeaAnalysisKind::ThermalMechanical || std::abs(d.temperatureDeltaK) > 1e-9) {
                inp << "*TEMPERATURE\nNALL, " << d.temperatureDeltaK << "\n";
            }
            emitCloads();
            emitDispBcs();
            inp << "*NODE FILE\nU\n*EL FILE\nS\n*END STEP\n";
        }
    }

    if (runCalculixChild(ccxPrefix, workDir, jobName) != 0) {
        throw std::runtime_error("FeaScene3D::solve: CalculiX ccx solver returned non-zero exit status");
    }

    FeaResult3D res{};
    res.restPositionsXyz = d.mesh.nodePositionsXyz;
    res.surfaceTriIndices = d.mesh.surfaceTriIndices;
    res.tetIndices = d.mesh.tetIndices;
    res.displacementsMeters.assign(nCornerNodes * 3U, 0.0);
    res.stressTensorPa.assign(nCornerNodes * 6U, 0.0);
    res.vonMisesPa.assign(nCornerNodes, 0.0);
    res.cacheFilePath = cachePath.string();
    const std::size_t nNodes = nCornerNodes;

    // Parse CalculiX ASCII .frd (takes the final increment's DISP and STRESS blocks)
    {
        std::ifstream frd(workDir / (jobName + ".frd"));
        std::string line;
        int blockMode = 0; // 0=none, 1=DISP, 2=STRESS
        while (std::getline(frd, line)) {
            if (line.size() >= 10U && line.rfind(" -4  DISP", 0) == 0) {
                blockMode = 1;
                continue;
            }
            if (line.size() >= 12U && line.rfind(" -4  STRESS", 0) == 0) {
                blockMode = 2;
                continue;
            }
            if (line.size() >= 3U && line.rfind(" -3", 0) == 0) {
                blockMode = 0;
                continue;
            }
            if (blockMode != 0 && line.size() >= 25U && line.rfind(" -1", 0) == 0) {
                const long nodeId = std::strtol(line.substr(3, 10).c_str(), nullptr, 10);
                if (nodeId >= 1 && static_cast<std::size_t>(nodeId) <= nNodes) {
                    const std::size_t idx = static_cast<std::size_t>(nodeId - 1);
                    if (blockMode == 1) {
                        res.displacementsMeters[idx * 3U + 0U] = parseFixedFloat(line, 13, 12);
                        res.displacementsMeters[idx * 3U + 1U] = parseFixedFloat(line, 25, 12);
                        res.displacementsMeters[idx * 3U + 2U] = parseFixedFloat(line, 37, 12);
                    } else if (blockMode == 2) {
                        const double sxx = parseFixedFloat(line, 13, 12);
                        const double syy = parseFixedFloat(line, 25, 12);
                        const double szz = parseFixedFloat(line, 37, 12);
                        const double sxy = parseFixedFloat(line, 49, 12);
                        const double syz = parseFixedFloat(line, 61, 12);
                        const double sxz = parseFixedFloat(line, 73, 12);
                        res.stressTensorPa[idx * 6U + 0U] = sxx;
                        res.stressTensorPa[idx * 6U + 1U] = syy;
                        res.stressTensorPa[idx * 6U + 2U] = szz;
                        res.stressTensorPa[idx * 6U + 3U] = sxy;
                        res.stressTensorPa[idx * 6U + 4U] = syz;
                        res.stressTensorPa[idx * 6U + 5U] = sxz;
                        const double d1 = sxx - syy;
                        const double d2 = syy - szz;
                        const double d3 = szz - sxx;
                        res.vonMisesPa[idx] = std::sqrt(
                            std::max(0.0, 0.5 * (d1 * d1 + d2 * d2 + d3 * d3 + 6.0 * (sxy * sxy + syz * syz + sxz * sxz))));
                    }
                }
            }
        }
    }

    // Parse eigenfrequencies or buckling load factors from .dat when applicable
    if (d.analysis == FeaAnalysisKind::ModalFrequencies || d.analysis == FeaAnalysisKind::Buckling) {
        std::ifstream dat(workDir / (jobName + ".dat"));
        std::string line;
        bool inTable = false;
        while (std::getline(dat, line)) {
            if (line.find("E I G E N V A L U E") != std::string::npos ||
                line.find("B U C K L I N G") != std::string::npos) {
                inTable = true;
                continue;
            }
            if (inTable) {
                std::istringstream iss(line);
                int modeNo = 0;
                double v1 = 0.0, v2 = 0.0, v3 = 0.0, v4 = 0.0;
                if (d.analysis == FeaAnalysisKind::ModalFrequencies) {
                    if (iss >> modeNo >> v1 >> v2 >> v3 >> v4) {
                        res.eigenFrequenciesHz.push_back(v3); // REAL PART (CYCLES/TIME = Hz)
                    }
                } else {
                    if (iss >> modeNo >> v1) {
                        res.bucklingLoadFactors.push_back(v1);
                    }
                }
            }
        }
    }

    for (std::size_t i = 0; i < nNodes; ++i) {
        const double ux = res.displacementsMeters[i * 3U + 0U];
        const double uy = res.displacementsMeters[i * 3U + 1U];
        const double uz = res.displacementsMeters[i * 3U + 2U];
        res.maxDisplacementMeters = std::max(res.maxDisplacementMeters, std::sqrt(ux * ux + uy * uy + uz * uz));
        res.maxVonMisesPa = std::max(res.maxVonMisesPa, res.vonMisesPa[i]);
    }
    if (d.material.yieldStressPa > 0.0 && res.maxVonMisesPa > 1e-6) {
        res.minSafetyFactor = d.material.yieldStressPa / res.maxVonMisesPa;
    }

    if (d.cachePolicy.enabled) {
        FeaWriter w;
        serializeFeaResult(res, w);
        writeFeaBlob(cachePath, hash, w.data(), d.cachePolicy);
    }
    return res;
}

} // namespace stucanvas::storm
