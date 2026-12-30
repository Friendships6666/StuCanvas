module;

#include "detail_reflect_hash.h"
#include "storm_fea_geometry.h"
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
#include <optional>
#include <set>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <cerrno>
#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
#include <unordered_map>
#include <unordered_set>
#include <vector>

module stucanvas.storm;

#include "storm_solver_process.h"

#include "storm_cache_payload.h"

template <>
struct stucanvas::reflect::SkipHash<stucanvas::storm::PhysicsCachePolicy> : std::true_type {};

namespace stucanvas::storm {

namespace {

constexpr std::uint32_t kFeaMagic = 0x53434645U; // "SCFE"
constexpr std::uint32_t kFeaVersion = 16U; // reject internal overlap without shared node IDs

using FeaHash128 = stucanvas::reflect::Hash128;

struct FeaCacheHeader {
    std::uint32_t magic{kFeaMagic};
    std::uint32_t version{kFeaVersion};
    std::uint32_t flags{0};
    std::uint32_t reserved{0};
    std::uint64_t hashLo{0};
    std::uint64_t hashHi{0};
    std::uint64_t rawBytes{0};
    std::uint64_t compressedBytes{0};
    std::uint64_t payloadHash{0};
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
    const auto libs=(ccxPrefix/"lib/x86_64-linux-gnu").string()+":"+(ccxPrefix/"lib").string();
    return runSolver(workDir,{(ccxPrefix/"bin/ccx").string(),"-i",jobName},
                     {"LD_LIBRARY_PATH="+libs,"OMP_NUM_THREADS=4"},"ccx.log",nullptr);
}

double parseFixedFloat(const std::string& line, std::size_t pos, std::size_t width) {
    if (pos+width > line.size()) throw std::runtime_error("CalculiX: truncated FRD field");
    const std::string sub = line.substr(pos, std::min(width, line.size() - pos));
    char* endPtr = nullptr;
    const double val = std::strtod(sub.c_str(), &endPtr);
    if (endPtr == sub.c_str() || !std::isfinite(val) || endPtr + std::strspn(endPtr, " ") != sub.c_str()+sub.size())
        throw std::runtime_error("CalculiX: invalid numeric FRD field: " + sub);
    return val;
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
    if (!readStoredPayload(in, hdr, outRaw)) return false;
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
        static std::atomic<std::uint64_t> writeCount{0};
        const bool tightBudget = (policy.maxCacheBytes > 0U && policy.maxCacheBytes < (4ULL * 1024ULL * 1024ULL));
        if (tightBudget || (writeCount.fetch_add(1U, std::memory_order_relaxed) & 31U) == 0U) {
            (void)prunePhysicsCache(policy);
        }
    }
}

void serializeFeaResult(const FeaResult3D& r, FeaWriter& w) {
    w.pod(r.solvedElementKind);
    w.pod(r.maxContactPressurePa);
    w.pod(r.maxContactShearPa);
    w.pod(r.maxContactShearRatio);
    w.pod(r.maxContactOverclosureMeters);
    w.pod(r.maxContactTangentialDisplacementMeters);
    w.vec(r.restPositionsXyz);
    w.vec(r.displacementsMeters);
    w.vec(r.vonMisesPa);
    w.vec(r.stressTensorPa);
    w.vec(r.temperaturesK);
    w.vec(r.plasticStrainPeeq);
    w.vec(r.surfaceTriIndices);
    w.vec(r.tetIndices);
    w.vec(r.eigenFrequenciesHz);
    w.vec(r.bucklingLoadFactors);
    const std::uint64_t dfCount = static_cast<std::uint64_t>(r.dynamicFrames.size());
    w.pod(dfCount);
    for (const auto& df : r.dynamicFrames) {
        w.pod(df.timeSeconds);
        w.vec(df.displacementsMeters);
        w.vec(df.vonMisesPa);
        w.vec(df.temperaturesK);
    }
    w.pod(r.maxDisplacementMeters);
    w.pod(r.maxVonMisesPa);
    w.pod(r.minTemperatureK);
    w.pod(r.maxTemperatureK);
    w.pod(r.maxPlasticStrain);
    w.pod(r.minSafetyFactor);
}

bool deserializeFeaResult(std::span<const std::uint8_t> raw, FeaResult3D& r) {
    FeaReader rd(raw);
    std::uint64_t dfCount = 0U;
    if (!rd.pod(r.solvedElementKind) || !rd.pod(r.maxContactPressurePa) ||
        !rd.pod(r.maxContactShearPa) || !rd.pod(r.maxContactShearRatio) || !rd.pod(r.maxContactOverclosureMeters) ||
        !rd.pod(r.maxContactTangentialDisplacementMeters) || !rd.vec(r.restPositionsXyz) || !rd.vec(r.displacementsMeters) ||
        !rd.vec(r.vonMisesPa) || !rd.vec(r.stressTensorPa) ||
        !rd.vec(r.temperaturesK) || !rd.vec(r.plasticStrainPeeq) ||
        !rd.vec(r.surfaceTriIndices) || !rd.vec(r.tetIndices) ||
        !rd.vec(r.eigenFrequenciesHz) || !rd.vec(r.bucklingLoadFactors) ||
        !rd.pod(dfCount) || dfCount > 100000U) {
        return false;
    }
    r.dynamicFrames.resize(static_cast<std::size_t>(dfCount));
    for (auto& df : r.dynamicFrames) {
        if (!rd.pod(df.timeSeconds) || !rd.vec(df.displacementsMeters) ||
            !rd.vec(df.vonMisesPa) || !rd.vec(df.temperaturesK)) {
            return false;
        }
    }
    return rd.pod(r.maxDisplacementMeters) && rd.pod(r.maxVonMisesPa) &&
           rd.pod(r.minTemperatureK) && rd.pod(r.maxTemperatureK) &&
           rd.pod(r.maxPlasticStrain) && rd.pod(r.minSafetyFactor);
}

void writeMaterialCards(std::ofstream& inp,
                        const std::string& matName,
                        const FeaMaterialDesc& mat,
                        bool needThermal,
                        bool needSpecificHeat,
                        bool allowPlastic,
                        double rayleighAlpha,
                        double rayleighBeta) {
    const bool neo = mat.kind==FeaMaterialKind::HyperelasticNeoHookean;
    const bool mooney = mat.kind==FeaMaterialKind::HyperelasticMooneyRivlin;
    const bool arruda = mat.kind==FeaMaterialKind::HyperelasticArrudaBoyce;
    if (!(mat.densityKgPerM3>0) || !std::isfinite(mat.densityKgPerM3) ||
        mat.kind>FeaMaterialKind::ViscoplasticCreep)
        throw std::invalid_argument("FEA: invalid material type or density");
    if (neo || mooney || arruda) {
        const double shear = arruda ? mat.mooneyC10Pa :
            2*(mat.mooneyC10Pa+(mooney ? mat.mooneyC01Pa : 0.0));
        if (!(shear>0 && mat.mooneyD1PerPa>0) || !std::isfinite(shear) ||
            !std::isfinite(mat.mooneyD1PerPa) || !std::isfinite(2/mat.mooneyD1PerPa) ||
            (arruda && (!(mat.arrudaLambdaM>1) || !std::isfinite(mat.arrudaLambdaM))))
            throw std::invalid_argument("FEA: invalid initial shear, compressibility or locking stretch");
    } else if (mat.kind!=FeaMaterialKind::OrthotropicComposite &&
               (!(mat.youngsModulusPa>0 && mat.poissonsRatio>-1 && mat.poissonsRatio<0.5) ||
                !std::isfinite(mat.youngsModulusPa)))
        throw std::invalid_argument("FEA: invalid isotropic elastic constants");
    if (mat.kind==FeaMaterialKind::ViscoplasticCreep &&
        (!(mat.creepA>0 && mat.creepN>0 && mat.creepM>-1) ||
         !std::isfinite(mat.creepA+mat.creepN+mat.creepM)))
        throw std::invalid_argument("FEA: Norton law requires A>0, n>0 and m>-1 for integration from zero");
    inp << "*MATERIAL, NAME=" << matName << "\n";
    inp << "*DENSITY\n" << mat.densityKgPerM3 << "\n";
    if (needThermal) {
        inp << "*EXPANSION, ZERO=0.0\n" << mat.thermalExpansionPerK << "\n";
        inp << "*CONDUCTIVITY\n" << mat.thermalConductivityWmK << "\n";
        if (needSpecificHeat) {
            inp << "*SPECIFIC HEAT\n" << mat.specificHeatJPerKgK << "\n";
        }
    }
    if (rayleighAlpha > 0.0 || rayleighBeta > 0.0) {
        inp << "*DAMPING, ALPHA=" << rayleighAlpha << ", BETA=" << rayleighBeta << "\n";
    }
    switch (mat.kind) {
        case FeaMaterialKind::LinearElastic:
            inp << "*ELASTIC\n" << mat.youngsModulusPa << ", " << mat.poissonsRatio << "\n";
            break;
        case FeaMaterialKind::ElastoplasticJ2:
            inp << "*ELASTIC\n" << mat.youngsModulusPa << ", " << mat.poissonsRatio << "\n";
            if (allowPlastic) {
                if (!(mat.yieldStressPa>0 && mat.hardeningModulusPa>=0) ||
                    !std::isfinite(mat.yieldStressPa+1000*mat.hardeningModulusPa))
                    throw std::invalid_argument("FEA: invalid J2 yield stress or isotropic hardening modulus");
                // CCX holds stress constant beyond the final tabulated plastic strain.
                inp << "*PLASTIC, HARDENING=ISOTROPIC\n";
                for (double ep : {0.,0.2,1.,10.,1000.})
                    inp << mat.yieldStressPa+mat.hardeningModulusPa*ep << ", " << ep << "\n";
            }
            break;
        case FeaMaterialKind::HyperelasticNeoHookean:
            inp << "*HYPERELASTIC, NEO HOOKE\n"
                << mat.mooneyC10Pa << ", " << mat.mooneyD1PerPa << "\n";
            break;
        case FeaMaterialKind::HyperelasticMooneyRivlin:
            inp << "*HYPERELASTIC, MOONEY-RIVLIN\n"
                << mat.mooneyC10Pa << ", " << mat.mooneyC01Pa << ", " << mat.mooneyD1PerPa << "\n";
            break;
        case FeaMaterialKind::HyperelasticArrudaBoyce:
            inp << "*HYPERELASTIC, ARRUDA-BOYCE\n"
                << mat.mooneyC10Pa << ", " << mat.arrudaLambdaM << ", " << mat.mooneyD1PerPa << "\n";
            break;
        case FeaMaterialKind::OrthotropicComposite:
            inp << "*ELASTIC, TYPE=ENGINEERING CONSTANTS\n"
                << mat.orthoYoungsPa[0] << ", " << mat.orthoYoungsPa[1] << ", " << mat.orthoYoungsPa[2] << ", "
                << mat.orthoPoissons[0] << ", " << mat.orthoPoissons[1] << ", " << mat.orthoPoissons[2] << ", "
                << mat.orthoShearPa[0] << ", " << mat.orthoShearPa[1] << "\n"
                << mat.orthoShearPa[2] << "\n";
            break;
        case FeaMaterialKind::ViscoplasticCreep:
            inp << "*ELASTIC\n" << mat.youngsModulusPa << ", " << mat.poissonsRatio << "\n";
            inp << "*CREEP, LAW=NORTON\n"
                << mat.creepA << ", " << mat.creepN << ", " << mat.creepM << "\n";
            break;
    }
}

void writeNodeSet(std::ofstream& inp, const std::string& name, const std::vector<std::size_t>& nodes) {
    if (nodes.empty()) return;
    inp << "*NSET, NSET=" << name << "\n";
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        inp << nodes[i] << ((i + 1U) % 10U == 0U || i + 1U == nodes.size() ? "\n" : ", ");
    }
}

void checkSolidGrid(std::uint32_t nx, std::uint32_t ny, std::uint32_t nz,
                    const std::array<double,3>& low, const std::array<double,3>& high) {
    const std::array<std::uint32_t,3> n{nx,ny,nz};
    std::uint64_t nodes=1;
    for (unsigned k=0;k<3;++k) {
        const double length=high[k]-low[k];
        if (n[k]==0 || !std::isfinite(length) || !(length>0) ||
            low[k]+length/n[k]==low[k] || high[k]-length/n[k]==high[k])
            throw std::invalid_argument("FEA: invalid or unresolvable grid");
        nodes*=n[k]+1ULL;
        if (nodes>2147483647ULL/8)
            throw std::invalid_argument("FEA: grid exceeds supported mesh indexing");
    }
}

bool lockingRisk(const FeaMaterialDesc& m) {
    // K/G at the reference state. Use the undeformed shear approximation
    // used by CCX for Arruda-Boyce. This is an element selection heuristic.
    switch (m.kind) {
    case FeaMaterialKind::HyperelasticNeoHookean:
        return m.mooneyD1PerPa*m.mooneyC10Pa<=0.01;
    case FeaMaterialKind::HyperelasticMooneyRivlin:
        return m.mooneyD1PerPa*(m.mooneyC10Pa+m.mooneyC01Pa)<=0.01;
    case FeaMaterialKind::HyperelasticArrudaBoyce:
        return m.mooneyD1PerPa*m.mooneyC10Pa<=0.02;
    case FeaMaterialKind::OrthotropicComposite: return false;
    default: return 2*(1+m.poissonsRatio)>=300*(1-2*m.poissonsRatio);
    }
}

bool inBox3(double x, double y, double z, const std::array<double, 3>& mn, const std::array<double, 3>& mx) noexcept {
    return x >= mn[0] && x <= mx[0] && y >= mn[1] && y <= mx[1] && z >= mn[2] && z <= mx[2];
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
    checkSolidGrid(nx,ny,nz,minMeters,maxMeters);
    const std::uint32_t cx = nx;
    const std::uint32_t cy = ny;
    const std::uint32_t cz = nz;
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
    stucanvas::detail::orientAndCheckTets(mesh.nodePositionsXyz.data(), mesh.tetIndices.data(),
                                          mesh.tetCount(), "boxGrid");
    return mesh;
}

FeaMaterialDesc makeFeaMaterial(FeaMaterialPreset preset) {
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
            return {.kind = FeaMaterialKind::HyperelasticNeoHookean, .youngsModulusPa = 3.0e6, .poissonsRatio = 0.48, .densityKgPerM3 = 1150.0, .yieldStressPa = 6.0e6, .mooneyC10Pa = 0.5e6, .mooneyC01Pa = 0.1e6, .mooneyD1PerPa = 8.0e-8, .thermalExpansionPerK = 250.0e-6, .thermalConductivityWmK = 0.2, .specificHeatJPerKgK = 1500.0};
        case FeaMaterialPreset::CarbonFiberComposite:
            return {.kind = FeaMaterialKind::OrthotropicComposite, .youngsModulusPa = 140.0e9, .poissonsRatio = 0.30, .densityKgPerM3 = 1600.0, .yieldStressPa = 900.0e6, .thermalExpansionPerK = 1.0e-6, .thermalConductivityWmK = 7.0, .specificHeatJPerKgK = 800.0, .orthoYoungsPa = {140.0e9, 10.0e9, 10.0e9}, .orthoPoissons = {0.30, 0.30, 0.42}, .orthoShearPa = {5.0e9, 5.0e9, 3.5e9}};
    }
    throw std::invalid_argument("FEA: unknown material preset");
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
    FeaElementKind elementKind{FeaElementKind::TetC3D10};
    std::array<double, 3> gravityMps2{0.0, 0.0, 0.0};

    // Structured Hex / Shell / Beam geometry descriptors
    struct HexBoxSpec {
        bool active{false};
        std::uint32_t nx{4U}, ny{2U}, nz{2U};
        std::array<double, 3> minMeters{};
        std::array<double, 3> maxMeters{};
        bool quadratic{true};
    } hexBox{};

    struct ShellGridSpec {
        bool active{false};
        std::uint32_t nx{4U}, ny{4U};
        std::array<double, 2> minXy{};
        std::array<double, 2> maxXy{};
        double zMeters{0.0};
        double thicknessMeters{0.01};
    } shellGrid{};

    struct BeamChainSpec {
        bool active{false};
        std::vector<std::array<double, 3>> points{};
        double widthMeters{0.05};
        double heightMeters{0.05};
    } beamChain{};

    // Multi-part assembly support
    struct NamedPart {
        std::string name{};
        TetMesh3D mesh{};
        FeaMaterialDesc material{};
    };
    std::vector<NamedPart> parts{};

    struct BoxRegion {
        std::array<double, 3> minMeters{};
        std::array<double, 3> maxMeters{};
    };
    struct ForceRegion {
        std::array<double, 3> minMeters{};
        std::array<double, 3> maxMeters{};
        std::array<double, 3> totalForceN{};
    };
    struct PressureRegion {
        std::array<double, 3> minMeters{};
        std::array<double, 3> maxMeters{};
        std::array<double, 3> outwardNormalHint{0.0, 1.0, 0.0};
        double pressurePa{0.0};
    };
    struct DispRegion {
        std::array<double, 3> minMeters{};
        std::array<double, 3> maxMeters{};
        std::array<double, 3> displacementMeters{};
    };
    struct SymmetryPlane {
        std::uint8_t axis012{0U};
        double coordMeters{0.0};
        double tolMeters{1e-4};
    };
    struct RigidBodyRegion {
        std::array<double, 3> minMeters{};
        std::array<double, 3> maxMeters{};
        std::array<double, 3> refNodeMeters{};
        std::array<double, 3> appliedForceN{};
        std::array<double, 3> appliedMomentNm{};
    };
    struct MpcEquation {
        std::array<double, 3> boxAMin{};
        std::array<double, 3> boxAMax{};
        std::uint8_t dofA123{1U};
        double coeffA{1.0};
        std::array<double, 3> boxBMin{};
        std::array<double, 3> boxBMax{};
        std::uint8_t dofB123{1U};
        double coeffB{-1.0};
    };
    struct CentrifugalLoad {
        bool active{false};
        std::array<double, 3> axisPoint{};
        std::array<double, 3> axisDir{0.0, 0.0, 1.0};
        double omegaRadPerSec{0.0};
    } centrifugal{};

    struct TempRegion {
        std::array<double, 3> minMeters{};
        std::array<double, 3> maxMeters{};
        double tempKelvin{300.0};
    };
    struct FilmRegion {
        std::array<double, 3> minMeters{};
        std::array<double, 3> maxMeters{};
        double hCoeffWm2K{25.0};
        double sinkTempK{293.15};
    };
    struct RadRegion {
        std::array<double, 3> minMeters{};
        std::array<double, 3> maxMeters{};
        double emissivity{0.85};
        double sinkTempK{293.15};
    };
    struct TieContactSpec {
        std::string slavePart{};
        std::string masterPart{};
        double tolMeters{0.02};
    };
    struct SurfaceContactSpec {
        std::string slavePart{};
        std::string masterPart{};
        double frictionCoeff{0.25};
        double penaltyPaPerM{1.0e10};
        double stickSlopePaPerM{1.0e8};
    };
    struct PretensionSpec {
        std::array<double, 3> minMeters{};
        std::array<double, 3> maxMeters{};
        std::array<double, 3> axisDir{0.0, 1.0, 0.0};
        double forceN{0.0};
    };

    std::vector<BoxRegion> fixedBoxes{};
    std::vector<SymmetryPlane> symmetryPlanes{};
    std::vector<ForceRegion> forceBoxes{};
    std::vector<PressureRegion> pressureBoxes{};
    std::vector<DispRegion> dispBoxes{};
    std::vector<RigidBodyRegion> rigidBodies{};
    std::vector<MpcEquation> mpcEquations{};
    std::vector<TempRegion> tempBoxes{};
    std::vector<FilmRegion> filmBoxes{};
    std::vector<RadRegion> radBoxes{};
    std::vector<TieContactSpec> tieContacts{};
    std::vector<SurfaceContactSpec> surfaceContacts{};
    std::vector<PretensionSpec> pretensions{};

    double temperatureDeltaK{0.0};
    double initialTemperatureK{293.15};
    bool hasInitialTemp{false};
    bool quadraticElements{true};
    std::uint32_t modalCount{6U};
    bool explicitTime{false};
    double dynamicDtSeconds{0.005};
    double dynamicTotalSeconds{0.05};
    double rayleighAlpha{0.0};
    double rayleighBeta{0.0};
    double harmonicMinHz{10.0};
    double harmonicMaxHz{200.0};
    std::uint32_t harmonicPoints{10U};
    PhysicsCachePolicy cachePolicy{};

    [[nodiscard]] FeaHash128 computeHash() const {
        stucanvas::reflect::ReflectHasher h;
        h.add(kFeaVersion);
        h.add(*this);
        return h.finish128();
    }
};

FeaScene3D::FeaScene3D() : data_(std::make_shared<Data>()) {}

FeaScene3D::Data& FeaScene3D::ensureUnique() {
    if (!data_) data_ = std::make_shared<Data>();
    else if (data_.use_count() > 1L) data_ = std::make_shared<Data>(*data_);
    return *const_cast<Data*>(data_.get());
}

FeaScene3D FeaScene3D::withTetMesh(this FeaScene3D self, TetMesh3D mesh) {
    auto& d = self.ensureUnique();
    d.mesh = std::move(mesh);
    d.hexBox.active = false;
    d.shellGrid.active = false;
    d.beamChain.active = false;
    d.elementKind = d.quadraticElements ? FeaElementKind::TetC3D10 : FeaElementKind::TetC3D4;
    return self;
}

FeaScene3D FeaScene3D::withBoxMesh(this FeaScene3D self,
                                   std::uint32_t nx,
                                   std::uint32_t ny,
                                   std::uint32_t nz,
                                   std::array<double, 3> minMeters,
                                   std::array<double, 3> maxMeters) {
    return std::move(self).withTetMesh(TetMesh3D::boxGrid(nx, ny, nz, minMeters, maxMeters));
}

FeaScene3D FeaScene3D::withHexBoxMesh(this FeaScene3D self,
                                      std::uint32_t nx,
                                      std::uint32_t ny,
                                      std::uint32_t nz,
                                      std::array<double, 3> minMeters,
                                      std::array<double, 3> maxMeters,
                                      bool quadraticC3D20R) {
    checkSolidGrid(nx,ny,nz,minMeters,maxMeters);
    auto& d = self.ensureUnique();
    d.hexBox = {.active = true, .nx = nx, .ny = ny, .nz = nz,
                .minMeters = minMeters, .maxMeters = maxMeters, .quadratic = quadraticC3D20R};
    d.shellGrid.active = false;
    d.beamChain.active = false;
    d.elementKind = quadraticC3D20R ? FeaElementKind::HexC3D20R : FeaElementKind::HexC3D8;
    return self;
}

FeaScene3D FeaScene3D::withShellGridMesh(this FeaScene3D self,
                                         std::uint32_t nx,
                                         std::uint32_t ny,
                                         std::array<double, 2> minXyMeters,
                                         std::array<double, 2> maxXyMeters,
                                         double zMeters,
                                         double thicknessMeters) {
    // Reuse solid-grid indexing and coordinate-resolution checks with a unit dummy depth.
    checkSolidGrid(nx, ny, 1, {minXyMeters[0],minXyMeters[1],0}, {maxXyMeters[0],maxXyMeters[1],1});
    if (!(thicknessMeters > 0 && std::isfinite(thicknessMeters) && std::isfinite(zMeters)))
        throw std::invalid_argument("withShellGridMesh: invalid dimensions or parameters");
    auto& d = self.ensureUnique();
    d.shellGrid = {.active = true, .nx = nx, .ny = ny,
                   .minXy = minXyMeters, .maxXy = maxXyMeters, .zMeters = zMeters,
                   .thicknessMeters = thicknessMeters};
    d.hexBox.active = false;
    d.beamChain.active = false;
    d.elementKind = FeaElementKind::ShellS8R;
    return self;
}

FeaScene3D FeaScene3D::withBeamChain(this FeaScene3D self,
                                     std::vector<std::array<double, 3>> pointsXyzMeters,
                                     double sectionWidthMeters,
                                     double sectionHeightMeters) {
    if (!(sectionWidthMeters > 0 && sectionHeightMeters > 0 && std::isfinite(sectionWidthMeters+sectionHeightMeters)))
        throw std::invalid_argument("withBeamChain: invalid dimensions or parameters");
    auto& d = self.ensureUnique();
    d.beamChain = {.active = true, .points = std::move(pointsXyzMeters),
                   .widthMeters = sectionWidthMeters,
                   .heightMeters = sectionHeightMeters};
    d.hexBox.active = false;
    d.shellGrid.active = false;
    d.elementKind = FeaElementKind::BeamB32;
    return self;
}

FeaScene3D FeaScene3D::addPart(this FeaScene3D self,
                               std::string partName,
                               TetMesh3D mesh,
                               FeaMaterialDesc material) {
    self.ensureUnique().parts.push_back({.name = std::move(partName), .mesh = std::move(mesh), .material = material});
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
    if (kind > FeaAnalysisKind::SteadyStateDynamics)
        throw std::invalid_argument("FEA: unknown analysis kind");
    self.ensureUnique().analysis = kind;
    return self;
}

FeaScene3D FeaScene3D::withQuadraticElements(this FeaScene3D self, bool enabled) {
    auto& d = self.ensureUnique();
    if (!enabled && (d.shellGrid.active || d.beamChain.active))
        throw std::invalid_argument("FEA: S8R shells and B32 beams require quadratic elements");
    d.quadraticElements = enabled;
    if (d.hexBox.active) {
        d.hexBox.quadratic = enabled;
        d.elementKind = enabled ? FeaElementKind::HexC3D20R : FeaElementKind::HexC3D8;
    } else if (!d.shellGrid.active && !d.beamChain.active) {
        d.elementKind = enabled ? FeaElementKind::TetC3D10 : FeaElementKind::TetC3D4;
    }
    return self;
}

FeaScene3D FeaScene3D::withModalCount(this FeaScene3D self, std::uint32_t numModes) {
    if (!numModes || numModes > 2147483647U)
        throw std::invalid_argument("FEA: invalid mode count");
    self.ensureUnique().modalCount = numModes;
    return self;
}

FeaScene3D FeaScene3D::withDynamicTime(this FeaScene3D self, double timeStepSeconds, double totalTimeSeconds) {
    if (!(timeStepSeconds > 0 && totalTimeSeconds >= timeStepSeconds && std::isfinite(totalTimeSeconds) &&
          totalTimeSeconds/timeStepSeconds <= 1e9))
        throw std::invalid_argument("withDynamicTime: invalid dimensions or parameters");
    auto& d = self.ensureUnique();
    d.explicitTime = true;
    d.dynamicDtSeconds = timeStepSeconds;
    d.dynamicTotalSeconds = totalTimeSeconds;
    return self;
}

FeaScene3D FeaScene3D::withRayleighDamping(this FeaScene3D self, double alpha, double beta) {
    if (!(alpha >= 0 && beta >= 0 && std::isfinite(alpha+beta)))
        throw std::invalid_argument("withRayleighDamping: invalid dimensions or parameters");
    auto& d = self.ensureUnique();
    d.rayleighAlpha = alpha;
    d.rayleighBeta = beta;
    return self;
}

FeaScene3D FeaScene3D::withHarmonicSweep(this FeaScene3D self,
                                         double minFreqHz,
                                         double maxFreqHz,
                                         std::uint32_t numPoints) {
    if (!(minFreqHz >= 0 && maxFreqHz > minFreqHz && std::isfinite(maxFreqHz) && numPoints >= 2))
        throw std::invalid_argument("withHarmonicSweep: invalid dimensions or parameters");
    auto& d = self.ensureUnique();
    d.harmonicMinHz = minFreqHz;
    d.harmonicMaxHz = maxFreqHz;
    d.harmonicPoints = numPoints;
    return self;
}

FeaScene3D FeaScene3D::withGravity(this FeaScene3D self, std::array<double, 3> gravityMps2) {
    for (double v : gravityMps2) {
        if (!std::isfinite(v)) throw std::invalid_argument("FEA: non-finite gravity");
    }
    self.ensureUnique().gravityMps2 = gravityMps2;
    return self;
}

FeaScene3D FeaScene3D::withCentrifugalLoad(this FeaScene3D self,
                                           std::array<double, 3> axisPointMeters,
                                           std::array<double, 3> axisDirection,
                                           double omegaRadPerSec) {
    if (!std::isfinite(omegaRadPerSec))
        throw std::invalid_argument("FEA: non-finite centrifugal angular velocity");
    double aLenSq = 0.0;
    for (std::size_t k = 0; k < 3U; ++k) {
        if (!std::isfinite(axisPointMeters[k]) || !std::isfinite(axisDirection[k]))
            throw std::invalid_argument("FEA: non-finite centrifugal axis");
        aLenSq += axisDirection[k] * axisDirection[k];
    }
    if (!(aLenSq > 0.0) || !std::isfinite(aLenSq))
        throw std::invalid_argument("FEA: zero-length centrifugal axis direction");
    auto& d = self.ensureUnique();
    d.centrifugal = {.active = true, .axisPoint = axisPointMeters, .axisDir = axisDirection, .omegaRadPerSec = omegaRadPerSec};
    return self;
}

FeaScene3D FeaScene3D::withFixedBox(this FeaScene3D self,
                                    std::array<double, 3> minMeters,
                                    std::array<double, 3> maxMeters) {
    for (std::size_t k = 0; k < 3U; ++k) {
        if (!std::isfinite(minMeters[k]) || !std::isfinite(maxMeters[k]) || minMeters[k] > maxMeters[k])
            throw std::invalid_argument("FEA: invalid fixed box bounds");
    }
    self.ensureUnique().fixedBoxes.push_back({.minMeters = minMeters, .maxMeters = maxMeters});
    return self;
}

FeaScene3D FeaScene3D::withSymmetryPlane(this FeaScene3D self,
                                         std::uint8_t normalAxis012,
                                         double coordinateMeters,
                                         double toleranceMeters) {
    if (normalAxis012>2 || !(toleranceMeters>=0) || !std::isfinite(toleranceMeters) || !std::isfinite(coordinateMeters))
        throw std::invalid_argument("FEA: invalid symmetry plane");
    self.ensureUnique().symmetryPlanes.push_back({
        .axis012 = normalAxis012,
        .coordMeters = coordinateMeters,
        .tolMeters = toleranceMeters,
    });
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

FeaScene3D FeaScene3D::withPressureBox(this FeaScene3D self,
                                       std::array<double, 3> minMeters,
                                       std::array<double, 3> maxMeters,
                                       std::array<double, 3> outwardNormalHint,
                                       double pressurePa) {
    self.ensureUnique().pressureBoxes.push_back({
        .minMeters = minMeters,
        .maxMeters = maxMeters,
        .outwardNormalHint = outwardNormalHint,
        .pressurePa = pressurePa,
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

FeaScene3D FeaScene3D::withRigidBodyBox(this FeaScene3D self,
                                        std::array<double, 3> minMeters,
                                        std::array<double, 3> maxMeters,
                                        std::array<double, 3> refNodeMeters,
                                        std::array<double, 3> appliedForceN,
                                        std::array<double, 3> appliedMomentNm) {
    self.ensureUnique().rigidBodies.push_back({
        .minMeters = minMeters,
        .maxMeters = maxMeters,
        .refNodeMeters = refNodeMeters,
        .appliedForceN = appliedForceN,
        .appliedMomentNm = appliedMomentNm,
    });
    return self;
}

FeaScene3D FeaScene3D::withMpcEquation(this FeaScene3D self,
                                       std::array<double, 3> boxAMin,
                                       std::array<double, 3> boxAMax,
                                       std::uint8_t dofA123,
                                       double coeffA,
                                       std::array<double, 3> boxBMin,
                                       std::array<double, 3> boxBMax,
                                       std::uint8_t dofB123,
                                       double coeffB) {
    if (dofA123 < 1 || dofA123 > 3 || dofB123 < 1 || dofB123 > 3)
        throw std::invalid_argument("FEA: MPC translation DOF must be 1, 2 or 3");
    self.ensureUnique().mpcEquations.push_back({
        .boxAMin = boxAMin, .boxAMax = boxAMax,
        .dofA123 = std::clamp<std::uint8_t>(dofA123, 1U, 3U), .coeffA = coeffA,
        .boxBMin = boxBMin, .boxBMax = boxBMax,
        .dofB123 = std::clamp<std::uint8_t>(dofB123, 1U, 3U), .coeffB = coeffB,
    });
    return self;
}

FeaScene3D FeaScene3D::withTemperatureDelta(this FeaScene3D self, double deltaTKelvin) {
    self.ensureUnique().temperatureDeltaK = deltaTKelvin;
    return self;
}

FeaScene3D FeaScene3D::withInitialTemperature(this FeaScene3D self, double tempKelvin) {
    auto& d = self.ensureUnique();
    d.initialTemperatureK = tempKelvin;
    d.hasInitialTemp = true;
    return self;
}

FeaScene3D FeaScene3D::withTemperatureBox(this FeaScene3D self,
                                          std::array<double, 3> minMeters,
                                          std::array<double, 3> maxMeters,
                                          double tempKelvin) {
    if (!(tempKelvin>=0) || !std::isfinite(tempKelvin))
        throw std::invalid_argument("FEA: invalid prescribed temperature");
    self.ensureUnique().tempBoxes.push_back({.minMeters = minMeters, .maxMeters = maxMeters, .tempKelvin = tempKelvin});
    return self;
}

FeaScene3D FeaScene3D::withConvectionFilmBox(this FeaScene3D self,
                                             std::array<double, 3> minMeters,
                                             std::array<double, 3> maxMeters,
                                             double filmCoeffWm2K,
                                             double sinkTempKelvin) {
    if (!(sinkTempKelvin>=0 && std::isfinite(sinkTempKelvin) && filmCoeffWm2K>=0 && std::isfinite(filmCoeffWm2K)))
        throw std::invalid_argument("FEA: invalid heat transfer boundary");
    self.ensureUnique().filmBoxes.push_back({
        .minMeters = minMeters, .maxMeters = maxMeters,
        .hCoeffWm2K = filmCoeffWm2K, .sinkTempK = sinkTempKelvin,
    });
    return self;
}

FeaScene3D FeaScene3D::withRadiationBox(this FeaScene3D self,
                                        std::array<double, 3> minMeters,
                                        std::array<double, 3> maxMeters,
                                        double emissivity,
                                        double sinkTempKelvin) {
    if (!(sinkTempKelvin>=0 && std::isfinite(sinkTempKelvin) && emissivity>=0 && emissivity<=1))
        throw std::invalid_argument("FEA: invalid heat transfer boundary");
    self.ensureUnique().radBoxes.push_back({
        .minMeters = minMeters, .maxMeters = maxMeters,
        .emissivity = emissivity, .sinkTempK = sinkTempKelvin,
    });
    return self;
}

FeaScene3D FeaScene3D::withTieContact(this FeaScene3D self,
                                      std::string slavePartName,
                                      std::string masterPartName,
                                      double positionToleranceMeters) {
    if (!(positionToleranceMeters>0) || !std::isfinite(positionToleranceMeters))
        throw std::invalid_argument("FEA: invalid tie tolerance");
    self.ensureUnique().tieContacts.push_back({
        .slavePart = std::move(slavePartName),
        .masterPart = std::move(masterPartName),
        .tolMeters = positionToleranceMeters,
    });
    return self;
}

FeaScene3D FeaScene3D::withSurfaceContact(this FeaScene3D self,
                                          std::string slavePartName,
                                          std::string masterPartName,
                                          double frictionCoeff,
                                          double penaltyStiffnessPaPerM,
                                          double stickSlopePaPerM) {
    if (!(frictionCoeff>=0 && penaltyStiffnessPaPerM>0 && stickSlopePaPerM>0) ||
        !std::isfinite(frictionCoeff+penaltyStiffnessPaPerM+stickSlopePaPerM))
        throw std::invalid_argument("FEA: invalid contact friction, penalty or stick slope");
    self.ensureUnique().surfaceContacts.push_back({
        .slavePart = std::move(slavePartName),
        .masterPart = std::move(masterPartName),
        .frictionCoeff = frictionCoeff,
        .penaltyPaPerM = penaltyStiffnessPaPerM,
        .stickSlopePaPerM = stickSlopePaPerM,
    });
    return self;
}

FeaScene3D FeaScene3D::withPretensionBox(this FeaScene3D self,
                                         std::array<double, 3> minMeters,
                                         std::array<double, 3> maxMeters,
                                         std::array<double, 3> axisDir,
                                         double pretensionForceN) {
    if (!std::isfinite(pretensionForceN))
        throw std::invalid_argument("FEA: non-finite pretension force");
    double aLenSq = 0.0;
    for (std::size_t k = 0; k < 3U; ++k) {
        if (!std::isfinite(minMeters[k]) || !std::isfinite(maxMeters[k]) || minMeters[k] > maxMeters[k] ||
            !std::isfinite(axisDir[k]))
            throw std::invalid_argument("FEA: invalid pretension box or axis");
        aLenSq += axisDir[k] * axisDir[k];
    }
    if (!(aLenSq > 0.0) || !std::isfinite(aLenSq))
        throw std::invalid_argument("FEA: zero-length pretension axis direction");
    self.ensureUnique().pretensions.push_back({
        .minMeters = minMeters, .maxMeters = maxMeters,
        .axisDir = axisDir, .forceN = pretensionForceN,
    });
    return self;
}

FeaScene3D FeaScene3D::withFluidLoadFromOpenFoam(this FeaScene3D self,
                                                 const VelocityField2D& fluidField,
                                                 std::array<double, 3> targetBoxMin,
                                                 std::array<double, 3> targetBoxMax,
                                                 double fluidDensityKgPerM3,
                                                 double pressureScale) {
    const auto& vf = fluidField;
    const auto n = vf.cellCount();
    if (!n || vf.uxMps.size()!=n || vf.uyMps.size()!=n ||
        (!vf.solidMask.empty() && vf.solidMask.size()!=n) ||
        !(fluidDensityKgPerM3 >= 0) || !std::isfinite(fluidDensityKgPerM3) || !std::isfinite(pressureScale))
        throw std::invalid_argument("FEA fluid load: invalid field, density or pressure scale");
    std::array<double,3> extent{};
    for (unsigned k=0; k<3; ++k) {
        extent[k] = targetBoxMax[k]-targetBoxMin[k];
        if (!std::isfinite(extent[k]) || extent[k]<0)
            throw std::invalid_argument("FEA fluid load: invalid target box");
    }
    // Integrate projected drag per fluid sample before averaging. Oblique and
    // opposing flows do not share the same projected area.
    double fx=0, fy=0;
    std::size_t samples=0;
    for (std::size_t i=0; i<n; ++i) {
        if (!vf.solidMask.empty() && vf.solidMask[i]) continue;
        const double u=vf.uxMps[i], v=vf.uyMps[i];
        const double speedArea = extent[2]*(std::abs(u)*extent[1]+std::abs(v)*extent[0]);
        fx += u*speedArea;
        fy += v*speedArea;
        ++samples;
    }
    if (!samples) throw std::invalid_argument("FEA fluid load: no fluid cells");
    const double scale=0.5*fluidDensityKgPerM3*pressureScale/static_cast<double>(samples);
    fx *= scale;
    fy *= scale;
    if (!std::isfinite(fx) || !std::isfinite(fy))
        throw std::invalid_argument("FEA fluid load: non-finite force");
    if (fx!=0 || fy!=0)
        self.ensureUnique().forceBoxes.push_back({.minMeters=targetBoxMin, .maxMeters=targetBoxMax,
                                                 .totalForceN={fx,fy,0.0}});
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
    const bool hasAnyGeom = !d.mesh.empty() || !d.parts.empty() || d.hexBox.active || d.shellGrid.active || d.beamChain.active;
    if (!d.parts.empty() && (!d.mesh.empty() || d.hexBox.active || d.shellGrid.active || d.beamChain.active))
        throw std::invalid_argument("FEA: cannot mix addPart with a standalone mesh");
    if (!hasAnyGeom) {
        throw std::invalid_argument("FeaScene3D::solve: empty mesh/geometry");
    }

    if (!d.surfaceContacts.empty() && (d.analysis==FeaAnalysisKind::ModalFrequencies ||
        d.analysis==FeaAnalysisKind::Buckling || d.analysis==FeaAnalysisKind::SteadyStateDynamics ||
        d.analysis==FeaAnalysisKind::HeatTransfer))
        throw std::invalid_argument("FEA: frictional contact needs a mechanical equilibrium or transient step");
    const bool thermalBoundary = !d.tempBoxes.empty() || !d.filmBoxes.empty() || !d.radBoxes.empty();
    if (thermalBoundary && d.analysis!=FeaAnalysisKind::HeatTransfer && d.analysis!=FeaAnalysisKind::ThermalMechanical)
        throw std::invalid_argument("FEA: thermal boundaries require heat transfer or thermomechanical analysis");
    if (!(d.initialTemperatureK >= 0 && d.initialTemperatureK+d.temperatureDeltaK >= 0) ||
        !std::isfinite(d.initialTemperatureK+d.temperatureDeltaK))
        throw std::invalid_argument("FEA: invalid absolute temperature");
    if (d.temperatureDeltaK!=0 && (thermalBoundary ||
        (d.analysis!=FeaAnalysisKind::ThermalMechanical && d.analysis!=FeaAnalysisKind::StaticLinear &&
         d.analysis!=FeaAnalysisKind::StaticNonlinear)))
        throw std::invalid_argument("FEA: uniform temperature delta requires a static analysis without thermal boundaries");
    if (!d.parts.empty() || !d.tieContacts.empty() || !d.surfaceContacts.empty()) {
        std::unordered_set<std::string> names;
        for (const auto& p : d.parts)
            if (p.name.empty() || p.mesh.empty() || !names.insert(p.name).second)
                throw std::invalid_argument("FEA: expected distinct named, nonempty parts");
        std::set<std::pair<std::string,std::string>> pairs;
        const auto checkPair = [&](const auto& pair) {
            const auto& a=pair.slavePart;
            const auto& b=pair.masterPart;
            if (a==b || !names.contains(a) || !names.contains(b) ||
                !pairs.emplace(std::min(a,b),std::max(a,b)).second)
                throw std::invalid_argument("FEA: unknown, identical or conflicting contact pair: "+a+" / "+b);
        };
        for (const auto& pair : d.tieContacts) checkPair(pair);
        for (const auto& pair : d.surfaceContacts) checkPair(pair);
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
    if (!std::filesystem::create_directory(workDir))
        throw std::runtime_error("CalculiX: job directory already exists");

    struct DirGuard {
        std::filesystem::path p;
        ~DirGuard() {
            std::error_code ec;
            std::filesystem::remove_all(p, ec);
        }
    } guard{workDir};

    // Build unified corner-node & element representation
    std::vector<double> cornerPos;
    std::vector<double> allNodePos;
    std::vector<std::uint32_t> surfTris;
    std::vector<std::uint32_t> outTetIndices;

    struct ElemBlock {
        std::string elsetName{};
        std::string matName{};
        std::string partName{};
        std::string ccxType{}; // C3D4, C3D10, C3D8, C3D20R, S8R, B32
        FeaMaterialDesc material{};
        std::size_t elemIdStart{1U}; // 1-based CalculiX element IDs
        std::vector<std::vector<std::uint32_t>> elems{}; // 0-based node indices into allNodePos
        // Face map for surface pressure / contact / film / radiation: (elemId 1-based, ccxFaceIdx 1..6, 3 corner node indices)
        struct FaceEntry {
            std::size_t elemId{0U};
            int faceIdx{1};
            std::array<std::uint32_t, 3> tri{};
            std::optional<std::uint32_t> fourth{};
        };
        std::vector<FaceEntry> faces{};
    };
    std::vector<ElemBlock> blocks;

    auto addEdgeMid = [&](std::unordered_map<std::uint64_t, std::uint32_t>& edgeMid, std::uint32_t a, std::uint32_t b) -> std::uint32_t {
        const std::uint32_t lo = std::min(a, b);
        const std::uint32_t hi = std::max(a, b);
        const std::uint64_t key = (static_cast<std::uint64_t>(lo) << 32U) | static_cast<std::uint64_t>(hi);
        if (const auto it = edgeMid.find(key); it != edgeMid.end()) return it->second;
        const std::uint32_t id = static_cast<std::uint32_t>(allNodePos.size() / 3U);
        allNodePos.push_back(0.5 * (allNodePos[lo * 3U + 0U] + allNodePos[hi * 3U + 0U]));
        allNodePos.push_back(0.5 * (allNodePos[lo * 3U + 1U] + allNodePos[hi * 3U + 1U]));
        allNodePos.push_back(0.5 * (allNodePos[lo * 3U + 2U] + allNodePos[hi * 3U + 2U]));
        edgeMid.emplace(key, id);
        return id;
    };

    std::size_t nextElemId = 1U;
    std::size_t nCornerNodes = 0U;

    const bool mechanical=d.analysis!=FeaAnalysisKind::HeatTransfer;
    const bool quadraticHex=d.hexBox.quadratic || (mechanical && lockingRisk(d.material));
    // Keep all connected parts conforming when any material needs enrichment.
    const bool quadraticTet=d.quadraticElements || (mechanical && (d.parts.empty()
        ? lockingRisk(d.material) : std::any_of(d.parts.begin(),d.parts.end(),
            [](const auto& part){return lockingRisk(part.material);})));
    FeaElementKind solvedKind=d.elementKind;
    if (d.hexBox.active) {
        const std::uint32_t cx = d.hexBox.nx, cy = d.hexBox.ny, cz = d.hexBox.nz;
        const std::uint32_t vx = cx + 1U, vy = cy + 1U, vz = cz + 1U;
        for (std::uint32_t k = 0; k < vz; ++k) {
            const double z = d.hexBox.minMeters[2] + (d.hexBox.maxMeters[2] - d.hexBox.minMeters[2]) * (static_cast<double>(k) / cz);
            for (std::uint32_t j = 0; j < vy; ++j) {
                const double y = d.hexBox.minMeters[1] + (d.hexBox.maxMeters[1] - d.hexBox.minMeters[1]) * (static_cast<double>(j) / cy);
                for (std::uint32_t i = 0; i < vx; ++i) {
                    const double x = d.hexBox.minMeters[0] + (d.hexBox.maxMeters[0] - d.hexBox.minMeters[0]) * (static_cast<double>(i) / cx);
                    cornerPos.insert(cornerPos.end(), {x, y, z});
                }
            }
        }
        allNodePos = cornerPos;
        nCornerNodes = cornerPos.size() / 3U;
        auto nid = [&](std::uint32_t i, std::uint32_t j, std::uint32_t k) -> std::uint32_t {
            return (k * vy + j) * vx + i;
        };
        ElemBlock blk{};
        blk.elsetName = "EALL";
        blk.matName = "MAT1";
        blk.partName = "default";
        // Reduced integration can introduce spurious low buckling modes in thin columns.
        const bool fullIntegration = quadraticHex && d.analysis==FeaAnalysisKind::Buckling;
        solvedKind = fullIntegration ? FeaElementKind::HexC3D20 :
                     quadraticHex ? FeaElementKind::HexC3D20R : FeaElementKind::HexC3D8;
        blk.ccxType = fullIntegration ? "C3D20" : quadraticHex ? "C3D20R" : "C3D8";
        blk.material = d.material;
        blk.elemIdStart = nextElemId;
        std::unordered_map<std::uint64_t, std::uint32_t> edgeMid;
        for (std::uint32_t k = 0; k < cz; ++k) {
            for (std::uint32_t j = 0; j < cy; ++j) {
                for (std::uint32_t i = 0; i < cx; ++i) {
                    const std::uint32_t n1 = nid(i, j, k);
                    const std::uint32_t n2 = nid(i + 1U, j, k);
                    const std::uint32_t n3 = nid(i + 1U, j + 1U, k);
                    const std::uint32_t n4 = nid(i, j + 1U, k);
                    const std::uint32_t n5 = nid(i, j, k + 1U);
                    const std::uint32_t n6 = nid(i + 1U, j, k + 1U);
                    const std::uint32_t n7 = nid(i + 1U, j + 1U, k + 1U);
                    const std::uint32_t n8 = nid(i, j + 1U, k + 1U);
                    const std::size_t eid = nextElemId++;
                    if (quadraticHex) {
                        blk.elems.push_back({
                            n1, n2, n3, n4, n5, n6, n7, n8,
                            addEdgeMid(edgeMid, n1, n2), addEdgeMid(edgeMid, n2, n3),
                            addEdgeMid(edgeMid, n3, n4), addEdgeMid(edgeMid, n4, n1),
                            addEdgeMid(edgeMid, n5, n6), addEdgeMid(edgeMid, n6, n7),
                            addEdgeMid(edgeMid, n7, n8), addEdgeMid(edgeMid, n8, n5),
                            addEdgeMid(edgeMid, n1, n5), addEdgeMid(edgeMid, n2, n6),
                            addEdgeMid(edgeMid, n3, n7), addEdgeMid(edgeMid, n4, n8),
                        });
                    } else {
                        blk.elems.push_back({n1, n2, n3, n4, n5, n6, n7, n8});
                    }
                    // CalculiX C3D8/C3D20R faces: 1=(1-2-3-4,-Z), 2=(5-8-7-6,+Z), 3=(1-5-6-2,-Y), 4=(2-6-7-3,+X), 5=(3-7-8-4,+Y), 6=(4-8-5-1,-X)
                    if (k == 0U) { blk.faces.push_back({eid, 1, {n1, n4, n3}, n2}); surfTris.insert(surfTris.end(), {n1, n4, n3, n1, n3, n2}); }
                    if (k + 1U == cz) { blk.faces.push_back({eid, 2, {n5, n6, n7}, n8}); surfTris.insert(surfTris.end(), {n5, n6, n7, n5, n7, n8}); }
                    if (j == 0U) { blk.faces.push_back({eid, 3, {n1, n2, n6}, n5}); surfTris.insert(surfTris.end(), {n1, n2, n6, n1, n6, n5}); }
                    if (i + 1U == cx) { blk.faces.push_back({eid, 4, {n2, n3, n7}, n6}); surfTris.insert(surfTris.end(), {n2, n3, n7, n2, n7, n6}); }
                    if (j + 1U == cy) { blk.faces.push_back({eid, 5, {n3, n4, n8}, n7}); surfTris.insert(surfTris.end(), {n3, n4, n8, n3, n8, n7}); }
                    if (i == 0U) { blk.faces.push_back({eid, 6, {n4, n1, n5}, n8}); surfTris.insert(surfTris.end(), {n4, n1, n5, n4, n5, n8}); }
                }
            }
        }
        blocks.push_back(std::move(blk));
    } else if (d.shellGrid.active) {
        const std::uint32_t cx = d.shellGrid.nx, cy = d.shellGrid.ny;
        const std::uint32_t vx = cx + 1U, vy = cy + 1U;
        for (std::uint32_t j = 0; j < vy; ++j) {
            const double y = d.shellGrid.minXy[1] + (d.shellGrid.maxXy[1] - d.shellGrid.minXy[1]) * (static_cast<double>(j) / cy);
            for (std::uint32_t i = 0; i < vx; ++i) {
                const double x = d.shellGrid.minXy[0] + (d.shellGrid.maxXy[0] - d.shellGrid.minXy[0]) * (static_cast<double>(i) / cx);
                cornerPos.insert(cornerPos.end(), {x, y, d.shellGrid.zMeters});
            }
        }
        allNodePos = cornerPos;
        nCornerNodes = cornerPos.size() / 3U;
        auto nid = [&](std::uint32_t i, std::uint32_t j) -> std::uint32_t { return j * vx + i; };
        ElemBlock blk{};
        blk.elsetName = "EALL";
        blk.matName = "MAT1";
        blk.partName = "default";
        blk.ccxType = "S8R";
        blk.material = d.material;
        blk.elemIdStart = nextElemId;
        std::unordered_map<std::uint64_t, std::uint32_t> edgeMid;
        for (std::uint32_t j = 0; j < cy; ++j) {
            for (std::uint32_t i = 0; i < cx; ++i) {
                const std::uint32_t n1 = nid(i, j), n2 = nid(i + 1U, j), n3 = nid(i + 1U, j + 1U), n4 = nid(i, j + 1U);
                const std::size_t eid = nextElemId++;
                blk.elems.push_back({
                    n1, n2, n3, n4,
                    addEdgeMid(edgeMid, n1, n2), addEdgeMid(edgeMid, n2, n3),
                    addEdgeMid(edgeMid, n3, n4), addEdgeMid(edgeMid, n4, n1),
                });
                blk.faces.push_back({eid, 1, {n1, n2, n3}, n4});
                surfTris.insert(surfTris.end(), {n1, n2, n3, n1, n3, n4});
            }
        }
        blocks.push_back(std::move(blk));
    } else if (d.beamChain.active) {
        if (d.beamChain.points.size() < 2U) {
            throw std::invalid_argument("FeaScene3D::solve: beamChain requires at least 2 points");
        }
        for (const auto& p : d.beamChain.points) {
            cornerPos.insert(cornerPos.end(), {p[0], p[1], p[2]});
        }
        allNodePos = cornerPos;
        nCornerNodes = cornerPos.size() / 3U;
        ElemBlock blk{};
        blk.elsetName = "EALL";
        blk.matName = "MAT1";
        blk.partName = "default";
        blk.ccxType = "B32";
        blk.material = d.material;
        blk.elemIdStart = nextElemId;
        std::unordered_map<std::uint64_t, std::uint32_t> edgeMid;
        for (std::size_t i = 0; i + 1U < d.beamChain.points.size(); ++i) {
            const auto n1 = static_cast<std::uint32_t>(i);
            const auto n2 = static_cast<std::uint32_t>(i + 1U);
            const auto mid = addEdgeMid(edgeMid, n1, n2);
            blk.elems.push_back({n1, mid, n2});
            ++nextElemId;
        }
        blocks.push_back(std::move(blk));
    } else {
        // Single-part or multi-part tetrahedral assembly (C3D4 / C3D10)
        std::vector<Data::NamedPart> activeParts;
        if (!d.parts.empty()) {
            activeParts = d.parts;
        } else {
            activeParts.push_back({.name = "default", .mesh = d.mesh, .material = d.material});
        }

        // First concatenate all corner nodes across all parts so corner node IDs are 1..nCornerNodes
        std::vector<std::uint32_t> partNodeOffsets;
        partNodeOffsets.reserve(activeParts.size());
        solvedKind=quadraticTet ? FeaElementKind::TetC3D10 : FeaElementKind::TetC3D4;
        for (auto& pt : activeParts) {
            if (pt.mesh.nodePositionsXyz.size()%3 || pt.mesh.tetIndices.size()%4 ||
                pt.mesh.surfaceTriIndices.size()%3)
                throw std::invalid_argument("FEA: incomplete tetrahedral mesh");
            const auto count = pt.mesh.nodePositionsXyz.size()/3;
            for (const double value : pt.mesh.nodePositionsXyz)
                if (!std::isfinite(value))
                    throw std::invalid_argument("FEA: non-finite tetrahedral coordinate in "+pt.name);
            for (const auto* indices : {&pt.mesh.tetIndices,&pt.mesh.surfaceTriIndices})
                for (auto index : *indices)
                    if (index>=count) throw std::invalid_argument("FEA: invalid part node index");
            if (pt.mesh.empty()) throw std::invalid_argument("FEA: empty tetrahedral part");
            std::vector<bool> referenced(count);
            for (auto vertex : pt.mesh.tetIndices) referenced[vertex] = true;
            if (std::find(referenced.begin(),referenced.end(),false) != referenced.end())
                throw std::invalid_argument("FEA: unconnected tetrahedral node in "+pt.name);
            stucanvas::detail::orientAndCheckTets(pt.mesh.nodePositionsXyz.data(),pt.mesh.tetIndices.data(),
                                                  pt.mesh.tetCount(),pt.name.c_str());
            stucanvas::detail::checkInternalOverlap(
                {pt.mesh.nodePositionsXyz.data(),pt.mesh.tetIndices.data(),pt.mesh.tetCount()},pt.name.c_str());
            const auto offset = static_cast<std::uint32_t>(cornerPos.size() / 3U);
            partNodeOffsets.push_back(offset);
            cornerPos.insert(cornerPos.end(), pt.mesh.nodePositionsXyz.begin(), pt.mesh.nodePositionsXyz.end());
            for (std::uint32_t idx : pt.mesh.surfaceTriIndices) {
                surfTris.push_back(idx + offset);
            }
            for (std::uint32_t idx : pt.mesh.tetIndices) {
                outTetIndices.push_back(idx + offset);
            }
        }
        auto view=[&](const std::string& name) -> stucanvas::detail::TetView {
            for (const auto& pt : activeParts) if (pt.name==name)
                return {pt.mesh.nodePositionsXyz.data(),pt.mesh.tetIndices.data(),pt.mesh.tetCount()};
            throw std::invalid_argument("FEA: unknown contact part "+name);
        };
        for (const auto& pair : d.surfaceContacts)
            stucanvas::detail::checkContactOverlap(view(pair.slavePart), view(pair.masterPart),
                                                 pair.slavePart.c_str(),pair.masterPart.c_str());
        allNodePos = cornerPos;
        nCornerNodes = cornerPos.size() / 3U;

        for (std::size_t pi = 0; pi < activeParts.size(); ++pi) {
            const auto& pt = activeParts[pi];
            const std::uint32_t off = partNodeOffsets[pi];
            const std::size_t nTets = pt.mesh.tetCount();
            ElemBlock blk{};
            blk.elsetName = (activeParts.size() == 1U) ? "EALL" : ("EPART_" + std::to_string(pi));
            blk.matName = (activeParts.size() == 1U) ? "MAT1" : ("MAT_" + std::to_string(pi));
            blk.partName = pt.name;
            blk.ccxType = quadraticTet ? "C3D10" : "C3D4";
            blk.material = pt.material;
            blk.elemIdStart = nextElemId;

            std::unordered_map<std::uint64_t, std::uint32_t> edgeMid;
            // Check topology even for volume-only loads. A flat list avoids
            // allocating a hash node for every face in large assemblies.
            struct Face {
                std::array<std::uint32_t,3> sorted;
                std::uint32_t localElement;
                int ccxFace;
                bool reversed;
            };
            const bool needSurfaceFaces = !d.pressureBoxes.empty() || !d.tieContacts.empty() ||
                                          !d.surfaceContacts.empty() || !d.filmBoxes.empty() ||
                                          !d.radBoxes.empty();
            std::vector<Face> faces;
            faces.reserve(nTets * 4U);
            for (std::size_t e = 0; e < nTets; ++e) {
                const std::uint32_t n0 = pt.mesh.tetIndices[e * 4U + 0U] + off;
                const std::uint32_t n1 = pt.mesh.tetIndices[e * 4U + 1U] + off;
                const std::uint32_t n2 = pt.mesh.tetIndices[e * 4U + 2U] + off;
                const std::uint32_t n3 = pt.mesh.tetIndices[e * 4U + 3U] + off;
                ++nextElemId;
                if (quadraticTet) {
                    blk.elems.push_back({
                        n0, n1, n2, n3,
                        addEdgeMid(edgeMid, n0, n1), addEdgeMid(edgeMid, n1, n2), addEdgeMid(edgeMid, n2, n0),
                        addEdgeMid(edgeMid, n0, n3), addEdgeMid(edgeMid, n1, n3), addEdgeMid(edgeMid, n2, n3),
                    });
                } else {
                    blk.elems.push_back({n0, n1, n2, n3});
                }
                // CalculiX faces wind inward on the positively oriented tets.
                const std::array<std::array<std::uint32_t,3>,4> inward{{
                    {n0,n1,n2}, {n0,n3,n1}, {n1,n3,n2}, {n2,n3,n0}}};
                for (int f=0; f<4; ++f) {
                    auto tri = inward[f];
                    std::rotate(tri.begin(),std::min_element(tri.begin(),tri.end()),tri.end());
                    const bool reversed = tri[1] > tri[2];
                    if (reversed) std::swap(tri[1],tri[2]);
                    faces.push_back({tri,static_cast<std::uint32_t>(e),f+1,reversed});
                }
            }
            std::ranges::sort(faces,{},&Face::sorted);
            for (std::size_t i=0; i<faces.size(); ++i) {
                const auto& face = faces[i];
                if (i+1 < faces.size() && faces[i+1].sorted == face.sorted) {
                    if (i+2 < faces.size() && faces[i+2].sorted == face.sorted)
                        throw std::invalid_argument("FEA: non-manifold tetrahedral face in "+pt.name);
                    if (faces[i+1].reversed == face.reversed)
                        throw std::invalid_argument("FEA: overlapping tetrahedra on the same side of a face in "+pt.name);
                    ++i;
                } else if (needSurfaceFaces) {
                    auto outward = face.sorted;
                    if (!face.reversed) std::swap(outward[1],outward[2]);
                    blk.faces.push_back({blk.elemIdStart+face.localElement,face.ccxFace,outward});
                }
            }
            blocks.push_back(std::move(blk));
        }
    }

    // Reserve extra reference/rotational nodes for *RIGID BODY constraints
    struct RigidNodeIds {
        std::size_t refNodeId{0U};
        std::size_t rotNodeId{0U};
    };
    std::vector<RigidNodeIds> rigidIds;
    for (const auto& rb : d.rigidBodies) {
        const std::size_t refId = (allNodePos.size() / 3U) + 1U;
        allNodePos.insert(allNodePos.end(), {rb.refNodeMeters[0], rb.refNodeMeters[1], rb.refNodeMeters[2]});
        const std::size_t rotId = (allNodePos.size() / 3U) + 1U;
        allNodePos.insert(allNodePos.end(), {rb.refNodeMeters[0], rb.refNodeMeters[1], rb.refNodeMeters[2]});
        rigidIds.push_back({refId, rotId});
    }

    const std::size_t nAllNodes = allNodePos.size() / 3U;
    const std::string jobName = "storm_fea";
    const bool isThermalCoupled = (d.analysis == FeaAnalysisKind::ThermalMechanical) &&
                                  (!d.tempBoxes.empty() || !d.filmBoxes.empty() || !d.radBoxes.empty());
    const bool isThermalAny = (d.analysis == FeaAnalysisKind::HeatTransfer) ||
                              (d.analysis == FeaAnalysisKind::ThermalMechanical) ||
                              d.temperatureDeltaK != 0.0 ||
                              !d.tempBoxes.empty() || !d.filmBoxes.empty() || !d.radBoxes.empty();
    const bool isShellOrBeam = (d.elementKind == FeaElementKind::ShellS8R || d.elementKind == FeaElementKind::BeamB32);
    const bool hasPlastic = std::any_of(blocks.begin(), blocks.end(), [](const ElemBlock& b) {
        return b.material.kind == FeaMaterialKind::ElastoplasticJ2 ||
               b.material.kind == FeaMaterialKind::ViscoplasticCreep;
    });

    const bool hasHyperelastic = std::any_of(blocks.begin(), blocks.end(), [](const ElemBlock& b) {
        return b.material.kind == FeaMaterialKind::HyperelasticNeoHookean ||
               b.material.kind == FeaMaterialKind::HyperelasticMooneyRivlin ||
               b.material.kind == FeaMaterialKind::HyperelasticArrudaBoyce;
    });
    const bool useNlgeom = (d.analysis == FeaAnalysisKind::StaticNonlinear) || hasHyperelastic || !d.surfaceContacts.empty();

    const bool hasCreep = std::any_of(blocks.begin(),blocks.end(), [](const auto& b) {
        return b.material.kind==FeaMaterialKind::ViscoplasticCreep;
    });
    if (hasCreep && d.analysis!=FeaAnalysisKind::StaticLinear && d.analysis!=FeaAnalysisKind::StaticNonlinear)
        throw std::invalid_argument("FEA: Norton creep requires a static VISCO step with withDynamicTime");
    // CCX 2.23 incplas.f floors A*t^m at 1e-20. Use MN, m, s for the
    // entire VISCO deck, so that stress is in MPa and A' = A*(1e6)^n.
    const double unitForce = hasCreep ? 1e6 : 1.0;
    auto solverMaterial = [&](FeaMaterialDesc m) {
        if (!hasCreep) return m;
        m.densityKgPerM3 /= unitForce;
        m.youngsModulusPa /= unitForce;
        m.yieldStressPa /= unitForce;
        m.hardeningModulusPa /= unitForce;
        m.mooneyC10Pa /= unitForce;
        m.mooneyC01Pa /= unitForce;
        m.mooneyD1PerPa *= unitForce;
        m.thermalConductivityWmK /= unitForce;
        for (auto& v : m.orthoYoungsPa) v /= unitForce;
        for (auto& v : m.orthoShearPa) v /= unitForce;
        if (m.kind==FeaMaterialKind::ViscoplasticCreep) {
            const double duration=d.explicitTime ? d.dynamicTotalSeconds : 1.0;
            const double dt=d.explicitTime ? d.dynamicDtSeconds : 0.05;
            const double first=std::min(1e-6,dt*0.01);
            m.creepA *= std::pow(unitForce,m.creepN);
            const double minA=m.creepA*std::pow(m.creepM>=0 ? first : duration,m.creepM);
            if (!(minA>=1e-20) || !std::isfinite(minA))
                throw std::invalid_argument("FEA: Norton coefficient outside CCX range after conversion to MPa");
        }
        return m;
    };

    // Delegate triangle/quad centroid and Newell normal computation to CGAL.
    auto faceCentroidAndNormal = [&](const ElemBlock::FaceEntry& face) -> std::pair<std::array<double, 3>, std::array<double, 3>> {
        const auto& tri = face.tri;
        const double* pa = &allNodePos[tri[0] * 3U];
        const double* pb = &allNodePos[tri[1] * 3U];
        const double* pc = &allNodePos[tri[2] * 3U];
        const double* pd = face.fourth ? &allNodePos[(*face.fourth) * 3U] : nullptr;
        std::array<double, 3> cent{};
        std::array<double, 3> nrm{};
        stucanvas::detail::computeFaceCentroidAndNormal(pa, pb, pc, pd, cent.data(), nrm.data());
        return {cent, nrm};
    };

    // Write CalculiX 2.23 .inp deck
    {
        std::ofstream inp(workDir / (jobName + ".inp"));
        inp << std::setprecision(12);
        inp << "*HEADING\nStuCanvas Storm Industrial FEA (CalculiX 2.23)\n";
        if (!d.radBoxes.empty()) {
            inp << "*PHYSICAL CONSTANTS, ABSOLUTE ZERO=0.0, STEFAN BOLTZMANN=" << (5.670374419e-8 / unitForce) << "\n";
        }
        inp << "*NODE, NSET=NALL\n";
        for (std::size_t i = 0; i < nAllNodes; ++i) {
            inp << (i + 1U) << ", "
                << allNodePos[i * 3U + 0U] << ", "
                << allNodePos[i * 3U + 1U] << ", "
                << allNodePos[i * 3U + 2U] << "\n";
        }

        for (const auto& blk : blocks) {
            inp << "*ELEMENT, TYPE=" << blk.ccxType << ", ELSET=" << blk.elsetName << "\n";
            for (std::size_t e = 0; e < blk.elems.size(); ++e) {
                inp << (blk.elemIdStart + e);
                std::size_t col = 1U;
                for (std::size_t k = 0; k < blk.elems[e].size(); ++k) {
                    if (col == 16U) {
                        inp << ",\n" << (blk.elems[e][k] + 1U);
                        col = 1U;
                    } else {
                        inp << ", " << (blk.elems[e][k] + 1U);
                        ++col;
                    }
                }
                inp << "\n";
            }
        }
        if (blocks.size() > 1U) {
            inp << "*ELSET, ELSET=EALL\n";
            for (std::size_t bi = 0; bi < blocks.size(); ++bi) {
                inp << blocks[bi].elsetName << (bi + 1U == blocks.size() ? "\n" : ", ");
            }
        }

        // Fixed boundary node set
        std::vector<std::size_t> fixedNodes;
        for (std::size_t i = 0; i < nAllNodes - rigidIds.size() * 2U; ++i) {
            const double x = allNodePos[i * 3U + 0U], y = allNodePos[i * 3U + 1U], z = allNodePos[i * 3U + 2U];
            for (const auto& fb : d.fixedBoxes) {
                if (inBox3(x, y, z, fb.minMeters, fb.maxMeters)) {
                    fixedNodes.push_back(i + 1U);
                    break;
                }
            }
        }
        writeNodeSet(inp, "NFIX", fixedNodes);

        // Materials & Sections (StaticLinear strictly enforces linear elastic response)
        const bool allowPlastic = (d.analysis != FeaAnalysisKind::StaticLinear &&
                                   d.analysis != FeaAnalysisKind::ModalFrequencies &&
                                   d.analysis != FeaAnalysisKind::Buckling &&
                                   d.analysis != FeaAnalysisKind::SteadyStateDynamics &&
                                   d.analysis != FeaAnalysisKind::HeatTransfer);
        for (const auto& blk : blocks) {
            writeMaterialCards(inp, blk.matName, solverMaterial(blk.material), isThermalAny,
                               isThermalCoupled || d.analysis == FeaAnalysisKind::HeatTransfer,
                               allowPlastic,
                               d.rayleighAlpha, d.rayleighBeta);
            if (blk.ccxType == "S8R") {
                inp << "*SHELL SECTION, ELSET=" << blk.elsetName << ", MATERIAL=" << blk.matName << "\n"
                    << d.shellGrid.thicknessMeters << "\n";
            } else if (blk.ccxType == "B32") {
                // Parallel transport the section axis through bends. A threshold on each
                // segment's global Z component would introduce a spurious 90 degree twist.
                using V = std::array<double, 3>;
                auto dot = [](V a, V b) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; };
                auto unit = [&](V v) {
                    const double n = std::sqrt(dot(v, v));
                    if (!(n > 1e-12) || !std::isfinite(n))
                        throw std::invalid_argument("FEA: invalid or zero-length beam segment");
                    for (double& x : v) x /= n;
                    return v;
                };
                V prev{}, normal{0, 0, 1}, groupNormal{};
                std::size_t start = 0;
                auto writeGroup = [&](std::size_t end) {
                    const auto name = blk.elsetName + "_B" + std::to_string(start);
                    inp << "*ELSET, ELSET=" << name << ", GENERATE\n"
                        << blk.elemIdStart + start << ", " << blk.elemIdStart + end - 1 << ", 1\n"
                        << "*BEAM SECTION, ELSET=" << name << ", MATERIAL=" << blk.matName << ", SECTION=RECT\n"
                        << d.beamChain.widthMeters << ", " << d.beamChain.heightMeters << "\n"
                        << groupNormal[0] << ", " << groupNormal[1] << ", " << groupNormal[2] << "\n";
                };
                for (std::size_t i = 0; i < blk.elems.size(); ++i) {
                    const auto& elem = blk.elems[i];
                    V t{};
                    for (std::size_t j = 0; j < 3; ++j)
                        t[j] = allNodePos[3U * elem.back() + j] - allNodePos[3U * elem.front() + j];
                    t = unit(t);
                    if (i == 0) {
                        if (std::abs(t[2]) > 0.98) normal = {0, 1, 0};
                    } else {
                        const double denom = 1.0 + dot(prev, t);
                        if (denom > 1e-10) {
                            const double k = dot(normal, t) / denom;
                            for (std::size_t j = 0; j < 3; ++j) normal[j] -= k * (prev[j] + t[j]);
                        }
                    }
                    const double axial = dot(normal, t);
                    for (std::size_t j = 0; j < 3; ++j) normal[j] -= axial * t[j];
                    normal = unit(normal);
                    if (i == 0 || dot(normal, groupNormal) < 1.0 - 1e-14) {
                        if (i != 0) writeGroup(i);
                        start = i;
                        groupNormal = normal;
                    }
                    prev = t;
                }
                writeGroup(blk.elems.size());
            } else {
                inp << "*SOLID SECTION, ELSET=" << blk.elsetName << ", MATERIAL=" << blk.matName << "\n";
            }
        }

        // Track dependent DOFs individually as (nodeId, dof) pairs so independent DOFs on the same
        // node (e.g. Ax=Bx, Ay=By, Az=Bz, or X-MPC + Y-symmetry) are never dropped.
        auto dofKey = [](std::size_t nid, int dof) noexcept -> std::uint64_t {
            return (static_cast<std::uint64_t>(nid) << 4U) | static_cast<std::uint64_t>(dof & 0xF);
        };
        std::unordered_set<std::uint64_t> mpcDependentDofs;
        std::unordered_map<std::size_t, std::size_t> rigidOwnedNodes;

        // Rigid body constraints (*RIGID BODY) — reject empty or overlapping rigid body regions
        // loudly instead of silently dropping loads or stealing slave nodes.
        for (std::size_t ri = 0; ri < d.rigidBodies.size(); ++ri) {
            const auto& rb = d.rigidBodies[ri];
            std::vector<std::size_t> rNodes;
            for (std::size_t i = 0; i < nAllNodes - rigidIds.size() * 2U; ++i) {
                if (inBox3(allNodePos[i * 3U], allNodePos[i * 3U + 1U], allNodePos[i * 3U + 2U], rb.minMeters, rb.maxMeters)) {
                    const std::size_t nid = i + 1U;
                    if (rigidOwnedNodes.contains(nid)) {
                        throw std::invalid_argument(
                            "FeaScene3D::solve: overlapping rigid body regions share slave node " + std::to_string(nid));
                    }
                    rNodes.push_back(nid);
                }
            }
            if (rNodes.empty()) {
                throw std::invalid_argument(
                    "FeaScene3D::solve: rigid body region #" + std::to_string(ri) + " matched 0 nodes");
            }
            const int maxDof = isShellOrBeam ? 6 : 3;
            for (std::size_t nid : rNodes) {
                rigidOwnedNodes.emplace(nid, ri);
                for (int dof = 1; dof <= maxDof; ++dof) {
                    mpcDependentDofs.insert(dofKey(nid, dof));
                }
            }
            const std::string nset = "NRIGID_" + std::to_string(ri);
            writeNodeSet(inp, nset, rNodes);
            inp << "*RIGID BODY, NSET=" << nset
                << ", REF NODE=" << rigidIds[ri].refNodeId
                << ", ROT NODE=" << rigidIds[ri].rotNodeId << "\n";
        }

        // Keep prescribed DOFs independent. CalculiX eliminates the first term
        // of each equation, so swap both the indices and their coefficients.
        std::unordered_map<std::uint64_t, double> prescribed;
        auto prescribe = [&](std::size_t node, int dof, double value) {
            if (rigidOwnedNodes.contains(node))
                throw std::invalid_argument("FEA: boundary condition on a rigid dependent node");
            auto [it, inserted] = prescribed.emplace(dofKey(node, dof), value);
            if (!std::isfinite(value) || (!inserted && it->second != value))
                throw std::invalid_argument("FEA: invalid or conflicting prescribed displacements");
        };
        if (d.analysis != FeaAnalysisKind::HeatTransfer && (!d.mpcEquations.empty() || !rigidOwnedNodes.empty())) {
            for (auto nid : fixedNodes)
                for (int j = 1; j <= (isShellOrBeam ? 6 : 3); ++j) prescribe(nid, j, 0);
            for (std::size_t i = 0; i < nAllNodes - rigidIds.size() * 2U; ++i) {
                const auto* p = allNodePos.data() + i * 3U;
                for (const auto& sp : d.symmetryPlanes) {
                    if (std::abs(p[sp.axis012] - sp.coordMeters) > sp.tolMeters) continue;
                    if (rigidOwnedNodes.contains(i + 1)) continue;
                    prescribe(i + 1, sp.axis012 + 1, 0);
                    if (isShellOrBeam)
                        for (int j = 0; j < 3; ++j)
                            if (j != sp.axis012) prescribe(i + 1, j + 4, 0);
                }
                for (const auto& dr : d.dispBoxes)
                    if (inBox3(p[0], p[1], p[2], dr.minMeters, dr.maxMeters))
                        for (int j = 0; j < 3; ++j) prescribe(i + 1, j + 1, dr.displacementMeters[static_cast<std::size_t>(j)]);
            }
        }
        for (const auto& eq : d.mpcEquations) {
            if (!std::isfinite(eq.coeffA) || !std::isfinite(eq.coeffB) || eq.coeffA == 0 || eq.coeffB == 0)
                throw std::invalid_argument("FEA: two-term MPC requires two finite nonzero coefficients");
            std::vector<std::size_t> nA, nB;
            for (std::size_t i = 0; i < nAllNodes - rigidIds.size() * 2U; ++i) {
                const auto* p = allNodePos.data() + i * 3U;
                if (inBox3(p[0], p[1], p[2], eq.boxAMin, eq.boxAMax)) nA.push_back(i + 1U);
                if (inBox3(p[0], p[1], p[2], eq.boxBMin, eq.boxBMax)) nB.push_back(i + 1U);
            }
            if (nA.empty() || nA.size() != nB.size())
                throw std::invalid_argument("FEA: MPC regions must select equal nonzero node counts");
            for (std::size_t p = 0; p < nA.size(); ++p) {
                const auto a = dofKey(nA[p], eq.dofA123), b = dofKey(nB[p], eq.dofB123);
                if (a == b && eq.coeffA == -eq.coeffB) continue;
                if (a == b) throw std::invalid_argument("FEA: MPC requires two distinct DOFs");
                if (prescribed.contains(a) && prescribed.contains(b)) {
                    const double lhs = eq.coeffA * prescribed.at(a), rhs = eq.coeffB * prescribed.at(b);
                    if (std::abs(lhs + rhs) > 1e-12 * (std::abs(lhs) + std::abs(rhs)))
                        throw std::invalid_argument("FEA: MPC contradicts prescribed displacements");
                    continue;
                }
                const bool swap = prescribed.contains(a) || mpcDependentDofs.contains(a);
                const auto slave = swap ? b : a;
                if (prescribed.contains(slave) || !mpcDependentDofs.insert(slave).second)
                    throw std::invalid_argument("FEA: no independent DOF available for MPC elimination");
                auto term = [&](std::uint64_t key, double c) {
                    inp << (key >> 4U) << ", " << (key & 15U) << ", " << c;
                };
                inp << "*EQUATION\n2\n";
                term(slave, swap ? eq.coeffB : eq.coeffA);
                inp << ", ";
                term(swap ? a : b, swap ? eq.coeffA : eq.coeffB);
                inp << "\n";
            }
        }

        // Multi-part surfaces for *TIE and *CONTACT PAIR
        auto findPartBlock = [&](const std::string& name) -> std::optional<std::size_t> {
            for (std::size_t bi = 0; bi < blocks.size(); ++bi) {
                if (blocks[bi].partName == name) return bi;
            }
            return std::nullopt;
        };
        if (!d.tieContacts.empty() || !d.surfaceContacts.empty()) {
            for (std::size_t bi = 0; bi < blocks.size(); ++bi) {
                if (blocks[bi].faces.empty()) throw std::invalid_argument("FEA: no exterior faces on "+blocks[bi].partName);
                inp << "*SURFACE, NAME=SPART_" << bi << ", TYPE=ELEMENT\n";
                for (const auto& f : blocks[bi].faces) {
                    inp << f.elemId << ", S" << f.faceIdx << "\n";
                }
            }
            for (std::size_t ti = 0; ti < d.tieContacts.size(); ++ti) {
                const auto sIdx = findPartBlock(d.tieContacts[ti].slavePart);
                const auto mIdx = findPartBlock(d.tieContacts[ti].masterPart);
                if (sIdx && mIdx && *sIdx != *mIdx) {
                    inp << "*TIE, NAME=TIE_" << ti << ", POSITION TOLERANCE=" << d.tieContacts[ti].tolMeters << "\n"
                        << "SPART_" << *sIdx << ", SPART_" << *mIdx << "\n";
                }
            }
            for (std::size_t ci = 0; ci < d.surfaceContacts.size(); ++ci) {
                const auto sIdx = findPartBlock(d.surfaceContacts[ci].slavePart);
                const auto mIdx = findPartBlock(d.surfaceContacts[ci].masterPart);
                if (sIdx && mIdx && *sIdx != *mIdx) {
                    inp << "*SURFACE INTERACTION, NAME=SINT_" << ci << "\n";
                    inp << "*SURFACE BEHAVIOR, PRESSURE-OVERCLOSURE=LINEAR\n"
                        << d.surfaceContacts[ci].penaltyPaPerM / unitForce << "\n";
                    if (d.surfaceContacts[ci].frictionCoeff > 0.0) {
                        inp << "*FRICTION\n" << d.surfaceContacts[ci].frictionCoeff << ", " << d.surfaceContacts[ci].stickSlopePaPerM / unitForce << "\n";
                    }
                    inp << "*CONTACT PAIR, INTERACTION=SINT_" << ci << ", TYPE=SURFACE TO SURFACE\n"
                        << "SPART_" << *sIdx << ", SPART_" << *mIdx << "\n";
                }
            }
        }

        // Initial temperature conditions
        if (isThermalAny) {
            const double t0 = d.initialTemperatureK;
            inp << "*INITIAL CONDITIONS, TYPE=TEMPERATURE\nNALL, " << t0 << "\n";
        }

        // Fixed & Symmetry boundaries (structural analyses) — per-DOF conflict check against MPC/rigid dependent DOFs
        if (d.analysis != FeaAnalysisKind::HeatTransfer) {
            if (!fixedNodes.empty()) {
                const int maxDof = isShellOrBeam ? 6 : 3;
                if (mpcDependentDofs.empty()) {
                    inp << "*BOUNDARY\nNFIX, 1, " << maxDof << ", 0.0\n";
                } else {
                    bool openedFix = false;
                    for (std::size_t nid : fixedNodes) {
                        for (int dof = 1; dof <= maxDof; ++dof) {
                            if (mpcDependentDofs.contains(dofKey(nid, dof))) continue;
                            if (!openedFix) {
                                inp << "*BOUNDARY\n";
                                openedFix = true;
                            }
                            inp << nid << ", " << dof << ", " << dof << ", 0.0\n";
                        }
                    }
                }
            }
            for (const auto& sp : d.symmetryPlanes) {
                const int transDof = static_cast<int>(sp.axis012) + 1;
                const int rotDof1 = (sp.axis012 == 0U) ? 5 : 4;
                const int rotDof2 = (sp.axis012 == 2U) ? 5 : 6;
                bool openedSym = false;
                std::unordered_set<std::size_t> symmetricBodies;
                for (std::size_t i = 0; i < nAllNodes - rigidIds.size() * 2U; ++i) {
                    const double coord = allNodePos[i * 3U + sp.axis012];
                    if (std::abs(coord - sp.coordMeters) > sp.tolMeters) continue;
                    const std::size_t nid = i + 1U;
                    // A symmetric rigid region can only translate in-plane and
                    // rotate around the normal. ROT NODE stores rotations as 1..3.
                    if (auto owner = rigidOwnedNodes.find(nid); owner != rigidOwnedNodes.end()) {
                        if (symmetricBodies.insert(owner->second).second) {
                            const auto& ids = rigidIds[owner->second];
                            if (!openedSym) inp << "*BOUNDARY\n";
                            openedSym = true;
                            for (int axis = 1; axis <= 3; ++axis)
                                inp << (axis == transDof ? ids.refNodeId : ids.rotNodeId)
                                    << ", " << axis << ", " << axis << ", 0.0\n";
                        }
                        continue;
                    }
                    auto emitSymDof = [&](int dof) {
                        if (mpcDependentDofs.contains(dofKey(nid, dof))) return;
                        if (!openedSym) {
                            inp << "*BOUNDARY\n";
                            openedSym = true;
                        }
                        inp << nid << ", " << dof << ", " << dof << ", 0.0\n";
                    };
                    emitSymDof(transDof);
                    if (isShellOrBeam) {
                        emitSymDof(rotDof1);
                        emitSymDof(rotDof2);
                    }
                }
            }
        }

        auto emitCloads = [&]() {
            for (const auto& lb : d.forceBoxes) {
                std::vector<std::size_t> loadNodes;
                for (std::size_t i = 0; i < nAllNodes - rigidIds.size() * 2U; ++i) {
                    if (inBox3(allNodePos[i * 3U], allNodePos[i * 3U + 1U], allNodePos[i * 3U + 2U], lb.minMeters, lb.maxMeters)) {
                        loadNodes.push_back(i + 1U);
                    }
                }
                if (!loadNodes.empty()) {
                    const double invN = 1.0 / static_cast<double>(loadNodes.size());
                    inp << "*CLOAD\n";
                    for (std::size_t nid : loadNodes) {
                        for (int dof = 0; dof < 3; ++dof) {
                            if (std::abs(lb.totalForceN[static_cast<std::size_t>(dof)]) > 0.0) {
                                inp << nid << ", " << (dof + 1) << ", "
                                    << (lb.totalForceN[static_cast<std::size_t>(dof)] * invN / unitForce) << "\n";
                            }
                        }
                    }
                }
            }
            for (std::size_t ri = 0; ri < d.rigidBodies.size(); ++ri) {
                const auto& rb = d.rigidBodies[ri];
                bool anyF = std::abs(rb.appliedForceN[0]) > 0.0 || std::abs(rb.appliedForceN[1]) > 0.0 || std::abs(rb.appliedForceN[2]) > 0.0;
                bool anyM = std::abs(rb.appliedMomentNm[0]) > 0.0 || std::abs(rb.appliedMomentNm[1]) > 0.0 || std::abs(rb.appliedMomentNm[2]) > 0.0;
                if (anyF || anyM) {
                    inp << "*CLOAD\n";
                    for (int dof = 0; dof < 3; ++dof) {
                        if (std::abs(rb.appliedForceN[static_cast<std::size_t>(dof)]) > 0.0) {
                            inp << rigidIds[ri].refNodeId << ", " << (dof + 1) << ", " << rb.appliedForceN[static_cast<std::size_t>(dof)] / unitForce << "\n";
                        }
                        if (std::abs(rb.appliedMomentNm[static_cast<std::size_t>(dof)]) > 0.0) {
                            inp << rigidIds[ri].rotNodeId << ", " << (dof + 1) << ", " << rb.appliedMomentNm[static_cast<std::size_t>(dof)] / unitForce << "\n";
                        }
                    }
                }
            }
            // Bolt pre-tension balanced clamping force pairs
            for (const auto& pt : d.pretensions) {
                const double axLen = std::sqrt(pt.axisDir[0] * pt.axisDir[0] + pt.axisDir[1] * pt.axisDir[1] + pt.axisDir[2] * pt.axisDir[2]);
                if (axLen < 1e-9 || std::abs(pt.forceN) < 1e-9) continue;
                const std::array<double, 3> u{pt.axisDir[0] / axLen, pt.axisDir[1] / axLen, pt.axisDir[2] / axLen};
                const std::array<double, 3> mid{
                    0.5 * (pt.minMeters[0] + pt.maxMeters[0]),
                    0.5 * (pt.minMeters[1] + pt.maxMeters[1]),
                    0.5 * (pt.minMeters[2] + pt.maxMeters[2]),
                };
                std::vector<std::size_t> posNodes, negNodes;
                for (std::size_t i = 0; i < nAllNodes - rigidIds.size() * 2U; ++i) {
                    const double x = allNodePos[i * 3U], y = allNodePos[i * 3U + 1U], z = allNodePos[i * 3U + 2U];
                    if (!inBox3(x, y, z, pt.minMeters, pt.maxMeters)) continue;
                    const double proj = (x - mid[0]) * u[0] + (y - mid[1]) * u[1] + (z - mid[2]) * u[2];
                    if (proj >= 0.0) posNodes.push_back(i + 1U);
                    else negNodes.push_back(i + 1U);
                }
                if (!posNodes.empty() && !negNodes.empty()) {
                    inp << "*CLOAD\n";
                    const double fPos = -pt.forceN / unitForce / static_cast<double>(posNodes.size());
                    const double fNeg = +pt.forceN / unitForce / static_cast<double>(negNodes.size());
                    for (std::size_t nid : posNodes) {
                        for (int dof = 0; dof < 3; ++dof) {
                            if (std::abs(u[static_cast<std::size_t>(dof)]) > 1e-9) {
                                inp << nid << ", " << (dof + 1) << ", " << (fPos * u[static_cast<std::size_t>(dof)]) << "\n";
                            }
                        }
                    }
                    for (std::size_t nid : negNodes) {
                        for (int dof = 0; dof < 3; ++dof) {
                            if (std::abs(u[static_cast<std::size_t>(dof)]) > 1e-9) {
                                inp << nid << ", " << (dof + 1) << ", " << (fNeg * u[static_cast<std::size_t>(dof)]) << "\n";
                            }
                        }
                    }
                }
            }
        };

        auto emitDloads = [&]() {
            const double gMag = std::sqrt(d.gravityMps2[0] * d.gravityMps2[0] +
                                          d.gravityMps2[1] * d.gravityMps2[1] +
                                          d.gravityMps2[2] * d.gravityMps2[2]);
            if (gMag > 1e-9) {
                inp << "*DLOAD\nEALL, GRAV, " << gMag << ", "
                    << (d.gravityMps2[0] / gMag) << ", "
                    << (d.gravityMps2[1] / gMag) << ", "
                    << (d.gravityMps2[2] / gMag) << "\n";
            }
            if (d.centrifugal.active && std::abs(d.centrifugal.omegaRadPerSec) > 1e-9) {
                const double aLen = std::sqrt(d.centrifugal.axisDir[0] * d.centrifugal.axisDir[0] +
                                              d.centrifugal.axisDir[1] * d.centrifugal.axisDir[1] +
                                              d.centrifugal.axisDir[2] * d.centrifugal.axisDir[2]);
                if (aLen > 1e-9) {
                    const double w2 = d.centrifugal.omegaRadPerSec * d.centrifugal.omegaRadPerSec;
                    inp << "*DLOAD\nEALL, CENTRIF, " << w2 << ", "
                        << d.centrifugal.axisPoint[0] << ", " << d.centrifugal.axisPoint[1] << ", " << d.centrifugal.axisPoint[2] << ", "
                        << (d.centrifugal.axisDir[0] / aLen) << ", "
                        << (d.centrifugal.axisDir[1] / aLen) << ", "
                        << (d.centrifugal.axisDir[2] / aLen) << "\n";
                }
            }
            for (const auto& pb : d.pressureBoxes) {
                const double hLen = std::sqrt(pb.outwardNormalHint[0] * pb.outwardNormalHint[0] +
                                              pb.outwardNormalHint[1] * pb.outwardNormalHint[1] +
                                              pb.outwardNormalHint[2] * pb.outwardNormalHint[2]);
                const std::array<double, 3> hDir = (hLen > 1e-9)
                    ? std::array<double, 3>{pb.outwardNormalHint[0] / hLen, pb.outwardNormalHint[1] / hLen, pb.outwardNormalHint[2] / hLen}
                    : std::array<double, 3>{0.0, 0.0, 0.0};
                bool opened = false;
                for (const auto& blk : blocks) {
                    for (const auto& f : blk.faces) {
                        const auto [cent, nrm] = faceCentroidAndNormal(f);
                        if (!inBox3(cent[0], cent[1], cent[2], pb.minMeters, pb.maxMeters)) continue;
                        if (hLen > 1e-9) {
                            const double dot = nrm[0] * hDir[0] + nrm[1] * hDir[1] + nrm[2] * hDir[2];
                            if (dot < 0.5) continue;
                        }
                        if (!opened) { inp << "*DLOAD\n"; opened = true; }
                        if (blk.ccxType == "S8R") {
                            inp << f.elemId << ", P, " << pb.pressurePa / unitForce << "\n";
                        } else {
                            inp << f.elemId << ", P" << f.faceIdx << ", " << pb.pressurePa / unitForce << "\n";
                        }
                    }
                }
                if (!opened && pb.pressurePa!=0)
                    throw std::invalid_argument("FEA: no face matches pressure box and outward normal");
            }
        };

        auto emitDispBcs = [&]() {
            if (!d.surfaceContacts.empty()) inp << "*CONTACT PRINT\nCDIS,CSTR\n";
            for (const auto& dr : d.dispBoxes) {
                std::vector<std::size_t> dispNodes;
                for (std::size_t i = 0; i < nAllNodes - rigidIds.size() * 2U; ++i) {
                    if (inBox3(allNodePos[i * 3U], allNodePos[i * 3U + 1U], allNodePos[i * 3U + 2U], dr.minMeters, dr.maxMeters)) {
                        dispNodes.push_back(i + 1U);
                    }
                }
                if (!dispNodes.empty()) {
                    bool openedDisp = false;
                    for (std::size_t nid : dispNodes) {
                        for (int dof = 0; dof < 3; ++dof) {
                            if (mpcDependentDofs.contains(dofKey(nid, dof + 1))) continue;
                            if (!openedDisp) {
                                inp << "*BOUNDARY\n";
                                openedDisp = true;
                            }
                            inp << nid << ", " << (dof + 1) << ", " << (dof + 1) << ", "
                                << dr.displacementMeters[static_cast<std::size_t>(dof)] << "\n";
                        }
                    }
                }
            }
        };

        auto emitThermalBcs = [&]() {
            for (const auto& tb : d.tempBoxes) {
                std::vector<std::size_t> tNodes;
                for (std::size_t i = 0; i < nAllNodes - rigidIds.size() * 2U; ++i) {
                    if (inBox3(allNodePos[i * 3U], allNodePos[i * 3U + 1U], allNodePos[i * 3U + 2U], tb.minMeters, tb.maxMeters)) {
                        tNodes.push_back(i + 1U);
                    }
                }
                if (!tNodes.empty()) {
                    inp << "*BOUNDARY\n";
                    for (std::size_t nid : tNodes) {
                        inp << nid << ", 11, 11, " << tb.tempKelvin << "\n";
                    }
                }
            }
            for (const auto& fb : d.filmBoxes) {
                bool opened = false;
                for (const auto& blk : blocks) {
                    for (const auto& f : blk.faces) {
                        const auto [cent, nrm] = faceCentroidAndNormal(f);
                        (void)nrm;
                        if (!inBox3(cent[0], cent[1], cent[2], fb.minMeters, fb.maxMeters)) continue;
                        if (!opened) { inp << "*FILM\n"; opened = true; }
                        inp << f.elemId << ", F" << f.faceIdx << ", " << fb.sinkTempK << ", " << (fb.hCoeffWm2K / unitForce) << "\n";
                    }
                }
            }
            for (const auto& rb : d.radBoxes) {
                bool opened = false;
                for (const auto& blk : blocks) {
                    for (const auto& f : blk.faces) {
                        const auto [cent, nrm] = faceCentroidAndNormal(f);
                        (void)nrm;
                        if (!inBox3(cent[0], cent[1], cent[2], rb.minMeters, rb.maxMeters)) continue;
                        if (!opened) { inp << "*RADIATE\n"; opened = true; }
                        inp << f.elemId << ", R" << f.faceIdx << ", " << rb.sinkTempK << ", " << rb.emissivity << "\n";
                    }
                }
            }
        };

        const std::string outOpt = isShellOrBeam ? ", OUTPUT=2D" : "";
        if (d.analysis == FeaAnalysisKind::ModalFrequencies) {
            inp << "*STEP\n*FREQUENCY\n" << d.modalCount << "\n";
            inp << "*NODE FILE" << outOpt << "\nU\n*END STEP\n";
        } else if (d.analysis == FeaAnalysisKind::Buckling) {
            inp << "*STEP\n*BUCKLE\n" << d.modalCount << "\n";
            emitDloads();
            emitCloads();
            inp << "*NODE FILE" << outOpt << "\nU\n*END STEP\n";
        } else if (d.analysis == FeaAnalysisKind::HeatTransfer) {
            inp << "*STEP\n*HEAT TRANSFER, STEADY STATE\n";
            emitThermalBcs();
            inp << "*NODE FILE" << outOpt << "\nNT\n*END STEP\n";
        } else if (isThermalCoupled) {
            inp << (useNlgeom ? "*STEP, NLGEOM\n" : "*STEP\n") << "*COUPLED TEMPERATURE-DISPLACEMENT, STEADY STATE\n";
            emitThermalBcs();
            emitDloads();
            emitCloads();
            emitDispBcs();
            inp << "*NODE FILE" << outOpt << "\nU, NT\n*EL FILE" << outOpt << (hasPlastic ? "\nS, PEEQ\n" : "\nS\n") << "*END STEP\n";
        } else if (d.analysis == FeaAnalysisKind::DynamicTransient) {
            const auto increments = static_cast<int>(std::ceil(d.dynamicTotalSeconds / d.dynamicDtSeconds));
            inp << "*STEP, INC=" << std::max(1000, 2*increments) << (useNlgeom ? ", NLGEOM" : "") << "\n*DYNAMIC, ALPHA=-0.05\n"
                << d.dynamicDtSeconds << ", " << d.dynamicTotalSeconds << ", " << std::min(1e-6, d.dynamicDtSeconds*0.01) << ", " << d.dynamicDtSeconds << "\n";
            emitDloads();
            emitCloads();
            emitDispBcs();
            inp << "*NODE FILE" << outOpt << "\nU\n*EL FILE" << outOpt << (hasPlastic ? "\nS, PEEQ\n" : "\nS\n") << "*END STEP\n";
        } else if (d.analysis == FeaAnalysisKind::SteadyStateDynamics) {
            inp << "*STEP\n*FREQUENCY, STORAGE=YES\n" << d.modalCount << "\n*END STEP\n";
            inp << "*STEP\n*STEADY STATE DYNAMICS\n"
                << d.harmonicMinHz << ", " << d.harmonicMaxHz << ", " << d.harmonicPoints << "\n";
            emitDloads();
            emitCloads();
            inp << "*NODE FILE" << outOpt << "\nU\n*EL FILE" << outOpt << "\nS\n*END STEP\n";
        } else if (hasCreep) {
            if (d.temperatureDeltaK!=0)
                throw std::invalid_argument("FEA: uniform temperature delta unsupported in creep analysis");
            const double dt = d.explicitTime ? d.dynamicDtSeconds : 0.05;
            const double duration = d.explicitTime ? d.dynamicTotalSeconds : 1.0;
            const auto steps = static_cast<int>(std::ceil(duration/dt));
            inp << "*STEP, INC=" << std::max(10000,2*steps) << (useNlgeom ? ", NLGEOM" : "")
                << "\n*VISCO, CETOL=1.0e-2\n" << dt << ", " << duration << ", "
                << std::min(1e-6,dt*0.01) << ", " << (d.explicitTime ? dt : 0.5) << "\n";
            emitDloads();
            emitCloads();
            emitDispBcs();
            // VISCO exposes the final state. Adaptive cutbacks can otherwise
            // generate thousands of full mesh outputs that are never returned.
            inp << "*NODE FILE, FREQUENCY=" << std::max(10000,2*steps) << outOpt
                << "\nU\n*EL FILE, FREQUENCY=" << std::max(10000,2*steps) << outOpt << "\nS, PEEQ\n*END STEP\n";
        } else {
            if (!d.surfaceContacts.empty())
                inp << "*STEP, NLGEOM, INC=1000\n*STATIC\n0.05, 1.0, 1e-8, 0.1\n";
            else
                inp << (useNlgeom ? "*STEP, NLGEOM, INC=100\n*STATIC\n0.2, 1.0, 1e-5, 1.0\n" : "*STEP\n*STATIC\n");
            emitDloads();
            if (d.analysis == FeaAnalysisKind::ThermalMechanical || d.temperatureDeltaK != 0.0) {
                const double t0 = d.initialTemperatureK;
                inp << "*TEMPERATURE\nNALL, " << (t0 + d.temperatureDeltaK) << "\n";
            }
            emitCloads();
            emitDispBcs();
            inp << "*NODE FILE" << outOpt << "\nU\n*EL FILE" << outOpt << "\n" << ((hasPlastic && allowPlastic) ? "S, PEEQ" : "S") << "\n*END STEP\n";
        }
    }

    if (const int ccxRc = runCalculixChild(ccxPrefix, workDir, jobName); ccxRc != 0) {
        std::string diag = " (rc=" + std::to_string(ccxRc) + ")";
        std::ifstream logIn(workDir / "ccx.log");
        std::string ln;
        std::vector<std::string> tail;
        int keepNext = 0;
        while (std::getline(logIn, ln)) {
            if (ln.find("*ERROR") != std::string::npos || ln.find("ERROR") != std::string::npos) {
                diag += " | " + ln;
                keepNext = 2;
            } else if (keepNext > 0) {
                diag += " " + ln;
                --keepNext;
            }
            tail.push_back(ln);
            if (tail.size() > 12U) tail.erase(tail.begin());
        }
        if (diag.find(" | ")==std::string::npos) {
            for (const auto& t : tail) diag += " | " + t;
        }
        throw std::runtime_error("FeaScene3D::solve: CalculiX ccx solver returned non-zero exit status" + diag);
    }

    const bool checkSteppedConvergence =
        !d.surfaceContacts.empty() ||
        (d.analysis != FeaAnalysisKind::ModalFrequencies &&
         d.analysis != FeaAnalysisKind::Buckling &&
         d.analysis != FeaAnalysisKind::SteadyStateDynamics &&
         d.analysis != FeaAnalysisKind::HeatTransfer &&
         (useNlgeom || hasCreep ||
          d.analysis == FeaAnalysisKind::DynamicTransient));
    if (checkSteppedConvergence) {
        // A failed cutback has a U suffix in the attempt column.
        std::ifstream status(workDir/(jobName+".sta"));
        double reached=0;
        std::string line;
        while (std::getline(status,line)) {
            std::istringstream row(line);
            int step,inc,it;
            std::string attempt;
            double total,time;
            if ((row>>step>>inc>>attempt>>it>>total>>time) && step==1 &&
                attempt.find('U')==std::string::npos) reached=time;
        }
        const double goal=d.analysis==FeaAnalysisKind::DynamicTransient ||
            (hasCreep && d.explicitTime) ? d.dynamicTotalSeconds : 1.0;
        if (!std::isfinite(reached) || std::abs(reached/goal-1)>1e-5)
            throw std::runtime_error("FEA: nonlinear/transient step did not converge to requested end time");
    }
    FeaResult3D res{};
    res.solvedElementKind=solvedKind;
    if (!d.surfaceContacts.empty()) {
        std::ifstream data(workDir/(jobName+".dat"));
        std::string line;
        enum class Table { None, Stress, Motion } table=Table::None;
        bool stress=false, motion=false, rows=false;
        while (std::getline(data,line)) {
            if (line.find("contact stress (slave element+face")!=std::string::npos) {
                table=Table::Stress;
                res.maxContactPressurePa=res.maxContactShearPa=res.maxContactShearRatio=0;
                stress=true; rows=false;
            } else if (line.find("relative contact displacement (slave element+face")!=std::string::npos) {
                table=Table::Motion;
                res.maxContactOverclosureMeters=res.maxContactTangentialDisplacementMeters=0;
                motion=true; rows=false;
            } else if (line.find_first_not_of(" \t\r")==std::string::npos) {
                if (rows) table=Table::None;
            } else if (table!=Table::None) {
                std::istringstream row(line);
                int element,face;
                double normal,t1,t2;
                if (!(row>>element>>face>>normal>>t1>>t2) || !std::isfinite(normal+t1+t2))
                    throw std::runtime_error("FEA: malformed CCX contact result: "+line);
                rows=true;
                if (table==Table::Stress) {
                    if (normal>0) res.maxContactShearRatio=std::max(res.maxContactShearRatio,std::hypot(t1,t2)/normal);
                    res.maxContactPressurePa=std::max(res.maxContactPressurePa,normal*unitForce);
                    res.maxContactShearPa=std::max(res.maxContactShearPa,std::hypot(t1,t2)*unitForce);
                } else {
                    res.maxContactOverclosureMeters=std::max(res.maxContactOverclosureMeters,-normal);
                    res.maxContactTangentialDisplacementMeters=std::max(
                        res.maxContactTangentialDisplacementMeters,std::hypot(t1,t2));
                }
            }
        }
        if (!stress || !motion) throw std::runtime_error("FEA: missing CCX contact output");
    }
    res.restPositionsXyz = cornerPos;
    res.surfaceTriIndices = std::move(surfTris);
    res.tetIndices = std::move(outTetIndices);
    res.displacementsMeters.assign(nCornerNodes * 3U, 0.0);
    res.stressTensorPa.assign(nCornerNodes * 6U, 0.0);
    res.vonMisesPa.assign(nCornerNodes, 0.0);
    if (isThermalAny) res.temperaturesK.assign(nCornerNodes, 0.0);
    if (hasPlastic) res.plasticStrainPeeq.assign(nCornerNodes, 0.0);
    res.cacheFilePath = cachePath.string();
    const std::size_t nNodes = nCornerNodes;

    // Parse CalculiX ASCII .frd (DISP, STRESS, NDTEMP, PE/PEEQ, and time-aligned dynamicFrames)
    {
        std::ifstream frd(workDir / (jobName + ".frd"));
        std::string line;
        if (!frd) throw std::runtime_error("CalculiX: missing FRD results");
        int blockMode = 0; // 0=none, 1=DISP, 2=STRESS, 3=NDTEMP, 4=PE/PEEQ
        double currentStepTime = 0.0;
        bool hasAnyStep = false;
        // FRD includes midside nodes. Keep those internal and expose only
        // corner results, as before. Modal vectors are not physical motion.
        const bool checkSolids = !isShellOrBeam &&
            (d.analysis == FeaAnalysisKind::StaticNonlinear ||
             d.analysis == FeaAnalysisKind::DynamicTransient ||
             d.analysis == FeaAnalysisKind::ThermalMechanical ||
             (d.analysis == FeaAnalysisKind::StaticLinear && useNlgeom));
        std::vector<double> deformed(checkSolids ? allNodePos.size() : 0);
        std::vector<unsigned char> seen(deformed.size()/3);
        bool checkedDisplacement = false;
        auto checkBlock = [&] {
            for (const auto& blk : blocks) for (std::size_t e=0; e<blk.elems.size(); ++e) {
                const auto& ids = blk.elems[e];
                double positions[20][3];
                if (ids.size() > 20) throw std::runtime_error("FEA: unsupported solid connectivity");
                for (std::size_t i=0; i<ids.size(); ++i) {
                    if (ids[i]>=seen.size() || !seen[ids[i]])
                        throw std::runtime_error("FEA: incomplete displacement field at node "+std::to_string(ids[i]+1));
                    std::copy_n(deformed.data()+3ULL*ids[i],3,positions[i]);
                }
                if (!stucanvas::detail::validSolidJacobian(positions,static_cast<unsigned>(ids.size())))
                    throw std::runtime_error("FEA: invalid deformed Jacobian in element "+
                        std::to_string(blk.elemIdStart+e)+" at time "+std::to_string(currentStepTime));
            }
            checkedDisplacement = true;
        };
        while (std::getline(frd, line)) {
            if (line.size() >= 25U && line.rfind("  100CL", 0) == 0) {
                if (blockMode != 0) throw std::runtime_error("CalculiX: unterminated FRD block");
                const double nextTime = parseFixedFloat(line, 12, 12);
                if (d.analysis == FeaAnalysisKind::DynamicTransient && nextTime < currentStepTime)
                    throw std::runtime_error("CalculiX: decreasing FRD step time");
                if (d.analysis == FeaAnalysisKind::DynamicTransient && hasAnyStep &&
                    nextTime != currentStepTime) {
                    res.dynamicFrames.push_back({
                        .timeSeconds = currentStepTime,
                        .displacementsMeters = res.displacementsMeters,
                        .vonMisesPa = res.vonMisesPa,
                        .temperaturesK = res.temperaturesK,
                    });
                }
                currentStepTime = nextTime;
                hasAnyStep = true;
                continue;
            }
            if (line.size() >= 10U && line.rfind(" -4  DISP ", 0) == 0) {
                std::fill(seen.begin(),seen.end(),0);
                blockMode = 1;
                continue;
            }
            if (line.size() >= 12U && line.rfind(" -4  STRESS ", 0) == 0) { blockMode = 2; continue; }
            if (line.size() >= 12U && line.rfind(" -4  NDTEMP", 0) == 0) {
                blockMode = 3;
                if (res.temperaturesK.empty()) res.temperaturesK.assign(nNodes, 0.0);
                continue;
            }
            if (line.size() >= 8U && (line.rfind(" -4  PE", 0) == 0 || line.rfind(" -4  PEEQ", 0) == 0)) {
                blockMode = 4;
                if (res.plasticStrainPeeq.empty()) res.plasticStrainPeeq.assign(nNodes, 0.0);
                continue;
            }
            if (line.size() >= 3U && line.rfind(" -3", 0) == 0) {
                if (checkSolids && blockMode == 1) checkBlock();
                blockMode = 0;
                continue;
            }
            if (blockMode != 0 && line.size() >= 20U && line.rfind(" -1", 0) == 0) {
                const long nodeId = std::strtol(line.substr(3, 10).c_str(), nullptr, 10);
                if (checkSolids && blockMode == 1) {
                    if (nodeId < 1 || static_cast<std::size_t>(nodeId) > seen.size() || seen[nodeId-1])
                        throw std::runtime_error("FEA: invalid or duplicate displacement node");
                    seen[nodeId-1] = 1;
                    const auto offset = 3ULL * (nodeId-1);
                    for (unsigned k=0; k<3; ++k) {
                        const double u = parseFixedFloat(line,13+12*k,12);
                        deformed[offset+k] = allNodePos[offset+k]+u;
                        if (static_cast<std::size_t>(nodeId) <= nNodes) res.displacementsMeters[offset+k]=u;
                    }
                    continue;
                }
                if (nodeId >= 1 && static_cast<std::size_t>(nodeId) <= nNodes) {
                    const std::size_t idx = static_cast<std::size_t>(nodeId - 1);
                    if (blockMode == 1) {
                        res.displacementsMeters[idx * 3U + 0U] = parseFixedFloat(line, 13, 12);
                        res.displacementsMeters[idx * 3U + 1U] = parseFixedFloat(line, 25, 12);
                        res.displacementsMeters[idx * 3U + 2U] = parseFixedFloat(line, 37, 12);
                    } else if (blockMode == 2) {
                        const double sxx = unitForce * parseFixedFloat(line, 13, 12);
                        const double syy = unitForce * parseFixedFloat(line, 25, 12);
                        const double szz = unitForce * parseFixedFloat(line, 37, 12);
                        const double sxy = unitForce * parseFixedFloat(line, 49, 12);
                        const double syz = unitForce * parseFixedFloat(line, 61, 12);
                        const double sxz = unitForce * parseFixedFloat(line, 73, 12);
                        res.stressTensorPa[idx * 6U + 0U] = sxx;
                        res.stressTensorPa[idx * 6U + 1U] = syy;
                        res.stressTensorPa[idx * 6U + 2U] = szz;
                        res.stressTensorPa[idx * 6U + 3U] = sxy;
                        res.stressTensorPa[idx * 6U + 4U] = syz;
                        res.stressTensorPa[idx * 6U + 5U] = sxz;
                        const double d1 = sxx - syy, d2 = syy - szz, d3 = szz - sxx;
                        res.vonMisesPa[idx] = std::sqrt(
                            std::max(0.0, 0.5 * (d1 * d1 + d2 * d2 + d3 * d3 + 6.0 * (sxy * sxy + syz * syz + sxz * sxz))));
                    } else if (blockMode == 3) {
                        res.temperaturesK[idx] = parseFixedFloat(line, 13, 12);
                    } else if (blockMode == 4) {
                        res.plasticStrainPeeq[idx] = parseFixedFloat(line, 13, 12);
                    }
                }
            }
        }
        if (blockMode != 0 || !hasAnyStep || (checkSolids && !checkedDisplacement))
            throw std::runtime_error("CalculiX: incomplete FRD results");
        if (d.analysis == FeaAnalysisKind::DynamicTransient && hasAnyStep) {
            res.dynamicFrames.push_back({
                .timeSeconds = currentStepTime,
                .displacementsMeters = res.displacementsMeters,
                .vonMisesPa = res.vonMisesPa,
                .temperaturesK = res.temperaturesK,
            });
        }
    }

    if (!isThermalCoupled && d.analysis != FeaAnalysisKind::HeatTransfer &&
        (d.analysis == FeaAnalysisKind::ThermalMechanical || d.temperatureDeltaK != 0.0)) {
        const double t0 = d.initialTemperatureK;
        res.temperaturesK.assign(nNodes, t0 + d.temperatureDeltaK);
    }

    if (d.analysis == FeaAnalysisKind::ModalFrequencies ||
        d.analysis == FeaAnalysisKind::Buckling ||
        d.analysis == FeaAnalysisKind::SteadyStateDynamics) {
        std::ifstream dat(workDir / (jobName + ".dat"));
        std::string line;
        bool inTable = false;
        int expectedMode = 1;
        while (std::getline(dat, line)) {
            if (d.analysis == FeaAnalysisKind::Buckling) {
                if (line.find("B U C K L I N G   F A C T O R") != std::string::npos) {
                    inTable = true;
                    expectedMode = 1;
                    continue;
                }
            } else {
                if (line.find("E I G E N V A L U E   O U T P U T") != std::string::npos) {
                    inTable = true;
                    expectedMode = 1;
                    continue;
                }
            }
            if (inTable) {
                if (line.find("P A R T I C I P A T I O N") != std::string::npos ||
                    line.find("E F F E C T I V E") != std::string::npos ||
                    line.find("T O T A L") != std::string::npos ||
                    line.find("S T E P") != std::string::npos) {
                    inTable = false;
                    continue;
                }
                std::istringstream iss(line);
                int modeNo = 0;
                double v1 = 0.0, v2 = 0.0, v3 = 0.0, v4 = 0.0;
                if (d.analysis == FeaAnalysisKind::Buckling) {
                    if ((iss >> modeNo >> v1) && modeNo == expectedMode) {
                        res.bucklingLoadFactors.push_back(v1);
                        ++expectedMode;
                        if (res.bucklingLoadFactors.size() >= d.modalCount) inTable = false;
                    }
                } else {
                    if ((iss >> modeNo >> v1 >> v2 >> v3 >> v4) && modeNo == expectedMode) {
                        res.eigenFrequenciesHz.push_back(v3);
                        ++expectedMode;
                        if (res.eigenFrequenciesHz.size() >= d.modalCount) inTable = false;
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
    if (!res.temperaturesK.empty()) {
        const auto [mn, mx] = std::minmax_element(res.temperaturesK.begin(), res.temperaturesK.end());
        res.minTemperatureK = *mn;
        res.maxTemperatureK = *mx;
    }
    if (!res.plasticStrainPeeq.empty()) {
        res.maxPlasticStrain = *std::max_element(res.plasticStrainPeeq.begin(), res.plasticStrainPeeq.end());
    }
    // Per-part yield safety factor: evaluate every element block against its OWN material yield strength
    double minSf = std::numeric_limits<double>::infinity();
    for (const auto& blk : blocks) {
        if (blk.material.yieldStressPa <= 0.0) continue;
        double blkMaxVm = 0.0;
        for (const auto& elem : blk.elems) {
            for (std::uint32_t nid : elem) {
                if (nid < nNodes) {
                    blkMaxVm = std::max(blkMaxVm, res.vonMisesPa[nid]);
                }
            }
        }
        if (blkMaxVm > 1e-6) {
            minSf = std::min(minSf, blk.material.yieldStressPa / blkMaxVm);
        }
    }
    if (std::isfinite(minSf)) {
        res.minSafetyFactor = minSf;
    }

    if (d.cachePolicy.enabled) {
        FeaWriter w;
        serializeFeaResult(res, w);
        writeFeaBlob(cachePath, hash, w.data(), d.cachePolicy);
    }
    return res;
}

} // namespace stucanvas::storm
