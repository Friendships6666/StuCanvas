#pragma once

#include "storm_cache_payload.h"

template <>
struct stucanvas::reflect::SkipHash<stucanvas::storm::PhysicsCachePolicy> : std::true_type {};

namespace stucanvas::storm {
namespace {


constexpr std::uint32_t kMpMagic = 0x53435043U; // "SCPC"
constexpr std::uint32_t kMpVersion = 8U; // checksummed payload
constexpr std::uint32_t kBackendChrono3D = 4U;
constexpr std::uint32_t kBackendLbm2D = 5U;
constexpr std::uint32_t kBackendFoam2D = 6U;

using MpHash128 = stucanvas::reflect::Hash128;

struct MpCacheHeader {
    std::uint32_t magic{kMpMagic};
    std::uint32_t version{kMpVersion};
    std::uint32_t backendId{0};
    std::uint32_t flags{0};
    std::uint64_t hashLo{0};
    std::uint64_t hashHi{0};
    std::uint64_t rawBytes{0};
    std::uint64_t compressedBytes{0};
    std::uint64_t payloadHash{0};
};

class MpWriter {
public:
    template <typename T>
    void pod(const T& v) {
        const auto* p = reinterpret_cast<const std::uint8_t*>(&v);
        buf_.insert(buf_.end(), p, p + sizeof(T));
    }
    [[maybe_unused]] void str(std::string_view s) {
        const std::uint64_t n = static_cast<std::uint64_t>(s.size());
        pod(n);
        const auto* p = reinterpret_cast<const std::uint8_t*>(s.data());
        buf_.insert(buf_.end(), p, p + s.size());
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

class MpReader {
public:
    explicit MpReader(std::span<const std::uint8_t> d) noexcept : data_(d) {}
    template <typename T>
    [[nodiscard]] bool pod(T& out) noexcept {
        if (off_ + sizeof(T) > data_.size()) return false;
        std::memcpy(&out, data_.data() + off_, sizeof(T));
        off_ += sizeof(T);
        return true;
    }
    [[maybe_unused]] [[nodiscard]] bool str(std::string& out) {
        std::uint64_t n = 0;
        if (!pod(n) || n > (64ULL * 1024ULL * 1024ULL) || off_ + n > data_.size()) return false;
        out.assign(reinterpret_cast<const char*>(data_.data() + off_), static_cast<std::size_t>(n));
        off_ += static_cast<std::size_t>(n);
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

inline std::filesystem::path resolveMpCacheRoot(std::string_view overrideDir) {
    if (!overrideDir.empty()) return std::filesystem::path(overrideDir);
    return std::filesystem::path(defaultPhysicsCacheDir());
}

inline bool readMpBlob(const std::filesystem::path& path,
                std::uint32_t expectedBackend,
                const MpHash128& expectedHash,
                std::vector<std::uint8_t>& outRaw) {
    std::error_code ec;
    if (!std::filesystem::is_regular_file(path, ec)) return false;
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    MpCacheHeader hdr{};
    if (!in.read(reinterpret_cast<char*>(&hdr), sizeof(hdr))) return false;
    if (hdr.magic != kMpMagic || hdr.version != kMpVersion ||
        hdr.backendId != expectedBackend ||
        hdr.hashLo != expectedHash.lo || hdr.hashHi != expectedHash.hi ||
        hdr.rawBytes > (512ULL * 1024ULL * 1024ULL) ||
        hdr.compressedBytes > (512ULL * 1024ULL * 1024ULL)) {
        return false;
    }
    if (!readStoredPayload(in, hdr, outRaw)) return false;
    std::filesystem::last_write_time(path, std::filesystem::file_time_type::clock::now(), ec);
    return true;
}

inline void writeMpBlob(const std::filesystem::path& path,
                 std::uint32_t backendId,
                 const MpHash128& hash,
                 const std::vector<std::uint8_t>& raw,
                 const PhysicsCachePolicy& policy) {
    static std::atomic<std::uint64_t> tmpSeq{0};
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);

    const std::size_t bound = ZSTD_compressBound(raw.size());
    std::vector<std::uint8_t> comp(bound);
    const int lvl = std::clamp(policy.zstdCompressionLevel, 1, 19);
    const std::size_t cSize = ZSTD_compress(comp.data(), comp.size(), raw.data(), raw.size(), lvl);

    MpCacheHeader hdr{};
    hdr.backendId = backendId;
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
        static std::atomic<std::uint64_t> autoPruneSeq{0};
        const std::uint64_t seq = autoPruneSeq.fetch_add(1U, std::memory_order_relaxed);
        if ((policy.maxCacheBytes > 0U && policy.maxCacheBytes < 4ULL * 1024ULL * 1024ULL) ||
            (seq % 32U) == 0U) {
            (void)prunePhysicsCache(policy);
        }
    }
}

inline std::filesystem::path findPluginPath(std::string_view filename) {
    std::error_code ec;
#ifdef STUCANVAS_PHYSICS_PLUGIN_DIR
    const std::filesystem::path p1 = std::filesystem::path(STUCANVAS_PHYSICS_PLUGIN_DIR) / std::string(filename);
    if (std::filesystem::is_regular_file(p1, ec)) return p1;
#endif
    const std::filesystem::path exePath = std::filesystem::read_symlink("/proc/self/exe", ec);
    if (!ec) {
        const std::filesystem::path p2 = exePath.parent_path() / "physics_plugins" / std::string(filename);
        if (std::filesystem::is_regular_file(p2, ec)) return p2;
    }
    return {};
}

inline ScChronoSimulateFn loadChronoPlugin() noexcept {
    static std::once_flag once;
    static ScChronoSimulateFn fn = nullptr;
    std::call_once(once, []() {
        const auto path = findPluginPath("libstucanvas_chrono_plugin.so");
        if (path.empty()) return;
        // RTLD_LOCAL isolates all Chrono & Eigen symbols from Jolt / IPC / host process!
        void* handle = ::dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
        if (handle == nullptr) return;
        fn = reinterpret_cast<ScChronoSimulateFn>(::dlsym(handle, "sc_chrono_simulate_3d"));
    });
    return fn;
}

inline ScOlbSimulate2dV2Fn loadOlbPlugin() noexcept {
    static std::once_flag once;
    static ScOlbSimulate2dV2Fn fn = nullptr;
    std::call_once(once, []() {
        const auto path = findPluginPath("libstucanvas_olb_plugin.so");
        if (path.empty()) return;
        // RTLD_LOCAL isolates all OpenLB & tinyxml2 symbols from host process!
        void* handle = ::dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
        if (handle == nullptr) return;
        fn = reinterpret_cast<ScOlbSimulate2dV2Fn>(::dlsym(handle, "sc_olb_simulate_2d_v2"));
    });
    return fn;
}

inline std::filesystem::path findOpenFoamPrefix() {
    std::error_code ec;
#ifdef STUCANVAS_OPENFOAM_PREFIX
    const std::filesystem::path p(STUCANVAS_OPENFOAM_PREFIX);
    if (std::filesystem::is_regular_file(p / "bin" / "blockMesh", ec) &&
        std::filesystem::is_regular_file(p / "bin" / "icoFoam", ec)) {
        return p;
    }
#endif
#ifdef STUCANVAS_SOURCE_DIR
    const std::filesystem::path p2 = std::filesystem::path(STUCANVAS_SOURCE_DIR) / "third_party" / "physics_deps" / "foam" / "usr";
    if (std::filesystem::is_regular_file(p2 / "bin" / "blockMesh", ec) &&
        std::filesystem::is_regular_file(p2 / "bin" / "icoFoam", ec)) {
        return p2;
    }
#endif
    return {};
}

// Cell-centred fields use central differences across periodic seams and
// one-sided differences at external edges and solid neighbours.
inline void updateCurl(VelocityField2D& f, bool periodicX, bool periodicY) {
    const auto n = f.cellCount();
    if (!n || !(f.dxMeters > 0) || !std::isfinite(f.dxMeters) ||
        (f.uxMps.empty() && f.uyMps.empty()) || (!f.uxMps.empty() && f.uxMps.size()!=n) ||
        (!f.uyMps.empty() && f.uyMps.size()!=n) || (!f.solidMask.empty() && f.solidMask.size()!=n)) {
        f.vorticityPerSec.clear();
        return;
    }
    f.vorticityPerSec.assign(n, 0);
    auto fluid = [&](std::size_t i) { return i >= f.solidMask.size() || !f.solidMask[i]; };
    for (std::size_t i=0; i<n; ++i) {
        if (!fluid(i)) continue;
        auto gradient = [&](const auto& u, std::size_t stride, std::size_t size, bool periodic) {
            if (u.empty()) return 0.0;
            const auto x = (i/stride)%size;
            const auto prev = x ? i-stride : periodic ? i+(size-1)*stride : i;
            const auto next = x+1<size ? i+stride : periodic ? i-(size-1)*stride : i;
            const bool left = prev!=i && fluid(prev), right = next!=i && fluid(next);
            return (u[right ? next : i]-u[left ? prev : i])/((left && right ? 2.0 : 1.0)*f.dxMeters);
        };
        f.vorticityPerSec[i] = gradient(f.uyMps,1,f.nx,periodicX) - gradient(f.uxMps,f.nx,f.ny,periodicY);
    }
}

// Matches rhoCentralFoam's initialized ambient pressure in this adapter.
constexpr double kGaugeDatumPa=100000.0;
inline void rebasePressure(std::vector<double>& p, std::optional<double> source, double target) {
    if (p.empty() || !source || *source==target) return;
    if (!std::isfinite(*source) || *source<0)
        throw std::invalid_argument("CFD: invalid absolute pressure datum");
    const double offset=*source-target;
    for (auto& value : p) value+=offset;
}

inline void validateInitialComponents(std::size_t cells, const std::vector<double>& ux,
                                      const std::vector<double>& uy, const std::vector<double>& pressure,
                                      const std::vector<double>& temperature) {
    for (const auto* field : {&ux,&uy,&pressure,&temperature}) {
        if (!field->empty() && field->size()!=cells)
            throw std::invalid_argument("CFD: supplied field size does not match the grid");
        for (const auto value : *field)
            if (!std::isfinite(value) || (field == &temperature && value<=0))
                throw std::invalid_argument("CFD: non-finite input or non-positive absolute temperature");
    }
}

// Raw velocity arrays acquire their layout from withGrid. Imported fields
// already have a physical grid, and changing it would require resampling.
inline void checkImportedGrid(bool bound, std::uint32_t oldNx, std::uint32_t oldNy, double oldDx,
                              std::uint32_t nx, std::uint32_t ny, double dx) {
    if (bound && (nx!=oldNx || ny!=oldNy || dx!=oldDx))
        throw std::invalid_argument("CFD: grid differs from imported field; supply a field on the target grid");
}

inline bool validFlowValues(const VelocityField2D& f) {
    const auto finite=[](double x){ return std::isfinite(x); };
    for (const auto* a : {&f.uxMps,&f.uyMps,&f.pressurePa,&f.vorticityPerSec})
        if (!std::ranges::all_of(*a,finite)) return false;
    return std::ranges::all_of(f.temperatureK,[](double t){ return t>0 && std::isfinite(t); });
}

inline void serializeVelocityField2D(const VelocityField2D& f, MpWriter& w) {
    w.pod(f.nx);
    w.pod(f.ny);
    w.pod(f.dxMeters);
    w.vec(f.uxMps);
    w.vec(f.uyMps);
    w.vec(f.pressurePa);
    w.vec(f.vorticityPerSec);
    w.vec(f.temperatureK);
    w.vec(f.solidMask);
}

inline bool deserializeVelocityField2D(std::span<const std::uint8_t> raw, VelocityField2D& out) {
    MpReader r(raw);
    return r.pod(out.nx) && r.pod(out.ny) && r.pod(out.dxMeters) &&
           r.vec(out.uxMps) && r.vec(out.uyMps) &&
           r.vec(out.pressurePa) && r.vec(out.vorticityPerSec) &&
           r.vec(out.temperatureK) && r.vec(out.solidMask) &&
           out.nx && out.ny && out.dxMeters > 0 && std::isfinite(out.dxMeters) &&
           out.uxMps.size() == out.cellCount() && out.uyMps.size() == out.cellCount() &&
           out.pressurePa.size() == out.cellCount() && out.vorticityPerSec.size() == out.cellCount() &&
           (out.temperatureK.empty() || out.temperatureK.size() == out.cellCount()) &&
           (out.solidMask.empty() || out.solidMask.size() == out.cellCount()) && validFlowValues(out);
}

} // namespace
} // namespace stucanvas::storm
