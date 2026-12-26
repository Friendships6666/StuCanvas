module;

#include "plugins/physics_plugin_abi.h"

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
#include <dlfcn.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <pwd.h>
#include <regex>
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

constexpr std::uint32_t kMpMagic = 0x53435043U; // "SCPC"
constexpr std::uint32_t kMpVersion = 5U;
constexpr std::uint32_t kBackendChrono3D = 4U;
constexpr std::uint32_t kBackendLbm2D = 5U;
constexpr std::uint32_t kBackendFoam2D = 6U;

struct MpCacheHeader {
    std::uint32_t magic{kMpMagic};
    std::uint32_t version{kMpVersion};
    std::uint32_t backendId{0};
    std::uint32_t flags{0};
    std::uint64_t hashLo{0};
    std::uint64_t hashHi{0};
    std::uint64_t rawBytes{0};
    std::uint64_t compressedBytes{0};
};

struct MpHash128 {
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

class MpHasher {
public:
    MpHasher() : state_(XXH3_createState()) {
        if (state_ == nullptr) throw std::runtime_error("stucanvas.storm: XXH3_createState failed");
        XXH3_128bits_reset(state_);
    }
    ~MpHasher() {
        if (state_ != nullptr) XXH3_freeState(state_);
    }
    MpHasher(const MpHasher&) = delete;
    MpHasher& operator=(const MpHasher&) = delete;

    void bytes(const void* data, std::size_t n) noexcept {
        if (data != nullptr && n > 0U) XXH3_128bits_update(state_, data, n);
    }
    template <typename T>
    void pod(const T& v) noexcept { bytes(&v, sizeof(T)); }
    void str(std::string_view s) noexcept {
        const std::uint64_t n = static_cast<std::uint64_t>(s.size());
        pod(n);
        bytes(s.data(), s.size());
    }
    template <typename T>
    void vec(const std::vector<T>& v) noexcept {
        const std::uint64_t n = static_cast<std::uint64_t>(v.size());
        pod(n);
        if (!v.empty()) bytes(v.data(), v.size() * sizeof(T));
    }
    [[nodiscard]] MpHash128 finish() const noexcept {
        const XXH128_hash_t d = XXH3_128bits_digest(state_);
        return {.lo = d.low64, .hi = d.high64};
    }

private:
    XXH3_state_t* state_{nullptr};
};

class MpWriter {
public:
    template <typename T>
    void pod(const T& v) {
        const auto* p = reinterpret_cast<const std::uint8_t*>(&v);
        buf_.insert(buf_.end(), p, p + sizeof(T));
    }
    void str(std::string_view s) {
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
    [[nodiscard]] bool str(std::string& out) {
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

std::filesystem::path resolveMpCacheRoot(std::string_view overrideDir) {
    if (!overrideDir.empty()) return std::filesystem::path(overrideDir);
    return std::filesystem::path(defaultPhysicsCacheDir());
}

bool readMpBlob(const std::filesystem::path& path,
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
        if (comp.size() != hdr.rawBytes) return false;
        outRaw = std::move(comp);
    }
    std::filesystem::last_write_time(path, std::filesystem::file_time_type::clock::now(), ec);
    return true;
}

void writeMpBlob(const std::filesystem::path& path,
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

std::filesystem::path findPluginPath(std::string_view filename) {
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

ScChronoSimulateFn loadChronoPlugin() noexcept {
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

ScOlbSimulate2dFn loadOlbPlugin() noexcept {
    static std::once_flag once;
    static ScOlbSimulate2dFn fn = nullptr;
    std::call_once(once, []() {
        const auto path = findPluginPath("libstucanvas_olb_plugin.so");
        if (path.empty()) return;
        // RTLD_LOCAL isolates all OpenLB & tinyxml2 symbols from host process!
        void* handle = ::dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
        if (handle == nullptr) return;
        fn = reinterpret_cast<ScOlbSimulate2dFn>(::dlsym(handle, "sc_olb_simulate_2d"));
    });
    return fn;
}

std::filesystem::path findOpenFoamPrefix() {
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

void serializeVelocityField2D(const VelocityField2D& f, MpWriter& w) {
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

bool deserializeVelocityField2D(std::span<const std::uint8_t> raw, VelocityField2D& out) {
    MpReader r(raw);
    return r.pod(out.nx) && r.pod(out.ny) && r.pod(out.dxMeters) &&
           r.vec(out.uxMps) && r.vec(out.uyMps) &&
           r.vec(out.pressurePa) && r.vec(out.vorticityPerSec) &&
           r.vec(out.temperatureK) && r.vec(out.solidMask);
}

int runChildProcess(const std::filesystem::path& exe,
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

} // namespace

// ============================================================================
// VelocityField2D
// ============================================================================

std::array<double, 2> VelocityField2D::at(std::uint32_t x, std::uint32_t y) const noexcept {
    if (nx == 0U || ny == 0U) return {0.0, 0.0};
    const std::uint32_t cx = std::min(x, nx - 1U);
    const std::uint32_t cy = std::min(y, ny - 1U);
    const std::size_t idx = static_cast<std::size_t>(cy) * nx + cx;
    const double ux = (idx < uxMps.size()) ? uxMps[idx] : 0.0;
    const double uy = (idx < uyMps.size()) ? uyMps[idx] : 0.0;
    return {ux, uy};
}

std::array<double, 2> VelocityField2D::sampleMps(double xMeters, double yMeters) const noexcept {
    if (nx == 0U || ny == 0U || dxMeters <= 0.0) return {0.0, 0.0};
    const double fx = std::clamp(xMeters / dxMeters - 0.5, 0.0, static_cast<double>(nx - 1U));
    const double fy = std::clamp(yMeters / dxMeters - 0.5, 0.0, static_cast<double>(ny - 1U));
    const std::uint32_t x0 = static_cast<std::uint32_t>(std::floor(fx));
    const std::uint32_t y0 = static_cast<std::uint32_t>(std::floor(fy));
    const std::uint32_t x1 = std::min(x0 + 1U, nx - 1U);
    const std::uint32_t y1 = std::min(y0 + 1U, ny - 1U);
    const double tx = fx - static_cast<double>(x0);
    const double ty = fy - static_cast<double>(y0);
    const auto v00 = at(x0, y0);
    const auto v10 = at(x1, y0);
    const auto v01 = at(x0, y1);
    const auto v11 = at(x1, y1);
    const double ux = (v00[0] * (1.0 - tx) + v10[0] * tx) * (1.0 - ty) +
                      (v01[0] * (1.0 - tx) + v11[0] * tx) * ty;
    const double uy = (v00[1] * (1.0 - tx) + v10[1] * tx) * (1.0 - ty) +
                      (v01[1] * (1.0 - tx) + v11[1] * tx) * ty;
    return {ux, uy};
}

double VelocityField2D::peakSpeedMps() const noexcept {
    double best = 0.0;
    const std::size_t n = std::min(uxMps.size(), uyMps.size());
    for (std::size_t i = 0; i < n; ++i) {
        best = std::max(best, std::hypot(uxMps[i], uyMps[i]));
    }
    return best;
}

double VelocityField2D::peakVorticityPerSec() const noexcept {
    double best = 0.0;
    for (double w : vorticityPerSec) {
        best = std::max(best, std::abs(w));
    }
    return best;
}

double VelocityField2D::peakTemperatureK() const noexcept {
    if (temperatureK.empty()) return 0.0;
    double best = temperatureK[0];
    for (double t : temperatureK) best = std::max(best, t);
    return best;
}

double VelocityField2D::minTemperatureK() const noexcept {
    if (temperatureK.empty()) return 0.0;
    double best = temperatureK[0];
    for (double t : temperatureK) best = std::min(best, t);
    return best;
}

void VelocityField2D::computeVorticity() {
    if (nx < 2U || ny < 2U || dxMeters <= 0.0) return;
    const std::size_t cells = static_cast<std::size_t>(nx) * ny;
    vorticityPerSec.assign(cells, 0.0);
    const double inv2dx = 1.0 / (2.0 * dxMeters);
    for (std::uint32_t y = 1U; y + 1U < ny; ++y) {
        for (std::uint32_t x = 1U; x + 1U < nx; ++x) {
            const std::size_t idx = static_cast<std::size_t>(y) * nx + x;
            if (idx < solidMask.size() && solidMask[idx] != 0U) continue;
            const double duydx = (at(x + 1U, y)[1] - at(x - 1U, y)[1]) * inv2dx;
            const double duxdy = (at(x, y + 1U)[0] - at(x, y - 1U)[0]) * inv2dx;
            vorticityPerSec[idx] = duydx - duxdy;
        }
    }
}

double VelocityField2D::relativeL2ErrorAgainst(const VelocityField2D& reference) const noexcept {
    const std::size_t n = std::min({uxMps.size(), uyMps.size(), reference.uxMps.size(), reference.uyMps.size()});
    if (n == 0U) return 1.0;
    double errSq = 0.0;
    double refSq = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const double dx = uxMps[i] - reference.uxMps[i];
        const double dy = uyMps[i] - reference.uyMps[i];
        errSq += dx * dx + dy * dy;
        refSq += reference.uxMps[i] * reference.uxMps[i] + reference.uyMps[i] * reference.uyMps[i];
    }
    if (refSq < 1e-24) return std::sqrt(errSq);
    return std::sqrt(errSq / refSq);
}

// ============================================================================
// ChronoScene3D (FBIP + RTLD_LOCAL Plugin + Zstd Cross-Process Cache)
// ============================================================================

bool chronoBackendAvailable() noexcept {
    return loadChronoPlugin() != nullptr;
}

const ChronoFrame3D& ChronoTrajectory3D::frame(std::size_t index) const {
    if (index >= frames.size()) throw std::out_of_range("ChronoTrajectory3D::frame: out of range");
    return frames[index];
}

const ChronoFrame3D& ChronoTrajectory3D::finalFrame() const {
    if (frames.empty()) throw std::out_of_range("ChronoTrajectory3D::finalFrame: empty");
    return frames.back();
}

const ChronoBodyState3D* ChronoTrajectory3D::findBody(std::size_t frameIndex, std::string_view name) const noexcept {
    if (frameIndex >= frames.size()) return nullptr;
    for (std::size_t i = 0; i < bodyNames.size(); ++i) {
        if (bodyNames[i] == name && i < frames[frameIndex].bodies.size()) {
            return &frames[frameIndex].bodies[i];
        }
    }
    return nullptr;
}

struct ChronoScene3D::Data {
    std::array<double, 3> gravityMps2{0.0, -9.81, 0.0};
    double timeStepSeconds{0.001};
    bool smoothContact{false};
    PhysicsCachePolicy cachePolicy{};

    struct NamedBody {
        std::string name{};
        ChronoBody3DDesc desc{};
    };
    struct NamedLink {
        std::uint8_t kind{0};
        std::string bodyAName{};
        std::string bodyBName{};
        std::array<double, 3> anchorA{0.0, 0.0, 0.0};
        std::array<double, 3> anchorB{0.0, 0.0, 0.0};
        std::array<double, 3> axis{0.0, 0.0, 1.0};
        std::array<double, 3> axisB{0.0, 0.0, 1.0};
        double stiffnessNpm{0.0};
        double dampingNsPm{0.0};
        double restLengthMeters{-1.0};
        double ratioOrPitch{1.0};
        double motorSpeedOrTarget{0.0};
        double motorAmplitude{0.0};
        double motorFrequencyHz{0.0};
    };
    std::vector<NamedBody> bodies{};
    std::vector<NamedLink> links{};

    [[nodiscard]] MpHash128 computeHash(std::uint32_t iterations) const {
        MpHasher h;
        h.pod(kMpVersion);
        h.pod(kBackendChrono3D);
        h.pod(gravityMps2);
        h.pod(timeStepSeconds);
        h.pod(smoothContact);
        h.pod(iterations);
        const std::uint64_t bc = static_cast<std::uint64_t>(bodies.size());
        h.pod(bc);
        for (const auto& b : bodies) {
            h.str(b.name);
            h.pod(b.desc.massKg);
            h.pod(b.desc.positionMeters);
            h.pod(b.desc.velocityMps);
            h.pod(b.desc.inertiaDiagKgM2);
            h.pod(b.desc.fixed);
        }
        const std::uint64_t lc = static_cast<std::uint64_t>(links.size());
        h.pod(lc);
        for (const auto& l : links) {
            h.pod(l.kind);
            h.str(l.bodyAName);
            h.str(l.bodyBName);
            h.pod(l.anchorA);
            h.pod(l.anchorB);
            h.pod(l.axis);
            h.pod(l.axisB);
            h.pod(l.stiffnessNpm);
            h.pod(l.dampingNsPm);
            h.pod(l.restLengthMeters);
            h.pod(l.ratioOrPitch);
            h.pod(l.motorSpeedOrTarget);
            h.pod(l.motorAmplitude);
            h.pod(l.motorFrequencyHz);
        }
        return h.finish();
    }
};

ChronoScene3D::ChronoScene3D() : data_(std::make_shared<Data>()) {}

ChronoScene3D ChronoScene3D::crankSliderMechanism(double crankRadiusMeters,
                                                  double rodLengthMeters,
                                                  double crankOmegaRadPerSec) {
    const double r = std::max(0.05, crankRadiusMeters);
    const double L = std::max(r * 1.5, rodLengthMeters);
    return ChronoScene3D{}
        .withGravity({0.0, -9.81, 0.0})
        .withTimeStep(0.002)
        .addBody("crank", {.massKg = 1.5, .positionMeters = {0.5 * r, 0.0, 0.0}, .inertiaDiagKgM2 = {0.02, 0.02, 0.05}})
        .addBody("piston", {.massKg = 2.0, .positionMeters = {r + L, 0.0, 0.0}, .inertiaDiagKgM2 = {0.04, 0.04, 0.04}})
        .addRotaryMotorSpeed("", "crank", {0.0, 0.0, 0.0}, crankOmegaRadPerSec, {0.0, 0.0, 1.0})
        .addPrismaticJoint("", "piston", {r + L, 0.0, 0.0}, {1.0, 0.0, 0.0})
        .addDistanceRod("crank", "piston", {r, 0.0, 0.0}, {r + L, 0.0, 0.0});
}

ChronoScene3D ChronoScene3D::gearTrainMechanism(double gearRatio, double inputOmegaRadPerSec) {
    return ChronoScene3D{}
        .withGravity({0.0, 0.0, 0.0})
        .withTimeStep(0.002)
        .addBody("gearIn", {.massKg = 1.2, .positionMeters = {0.0, 0.0, 0.0}, .inertiaDiagKgM2 = {0.04, 0.04, 0.08}})
        .addBody("gearOut", {.massKg = 2.4, .positionMeters = {0.45, 0.0, 0.0}, .inertiaDiagKgM2 = {0.08, 0.08, 0.16}})
        .addRotaryMotorSpeed("", "gearIn", {0.0, 0.0, 0.0}, inputOmegaRadPerSec, {0.0, 0.0, 1.0})
        .addRevoluteJoint("", "gearOut", {0.45, 0.0, 0.0}, {0.0, 0.0, 1.0})
        .addGearTransmission("gearIn", "gearOut", {0.0, 0.0, 0.0}, {0.45, 0.0, 0.0}, gearRatio, {0.0, 0.0, 1.0}, {0.0, 0.0, 1.0});
}

ChronoScene3D ChronoScene3D::fourBarLinkage(double crankRadiusMeters,
                                            double couplerLengthMeters,
                                            double rockerLengthMeters,
                                            double groundSpanMeters,
                                            double crankOmegaRadPerSec) {
    const double r = std::max(0.05, crankRadiusMeters);
    const double g = std::max(0.2, groundSpanMeters);
    const double rk = std::max(0.1, rockerLengthMeters);
    (void)couplerLengthMeters;
    return ChronoScene3D{}
        .withGravity({0.0, -9.81, 0.0})
        .withTimeStep(0.002)
        .addBody("crank", {.massKg = 1.0, .positionMeters = {0.0, 0.5 * r, 0.0}, .inertiaDiagKgM2 = {0.02, 0.02, 0.04}})
        .addBody("rocker", {.massKg = 1.5, .positionMeters = {g, 0.5 * rk, 0.0}, .inertiaDiagKgM2 = {0.03, 0.03, 0.06}})
        .addRotaryMotorSpeed("", "crank", {0.0, 0.0, 0.0}, crankOmegaRadPerSec, {0.0, 0.0, 1.0})
        .addRevoluteJoint("", "rocker", {g, 0.0, 0.0}, {0.0, 0.0, 1.0})
        .addDistanceRod("crank", "rocker", {0.0, r, 0.0}, {g, rk, 0.0});
}

ChronoScene3D ChronoScene3D::universalJointDriveshaft(double inputOmegaRadPerSec) {
    return ChronoScene3D{}
        .withGravity({0.0, 0.0, 0.0})
        .withTimeStep(0.002)
        .addBody("shaftIn", {.massKg = 2.0, .positionMeters = {-0.3, 0.0, 0.0}, .inertiaDiagKgM2 = {0.05, 0.08, 0.08}})
        .addBody("shaftOut", {.massKg = 2.0, .positionMeters = {0.3, 0.0, 0.0}, .inertiaDiagKgM2 = {0.05, 0.08, 0.08}})
        .addRotaryMotorSpeed("", "shaftIn", {-0.3, 0.0, 0.0}, inputOmegaRadPerSec, {1.0, 0.0, 0.0})
        .addRevoluteJoint("", "shaftOut", {0.3, 0.0, 0.0}, {1.0, 0.0, 0.0})
        .addUniversalJoint("shaftIn", "shaftOut", {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0});
}

ChronoScene3D::Data& ChronoScene3D::ensureUnique() {
    if (!data_) data_ = std::make_shared<Data>();
    else if (data_.use_count() > 1L) data_ = std::make_shared<Data>(*data_);
    return *const_cast<Data*>(data_.get());
}

ChronoScene3D ChronoScene3D::withGravity(this ChronoScene3D self, std::array<double, 3> gravityMps2) {
    self.ensureUnique().gravityMps2 = gravityMps2;
    return self;
}

ChronoScene3D ChronoScene3D::withTimeStep(this ChronoScene3D self, double timeStepSeconds) {
    self.ensureUnique().timeStepSeconds = timeStepSeconds;
    return self;
}

ChronoScene3D ChronoScene3D::withSmoothContact(this ChronoScene3D self, bool enabled) {
    self.ensureUnique().smoothContact = enabled;
    return self;
}

ChronoScene3D ChronoScene3D::withCache(this ChronoScene3D self, PhysicsCachePolicy policy) {
    self.ensureUnique().cachePolicy = std::move(policy);
    return self;
}

ChronoScene3D ChronoScene3D::addBody(this ChronoScene3D self, std::string name, ChronoBody3DDesc desc) {
    self.ensureUnique().bodies.push_back({.name = std::move(name), .desc = desc});
    return self;
}

ChronoScene3D ChronoScene3D::addRevoluteJoint(this ChronoScene3D self,
                                              std::string bodyAName,
                                              std::string bodyBName,
                                              std::array<double, 3> anchorMeters,
                                              std::array<double, 3> axis) {
    self.ensureUnique().links.push_back({
        .kind = 0U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
        .axis = axis,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addSphericalJoint(this ChronoScene3D self,
                                               std::string bodyAName,
                                               std::string bodyBName,
                                               std::array<double, 3> anchorMeters) {
    self.ensureUnique().links.push_back({
        .kind = 1U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addPrismaticJoint(this ChronoScene3D self,
                                               std::string bodyAName,
                                               std::string bodyBName,
                                               std::array<double, 3> anchorMeters,
                                               std::array<double, 3> axis) {
    self.ensureUnique().links.push_back({
        .kind = 2U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
        .axis = axis,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addSpringDamper(this ChronoScene3D self,
                                             std::string bodyAName,
                                             std::string bodyBName,
                                             std::array<double, 3> anchorAMeters,
                                             std::array<double, 3> anchorBMeters,
                                             double stiffnessNpm,
                                             double dampingNsPm,
                                             double restLengthMeters) {
    self.ensureUnique().links.push_back({
        .kind = 3U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorAMeters,
        .anchorB = anchorBMeters,
        .stiffnessNpm = stiffnessNpm,
        .dampingNsPm = dampingNsPm,
        .restLengthMeters = restLengthMeters,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addUniversalJoint(this ChronoScene3D self,
                                               std::string bodyAName,
                                               std::string bodyBName,
                                               std::array<double, 3> anchorMeters,
                                               std::array<double, 3> axis) {
    self.ensureUnique().links.push_back({
        .kind = 4U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
        .axis = axis,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addCylindricalJoint(this ChronoScene3D self,
                                                 std::string bodyAName,
                                                 std::string bodyBName,
                                                 std::array<double, 3> anchorMeters,
                                                 std::array<double, 3> axis) {
    self.ensureUnique().links.push_back({
        .kind = 5U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
        .axis = axis,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addPlanarJoint(this ChronoScene3D self,
                                            std::string bodyAName,
                                            std::string bodyBName,
                                            std::array<double, 3> anchorMeters,
                                            std::array<double, 3> normalAxis) {
    self.ensureUnique().links.push_back({
        .kind = 6U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
        .axis = normalAxis,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addFixedLock(this ChronoScene3D self,
                                          std::string bodyAName,
                                          std::string bodyBName,
                                          std::array<double, 3> anchorMeters) {
    self.ensureUnique().links.push_back({
        .kind = 7U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addDistanceRod(this ChronoScene3D self,
                                            std::string bodyAName,
                                            std::string bodyBName,
                                            std::array<double, 3> anchorAMeters,
                                            std::array<double, 3> anchorBMeters) {
    self.ensureUnique().links.push_back({
        .kind = 8U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorAMeters,
        .anchorB = anchorBMeters,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addGearTransmission(this ChronoScene3D self,
                                                 std::string bodyAName,
                                                 std::string bodyBName,
                                                 std::array<double, 3> anchorAMeters,
                                                 std::array<double, 3> anchorBMeters,
                                                 double gearRatio,
                                                 std::array<double, 3> axisA,
                                                 std::array<double, 3> axisB) {
    self.ensureUnique().links.push_back({
        .kind = 9U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorAMeters,
        .anchorB = anchorBMeters,
        .axis = axisA,
        .axisB = axisB,
        .ratioOrPitch = gearRatio,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addScrewJoint(this ChronoScene3D self,
                                           std::string bodyAName,
                                           std::string bodyBName,
                                           std::array<double, 3> anchorMeters,
                                           double pitchMetersPerRad,
                                           std::array<double, 3> axis) {
    self.ensureUnique().links.push_back({
        .kind = 10U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
        .axis = axis,
        .ratioOrPitch = pitchMetersPerRad,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addRotaryMotorSpeed(this ChronoScene3D self,
                                                 std::string bodyAName,
                                                 std::string bodyBName,
                                                 std::array<double, 3> anchorMeters,
                                                 double angularSpeedRadPerSec,
                                                 std::array<double, 3> axis) {
    self.ensureUnique().links.push_back({
        .kind = 11U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
        .axis = axis,
        .motorSpeedOrTarget = angularSpeedRadPerSec,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addRotaryMotorAngle(this ChronoScene3D self,
                                                 std::string bodyAName,
                                                 std::string bodyBName,
                                                 std::array<double, 3> anchorMeters,
                                                 double targetAngleOrAmpRad,
                                                 double sineFrequencyHz,
                                                 std::array<double, 3> axis) {
    self.ensureUnique().links.push_back({
        .kind = 12U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
        .axis = axis,
        .motorSpeedOrTarget = targetAngleOrAmpRad,
        .motorAmplitude = (sineFrequencyHz > 0.0) ? targetAngleOrAmpRad : 0.0,
        .motorFrequencyHz = sineFrequencyHz,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addLinearMotorSpeed(this ChronoScene3D self,
                                                 std::string bodyAName,
                                                 std::string bodyBName,
                                                 std::array<double, 3> anchorMeters,
                                                 double speedMps,
                                                 std::array<double, 3> axis) {
    self.ensureUnique().links.push_back({
        .kind = 13U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
        .axis = axis,
        .motorSpeedOrTarget = speedMps,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addRotationalSpringDamper(this ChronoScene3D self,
                                                       std::string bodyAName,
                                                       std::string bodyBName,
                                                       std::array<double, 3> anchorMeters,
                                                       double stiffnessNmPerRad,
                                                       double dampingNmsPerRad,
                                                       double restAngleRad,
                                                       std::array<double, 3> axis) {
    self.ensureUnique().links.push_back({
        .kind = 14U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
        .axis = axis,
        .stiffnessNpm = stiffnessNmPerRad,
        .dampingNsPm = dampingNmsPerRad,
        .restLengthMeters = restAngleRad,
    });
    return self;
}

std::uint32_t ChronoScene3D::bodyCount() const noexcept {
    return data_ ? static_cast<std::uint32_t>(data_->bodies.size()) : 0U;
}

std::string ChronoScene3D::contentHashHex(std::uint32_t iterations) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    return d.computeHash(iterations).toHex();
}

ChronoTrajectory3D ChronoScene3D::simulate(std::uint32_t iterations) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    const MpHash128 hash = d.computeHash(iterations);
    const auto cachePath = resolveMpCacheRoot(d.cachePolicy.cacheDirectory) / "chrono3d" / (hash.toHex() + ".scpc");

    if (d.cachePolicy.enabled) {
        std::vector<std::uint8_t> raw;
        if (readMpBlob(cachePath, kBackendChrono3D, hash, raw)) {
            MpReader r(raw);
            ChronoTrajectory3D cached{};
            std::uint64_t bn = 0, fn = 0;
            bool ok = r.pod(bn) && bn <= 1000000ULL;
            if (ok) {
                cached.bodyNames.resize(static_cast<std::size_t>(bn));
                for (auto& n : cached.bodyNames) ok = ok && r.str(n);
            }
            ok = ok && r.pod(fn) && fn <= 1000000ULL;
            if (ok) {
                cached.frames.resize(static_cast<std::size_t>(fn));
                for (auto& f : cached.frames) {
                    ok = ok && r.pod(f.stepIndex) && r.pod(f.timeSeconds) && r.vec(f.bodies);
                }
            }
            if (ok) {
                cached.fromDiskCache = true;
                cached.cacheFilePath = cachePath.string();
                return cached;
            }
        }
    }

    ScChronoSimulateFn simFn = loadChronoPlugin();
    if (simFn == nullptr) {
        throw std::runtime_error("ChronoScene3D::simulate: libstucanvas_chrono_plugin.so not available (run scripts/bootstrap_multiphysics.sh)");
    }

    std::vector<ScChronoBodyC> cBodies;
    cBodies.reserve(d.bodies.size());
    std::unordered_map<std::string, std::int32_t> nameToIdx;
    ChronoTrajectory3D result{};
    result.cacheFilePath = cachePath.string();
    result.bodyNames.reserve(d.bodies.size());
    for (std::size_t i = 0; i < d.bodies.size(); ++i) {
        const auto& b = d.bodies[i];
        ScChronoBodyC cb{};
        cb.massKg = b.desc.massKg;
        std::memcpy(cb.position, b.desc.positionMeters.data(), sizeof(cb.position));
        std::memcpy(cb.velocity, b.desc.velocityMps.data(), sizeof(cb.velocity));
        std::memcpy(cb.inertiaDiag, b.desc.inertiaDiagKgM2.data(), sizeof(cb.inertiaDiag));
        cb.fixed = b.desc.fixed ? 1U : 0U;
        cBodies.push_back(cb);
        result.bodyNames.push_back(b.name);
        if (!b.name.empty()) nameToIdx[b.name] = static_cast<std::int32_t>(i);
    }

    std::vector<ScChronoLinkC> cLinks;
    cLinks.reserve(d.links.size());
    for (const auto& l : d.links) {
        ScChronoLinkC cl{};
        cl.kind = l.kind;
        cl.bodyA = (l.bodyAName.empty() || !nameToIdx.contains(l.bodyAName)) ? -1 : nameToIdx[l.bodyAName];
        cl.bodyB = (l.bodyBName.empty() || !nameToIdx.contains(l.bodyBName)) ? -1 : nameToIdx[l.bodyBName];
        std::memcpy(cl.anchorA, l.anchorA.data(), sizeof(cl.anchorA));
        std::memcpy(cl.anchorB, l.anchorB.data(), sizeof(cl.anchorB));
        std::memcpy(cl.axis, l.axis.data(), sizeof(cl.axis));
        std::memcpy(cl.axisB, l.axisB.data(), sizeof(cl.axisB));
        cl.stiffnessNpm = l.stiffnessNpm;
        cl.dampingNsPm = l.dampingNsPm;
        cl.restLengthMeters = l.restLengthMeters;
        cl.ratioOrPitch = l.ratioOrPitch;
        cl.motorSpeedOrTarget = l.motorSpeedOrTarget;
        cl.motorAmplitude = l.motorAmplitude;
        cl.motorFrequencyHz = l.motorFrequencyHz;
        cLinks.push_back(cl);
    }

    ScChronoSimParamsC params{};
    std::memcpy(params.gravityMps2, d.gravityMps2.data(), sizeof(params.gravityMps2));
    params.timeStepSeconds = d.timeStepSeconds;
    params.iterations = iterations;
    params.bodyCount = static_cast<std::uint32_t>(cBodies.size());
    params.linkCount = static_cast<std::uint32_t>(cLinks.size());
    params.smoothContact = d.smoothContact ? 1U : 0U;

    std::vector<ScChronoBodyStateC> flat(static_cast<std::size_t>(iterations) * cBodies.size());
    const int rc = simFn(&params, cBodies.data(), cLinks.empty() ? nullptr : cLinks.data(), flat.data());
    if (rc != 0) {
        throw std::runtime_error("ChronoScene3D::simulate: plugin returned error code " + std::to_string(rc));
    }

    result.frames.resize(iterations);
    for (std::uint32_t s = 0; s < iterations; ++s) {
        ChronoFrame3D& f = result.frames[s];
        f.stepIndex = s + 1U;
        f.timeSeconds = static_cast<double>(s + 1U) * d.timeStepSeconds;
        f.bodies.resize(cBodies.size());
        for (std::size_t i = 0; i < cBodies.size(); ++i) {
            const auto& src = flat[static_cast<std::size_t>(s) * cBodies.size() + i];
            auto& dst = f.bodies[i];
            std::memcpy(dst.positionMeters.data(), src.position, sizeof(src.position));
            std::memcpy(dst.rotationQuat.data(), src.rotationQuat, sizeof(src.rotationQuat));
            std::memcpy(dst.velocityMps.data(), src.velocity, sizeof(src.velocity));
            std::memcpy(dst.angularVelocityRadPerSec.data(), src.angularVelocity, sizeof(src.angularVelocity));
        }
    }

    if (d.cachePolicy.enabled) {
        MpWriter w;
        const std::uint64_t bn = static_cast<std::uint64_t>(result.bodyNames.size());
        w.pod(bn);
        for (const auto& n : result.bodyNames) w.str(n);
        const std::uint64_t fn = static_cast<std::uint64_t>(result.frames.size());
        w.pod(fn);
        for (const auto& f : result.frames) {
            w.pod(f.stepIndex);
            w.pod(f.timeSeconds);
            w.vec(f.bodies);
        }
        writeMpBlob(cachePath, kBackendChrono3D, hash, w.data(), d.cachePolicy);
    }
    return result;
}

// ============================================================================
// LatticeBoltzmann2D (OpenLB D2Q9 FBIP + RTLD_LOCAL Plugin + Zstd Cache)
// ============================================================================

bool openLbBackendAvailable() noexcept {
    return loadOlbPlugin() != nullptr;
}

struct LatticeBoltzmann2D::Data {
    std::uint32_t nx{8U};
    std::uint32_t ny{16U};
    double dxMeters{0.01};
    double dtSeconds{0.0005};
    double viscosityM2ps{0.02};
    bool periodicX{true};
    bool periodicY{true};
    LbmBoundaryMode boundaryMode{LbmBoundaryMode::Periodic};
    double inletVelocityMps{1.0};
    LbmTurbulenceModel turbulenceModel{LbmTurbulenceModel::Laminar};
    double smagorinskyConstant{0.14};
    bool enableThermal{false};
    double ambientTempK{300.0};
    double thermalDiffusivityM2ps{0.0015};
    double thermalExpansionPerK{3.3e-3};
    double gravityMps2{9.81};
    struct Obstacle {
        std::uint8_t kind{0}; // 0=Circle, 1=Box
        std::array<double, 4> a{};
    };
    struct HeatSource {
        double cx{0.0};
        double cy{0.0};
        double radius{0.05};
        double temperatureK{800.0};
    };
    struct Blast {
        std::uint32_t stepIndex{0};
        double cx{0.0};
        double cy{0.0};
        double radius{0.08};
        double radialSpeedMps{6.0};
        double peakTemperatureK{2000.0};
        double densityJump{0.15};
    };
    std::vector<Obstacle> obstacles{};
    std::vector<HeatSource> heatSources{};
    std::vector<Blast> blasts{};
    std::vector<double> initUxMps{};
    std::vector<double> initUyMps{};
    PhysicsCachePolicy cachePolicy{};

    [[nodiscard]] MpHash128 computeHash(std::uint32_t iterations) const {
        MpHasher h;
        h.pod(kMpVersion);
        h.pod(kBackendLbm2D);
        h.pod(nx);
        h.pod(ny);
        h.pod(dxMeters);
        h.pod(dtSeconds);
        h.pod(viscosityM2ps);
        h.pod(periodicX);
        h.pod(periodicY);
        h.pod(boundaryMode);
        h.pod(inletVelocityMps);
        h.pod(turbulenceModel);
        h.pod(smagorinskyConstant);
        h.pod(enableThermal);
        h.pod(ambientTempK);
        h.pod(thermalDiffusivityM2ps);
        h.pod(thermalExpansionPerK);
        h.pod(gravityMps2);
        h.pod(iterations);
        const std::uint64_t oc = static_cast<std::uint64_t>(obstacles.size());
        h.pod(oc);
        for (const auto& o : obstacles) {
            h.pod(o.kind);
            h.pod(o.a);
        }
        const std::uint64_t hc = static_cast<std::uint64_t>(heatSources.size());
        h.pod(hc);
        for (const auto& hs : heatSources) {
            h.pod(hs.cx);
            h.pod(hs.cy);
            h.pod(hs.radius);
            h.pod(hs.temperatureK);
        }
        const std::uint64_t bc = static_cast<std::uint64_t>(blasts.size());
        h.pod(bc);
        for (const auto& bl : blasts) {
            h.pod(bl.stepIndex);
            h.pod(bl.cx);
            h.pod(bl.cy);
            h.pod(bl.radius);
            h.pod(bl.radialSpeedMps);
            h.pod(bl.peakTemperatureK);
            h.pod(bl.densityJump);
        }
        h.vec(initUxMps);
        h.vec(initUyMps);
        return h.finish();
    }
};

LatticeBoltzmann2D::LatticeBoltzmann2D() : data_(std::make_shared<Data>()) {}

LatticeBoltzmann2D LatticeBoltzmann2D::karmanVortexStreet(std::uint32_t nx,
                                                           std::uint32_t ny,
                                                           double dxMeters,
                                                           double inletVelocityMps,
                                                           double reynoldsNumber) {
    const double H = static_cast<double>(ny) * dxMeters;
    const double cylRad = H * 0.11;
    const double cylD = 2.0 * cylRad;
    const double nu = std::max(1e-5, inletVelocityMps * cylD / std::max(10.0, reynoldsNumber));
    // Choose dt so lattice Mach number uLat <= 0.10 and omega stays well within stability range
    const double dt = std::min(0.08 * dxMeters / std::max(0.1, inletVelocityMps), 0.12 * dxMeters * dxMeters / nu);
    return LatticeBoltzmann2D{}
        .withGrid(nx, ny, dxMeters)
        .withTimeStep(dt)
        .withViscosity(nu)
        .withBoundaryMode(LbmBoundaryMode::WindTunnel)
        .withInletVelocity(inletVelocityMps)
        .addCylinderObstacle(static_cast<double>(nx) * dxMeters * 0.22, H * 0.485, cylRad);
}

LatticeBoltzmann2D LatticeBoltzmann2D::thermalPlume(std::uint32_t nx,
                                                    std::uint32_t ny,
                                                    double dxMeters,
                                                    double heatTempK,
                                                    double ambientTempK) {
    const double W = static_cast<double>(nx) * dxMeters;
    const double H = static_cast<double>(ny) * dxMeters;
    const double nu = 0.002;
    const double dt = std::min(0.0008, 0.10 * dxMeters * dxMeters / nu);
    return LatticeBoltzmann2D{}
        .withGrid(nx, ny, dxMeters)
        .withTimeStep(dt)
        .withViscosity(nu)
        .withBoundaryMode(LbmBoundaryMode::ClosedBox)
        .withTurbulence(LbmTurbulenceModel::SmagorinskyLES, 0.14)
        .withThermalBuoyancy(ambientTempK, 0.0018, 3.3e-3, 9.81)
        .addHeatSource(W * 0.50, H * 0.10, W * 0.11, heatTempK);
}

LatticeBoltzmann2D LatticeBoltzmann2D::blastWave2D(std::uint32_t nx,
                                                   std::uint32_t ny,
                                                   double dxMeters,
                                                   double radialSpeedMps,
                                                   double peakTempK) {
    const double W = static_cast<double>(nx) * dxMeters;
    const double H = static_cast<double>(ny) * dxMeters;
    const double nu = 0.003;
    const double dt = std::min(0.08 * dxMeters / std::max(1.0, radialSpeedMps), 0.10 * dxMeters * dxMeters / nu);
    return LatticeBoltzmann2D{}
        .withGrid(nx, ny, dxMeters)
        .withTimeStep(dt)
        .withViscosity(nu)
        .withBoundaryMode(LbmBoundaryMode::ClosedBox)
        .withTurbulence(LbmTurbulenceModel::SmagorinskyLES, 0.16)
        .withThermalBuoyancy(300.0, 0.0025, 3.0e-3, 9.81)
        .addBlastImpulse(0U, W * 0.50, H * 0.38, std::min(W, H) * 0.10, radialSpeedMps, peakTempK, 0.22);
}

LatticeBoltzmann2D::Data& LatticeBoltzmann2D::ensureUnique() {
    if (!data_) data_ = std::make_shared<Data>();
    else if (data_.use_count() > 1L) data_ = std::make_shared<Data>(*data_);
    return *const_cast<Data*>(data_.get());
}

LatticeBoltzmann2D LatticeBoltzmann2D::withGrid(this LatticeBoltzmann2D self,
                                                std::uint32_t nx,
                                                std::uint32_t ny,
                                                double dxMeters) {
    auto& d = self.ensureUnique();
    d.nx = nx;
    d.ny = ny;
    d.dxMeters = dxMeters;
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::withTimeStep(this LatticeBoltzmann2D self, double dtSeconds) {
    self.ensureUnique().dtSeconds = dtSeconds;
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::withViscosity(this LatticeBoltzmann2D self, double kinematicViscosityM2ps) {
    self.ensureUnique().viscosityM2ps = kinematicViscosityM2ps;
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::withPeriodicity(this LatticeBoltzmann2D self, bool periodicX, bool periodicY) {
    auto& d = self.ensureUnique();
    d.periodicX = periodicX;
    d.periodicY = periodicY;
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::withBoundaryMode(this LatticeBoltzmann2D self, LbmBoundaryMode mode) {
    self.ensureUnique().boundaryMode = mode;
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::withInletVelocity(this LatticeBoltzmann2D self, double inletVelocityMps) {
    self.ensureUnique().inletVelocityMps = inletVelocityMps;
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::withTurbulence(this LatticeBoltzmann2D self,
                                                      LbmTurbulenceModel model,
                                                      double smagorinskyConstant) {
    auto& d = self.ensureUnique();
    d.turbulenceModel = model;
    d.smagorinskyConstant = smagorinskyConstant;
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::withThermalBuoyancy(this LatticeBoltzmann2D self,
                                                           double ambientTempK,
                                                           double thermalDiffusivityM2ps,
                                                           double thermalExpansionPerK,
                                                           double gravityMps2) {
    auto& d = self.ensureUnique();
    d.enableThermal = true;
    d.ambientTempK = ambientTempK;
    d.thermalDiffusivityM2ps = thermalDiffusivityM2ps;
    d.thermalExpansionPerK = thermalExpansionPerK;
    d.gravityMps2 = gravityMps2;
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::addHeatSource(this LatticeBoltzmann2D self,
                                                     double centerXMeters,
                                                     double centerYMeters,
                                                     double radiusMeters,
                                                     double temperatureK) {
    auto& d = self.ensureUnique();
    d.enableThermal = true;
    d.heatSources.push_back({.cx = centerXMeters, .cy = centerYMeters, .radius = radiusMeters, .temperatureK = temperatureK});
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::addBlastImpulse(this LatticeBoltzmann2D self,
                                                       std::uint32_t stepIndex,
                                                       double centerXMeters,
                                                       double centerYMeters,
                                                       double radiusMeters,
                                                       double radialSpeedMps,
                                                       double peakTemperatureK,
                                                       double densityJump) {
    auto& d = self.ensureUnique();
    d.enableThermal = true;
    d.blasts.push_back({
        .stepIndex = stepIndex,
        .cx = centerXMeters,
        .cy = centerYMeters,
        .radius = radiusMeters,
        .radialSpeedMps = radialSpeedMps,
        .peakTemperatureK = peakTemperatureK,
        .densityJump = densityJump,
    });
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::addCylinderObstacle(this LatticeBoltzmann2D self,
                                                           double centerXMeters,
                                                           double centerYMeters,
                                                           double radiusMeters) {
    self.ensureUnique().obstacles.push_back({.kind = 0U, .a = {centerXMeters, centerYMeters, radiusMeters, 0.0}});
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::addBoxObstacle(this LatticeBoltzmann2D self,
                                                      double minXMeters,
                                                      double minYMeters,
                                                      double maxXMeters,
                                                      double maxYMeters) {
    self.ensureUnique().obstacles.push_back({.kind = 1U, .a = {minXMeters, minYMeters, maxXMeters, maxYMeters}});
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::withInitialVelocity(this LatticeBoltzmann2D self,
                                                           std::vector<double> uxMps,
                                                           std::vector<double> uyMps) {
    auto& d = self.ensureUnique();
    d.initUxMps = std::move(uxMps);
    d.initUyMps = std::move(uyMps);
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::withInitialField(this LatticeBoltzmann2D self, const VelocityField2D& field) {
    auto& d = self.ensureUnique();
    d.nx = field.nx;
    d.ny = field.ny;
    d.dxMeters = field.dxMeters;
    d.initUxMps = field.uxMps;
    d.initUyMps = field.uyMps;
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::withCache(this LatticeBoltzmann2D self, PhysicsCachePolicy policy) {
    self.ensureUnique().cachePolicy = std::move(policy);
    return self;
}

std::string LatticeBoltzmann2D::contentHashHex(std::uint32_t iterations) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    return d.computeHash(iterations).toHex();
}

VelocityField2D LatticeBoltzmann2D::simulate(std::uint32_t iterations) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    const MpHash128 hash = d.computeHash(iterations);
    const auto cachePath = resolveMpCacheRoot(d.cachePolicy.cacheDirectory) / "lbm2d" / (hash.toHex() + ".scpc");

    if (d.cachePolicy.enabled) {
        std::vector<std::uint8_t> raw;
        if (readMpBlob(cachePath, kBackendLbm2D, hash, raw)) {
            VelocityField2D cached{};
            if (deserializeVelocityField2D(raw, cached)) {
                cached.fromDiskCache = true;
                cached.cacheFilePath = cachePath.string();
                return cached;
            }
        }
    }

    ScOlbSimulate2dFn simFn = loadOlbPlugin();
    if (simFn == nullptr) {
        throw std::runtime_error("LatticeBoltzmann2D::simulate: libstucanvas_olb_plugin.so not available (run scripts/bootstrap_multiphysics.sh)");
    }

    const std::size_t cells = static_cast<std::size_t>(d.nx) * d.ny;
    std::vector<double> inUx = d.initUxMps;
    std::vector<double> inUy = d.initUyMps;
    inUx.resize(cells, 0.0);
    inUy.resize(cells, 0.0);

    VelocityField2D out{};
    out.nx = d.nx;
    out.ny = d.ny;
    out.dxMeters = d.dxMeters;
    out.uxMps.resize(cells, 0.0);
    out.uyMps.resize(cells, 0.0);
    out.pressurePa.resize(cells, 0.0);
    out.temperatureK.resize(cells, d.ambientTempK);
    out.solidMask.resize(cells, 0U);
    out.cacheFilePath = cachePath.string();

    std::vector<ScOlbObstacle2dC> cObs;
    cObs.reserve(d.obstacles.size());
    for (const auto& o : d.obstacles) {
        ScOlbObstacle2dC co{};
        co.kind = o.kind;
        std::memcpy(co.a, o.a.data(), sizeof(co.a));
        cObs.push_back(co);
    }

    std::vector<ScOlbHeatSource2dC> cHeat;
    cHeat.reserve(d.heatSources.size());
    for (const auto& hs : d.heatSources) {
        cHeat.push_back({.centerXMeters = hs.cx, .centerYMeters = hs.cy,
                         .radiusMeters = hs.radius, .temperatureK = hs.temperatureK});
    }

    std::vector<ScOlbBlast2dC> cBlasts;
    cBlasts.reserve(d.blasts.size());
    for (const auto& bl : d.blasts) {
        cBlasts.push_back({
            .stepIndex = bl.stepIndex,
            .pad0 = 0U,
            .centerXMeters = bl.cx,
            .centerYMeters = bl.cy,
            .radiusMeters = bl.radius,
            .radialSpeedMps = bl.radialSpeedMps,
            .peakTemperatureK = bl.peakTemperatureK,
            .densityJump = bl.densityJump,
        });
    }

    ScOlb2dParamsC p{};
    p.nx = d.nx;
    p.ny = d.ny;
    p.iterations = iterations;
    p.boundaryMode = static_cast<std::uint8_t>(d.boundaryMode);
    p.periodicX = d.periodicX ? 1U : 0U;
    p.periodicY = d.periodicY ? 1U : 0U;
    p.turbulenceModel = static_cast<std::uint8_t>(d.turbulenceModel);
    p.dxMeters = d.dxMeters;
    p.dtSeconds = d.dtSeconds;
    p.viscosityM2ps = d.viscosityM2ps;
    p.inletVelocityMps = d.inletVelocityMps;
    p.smagorinskyConstant = d.smagorinskyConstant;
    p.enableThermal = d.enableThermal ? 1U : 0U;
    p.obstacleCount = static_cast<std::uint32_t>(cObs.size());
    p.heatSourceCount = static_cast<std::uint32_t>(cHeat.size());
    p.blastCount = static_cast<std::uint32_t>(cBlasts.size());
    p.ambientTempK = d.ambientTempK;
    p.thermalDiffusivityM2ps = d.thermalDiffusivityM2ps;
    p.thermalExpansionPerK = d.thermalExpansionPerK;
    p.gravityMps2 = d.gravityMps2;

    const int rc = simFn(&p,
                         cObs.empty() ? nullptr : cObs.data(),
                         cHeat.empty() ? nullptr : cHeat.data(),
                         cBlasts.empty() ? nullptr : cBlasts.data(),
                         inUx.data(), inUy.data(),
                         out.uxMps.data(), out.uyMps.data(),
                         out.pressurePa.data(), out.temperatureK.data(),
                         out.solidMask.data());
    if (rc != 0) {
        throw std::runtime_error("LatticeBoltzmann2D::simulate: OpenLB plugin returned error code " + std::to_string(rc));
    }
    out.computeVorticity();

    if (d.cachePolicy.enabled) {
        MpWriter w;
        serializeVelocityField2D(out, w);
        writeMpBlob(cachePath, kBackendLbm2D, hash, w.data(), d.cachePolicy);
    }
    return out;
}

// ============================================================================
// OpenFoamScene2D (FBIP + Isolated Subprocess + Zstd Cross-Process Cache)
// ============================================================================

bool openFoamBackendAvailable() noexcept {
    return !findOpenFoamPrefix().empty();
}

struct OpenFoamScene2D::Data {
    std::uint32_t nx{8U};
    std::uint32_t ny{16U};
    double dxMeters{0.01};
    double dtSeconds{0.0005};
    double viscosityM2ps{0.02};
    FoamBoundaryMode boundaryMode{FoamBoundaryMode::PeriodicShear};
    FoamSolverKind solverKind{FoamSolverKind::IcoFoam};
    FoamTurbulenceModel turbulenceModel{FoamTurbulenceModel::Laminar};
    double lidVelocityMps{1.0};
    double hotWallTempK{340.0};
    double coldWallTempK{290.0};
    double ambientTempK{300.0};
    double blastCenterXMeters{0.32};
    double blastCenterYMeters{0.32};
    double blastRadiusMeters{0.08};
    double blastPeakPressurePa{3.5e5};
    double blastPeakTempK{1200.0};
    std::vector<double> initUxMps{};
    std::vector<double> initUyMps{};
    PhysicsCachePolicy cachePolicy{};

    [[nodiscard]] MpHash128 computeHash(std::uint32_t iterations) const {
        MpHasher h;
        h.pod(kMpVersion);
        h.pod(kBackendFoam2D);
        h.pod(nx);
        h.pod(ny);
        h.pod(dxMeters);
        h.pod(dtSeconds);
        h.pod(viscosityM2ps);
        h.pod(boundaryMode);
        h.pod(solverKind);
        h.pod(turbulenceModel);
        h.pod(lidVelocityMps);
        h.pod(hotWallTempK);
        h.pod(coldWallTempK);
        h.pod(ambientTempK);
        h.pod(blastCenterXMeters);
        h.pod(blastCenterYMeters);
        h.pod(blastRadiusMeters);
        h.pod(blastPeakPressurePa);
        h.pod(blastPeakTempK);
        h.pod(iterations);
        h.vec(initUxMps);
        h.vec(initUyMps);
        return h.finish();
    }
};

OpenFoamScene2D::OpenFoamScene2D() : data_(std::make_shared<Data>()) {}

OpenFoamScene2D OpenFoamScene2D::thermalConvectionCavity(std::uint32_t nx,
                                                         std::uint32_t ny,
                                                         double dxMeters,
                                                         double hotWallTempK,
                                                         double coldWallTempK) {
    return OpenFoamScene2D{}
        .withGrid(nx, ny, dxMeters)
        .withTimeStep(0.01)
        .withViscosity(1.5e-5)
        .withBoundaryMode(FoamBoundaryMode::ClosedBox)
        .withSolver(FoamSolverKind::BuoyantBoussinesq)
        .withThermalWalls(hotWallTempK, coldWallTempK, 0.5 * (hotWallTempK + coldWallTempK));
}

OpenFoamScene2D OpenFoamScene2D::compressibleBlastWave(std::uint32_t nx,
                                                       std::uint32_t ny,
                                                       double dxMeters,
                                                       double peakPressurePa,
                                                       double peakTempK) {
    const double W = static_cast<double>(nx) * dxMeters;
    const double H = static_cast<double>(ny) * dxMeters;
    return OpenFoamScene2D{}
        .withGrid(nx, ny, dxMeters)
        .withTimeStep(1.5e-5)
        .withBoundaryMode(FoamBoundaryMode::ClosedBox)
        .withSolver(FoamSolverKind::SonicBlast)
        .withBlastRegion(0.5 * W, 0.5 * H, std::min(W, H) * 0.14, peakPressurePa, peakTempK);
}

OpenFoamScene2D::Data& OpenFoamScene2D::ensureUnique() {
    if (!data_) data_ = std::make_shared<Data>();
    else if (data_.use_count() > 1L) data_ = std::make_shared<Data>(*data_);
    return *const_cast<Data*>(data_.get());
}

OpenFoamScene2D OpenFoamScene2D::withGrid(this OpenFoamScene2D self,
                                          std::uint32_t nx,
                                          std::uint32_t ny,
                                          double dxMeters) {
    auto& d = self.ensureUnique();
    d.nx = nx;
    d.ny = ny;
    d.dxMeters = dxMeters;
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withTimeStep(this OpenFoamScene2D self, double dtSeconds) {
    self.ensureUnique().dtSeconds = dtSeconds;
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withViscosity(this OpenFoamScene2D self, double kinematicViscosityM2ps) {
    self.ensureUnique().viscosityM2ps = kinematicViscosityM2ps;
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withBoundaryMode(this OpenFoamScene2D self, FoamBoundaryMode mode) {
    self.ensureUnique().boundaryMode = mode;
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withSolver(this OpenFoamScene2D self, FoamSolverKind solver) {
    self.ensureUnique().solverKind = solver;
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withTurbulence(this OpenFoamScene2D self, FoamTurbulenceModel model) {
    self.ensureUnique().turbulenceModel = model;
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withLidVelocity(this OpenFoamScene2D self, double lidVelocityMps) {
    self.ensureUnique().lidVelocityMps = lidVelocityMps;
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withThermalWalls(this OpenFoamScene2D self,
                                                  double hotTempK,
                                                  double coldTempK,
                                                  double ambientTempK) {
    auto& d = self.ensureUnique();
    d.hotWallTempK = hotTempK;
    d.coldWallTempK = coldTempK;
    d.ambientTempK = ambientTempK;
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withBlastRegion(this OpenFoamScene2D self,
                                                 double centerXMeters,
                                                 double centerYMeters,
                                                 double radiusMeters,
                                                 double peakPressurePa,
                                                 double peakTempK) {
    auto& d = self.ensureUnique();
    d.blastCenterXMeters = centerXMeters;
    d.blastCenterYMeters = centerYMeters;
    d.blastRadiusMeters = radiusMeters;
    d.blastPeakPressurePa = peakPressurePa;
    d.blastPeakTempK = peakTempK;
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withInitialVelocity(this OpenFoamScene2D self,
                                                     std::vector<double> uxMps,
                                                     std::vector<double> uyMps) {
    auto& d = self.ensureUnique();
    d.initUxMps = std::move(uxMps);
    d.initUyMps = std::move(uyMps);
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withInitialField(this OpenFoamScene2D self, const VelocityField2D& field) {
    auto& d = self.ensureUnique();
    d.nx = field.nx;
    d.ny = field.ny;
    d.dxMeters = field.dxMeters;
    d.initUxMps = field.uxMps;
    d.initUyMps = field.uyMps;
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withCache(this OpenFoamScene2D self, PhysicsCachePolicy policy) {
    self.ensureUnique().cachePolicy = std::move(policy);
    return self;
}

std::string OpenFoamScene2D::contentHashHex(std::uint32_t iterations) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    return d.computeHash(iterations).toHex();
}

VelocityField2D OpenFoamScene2D::simulate(std::uint32_t iterations) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    const MpHash128 hash = d.computeHash(iterations);
    const auto cachePath = resolveMpCacheRoot(d.cachePolicy.cacheDirectory) / "foam2d" / (hash.toHex() + ".scpc");

    if (d.cachePolicy.enabled) {
        std::vector<std::uint8_t> raw;
        if (readMpBlob(cachePath, kBackendFoam2D, hash, raw)) {
            VelocityField2D cached{};
            if (deserializeVelocityField2D(raw, cached)) {
                cached.fromDiskCache = true;
                cached.cacheFilePath = cachePath.string();
                return cached;
            }
        }
    }

    const auto foamPrefix = findOpenFoamPrefix();
    if (foamPrefix.empty()) {
        throw std::runtime_error("OpenFoamScene2D::simulate: OpenFOAM binaries not found under third_party/physics_deps/foam/usr");
    }

    static std::atomic<std::uint64_t> caseSeq{0};
    const std::filesystem::path caseDir =
        std::filesystem::temp_directory_path() /
        ("stucanvas_foam_" + std::to_string(static_cast<unsigned long long>(::getpid())) + "_" +
         std::to_string(caseSeq.fetch_add(1U, std::memory_order_relaxed)));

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

    const double endTime = static_cast<double>(iterations) * d.dtSeconds;
    const std::size_t cells = static_cast<std::size_t>(d.nx) * d.ny;
    std::vector<double> inUx = d.initUxMps;
    std::vector<double> inUy = d.initUyMps;
    inUx.resize(cells, 0.0);
    inUy.resize(cells, 0.0);

    const char* solverApp = "icoFoam";
    if (d.solverKind == FoamSolverKind::PimpleFoam) solverApp = "pimpleFoam";
    else if (d.solverKind == FoamSolverKind::BuoyantBoussinesq) solverApp = "buoyantBoussinesqPimpleFoam";
    else if (d.solverKind == FoamSolverKind::SonicBlast) solverApp = "rhoCentralFoam";

    {
        std::ostringstream ss;
        ss << std::setprecision(16)
           << "application " << solverApp << ";\nstartFrom startTime; startTime 0; stopAt endTime; endTime " << endTime
           << ";\ndeltaT " << d.dtSeconds << "; writeControl timeStep; writeInterval " << std::max(1U, iterations)
           << "; writePrecision 14; adjustTimeStep no; maxCo 1; maxDeltaT 1;\n";
        writeFoamFile("system/controlDict", "dictionary", ss.str());
    }
    const bool isCavity = (d.boundaryMode == FoamBoundaryMode::LidDrivenCavity);
    const bool isClosedBox = (d.boundaryMode == FoamBoundaryMode::ClosedBox) ||
                             (d.solverKind == FoamSolverKind::BuoyantBoussinesq) ||
                             (d.solverKind == FoamSolverKind::SonicBlast);
    {
        std::ostringstream ss;
        ss << std::setprecision(16)
           << "scale " << d.dxMeters << ";\n"
           << "vertices ((0 0 0) (" << d.nx << " 0 0) (" << d.nx << " " << d.ny << " 0) (0 " << d.ny << " 0)\n"
           << "          (0 0 1) (" << d.nx << " 0 1) (" << d.nx << " " << d.ny << " 1) (0 " << d.ny << " 1));\n"
           << "blocks (hex (0 1 2 3 4 5 6 7) (" << d.nx << " " << d.ny << " 1) simpleGrading (1 1 1));\n"
           << "edges ();\n"
           << "boundary (\n";
        if (isClosedBox) {
            ss << " hotWall { type wall; faces ((0 4 7 3)); }\n"
               << " coldWall { type wall; faces ((1 2 6 5)); }\n"
               << " topBottom { type wall; faces ((3 7 6 2) (1 5 4 0)); }\n"
               << " ends { type empty; faces ((0 3 2 1) (4 5 6 7)); }\n";
        } else if (isCavity) {
            ss << " movingWall { type wall; faces ((3 7 6 2)); }\n"
               << " fixedWalls { type wall; faces ((0 4 7 3) (2 6 5 1) (1 5 4 0)); }\n"
               << " ends { type empty; faces ((0 3 2 1) (4 5 6 7)); }\n";
        } else {
            ss << " left { type cyclic; neighbourPatch right; faces ((0 4 7 3)); }\n"
               << " right { type cyclic; neighbourPatch left; faces ((1 2 6 5)); }\n"
               << " low { type cyclic; neighbourPatch high; faces ((0 1 5 4)); }\n"
               << " high { type cyclic; neighbourPatch low; faces ((3 7 6 2)); }\n"
               << " ends { type empty; faces ((0 3 2 1) (4 5 6 7)); }\n";
        }
        ss << ");\n";
        writeFoamFile("system/blockMeshDict", "dictionary", ss.str());
    }

    if (d.solverKind == FoamSolverKind::SonicBlast) {
        writeFoamFile("system/fvSchemes", "dictionary",
                      "fluxScheme Kurganov;\n"
                      "ddtSchemes { default Euler; }\n"
                      "gradSchemes { default Gauss linear; }\n"
                      "divSchemes { default none; div(tauMC) Gauss linear; }\n"
                      "laplacianSchemes { default Gauss linear orthogonal; }\n"
                      "interpolationSchemes { default linear; reconstruct(rho) vanLeer; reconstruct(U) vanLeerV; reconstruct(T) vanLeer; }\n"
                      "snGradSchemes { default orthogonal; }\n");
        writeFoamFile("system/fvSolution", "dictionary",
                      "solvers {\n"
                      "  \"(rho|rhoU|rhoE)\" { solver diagonal; }\n"
                      "  U { solver smoothSolver; smoother GaussSeidel; nSweeps 2; tolerance 1e-8; relTol 0; }\n"
                      "  e { $U; }\n"
                      "}\n");
        writeFoamFile("constant/thermophysicalProperties", "dictionary",
                      "thermoType { type hePsiThermo; mixture pureMixture; transport const; thermo hConst; equationOfState perfectGas; specie specie; energy sensibleInternalEnergy; }\n"
                      "mixture { specie { molWeight 28.9; } thermodynamics { Cp 1005; Hf 0; } transport { mu 1.8e-05; Pr 0.71; } }\n");
        writeFoamFile("constant/turbulenceProperties", "dictionary", "simulationType laminar;\n");
        writeFoamFile("0/U", "volVectorField",
                      "dimensions [0 1 -1 0 0 0 0];\ninternalField uniform (0 0 0);\n"
                      "boundaryField { hotWall { type slip; } coldWall { type slip; } topBottom { type slip; } ends { type empty; } }\n");
        {
            std::ostringstream pss, tss;
            pss << std::setprecision(12) << "dimensions [1 -1 -2 0 0 0 0];\ninternalField nonuniform List<scalar> " << cells << "\n(\n";
            tss << std::setprecision(12) << "dimensions [0 0 0 1 0 0 0];\ninternalField nonuniform List<scalar> " << cells << "\n(\n";
            const double r0 = std::max(d.dxMeters, d.blastRadiusMeters);
            for (std::uint32_t j = 0U; j < d.ny; ++j) {
                const double cy = (static_cast<double>(j) + 0.5) * d.dxMeters;
                for (std::uint32_t i = 0U; i < d.nx; ++i) {
                    const double cx = (static_cast<double>(i) + 0.5) * d.dxMeters;
                    const double dist = std::hypot(cx - d.blastCenterXMeters, cy - d.blastCenterYMeters);
                    const double w = std::exp(-(dist * dist) / (r0 * r0));
                    pss << (1.0e5 + (d.blastPeakPressurePa - 1.0e5) * w) << "\n";
                    tss << (d.ambientTempK + (d.blastPeakTempK - d.ambientTempK) * w) << "\n";
                }
            }
            pss << ");\nboundaryField { hotWall { type zeroGradient; } coldWall { type zeroGradient; } topBottom { type zeroGradient; } ends { type empty; } }\n";
            tss << ");\nboundaryField { hotWall { type zeroGradient; } coldWall { type zeroGradient; } topBottom { type zeroGradient; } ends { type empty; } }\n";
            writeFoamFile("0/p", "volScalarField", pss.str());
            writeFoamFile("0/T", "volScalarField", tss.str());
        }
    } else if (d.solverKind == FoamSolverKind::BuoyantBoussinesq) {
        writeFoamFile("system/fvSchemes", "dictionary",
                      "ddtSchemes { default Euler; }\n"
                      "gradSchemes { default Gauss linear; }\n"
                      "divSchemes { default none; div(phi,U) Gauss upwind; div(phi,T) Gauss upwind; div((nuEff*dev2(T(grad(U))))) Gauss linear; }\n"
                      "laplacianSchemes { default Gauss linear orthogonal; }\n"
                      "interpolationSchemes { default linear; }\n"
                      "snGradSchemes { default orthogonal; }\n");
        writeFoamFile("system/fvSolution", "dictionary",
                      "solvers {\n"
                      "  p_rgh { solver PCG; preconditioner DIC; tolerance 1e-8; relTol 0.01; }\n"
                      "  p_rghFinal { $p_rgh; relTol 0; }\n"
                      "  U { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-8; relTol 0; }\n"
                      "  UFinal { $U; }\n"
                      "  T { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-8; relTol 0; }\n"
                      "  TFinal { $T; }\n"
                      "}\n"
                      "PIMPLE { momentumPredictor no; nOuterCorrectors 1; nCorrectors 2; nNonOrthogonalCorrectors 0; pRefCell 0; pRefValue 0; }\n");
        writeFoamFile("constant/g", "uniformDimensionedVectorField", "dimensions [0 1 -2 0 0 0 0];\nvalue (0 -9.81 0);\n");
        {
            std::ostringstream ss;
            ss << std::setprecision(12)
               << "transportModel Newtonian;\n"
               << "nu [0 2 -1 0 0 0 0] " << d.viscosityM2ps << ";\n"
               << "beta [0 0 0 -1 0 0 0] 3.3e-03;\n"
               << "TRef [0 0 0 1 0 0 0] " << d.ambientTempK << ";\n"
               << "Pr [0 0 0 0 0 0 0] 0.71;\n"
               << "Prt [0 0 0 0 0 0 0] 0.85;\n";
            writeFoamFile("constant/transportProperties", "dictionary", ss.str());
        }
        writeFoamFile("constant/turbulenceProperties", "dictionary", "simulationType laminar;\n");
        writeFoamFile("0/U", "volVectorField",
                      "dimensions [0 1 -1 0 0 0 0];\ninternalField uniform (0 0 0);\n"
                      "boundaryField { hotWall { type noSlip; } coldWall { type noSlip; } topBottom { type noSlip; } ends { type empty; } }\n");
        writeFoamFile("0/p_rgh", "volScalarField",
                      "dimensions [0 2 -2 0 0 0 0];\ninternalField uniform 0;\n"
                      "boundaryField { hotWall { type fixedFluxPressure; value uniform 0; } coldWall { type fixedFluxPressure; value uniform 0; } topBottom { type fixedFluxPressure; value uniform 0; } ends { type empty; } }\n");
        {
            std::ostringstream tss;
            tss << std::setprecision(12)
                << "dimensions [0 0 0 1 0 0 0];\ninternalField uniform " << d.ambientTempK << ";\n"
                << "boundaryField {\n"
                << " hotWall { type fixedValue; value uniform " << d.hotWallTempK << "; }\n"
                << " coldWall { type fixedValue; value uniform " << d.coldWallTempK << "; }\n"
                << " topBottom { type zeroGradient; }\n"
                << " ends { type empty; }\n"
                << "}\n";
            writeFoamFile("0/T", "volScalarField", tss.str());
        }
        writeFoamFile("0/alphat", "volScalarField",
                      "dimensions [0 2 -1 0 0 0 0];\ninternalField uniform 0;\n"
                      "boundaryField { hotWall { type calculated; value uniform 0; } coldWall { type calculated; value uniform 0; } topBottom { type calculated; value uniform 0; } ends { type empty; } }\n");
    } else {
        writeFoamFile("system/fvSchemes", "dictionary",
                      "ddtSchemes { default Euler; }\n"
                      "gradSchemes { default Gauss linear; }\n"
                      "divSchemes { default none; div(phi,U) Gauss linear; div((nuEff*dev2(T(grad(U))))) Gauss linear; div(phi,k) Gauss upwind; div(phi,epsilon) Gauss upwind; }\n"
                      "laplacianSchemes { default Gauss linear orthogonal; }\n"
                      "interpolationSchemes { default linear; }\n"
                      "snGradSchemes { default orthogonal; }\n");
        writeFoamFile("system/fvSolution", "dictionary",
                      "solvers {\n"
                      "  p { solver PCG; preconditioner DIC; tolerance 1e-10; relTol 0; }\n"
                      "  pFinal { $p; }\n"
                      "  U { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-12; relTol 0; }\n"
                      "  UFinal { $U; }\n"
                      "  \"(k|epsilon)\" { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-8; relTol 0; }\n"
                      "  \"(k|epsilon)Final\" { $U; }\n"
                      "}\n"
                      "PISO { nCorrectors 2; nNonOrthogonalCorrectors 0; pRefCell 0; pRefValue 0; }\n"
                      "PIMPLE { nOuterCorrectors 1; nCorrectors 2; nNonOrthogonalCorrectors 0; pRefCell 0; pRefValue 0; }\n");
        {
            std::ostringstream ss;
            ss << std::setprecision(16) << "transportModel Newtonian;\nnu [0 2 -1 0 0 0 0] " << d.viscosityM2ps << ";";
            writeFoamFile("constant/transportProperties", "dictionary", ss.str());
        }
        if (d.solverKind == FoamSolverKind::PimpleFoam) {
            if (d.turbulenceModel == FoamTurbulenceModel::SmagorinskyLES) {
                writeFoamFile("constant/turbulenceProperties", "dictionary",
                              "simulationType LES;\nLES { LESModel Smagorinsky; turbulence on; printCoeffs off; delta cubeRootVol; cubeRootVolCoeffs { deltaCoeff 1; } }\n");
            } else {
                writeFoamFile("constant/turbulenceProperties", "dictionary", "simulationType laminar;\n");
            }
        }
        std::string uBc;
        std::string pBc;
        if (isClosedBox) {
            uBc = "boundaryField { hotWall { type noSlip; } coldWall { type noSlip; } topBottom { type noSlip; } ends { type empty; } }";
            pBc = "boundaryField { hotWall { type zeroGradient; } coldWall { type zeroGradient; } topBottom { type zeroGradient; } ends { type empty; } }";
        } else if (isCavity) {
            std::ostringstream ubs;
            ubs << std::setprecision(16)
                << "boundaryField {\n"
                << " movingWall { type fixedValue; value uniform (" << d.lidVelocityMps << " 0 0); }\n"
                << " fixedWalls { type noSlip; }\n"
                << " ends { type empty; }\n"
                << "}";
            uBc = ubs.str();
            pBc = "boundaryField {\n"
                  " movingWall { type zeroGradient; }\n"
                  " fixedWalls { type zeroGradient; }\n"
                  " ends { type empty; }\n"
                  "}";
        } else {
            uBc = "boundaryField {\n"
                  " left { type cyclic; } right { type cyclic; }\n"
                  " low { type cyclic; } high { type cyclic; } ends { type empty; }\n"
                  "}";
            pBc = uBc;
        }
        {
            std::ostringstream ss;
            ss << std::setprecision(16)
               << "dimensions [0 1 -1 0 0 0 0];\n"
               << "internalField nonuniform List<vector> " << cells << "\n(\n";
            for (std::size_t i = 0; i < cells; ++i) {
                ss << "(" << inUx[i] << " " << inUy[i] << " 0)\n";
            }
            ss << ");\n" << uBc;
            writeFoamFile("0/U", "volVectorField", ss.str());
        }
        writeFoamFile("0/p", "volScalarField",
                      "dimensions [0 2 -2 0 0 0 0];\ninternalField uniform 0;\n" + pBc);
        if (d.solverKind == FoamSolverKind::PimpleFoam && d.turbulenceModel != FoamTurbulenceModel::Laminar) {
            std::string nutBc;
            if (isClosedBox) {
                nutBc = "boundaryField { hotWall { type nutkWallFunction; value uniform 0; } coldWall { type nutkWallFunction; value uniform 0; } topBottom { type nutkWallFunction; value uniform 0; } ends { type empty; } }";
            } else if (isCavity) {
                nutBc = "boundaryField { movingWall { type nutkWallFunction; value uniform 0; } fixedWalls { type nutkWallFunction; value uniform 0; } ends { type empty; } }";
            } else {
                nutBc = "boundaryField { left { type cyclic; } right { type cyclic; } low { type cyclic; } high { type cyclic; } ends { type empty; } }";
            }
            writeFoamFile("0/nut", "volScalarField",
                          "dimensions [0 2 -1 0 0 0 0];\ninternalField uniform 0;\n" + nutBc);
            writeFoamFile("0/k", "volScalarField",
                          "dimensions [0 2 -2 0 0 0 0];\ninternalField uniform 1e-4;\n" + pBc);
        }
    }

    std::string foamErr;
    if (runChildProcess(foamPrefix / "bin" / "blockMesh", caseDir, foamPrefix, &foamErr) != 0) {
        throw std::runtime_error("OpenFoamScene2D::simulate: blockMesh failed: " + foamErr);
    }
    if (runChildProcess(foamPrefix / "bin" / solverApp, caseDir, foamPrefix, &foamErr) != 0) {
        throw std::runtime_error(std::string("OpenFoamScene2D::simulate: ") + solverApp + " failed: " + foamErr);
    }

    // Find the latest numeric time directory > 0
    double bestTime = -1.0;
    std::filesystem::path bestTimeDir;
    for (const auto& entry : std::filesystem::directory_iterator(caseDir)) {
        if (!entry.is_directory()) continue;
        const std::string name = entry.path().filename().string();
        char* endPtr = nullptr;
        const double tVal = std::strtod(name.c_str(), &endPtr);
        if (endPtr != name.c_str() && *endPtr == '\0' && tVal > bestTime) {
            if (std::filesystem::is_regular_file(entry.path() / "U")) {
                bestTime = tVal;
                bestTimeDir = entry.path();
            }
        }
    }
    if (bestTimeDir.empty()) {
        throw std::runtime_error("OpenFoamScene2D::simulate: missing output velocity field U");
    }

    auto readScalarField = [&](const std::filesystem::path& filePath, std::vector<double>& dst) {
        std::ifstream fIn(filePath);
        if (!fIn) return;
        const std::string txt((std::istreambuf_iterator<char>(fIn)), std::istreambuf_iterator<char>());
        const std::size_t lp = txt.find("List<scalar>");
        if (lp == std::string::npos) return;
        const std::size_t op = txt.find('(', lp);
        if (op == std::string::npos) return;
        dst.clear();
        dst.reserve(cells);
        const char* c = txt.c_str() + op + 1U;
        while (dst.size() < cells && *c != '\0') {
            char* nxt = nullptr;
            const double val = std::strtod(c, &nxt);
            if (nxt == c) break;
            dst.push_back(val);
            c = nxt;
        }
    };

    std::ifstream uIn(bestTimeDir / "U");
    const std::string content((std::istreambuf_iterator<char>(uIn)), std::istreambuf_iterator<char>());
    const std::size_t listPos = content.find("List<vector>");
    if (listPos == std::string::npos) {
        throw std::runtime_error("OpenFoamScene2D::simulate: unexpected U field format");
    }
    const std::size_t openParen = content.find('(', listPos);
    if (openParen == std::string::npos) {
        throw std::runtime_error("OpenFoamScene2D::simulate: malformed U list");
    }

    VelocityField2D out{};
    out.nx = d.nx;
    out.ny = d.ny;
    out.dxMeters = d.dxMeters;
    out.uxMps.reserve(cells);
    out.uyMps.reserve(cells);
    out.cacheFilePath = cachePath.string();

    const char* cur = content.c_str() + openParen + 1U;
    while (out.uxMps.size() < cells) {
        const char* p = std::strchr(cur, '(');
        if (p == nullptr) break;
        char* next = nullptr;
        const double vx = std::strtod(p + 1, &next);
        const double vy = std::strtod(next, &next);
        (void)std::strtod(next, &next);
        out.uxMps.push_back(vx);
        out.uyMps.push_back(vy);
        cur = next;
    }
    if (out.uxMps.size() != cells) {
        throw std::runtime_error("OpenFoamScene2D::simulate: parsed fewer cells than expected");
    }
    if (std::filesystem::is_regular_file(bestTimeDir / "T")) {
        readScalarField(bestTimeDir / "T", out.temperatureK);
    }
    if (std::filesystem::is_regular_file(bestTimeDir / "p")) {
        readScalarField(bestTimeDir / "p", out.pressurePa);
    } else if (std::filesystem::is_regular_file(bestTimeDir / "p_rgh")) {
        readScalarField(bestTimeDir / "p_rgh", out.pressurePa);
    }
    out.computeVorticity();

    if (d.cachePolicy.enabled) {
        MpWriter w;
        serializeVelocityField2D(out, w);
        writeMpBlob(cachePath, kBackendFoam2D, hash, w.data(), d.cachePolicy);
    }
    return out;
}

} // namespace stucanvas::storm
