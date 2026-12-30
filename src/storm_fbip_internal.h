#pragma once

#include "storm_cache_payload.h"

template <>
struct stucanvas::reflect::SkipHash<stucanvas::storm::PhysicsCachePolicy> : std::true_type {};

namespace stucanvas::storm {
namespace {


constexpr std::uint32_t kScpcMagic = 0x53435043U; // "SCPC" (StuCanvas Physics Cache)
constexpr std::uint32_t kScpcVersion = 12U; // strict contact convergence
constexpr std::uint32_t kBackendRigid3D = 1U;
constexpr std::uint32_t kBackendRigid2D = 2U;
constexpr std::uint32_t kBackendFluid3D = 3U;

using Hash128 = stucanvas::reflect::Hash128;

struct ScpcHeader {
    std::uint32_t magic{kScpcMagic};
    std::uint32_t version{kScpcVersion};
    std::uint32_t backendId{0};
    std::uint32_t flags{0}; // bit 0 = zstd compressed
    std::uint64_t hashLo{0};
    std::uint64_t hashHi{0};
    std::uint64_t rawBytes{0};
    std::uint64_t compressedBytes{0};
    std::uint64_t payloadHash{0};
};

class ByteWriter {
public:
    template <typename T>
    void pod(const T& v) {
        const auto* p = reinterpret_cast<const std::uint8_t*>(&v);
        buf_.insert(buf_.end(), p, p + sizeof(T));
    }

    [[maybe_unused]] void str(std::string_view s) {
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

    [[maybe_unused]] [[nodiscard]] bool str(std::string& out) {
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

inline std::filesystem::path resolveCacheRoot(std::string_view overrideDir) {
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

inline std::filesystem::path makeCacheBlobPath(const std::filesystem::path& root,
                                        std::string_view bucket,
                                        const Hash128& hash) {
    return root / std::string(bucket) / (hash.toHex() + ".scpc");
}

inline void touchCacheMtime(const std::filesystem::path& path) noexcept {
    std::error_code ec;
    std::filesystem::last_write_time(path, std::filesystem::file_time_type::clock::now(), ec);
}

inline bool readCacheBlob(const std::filesystem::path& path,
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

    if (!readStoredPayload(in, hdr, outRaw)) return false;

    touchCacheMtime(path);
    return true;
}

inline void writeCacheBlob(const std::filesystem::path& path,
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
        hdr.payloadHash = storedPayloadHash(hdr, payloadPtr);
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
        static std::atomic<std::uint64_t> autoPruneSeq{0};
        const std::uint64_t seq = autoPruneSeq.fetch_add(1U, std::memory_order_relaxed);
        if ((policy.maxCacheBytes > 0U && policy.maxCacheBytes < 4ULL * 1024ULL * 1024ULL) ||
            (seq % 32U) == 0U) {
            (void)prunePhysicsCache(policy);
        }
    }
}

} // namespace
} // namespace stucanvas::storm
