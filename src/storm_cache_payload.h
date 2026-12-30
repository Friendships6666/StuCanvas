#pragma once

namespace stucanvas::storm {
namespace {

// Validate the exact bytes on disk before allocating the decoded trajectory.
// The per-backend reader already checked the expected input hash and raw size limit.
template<class Header>
std::uint64_t storedPayloadHash(const Header& hdr, const void* data) {
    stucanvas::reflect::ReflectHasher h;
    h.addExcluding<"payloadHash">(hdr);
    h.bytes(data, static_cast<std::size_t>(hdr.compressedBytes));
    return h.finish64();
}

template<class Header>
bool readStoredPayload(std::ifstream& in, const Header& hdr, std::vector<std::uint8_t>& raw) {
    if (hdr.flags > 1 || (hdr.flags == 0 ? hdr.compressedBytes != hdr.rawBytes
                                         : hdr.compressedBytes >= hdr.rawBytes)) return false;
    const auto start = in.tellg();
    in.seekg(0, std::ios::end);
    if (!in || in.tellg() - start != static_cast<std::streamoff>(hdr.compressedBytes)) return false;
    in.seekg(start);
    std::vector<std::uint8_t> data(static_cast<std::size_t>(hdr.compressedBytes));
    if (!data.empty() && !in.read(reinterpret_cast<char*>(data.data()), static_cast<std::streamsize>(data.size()))) return false;
    if (storedPayloadHash(hdr, data.data()) != hdr.payloadHash) return false;
    if (!hdr.flags) {
        raw = std::move(data);
        return true;
    }
    if (ZSTD_getFrameContentSize(data.data(), data.size()) != hdr.rawBytes) return false;
    raw.resize(static_cast<std::size_t>(hdr.rawBytes));
    const auto size = ZSTD_decompress(raw.data(), raw.size(), data.data(), data.size());
    return !ZSTD_isError(size) && size == raw.size();
}
} // namespace
} // namespace stucanvas::storm
