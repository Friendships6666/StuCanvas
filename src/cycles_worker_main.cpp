/* Cross-process zero-copy Cycles render worker for StuCanvas-Reborn.
 * Communicates over a Unix domain socket (passing scene_memfd & out_memfd via SCM_RIGHTS)
 * and renders on GPU with zero symbol/ABI overlap with the host process. */

#include "cycles_ipc_protocol.h"
#include "cycles_graph_wire.h"
#include "cycles_shader_graph.h"

#include "device/device.h"
#include "scene/background.h"
#include "integrator/path_trace_tile.h"
#include "scene/camera.h"
#include "scene/image.h"
#include "scene/image_loader.h"
#include "scene/image_vdb.h"
#include "scene/integrator.h"
#include "scene/light.h"
#include "scene/mesh.h"
#include "scene/object.h"
#include "scene/pass.h"
#include "scene/scene.h"
#include "scene/shader.h"
#include "scene/shader_graph.h"
#include "scene/shader_nodes.h"
#include "scene/svm.h"
#include "scene/volume.h"
#include "kernel/svm/types.h"
#include "session/buffers.h"
#include "session/output_driver.h"
#include "session/session.h"
#include "util/log.h"
#include "util/path.h"
#include "util/transform.h"
#include "util/colorspace.h"


#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <cstdio>
#include <cstring>
#include <memory>
#include <unordered_map>
#include <vector>

namespace {

using namespace stucanvas::cycles_ipc;

bool fdContains(int fd, std::uint64_t bytes) {
    struct stat st{};
    return fd >= 0 && ::fstat(fd, &st) == 0 && S_ISREG(st.st_mode) && st.st_size >= 0 &&
        bytes <= static_cast<std::uint64_t>(st.st_size);
}

std::uint64_t rgbaBytes(std::uint32_t width, std::uint32_t height, std::uint64_t bytesPerPixel) {
    if (width == 0U || height == 0U || width > INT32_MAX || height > INT32_MAX) return 0U;
    const auto pixels = static_cast<std::uint64_t>(width) * height;
    return pixels <= std::numeric_limits<std::uint64_t>::max() / bytesPerPixel ? pixels * bytesPerPixel : 0U;
}

std::uint64_t fnv1a64Worker(const void*, std::size_t, std::uint64_t seed = 14695981039346656037ULL) noexcept;

bool recvExact(int fd, void* dst, std::size_t bytes) {
    auto* p = static_cast<std::uint8_t*>(dst);
    std::size_t got = 0;
    while (got < bytes) {
        const ssize_t r = ::recv(fd, p + got, bytes - got, 0);
        if (r < 0 && errno == EINTR) continue;
        if (r <= 0) {
            return false;
        }
        got += static_cast<std::size_t>(r);
    }
    return true;
}

bool sendExact(int fd, const void* src, std::size_t bytes) {
    const auto* p = static_cast<const std::uint8_t*>(src);
    std::size_t sent = 0;
    while (sent < bytes) {
        const ssize_t w = ::send(fd, p + sent, bytes - sent, MSG_NOSIGNAL);
        if (w < 0 && errno == EINTR) continue;
        if (w <= 0) {
            return false;
        }
        sent += static_cast<std::size_t>(w);
    }
    return true;
}

bool recvHeaderAndFds(int sockFd, RenderRequestHeader& hdr, int& sceneFd, int& outFd) {
    sceneFd = -1;
    outFd = -1;
    struct iovec iov{};
    // Validate the fixed prefix before blocking for the version-dependent body.
    constexpr std::size_t prefixBytes = offsetof(RenderRequestHeader, width);
    iov.iov_base = &hdr;
    iov.iov_len = prefixBytes;

    union {
        char buf[CMSG_SPACE(sizeof(int) * 2)];
        struct cmsghdr align;
    } ctrl{};

    struct msghdr msg{};
    msg.msg_iov = &iov;
    msg.msg_iovlen = 1;
    msg.msg_control = ctrl.buf;
    msg.msg_controllen = sizeof(ctrl.buf);

    ssize_t n;
    do {
        n = ::recvmsg(sockFd, &msg, MSG_WAITALL | MSG_CMSG_CLOEXEC);
    } while (n < 0 && errno == EINTR);
    if (n <= 0) return false;

    for (struct cmsghdr* cmsg = CMSG_FIRSTHDR(&msg); cmsg != nullptr; cmsg = CMSG_NXTHDR(&msg, cmsg)) {
        if (cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SCM_RIGHTS) {
            const std::size_t fdCount = (cmsg->cmsg_len - CMSG_LEN(0)) / sizeof(int);
            const auto* fds = reinterpret_cast<const int*>(CMSG_DATA(cmsg));
            if (fdCount >= 1) sceneFd = fds[0];
            if (fdCount >= 2) outFd = fds[1];
        }
    }
    auto* bytes = reinterpret_cast<std::uint8_t*>(&hdr);
    const auto received = static_cast<std::size_t>(n);
    const bool prefixOk = recvExact(sockFd, bytes + received, prefixBytes - received);
    if (prefixOk && hdr.magic == kIpcMagic && hdr.version == kIpcVersion &&
        recvExact(sockFd, bytes + prefixBytes, sizeof(hdr) - prefixBytes)) {
        return true;
    }
    if (prefixOk && (hdr.magic != kIpcMagic || hdr.version != kIpcVersion)) {
        return true; // the caller rejects the prefix without waiting for the body
    }
    if (sceneFd >= 0) ::close(sceneFd);
    if (outFd >= 0) ::close(outFd);
    return false;
}

class MemfdOutputDriver final : public ccl::OutputDriver {
public:
    MemfdOutputDriver() = default;

    void setTarget(void* dstPtr,
                   std::uint32_t width,
                   std::uint32_t height,
                   std::string passName = "combined",
                   int passComponents = 4) {
        dst_ = static_cast<float*>(dstPtr);
        width_ = width;
        height_ = height;
        passName_ = std::move(passName);
        passComponents_ = std::clamp(passComponents, 1, 4);
        writtenPixels_ = 0;
        passReadFailed_ = false;
    }

    bool complete() const noexcept {
        return !passReadFailed_ && writtenPixels_ == static_cast<std::uint64_t>(width_) * height_;
    }

    void write_render_tile(const Tile& tile) override {
        const int tw = tile.size.x;
        const int th = tile.size.y;
        if (tw <= 0 || th <= 0 || dst_ == nullptr) {
            return;
        }
        const std::size_t pxCount = static_cast<std::size_t>(tw) * static_cast<std::size_t>(th);
        std::vector<float> rawBuf(pxCount * static_cast<std::size_t>(passComponents_));
        const auto* gpuTile = dynamic_cast<const ccl::PathTraceTile*>(&tile);
        if (!gpuTile || !gpuTile->get_pass_pixels_gpu(passName_, passComponents_, rawBuf.data())) {
            passReadFailed_ = true;
            return;
        }
        const auto overlap = [](int offset, int extent, std::uint32_t limit) {
            return std::max<std::int64_t>(0,
                std::min<std::int64_t>(static_cast<std::int64_t>(offset) + extent, limit) -
                std::max<std::int64_t>(0, offset));
        };
        writtenPixels_ += static_cast<std::uint64_t>(overlap(tile.offset.x, tw, width_)) *
            static_cast<std::uint64_t>(overlap(tile.offset.y, th, height_));
        const auto components = static_cast<std::size_t>(passComponents_);
        for (int y = 0; y < th; ++y) {
            const int globalY = tile.offset.y + y;
            if (globalY < 0 || globalY >= static_cast<int>(height_)) continue;
            const int xStart = std::max(0, -tile.offset.x);
            const int xEnd = std::min(tw, static_cast<int>(width_) - tile.offset.x);
            if (xEnd <= xStart) continue;
            const auto src = (static_cast<std::size_t>(y) * tw + xStart) * components;
            const auto dst = (static_cast<std::size_t>(globalY) * width_ + tile.offset.x + xStart) * components;
            std::memcpy(dst_ + dst, rawBuf.data() + src, static_cast<std::size_t>(xEnd - xStart) * components * sizeof(float));
        }
    }

private:
    float* dst_{nullptr};
    std::uint32_t width_{0};
    std::uint32_t height_{0};
    std::string passName_{"combined"};
    int passComponents_{4};
    std::uint64_t writtenPixels_{0};
    bool passReadFailed_{false};
};

class MemfdImageLoader final : public ccl::ImageLoader {
public:
    MemfdImageLoader(std::uint32_t w,
                     std::uint32_t h,
                     std::uint8_t fmt,
                     const std::uint8_t* data,
                     std::size_t bytes,
                     ccl::ImageAlphaType alphaType = ccl::IMAGE_ALPHA_CHANNEL_PACKED)
        : w_(w), h_(h), fmt_(fmt), alphaType_(alphaType) {
        if (data != nullptr && bytes > 0) {
            owned_.assign(data, data + bytes);
            hash_ = fnv1a64Worker(owned_.data(), owned_.size());
            hash_ = fnv1a64Worker(&alphaType_, sizeof(alphaType_), hash_);
        }
    }

    bool load_metadata(ccl::ImageMetaData& metadata,
                       const ccl::ImageLoaderParams& /*params*/,
                       ccl::Progress& /*progress*/) override {
        metadata.width = static_cast<int>(w_);
        metadata.height = static_cast<int>(h_);
        metadata.channels = 4;
        const bool expandToFloat =
            (alphaType_ == ccl::IMAGE_ALPHA_AUTO || alphaType_ == ccl::IMAGE_ALPHA_UNASSOCIATED);
        metadata.type = (fmt_ == 2U || expandToFloat)
            ? ccl::IMAGE_DATA_TYPE_FLOAT4
            : ccl::IMAGE_DATA_TYPE_BYTE4;
        // When expanding straight sRGB to FLOAT4 for premultiplied filtering, decode sRGB here.
        metadata.colorspace = (fmt_ == 0U && !expandToFloat)
            ? ccl::u_colorspace_scene_linear_srgb
            : ccl::u_colorspace_scene_linear;
        return true;
    }

    bool load_pixels(const ccl::ImageMetaData& /*metadata*/, void* pixels) override {
        const auto bytes = rgbaBytes(w_, h_, fmt_ == 2U ? 16U : 4U);
        if (pixels == nullptr || fmt_ > 2U || bytes == 0U || bytes != owned_.size()) {
            return false;
        }
        const std::size_t pxCount = static_cast<std::size_t>(w_) * static_cast<std::size_t>(h_);
        const bool premul =
            (alphaType_ == ccl::IMAGE_ALPHA_AUTO || alphaType_ == ccl::IMAGE_ALPHA_UNASSOCIATED);
        const bool ignoreAlpha = (alphaType_ == ccl::IMAGE_ALPHA_IGNORE);

        if (premul) {
            auto* dst = static_cast<float*>(pixels);
            const auto srgbToLin = [](float c) -> float {
                return (c <= 0.04045f) ? (c / 12.92f) : std::pow((c + 0.055f) / 1.055f, 2.4f);
            };
            if (fmt_ == 2U) {
                const auto* src = reinterpret_cast<const float*>(owned_.data());
                for (std::size_t i = 0; i < pxCount; ++i) {
                    const std::size_t s = i * 4U;
                    const float a = src[s + 3U];
                    dst[s + 0U] = src[s + 0U] * a;
                    dst[s + 1U] = src[s + 1U] * a;
                    dst[s + 2U] = src[s + 2U] * a;
                    dst[s + 3U] = a;
                }
            } else {
                for (std::size_t i = 0; i < pxCount; ++i) {
                    const std::size_t s = i * 4U;
                    float r = static_cast<float>(owned_[s + 0U]) / 255.0f;
                    float g = static_cast<float>(owned_[s + 1U]) / 255.0f;
                    float b = static_cast<float>(owned_[s + 2U]) / 255.0f;
                    const float a = static_cast<float>(owned_[s + 3U]) / 255.0f;
                    if (fmt_ == 0U) {
                        r = srgbToLin(r);
                        g = srgbToLin(g);
                        b = srgbToLin(b);
                    }
                    dst[s + 0U] = r * a;
                    dst[s + 1U] = g * a;
                    dst[s + 2U] = b * a;
                    dst[s + 3U] = a;
                }
            }
            return true;
        }

        if (ignoreAlpha) {
            if (fmt_ == 2U) {
                auto* dst = static_cast<float*>(pixels);
                std::memcpy(dst, owned_.data(), owned_.size());
                for (std::size_t i = 0; i < pxCount; ++i) {
                    dst[i * 4U + 3U] = 1.0f;
                }
            } else {
                auto* dst = static_cast<std::uint8_t*>(pixels);
                std::memcpy(dst, owned_.data(), owned_.size());
                for (std::size_t i = 0; i < pxCount; ++i) {
                    dst[i * 4U + 3U] = 255U;
                }
            }
            return true;
        }

        std::memcpy(pixels, owned_.data(), owned_.size());
        return true;
    }

    ccl::string name() const override {
        return "stucanvas_memfd_tex";
    }

    bool equals(const ImageLoader& other) const override {
        const auto* o = dynamic_cast<const MemfdImageLoader*>(&other);
        return o != nullptr && o->w_ == w_ && o->h_ == h_ && o->fmt_ == fmt_ &&
            o->alphaType_ == alphaType_ && o->hash_ == hash_ && o->owned_ == owned_;
    }

private:
    std::uint32_t w_{0};
    std::uint32_t h_{0};
    std::uint8_t fmt_{0};
    ccl::ImageAlphaType alphaType_{ccl::IMAGE_ALPHA_CHANNEL_PACKED};
    std::uint64_t hash_{0};
    std::vector<std::uint8_t> owned_;
};

class DenseVdbLoader final : public ccl::VDBImageLoader {
public:
    DenseVdbLoader(std::uint32_t w, std::uint32_t h, std::uint32_t d,
                   const float* voxels, const ccl::Transform& tfm,
                   const char* channelName)
        : ccl::VDBImageLoader(channelName, 0.0f) {
        grid_from_dense_voxels(w, h, d, 1, voxels, tfm);
    }
};

ccl::DeviceInfo pickCyclesDevice(DeviceKind reqKind, std::uint32_t& outActiveKind) {
    auto tryType = [&](ccl::DeviceType dt, std::uint32_t kindCode, ccl::DeviceInfo& out) -> bool {
        using ccl::DeviceTypeMask;
        for (const ccl::DeviceInfo& info : ccl::Device::available_devices(DEVICE_MASK(dt))) {
            if (info.meets_driver_requirement) {
                out = info;
                outActiveKind = kindCode;
                return true;
            }
        }
        return false;
    };

    outActiveKind = 0U;
    ccl::DeviceInfo chosen{};
    const auto select = [&](DeviceKind kind, ccl::DeviceType type) {
        return (reqKind == kind || reqKind == DeviceKind::Auto) &&
               tryType(type, static_cast<std::uint32_t>(kind), chosen);
    };
    if (select(DeviceKind::OptiX, ccl::DEVICE_OPTIX) ||
        select(DeviceKind::CUDA, ccl::DEVICE_CUDA) ||
        select(DeviceKind::HIP, ccl::DEVICE_HIP) ||
        select(DeviceKind::OneAPI, ccl::DEVICE_ONEAPI)) return chosen;
    chosen.type = ccl::DEVICE_NONE;
    return chosen;
}

ccl::Transform toCyclesMatrix(const float cols[16]) {
    // Convert column-major 4x4 into Cycles row-major 3x4 Transform
    ccl::Transform tfm;
    tfm.x = ccl::make_float4(cols[0], cols[4], cols[8], cols[12]);
    tfm.y = ccl::make_float4(cols[1], cols[5], cols[9], cols[13]);
    tfm.z = ccl::make_float4(cols[2], cols[6], cols[10], cols[14]);
    return tfm;
}

std::uint64_t fnv1a64Worker(const void* data, std::size_t bytes, std::uint64_t seed) noexcept {
    const auto* p = static_cast<const std::uint8_t*>(data);
    std::uint64_t h = seed;
    for (std::size_t i = 0; i < bytes; ++i) {
        h ^= static_cast<std::uint64_t>(p[i]);
        h *= 1099511628211ULL;
    }
    return h;
}

struct WorkerMeshAttr {
    std::string_view name;
    std::uint8_t kind{0}; // 0=Float, 1=Float3, 2=ColorRgba
    const float* data{nullptr};
};

// Build a Cycles Mesh with 60-degree crease-angle vertex splitting so CAD flat faces
// stay razor-sharp while cylindrical/curved walls remain smoothly shaded.
void buildCreaseSplitCyclesMesh(
    ccl::Mesh* m,
    const float* pos,
    std::uint32_t vertexCount,
    const std::uint32_t* idx,
    std::uint32_t triangleCount,
    const float* uvs,
    const float* vertexColors,
    const std::vector<WorkerMeshAttr>& meshAttrs,
    ccl::Shader* defaultShader) {
    constexpr float kCreaseCos = 0.5f; // cos(60 deg) — keeps 90-deg CAD edges sharp & cloth folds smooth

    std::vector<ccl::float3> faceNormals(triangleCount, ccl::make_float3(0.0f, 1.0f, 0.0f));
    std::vector<std::vector<std::uint32_t>> vertTris(vertexCount);
    for (std::uint32_t t = 0; t < triangleCount; ++t) {
        const std::uint32_t i0 = idx[t * 3 + 0];
        const std::uint32_t i1 = idx[t * 3 + 1];
        const std::uint32_t i2 = idx[t * 3 + 2];
        if (i0 < vertexCount && i1 < vertexCount && i2 < vertexCount) {
            const ccl::float3 p0 = ccl::make_float3(pos[i0 * 3 + 0], pos[i0 * 3 + 1], pos[i0 * 3 + 2]);
            const ccl::float3 p1 = ccl::make_float3(pos[i1 * 3 + 0], pos[i1 * 3 + 1], pos[i1 * 3 + 2]);
            const ccl::float3 p2 = ccl::make_float3(pos[i2 * 3 + 0], pos[i2 * 3 + 1], pos[i2 * 3 + 2]);
            const ccl::float3 n = ccl::cross(p1 - p0, p2 - p0);
            const float len = ccl::len(n);
            if (len > 1e-8f) {
                faceNormals[t] = n / len;
            }
            vertTris[i0].push_back(t);
            vertTris[i1].push_back(t);
            vertTris[i2].push_back(t);
        }
    }

    struct SplitGroup {
        ccl::float3 seedNormal;
        std::uint32_t newVertIdx;
    };
    std::vector<ccl::float3> outPositions;
    std::vector<std::uint32_t> newVertToOrigVert;
    outPositions.reserve(vertexCount);
    newVertToOrigVert.reserve(vertexCount);
    std::vector<std::uint32_t> outIndices(static_cast<std::size_t>(triangleCount) * 3U, 0U);
    std::vector<std::vector<SplitGroup>> groups(vertexCount);

    for (std::uint32_t t = 0; t < triangleCount; ++t) {
        const ccl::float3 fn = faceNormals[t];
        for (int c = 0; c < 3; ++c) {
            const std::uint32_t ov = idx[t * 3 + c];
            if (ov >= vertexCount) {
                continue;
            }
            std::uint32_t assigned = UINT32_MAX;
            for (const auto& g : groups[ov]) {
                if (ccl::dot(g.seedNormal, fn) >= kCreaseCos) {
                    assigned = g.newVertIdx;
                    break;
                }
            }
            if (assigned == UINT32_MAX) {
                assigned = static_cast<std::uint32_t>(outPositions.size());
                outPositions.push_back(ccl::make_float3(pos[ov * 3 + 0], pos[ov * 3 + 1], pos[ov * 3 + 2]));
                newVertToOrigVert.push_back(ov);
                groups[ov].push_back(SplitGroup{fn, assigned});
            }
            outIndices[t * 3 + c] = assigned;
        }
    }

    const std::uint32_t newVertCount = static_cast<std::uint32_t>(outPositions.size());
    m->resize_mesh(newVertCount, triangleCount);
    ccl::packed_float3* dstPos = m->get_position_for_write();
    for (std::uint32_t v = 0; v < newVertCount; ++v) {
        dstPos[v] = outPositions[v];
    }
    int* triangles = m->get_triangles().data();
    for (std::uint32_t t = 0; t < triangleCount; ++t) {
        triangles[t * 3 + 0] = static_cast<int>(outIndices[t * 3 + 0]);
        triangles[t * 3 + 1] = static_cast<int>(outIndices[t * 3 + 1]);
        triangles[t * 3 + 2] = static_cast<int>(outIndices[t * 3 + 2]);
    }
    if (!outPositions.empty()) {
        ccl::float3 bmin = outPositions[0];
        ccl::float3 bmax = outPositions[0];
        for (const auto& p : outPositions) {
            bmin = ccl::min(bmin, p);
            bmax = ccl::max(bmax, p);
        }
        const ccl::float3 ext = bmax - bmin;
        auto* genAttr = m->attributes.add(ccl::ATTR_STD_GENERATED);
        auto* gen = genAttr->data_for_write<ccl::packed_float3>();
        for (std::uint32_t v = 0; v < newVertCount; ++v) {
            const ccl::float3 p = outPositions[v];
            gen[v] = ccl::make_float3(
                ext.x > 1e-6f ? (p.x - bmin.x) / ext.x : 0.5f,
                ext.y > 1e-6f ? (p.y - bmin.y) / ext.y : 0.5f,
                ext.z > 1e-6f ? (p.z - bmin.z) / ext.z : 0.5f);
        }
    }
    if (uvs != nullptr) {
        // Crease splitting changes vertex indices, but preserves triangle corner order.
        auto* uvAttr = m->attributes.add(ccl::ATTR_STD_UV, ccl::ustring("UVMap"));
        auto* corners = uvAttr->data_for_write<ccl::float2>();
        for (std::size_t corner = 0; corner < static_cast<std::size_t>(triangleCount) * 3U; ++corner) {
            const auto uv = static_cast<std::size_t>(idx[corner]) * 2U;
            corners[corner] = ccl::make_float2(uvs[uv], uvs[uv + 1U]);
        }
    }
    if (vertexColors != nullptr) {
        auto* vcAttr = m->attributes.add(ccl::ATTR_STD_VERTEX_COLOR);
        auto* corners = vcAttr->data_for_write<ccl::uchar4>();
        const auto toByte = [](float x) -> ccl::uchar {
            return static_cast<ccl::uchar>(std::lround(std::clamp(x, 0.0f, 1.0f) * 255.0f));
        };
        for (std::size_t corner = 0; corner < static_cast<std::size_t>(triangleCount) * 3U; ++corner) {
            const auto base = static_cast<std::size_t>(idx[corner]) * 4U;
            corners[corner] = ccl::make_uchar4(
                toByte(vertexColors[base + 0U]),
                toByte(vertexColors[base + 1U]),
                toByte(vertexColors[base + 2U]),
                toByte(vertexColors[base + 3U]));
        }
    }
    for (const auto& ma : meshAttrs) {
        if (ma.data == nullptr || ma.name.empty()) continue;
        const ccl::ustring attrName(std::string(ma.name).c_str());
        if (ma.kind == 0U) {
            auto* attr = m->attributes.add(attrName, ccl::TypeFloat, ccl::ATTR_ELEMENT_VERTEX);
            auto* dst = attr->data_for_write<float>();
            for (std::uint32_t v = 0; v < newVertCount; ++v) {
                dst[v] = ma.data[newVertToOrigVert[v]];
            }
        } else if (ma.kind == 1U) {
            auto* attr = m->attributes.add(attrName, ccl::TypeVector, ccl::ATTR_ELEMENT_VERTEX);
            auto* dst = attr->data_for_write<ccl::packed_float3>();
            for (std::uint32_t v = 0; v < newVertCount; ++v) {
                const std::size_t b = static_cast<std::size_t>(newVertToOrigVert[v]) * 3U;
                dst[v] = ccl::make_float3(ma.data[b + 0U], ma.data[b + 1U], ma.data[b + 2U]);
            }
        } else if (ma.kind == 2U) {
            auto* attr = m->attributes.add(attrName, ccl::TypeRGBA, ccl::ATTR_ELEMENT_VERTEX);
            auto* dst = attr->data_for_write<ccl::float4>();
            for (std::uint32_t v = 0; v < newVertCount; ++v) {
                const std::size_t b = static_cast<std::size_t>(newVertToOrigVert[v]) * 4U;
                dst[v] = ccl::make_float4(ma.data[b + 0U], ma.data[b + 1U], ma.data[b + 2U], ma.data[b + 3U]);
            }
        }
    }
    std::fill_n(m->get_smooth().data(), triangleCount, true);
    std::fill_n(m->get_shader().data(), triangleCount, 0);
    ccl::array<ccl::Node*> used;
    used.push_back_slow(defaultShader);
    m->set_used_shaders(used);
}

void resolvePassDescriptor(const RenderRequestHeader& hdr,
                           ccl::PassType& outType,
                           std::string& outName,
                           int& outComponents) {
    const auto kind = static_cast<RenderPassKind>(hdr.passKind);
    switch (kind) {
    case RenderPassKind::Normal:
        outType = ccl::PASS_NORMAL;
        outName = "normal";
        outComponents = 3;
        return;
    case RenderPassKind::Depth:
        outType = ccl::PASS_DEPTH;
        outName = "depth";
        outComponents = 1;
        return;
    case RenderPassKind::Albedo:
        outType = ccl::PASS_DIFFUSE_COLOR;
        outName = "diffuse_color";
        outComponents = 3;
        return;
    case RenderPassKind::Emission:
        outType = ccl::PASS_EMISSION;
        outName = "emission";
        outComponents = 3;
        return;
    case RenderPassKind::AovColor:
        outType = ccl::PASS_AOV_COLOR;
        outName = hdr.aovName[0] != '\0' ? std::string(hdr.aovName, ::strnlen(hdr.aovName, sizeof(hdr.aovName)))
                                        : std::string("aov");
        outComponents = 4;
        return;
    case RenderPassKind::AovValue:
        outType = ccl::PASS_AOV_VALUE;
        outName = hdr.aovName[0] != '\0' ? std::string(hdr.aovName, ::strnlen(hdr.aovName, sizeof(hdr.aovName)))
                                        : std::string("aov");
        outComponents = 1;
        return;
    case RenderPassKind::Combined:
    default:
        outType = ccl::PASS_COMBINED;
        outName = "combined";
        outComponents = 4;
        return;
    }
}

} // namespace

std::atomic<bool> g_svmCompileFailed{false};
std::mutex g_logErrorMutex;
std::string g_svmErrorMsg;

void cyclesWorkerLogCallback(const ccl::LogLevel level,
                             const char* /*file_line*/,
                             const char* /*func*/,
                             const char* msg) {
    if (msg != nullptr && level <= ccl::LOG_LEVEL_ERROR) {
        const std::string_view sv(msg);
        if (sv.find("out of SVM stack space") != std::string_view::npos ||
            sv.find("Shader graph:") != std::string_view::npos) {
            std::lock_guard<std::mutex> lock(g_logErrorMutex);
            g_svmCompileFailed.store(true, std::memory_order_release);
            g_svmErrorMsg.assign(sv);
        }
    }
}

int main(int argc, char** argv) {
    int sockFd = 3;
    if (argc >= 2) {
        sockFd = std::atoi(argv[1]);
    }

    ccl::log_init(cyclesWorkerLogCallback);
    ccl::path_init();

    // Persistent Cycles Session & scene-level caches across frames (eliminates per-frame OptiX/BVH/texture rebuilds)
    std::unique_ptr<ccl::Session> session;
    MemfdOutputDriver* outputDriver = nullptr;
    std::uint8_t cachedDeviceKind = 255U;
    std::uint32_t cachedActiveKind = 3U;
    std::uint8_t cachedPassKind = 255U;
    std::string cachedAovName;
    struct CachedImage {
        ccl::ImageParams params;
        ccl::ImageHandle handle;
    };
    std::unordered_multimap<std::uint64_t, CachedImage> cachedImages;
    std::unordered_map<std::uint64_t, ccl::Mesh*> cachedMeshes;
    std::unordered_map<std::uint64_t, ccl::Shader*> cachedShaders;
    std::vector<ccl::Object*> cachedInstanceObjects;
    ccl::set<ccl::Object*> transientLightObjects;
    ccl::set<ccl::Geometry*> transientLights;
    ccl::set<ccl::Shader*> transientLightShaders;
    ccl::set<ccl::Geometry*> transientVolumes;
    ccl::set<ccl::Object*> transientVolumeObjects;
    ccl::set<ccl::Shader*> transientVolumeShaders;
    std::uint64_t cachedBgHash = 0;
    bool hasCachedBg = false;
    std::uint64_t cachedLightsHash = 0;
    bool hasCachedLights = false;

    const auto clearSession = [&] {
        // ImageHandle releases its reference through the session's ImageManager.
        cachedImages.clear();
        cachedMeshes.clear();
        cachedShaders.clear();
        cachedInstanceObjects.clear();
        transientLightObjects.clear();
        transientLights.clear();
        transientLightShaders.clear();
        transientVolumeObjects.clear();
        transientVolumes.clear();
        transientVolumeShaders.clear();
        hasCachedBg = false;
        hasCachedLights = false;
        outputDriver = nullptr;
        session.reset();
    };

    while (true) {
        RenderRequestHeader hdr{};
        int sceneFd = -1;
        int outFd = -1;
        if (!recvHeaderAndFds(sockFd, hdr, sceneFd, outFd)) {
            break;
        }
        if (hdr.magic != kIpcMagic || hdr.shutdown != 0) {
            if (sceneFd >= 0) ::close(sceneFd);
            if (outFd >= 0) ::close(outFd);
            break;
        }
        if (hdr.version != kIpcVersion) {
            if (sceneFd >= 0) ::close(sceneFd);
            if (outFd >= 0) ::close(outFd);
            RenderReply errReply{};
            errReply.status = 2;
            static_cast<void>(::send(sockFd, &errReply, sizeof(errReply), MSG_NOSIGNAL));
            break;
        }
        constexpr std::size_t kMaxCachedMeshes = 256U;
        constexpr std::size_t kMaxCachedShaders = 256U;
        constexpr std::size_t kMaxCachedImages = 128U;
        bool didSessionReset = false;
        bool cacheMissDetected = false;
        if (cachedMeshes.size() > kMaxCachedMeshes ||
            cachedShaders.size() > kMaxCachedShaders ||
            cachedImages.size() > kMaxCachedImages) {
            didSessionReset = true;
            clearSession();
        }

        void* sceneMap = nullptr;
        void* outMap = nullptr;
        if (hdr.sceneMemfdBytes > 0 && fdContains(sceneFd, hdr.sceneMemfdBytes)) {
            sceneMap = ::mmap(nullptr, hdr.sceneMemfdBytes, PROT_READ, MAP_SHARED, sceneFd, 0);
        }
        const auto componentCount = passComponents(hdr.passKind);
        const auto expectedBytes = componentCount ? rgbaBytes(hdr.width, hdr.height, componentCount * sizeof(float)) : 0U;
        if (expectedBytes != 0U && expectedBytes == hdr.outputMemfdBytes &&
            fdContains(outFd, expectedBytes)) {
            outMap = ::mmap(nullptr, hdr.outputMemfdBytes, PROT_READ | PROT_WRITE, MAP_SHARED, outFd, 0);
        }

        RenderReply reply{};
        reply.width = hdr.width;
        reply.height = hdr.height;

        if (outMap == nullptr || outMap == MAP_FAILED ||
            (hdr.sceneMemfdBytes != 0U && (!sceneMap || sceneMap == MAP_FAILED))) {
            reply.status = 1;
            std::snprintf(reply.diagnostic, sizeof(reply.diagnostic), "invalid Cycles scene or output mapping size");
            if (sceneMap && sceneMap != MAP_FAILED) ::munmap(sceneMap, hdr.sceneMemfdBytes);
            if (outMap && outMap != MAP_FAILED) ::munmap(outMap, hdr.outputMemfdBytes);
            if (sceneFd >= 0) ::close(sceneFd);
            if (outFd >= 0) ::close(outFd);
            if (!sendExact(sockFd, &reply, sizeof(reply))) break;
            continue;
        }

        ccl::SessionParams sessionParams;
        sessionParams.background = true;
        // Cycles assembles disk tiles in a host framebuffer, which cannot drive GPU pass extraction.
        sessionParams.use_auto_tile = false;
        sessionParams.samples = static_cast<int>(std::max(1U, hdr.samples));
        const auto reportGpuFailure = [&](const char* message) {
            reply.status = kStatusGpuUnavailable;
            std::snprintf(reply.diagnostic, sizeof(reply.diagnostic), "%s", message);
            if (sceneMap && sceneMap != MAP_FAILED) ::munmap(sceneMap, hdr.sceneMemfdBytes);
            ::munmap(outMap, hdr.outputMemfdBytes);
            if (sceneFd >= 0) ::close(sceneFd);
            if (outFd >= 0) ::close(outFd);
            sendExact(sockFd, &reply, sizeof(reply));
        };
        sessionParams.device = pickCyclesDevice(static_cast<DeviceKind>(hdr.deviceKind), cachedActiveKind);
        if (!isGpuDeviceKind(cachedActiveKind) || sessionParams.device.type == ccl::DEVICE_CPU) {
            reportGpuFailure("No compatible Cycles GPU was found; CPU fallback is disabled");
            return 1;
        }
        sessionParams.denoise_device = sessionParams.device;
        reply.activeDeviceKind = cachedActiveKind;

        ccl::PassType reqPassType = ccl::PASS_COMBINED;
        std::string reqPassName = "combined";
        int reqPassComponents = 4;
        resolvePassDescriptor(hdr, reqPassType, reqPassName, reqPassComponents);
        const std::string reqAovKey =
            (reqPassType == ccl::PASS_AOV_COLOR || reqPassType == ccl::PASS_AOV_VALUE) ? reqPassName : std::string{};

        if (session == nullptr || hdr.deviceKind != cachedDeviceKind ||
            hdr.passKind != cachedPassKind || reqAovKey != cachedAovName) {
            if (session != nullptr) {
                didSessionReset = true;
                clearSession();
            }

            ccl::SceneParams sceneParams;
            sceneParams.shadingsystem = ccl::SHADINGSYSTEM_SVM;
            sceneParams.bvh_type = ccl::BVH_TYPE_DYNAMIC;

            try {
                session = std::make_unique<ccl::Session>(sessionParams, sceneParams);
            } catch (const std::exception& error) {
                reportGpuFailure(error.what());
                return 1;
            }
            if (session->progress.get_error() || !session->device ||
                session->device->info.type == ccl::DEVICE_CPU) {
                const auto error = session->progress.get_error_message();
                reportGpuFailure(error.empty() ? "Cycles failed to initialize a GPU device" : error.c_str());
                return 1;
            }
            auto drv = std::make_unique<MemfdOutputDriver>();
            outputDriver = drv.get();
            session->set_output_driver(std::move(drv));
            cachedDeviceKind = hdr.deviceKind;
            cachedPassKind = hdr.passKind;
            cachedAovName = reqAovKey;

            ccl::Pass* pass = session->scene->create_node<ccl::Pass>();
            pass->set_name(ccl::ustring(reqPassName));
            pass->set_type(reqPassType);
        }

        outputDriver->setTarget(outMap, hdr.width, hdr.height, reqPassName, reqPassComponents);
        ccl::Scene* scene = session->scene.get();

        // Integrator settings
        scene->integrator->set_max_bounce(static_cast<int>(hdr.maxBounces));
        scene->integrator->set_max_diffuse_bounce(static_cast<int>(std::min(4U, hdr.maxBounces)));
        scene->integrator->set_max_glossy_bounce(static_cast<int>(std::min(8U, hdr.maxBounces)));
        scene->integrator->set_max_transmission_bounce(static_cast<int>(hdr.maxBounces));
        scene->integrator->set_max_volume_bounce(2);
        scene->integrator->set_volume_step_rate(0.65f);
        scene->integrator->set_sample_clamp_indirect(12.0f);
        scene->integrator->set_filter_glossy(1.0f);
        scene->integrator->set_use_adaptive_sampling(true);
        scene->integrator->set_adaptive_threshold(0.0025f);
        const auto& renderDevice = session->device->info;
        const bool hasOptixDenoiser = renderDevice.type == ccl::DEVICE_OPTIX &&
            (renderDevice.denoisers & ccl::DENOISER_OPTIX) != 0;
        scene->integrator->set_use_denoise(hdr.useDenoise != 0 && hasOptixDenoiser);
        if (hasOptixDenoiser) {
            scene->integrator->set_denoiser_type(ccl::DENOISER_OPTIX);
        }

        // Transparent film & scene time
        const bool wantTransparentFilm = (hdr.transparentFilm != 0U);
        if (scene->background->get_transparent() != wantTransparentFilm) {
            scene->background->set_transparent(wantTransparentFilm);
            scene->background->tag_update(scene);
        }
        if (scene->scene_attribute != nullptr) {
            scene->scene_attribute->set_time(hdr.sceneTime);
            scene->scene_attribute->set_frame(hdr.sceneFrame);
        }

        // Camera setup (lookAt -> Cycles camera matrix)
        ccl::Camera* cam = scene->camera;
        cam->set_full_width(static_cast<int>(hdr.width));
        cam->set_full_height(static_cast<int>(hdr.height));
        cam->set_fov(static_cast<float>(hdr.fovDegrees * 3.14159265358979323846 / 180.0));
        const ccl::float3 eye = ccl::make_float3(
            static_cast<float>(hdr.cameraEye[0]),
            static_cast<float>(hdr.cameraEye[1]),
            static_cast<float>(hdr.cameraEye[2]));
        const ccl::float3 target = ccl::make_float3(
            static_cast<float>(hdr.cameraTarget[0]),
            static_cast<float>(hdr.cameraTarget[1]),
            static_cast<float>(hdr.cameraTarget[2]));
        const ccl::float3 up = ccl::normalize(ccl::make_float3(
            static_cast<float>(hdr.cameraUp[0]),
            static_cast<float>(hdr.cameraUp[1]),
            static_cast<float>(hdr.cameraUp[2])));
        const ccl::float3 forward = ccl::normalize(target - eye);
        const ccl::float3 right = ccl::normalize(ccl::cross(forward, up));
        const ccl::float3 camUp = ccl::cross(right, forward);
        // Cycles camera looks down +Z (forward), +X right, +Y up
        ccl::Transform camMat;
        camMat.x = ccl::make_float4(right.x, camUp.x, forward.x, eye.x);
        camMat.y = ccl::make_float4(right.y, camUp.y, forward.y, eye.y);
        camMat.z = ccl::make_float4(right.z, camUp.z, forward.z, eye.z);
        cam->set_matrix(camMat);
        const float nearClip = static_cast<float>(std::max(1e-5, hdr.cameraNearPlane));
        const float farClip = static_cast<float>(std::max(static_cast<double>(nearClip) + 1e-4, hdr.cameraFarPlane));
        cam->set_nearclip(nearClip);
        cam->set_farclip(farClip);
        cam->set_aperturesize(std::max(0.0f, hdr.dofApertureRadius));
        cam->set_focaldistance(std::max(0.01f, hdr.dofFocusDistance));
        if (hdr.cameraPanoramic != 0U) {
            cam->set_camera_type(ccl::CAMERA_PANORAMA);
            cam->set_panorama_type(ccl::PANORAMA_EQUIRECTANGULAR);
            cam->compute_auto_viewplane();
        } else if (hdr.cameraOrthographic != 0U) {
            cam->set_camera_type(ccl::CAMERA_ORTHOGRAPHIC);
            cam->set_viewplane_left(static_cast<float>(hdr.orthoLeft));
            cam->set_viewplane_right(static_cast<float>(hdr.orthoRight));
            cam->set_viewplane_bottom(static_cast<float>(hdr.orthoBottom));
            cam->set_viewplane_top(static_cast<float>(hdr.orthoTop));
        } else {
            cam->set_camera_type(ccl::CAMERA_PERSPECTIVE);
            cam->compute_auto_viewplane();
        }
        cam->need_flags_update = true;
        cam->need_device_update = true;

        // World Background Shader helper (studio hemisphere gradient fallback when no custom world graph is provided).
        auto applyStudioBackground = [&]() {
            std::uint64_t bgHash = fnv1a64Worker(hdr.envSkyColor, sizeof(hdr.envSkyColor));
            bgHash = fnv1a64Worker(hdr.envHorizonColor, sizeof(hdr.envHorizonColor), bgHash);
            bgHash = fnv1a64Worker(hdr.envGroundColor, sizeof(hdr.envGroundColor), bgHash);
            bgHash = fnv1a64Worker(&hdr.envIblIntensity, sizeof(hdr.envIblIntensity), bgHash);
            bgHash = fnv1a64Worker(hdr.clearColor, sizeof(hdr.clearColor), bgHash);

            if (!hasCachedBg || bgHash != cachedBgHash) {
                ccl::Shader* bgShader = scene->background->get_shader(scene);
                if (bgShader == nullptr) bgShader = scene->default_background;
                auto bgGraph = std::make_unique<ccl::ShaderGraph>();

                ccl::TextureCoordinateNode* tc = bgGraph->create_node<ccl::TextureCoordinateNode>();
                ccl::SeparateXYZNode* sep = bgGraph->create_node<ccl::SeparateXYZNode>();
                bgGraph->connect(tc->output("Object"), sep->input("Vector"));

                // Lower hemisphere: ground -> horizon for y in [-0.45, 0.0]
                ccl::MathNode* lowT = bgGraph->create_node<ccl::MathNode>();
                lowT->set_math_type(ccl::NODE_MATH_MULTIPLY_ADD);
                lowT->set_value1(2.2f);
                lowT->set_value2(1.0f);
                lowT->set_use_clamp(true);
                bgGraph->connect(sep->output("Y"), lowT->input("Value1"));

                ccl::MixColorNode* lowMix = bgGraph->create_node<ccl::MixColorNode>();
                lowMix->set_use_clamp(true);
                lowMix->set_a(ccl::make_float3(hdr.envGroundColor[0], hdr.envGroundColor[1], hdr.envGroundColor[2]));
                lowMix->set_b(ccl::make_float3(hdr.envHorizonColor[0], hdr.envHorizonColor[1], hdr.envHorizonColor[2]));
                bgGraph->connect(lowT->output("Value"), lowMix->input("Factor"));

                // Upper hemisphere: horizon -> sky for y in [0.0, 0.65]
                ccl::MathNode* upT = bgGraph->create_node<ccl::MathNode>();
                upT->set_math_type(ccl::NODE_MATH_MULTIPLY);
                upT->set_value2(1.55f);
                upT->set_use_clamp(true);
                bgGraph->connect(sep->output("Y"), upT->input("Value1"));

                ccl::MixColorNode* fullMix = bgGraph->create_node<ccl::MixColorNode>();
                fullMix->set_use_clamp(true);
                fullMix->set_b(ccl::make_float3(hdr.envSkyColor[0], hdr.envSkyColor[1], hdr.envSkyColor[2]));
                bgGraph->connect(upT->output("Value"), fullMix->input("Factor"));
                bgGraph->connect(lowMix->output("Result"), fullMix->input("A"));

                ccl::BackgroundNode* envBg = bgGraph->create_node<ccl::BackgroundNode>();
                envBg->set_strength(std::clamp(hdr.envIblIntensity, 0.35f, 2.5f));
                bgGraph->connect(fullMix->output("Result"), envBg->input("Color"));

                ccl::BackgroundNode* camBg = bgGraph->create_node<ccl::BackgroundNode>();
                camBg->set_color(ccl::make_float3(hdr.clearColor[0], hdr.clearColor[1], hdr.clearColor[2]));
                camBg->set_strength(1.0f);

                ccl::LightPathNode* lp = bgGraph->create_node<ccl::LightPathNode>();
                ccl::MixClosureNode* mixBg = bgGraph->create_node<ccl::MixClosureNode>();
                bgGraph->connect(lp->output("Is Camera Ray"), mixBg->input("Fac"));
                bgGraph->connect(envBg->output("Background"), mixBg->input("Closure1"));
                bgGraph->connect(camBg->output("Background"), mixBg->input("Closure2"));
                bgGraph->connect(mixBg->output("Closure"), bgGraph->output()->input("Surface"));

                bgShader->set_graph(std::move(bgGraph));
                bgShader->tag_update(scene);
                cachedBgHash = bgHash;
                hasCachedBg = true;
            }
        };
        if (hdr.worldGraphBytes == 0U) {
            applyStudioBackground();
        }

        const auto* basePtr = static_cast<const std::uint8_t*>(sceneMap);
        const std::size_t fixedTableBytes = hdr.textureCount * sizeof(TextureRecord) +
            hdr.materialCount * sizeof(MaterialRecord) + hdr.meshCount * sizeof(MeshRecord) +
            hdr.instanceCount * sizeof(InstanceRecord) + hdr.lightCount * sizeof(LightRecord) +
            hdr.volumeMaterialCount * sizeof(VolumeMaterialRecord) + hdr.volumeCount * sizeof(VolumeRecord);
        if (fixedTableBytes > hdr.sceneMemfdBytes ||
            (fixedTableBytes != 0U && (basePtr == nullptr || sceneMap == MAP_FAILED))) {
            reply.status = 1U;
        }
        if (reply.status == 0U && basePtr != nullptr && sceneMap != MAP_FAILED) {
            std::size_t cursor = 0;
            const auto* texRecs = reinterpret_cast<const TextureRecord*>(basePtr + cursor);
            cursor += hdr.textureCount * sizeof(TextureRecord);
            const auto* matRecs = reinterpret_cast<const MaterialRecord*>(basePtr + cursor);
            cursor += hdr.materialCount * sizeof(MaterialRecord);
            const auto* meshRecs = reinterpret_cast<const MeshRecord*>(basePtr + cursor);
            cursor += hdr.meshCount * sizeof(MeshRecord);
            const auto* instRecs = reinterpret_cast<const InstanceRecord*>(basePtr + cursor);
            cursor += hdr.instanceCount * sizeof(InstanceRecord);
            const auto* lightRecs = reinterpret_cast<const LightRecord*>(basePtr + cursor);
            cursor += hdr.lightCount * sizeof(LightRecord);
            const auto* volMatRecs = reinterpret_cast<const VolumeMaterialRecord*>(basePtr + cursor);
            cursor += hdr.volumeMaterialCount * sizeof(VolumeMaterialRecord);
            const auto* volRecs = reinterpret_cast<const VolumeRecord*>(basePtr + cursor);

            const auto textureHash = [&](const TextureRecord& tr) -> std::uint64_t {
                auto hash = fnv1a64Worker(&tr.width, sizeof(tr.width));
                hash = fnv1a64Worker(&tr.height, sizeof(tr.height), hash);
                hash = fnv1a64Worker(&tr.format, sizeof(tr.format), hash);
                if (tr.contentHash != 0U) return fnv1a64Worker(&tr.contentHash, sizeof(tr.contentHash), hash);
                return tr.dataBytes != 0U ? fnv1a64Worker(basePtr + tr.dataOffset, tr.dataBytes, hash) : 0U;
            };
            const auto validTextureRange = [&](const TextureRecord& tr) {
                const auto bytes = rgbaBytes(tr.width, tr.height, tr.format == 2U ? 16U : 4U);
                return tr.format <= 2U && bytes != 0U && (tr.dataBytes == 0U ||
                    (bytes == tr.dataBytes && tr.dataOffset >= fixedTableBytes &&
                        tr.dataOffset <= hdr.sceneMemfdBytes && bytes <= hdr.sceneMemfdBytes - tr.dataOffset));
            };

            const auto getCachedImage = [&](std::uint32_t index, ccl::ImageParams params) -> ccl::ImageHandle {
                if (index == 0U || index > hdr.textureCount) return {};
                const TextureRecord& tr = texRecs[index - 1U];
                if (!validTextureRange(tr)) throw std::invalid_argument("invalid Cycles texture data range");
                const auto hash = textureHash(tr);
                if (hash != 0U) {
                    const auto [first, last] = cachedImages.equal_range(hash);
                    for (auto it = first; it != last; ++it) {
                        if (it->second.params == params) return it->second.handle;
                    }
                }
                if (tr.dataBytes == 0) {
                    cacheMissDetected = true;
                    return ccl::ImageHandle{};
                }
                auto loader = std::make_unique<MemfdImageLoader>(
                    tr.width, tr.height, tr.format, basePtr + tr.dataOffset, tr.dataBytes, params.alpha_type);
                ccl::ImageHandle handle = scene->image_manager->add_image(std::move(loader), params);
                if (hash != 0U && !handle.empty()) {
                    cachedImages.emplace(hash, CachedImage{.params = params, .handle = handle});
                }
                return handle;
            };

            if (hdr.worldGraphBytes > 0U) {
                try {
                    if (hdr.worldGraphOffset < fixedTableBytes ||
                        hdr.worldGraphOffset > hdr.sceneMemfdBytes ||
                        hdr.worldGraphBytes > hdr.sceneMemfdBytes - hdr.worldGraphOffset) {
                        throw std::invalid_argument("invalid Cycles world graph range");
                    }
                    const std::string_view worldPayload(
                        reinterpret_cast<const char*>(basePtr + hdr.worldGraphOffset),
                        static_cast<std::size_t>(hdr.worldGraphBytes));
                    const auto worldGraphData = stucanvas::cycles_graph::decode(worldPayload);
                    auto bgHash = fnv1a64Worker(worldPayload.data(), worldPayload.size());
                    for (const auto& node : worldGraphData.nodes) {
                        if (node.textureId == 0U) continue;
                        if (node.textureId > hdr.textureCount) throw std::invalid_argument("invalid world graph texture index");
                        const auto& tr = texRecs[node.textureId - 1U];
                        if (!validTextureRange(tr)) throw std::invalid_argument("invalid Cycles texture data range");
                        const auto hash = textureHash(tr);
                        bgHash = fnv1a64Worker(&hash, sizeof(hash), bgHash);
                    }
                    if (!hasCachedBg || bgHash != cachedBgHash) {
                        auto bgGraph = buildNativeShaderGraph(worldGraphData, getCachedImage);
                        ccl::Shader* bgShader = scene->background->get_shader(scene);
                        if (bgShader == nullptr) bgShader = scene->default_background;
                        bgShader->set_graph(std::move(bgGraph));
                        bgShader->tag_update(scene);
                        cachedBgHash = bgHash;
                        hasCachedBg = true;
                    }
                } catch (const std::exception& e) {
                    if (!cacheMissDetected) {
                        reply.status = 4U;
                        std::snprintf(reply.diagnostic, sizeof(reply.diagnostic), "world shader: %s", e.what());
                    }
                }
            }

            // Frame-local texture indices alone cannot identify a material across render requests.
            std::vector<ccl::Shader*> shaders;
            shaders.reserve(hdr.materialCount);
            for (std::uint32_t mi = 0; mi < hdr.materialCount; ++mi) {
                try {
                    const auto& mr = matRecs[mi];
                    if (mr.graphBytes == 0U || mr.graphOffset < fixedTableBytes ||
                        mr.graphOffset > hdr.sceneMemfdBytes || mr.graphBytes > hdr.sceneMemfdBytes - mr.graphOffset) {
                        throw std::invalid_argument("invalid Cycles material graph range");
                    }
                    const std::string_view payload(reinterpret_cast<const char*>(basePtr + mr.graphOffset),
                                                   static_cast<std::size_t>(mr.graphBytes));
                    const auto graphData = stucanvas::cycles_graph::decode(payload);
                    auto shHash = fnv1a64Worker(payload.data(), payload.size());
                    shHash = fnv1a64Worker(&mr.displacementMethod, sizeof(mr.displacementMethod), shHash);
                    shHash = fnv1a64Worker(&mr.materialPassId, sizeof(mr.materialPassId), shHash);
                    for (const auto& node : graphData.nodes) {
                        if (node.textureId == 0U) continue;
                        if (node.textureId > hdr.textureCount) throw std::invalid_argument("invalid graph texture index");
                        const auto& tr = texRecs[node.textureId - 1U];
                        if (!validTextureRange(tr)) throw std::invalid_argument("invalid Cycles texture data range");
                        const auto hash = textureHash(tr);
                        shHash = fnv1a64Worker(&hash, sizeof(hash), shHash);
                    }
                    if (const auto it = cachedShaders.find(shHash); it != cachedShaders.end()) {
                        shaders.push_back(it->second);
                        continue;
                    }
                    auto graph = buildNativeShaderGraph(graphData, getCachedImage);
                    auto* sh = scene->create_node<ccl::Shader>();
                    sh->set_graph(std::move(graph));
                    ccl::DisplacementMethod dispMethod = ccl::DISPLACE_BUMP;
                    if (mr.displacementMethod == 1U) dispMethod = ccl::DISPLACE_TRUE;
                    else if (mr.displacementMethod == 2U) dispMethod = ccl::DISPLACE_BOTH;
                    sh->set_displacement_method(dispMethod);
                    sh->set_pass_id(mr.materialPassId);
                    sh->tag_update(scene);
                    cachedShaders.emplace(shHash, sh);
                    shaders.push_back(sh);
                } catch (const std::exception& e) {
                    if (!cacheMissDetected) {
                        reply.status = 4U;
                        std::snprintf(reply.diagnostic, sizeof(reply.diagnostic), "material %u: %s", mi + 1U, e.what());
                    }
                    break;
                }
            }
            if (reply.status != 0U || cacheMissDetected) {
                if (reply.status == 0U) {
                    reply.status = 3U;
                    reply.sessionReset = 1U;
                }
                ::munmap(sceneMap, hdr.sceneMemfdBytes);
                ::munmap(outMap, hdr.outputMemfdBytes);
                if (sceneFd >= 0) ::close(sceneFd);
                if (outFd >= 0) ::close(outFd);
                sendExact(sockFd, &reply, sizeof(reply));
                continue;
            }

            // Track per-shader hashes alongside shaders so instanced meshes with different
            // overrideMaterialId values each get their own ccl::Mesh* (avoiding shared used_shaders overwrite).
            std::vector<std::uint64_t> shaderHashes;
            shaderHashes.reserve(shaders.size());
            for (const auto* sPtr : shaders) {
                shaderHashes.push_back(static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(sPtr)));
            }

            ccl::Shader* fallbackShader = shaders.empty() ? scene->default_surface : shaders[0];
            auto getOrCreateMeshForShader = [&](std::uint32_t meshIdx, ccl::Shader* targetSh, std::uint64_t shPtrHash) -> ccl::Mesh* {
                if (meshIdx >= hdr.meshCount) { reply.status = 1U; return nullptr; }
                const MeshRecord& gr = meshRecs[meshIdx];
                const auto vCount = gr.vertexCount;
                const auto tCount = gr.triangleCount;
                const auto pCount = static_cast<std::size_t>(vCount) * 3U;
                const auto iCount = static_cast<std::size_t>(tCount) * 3U;
                const auto uvCount = static_cast<std::size_t>(vCount) * 2U;
                const auto vcCount = static_cast<std::size_t>(vCount) * 4U;
                const auto rangeValid = [&](std::uint64_t offset, std::size_t bytes) {
                    return offset >= fixedTableBytes && offset % alignof(float) == 0U &&
                           offset <= hdr.sceneMemfdBytes && bytes <= hdr.sceneMemfdBytes - offset;
                };
                if (vCount == 0U || tCount == 0U || pCount > INT32_MAX || iCount > INT32_MAX ||
                    !rangeValid(gr.positionsOffset, pCount * sizeof(float)) ||
                    !rangeValid(gr.indicesOffset, iCount * sizeof(std::uint32_t)) ||
                    (gr.uvsOffset != 0U && !rangeValid(gr.uvsOffset, uvCount * sizeof(float))) ||
                    (gr.vertexColorsOffset != 0U && !rangeValid(gr.vertexColorsOffset, vcCount * sizeof(float))) ||
                    (gr.attributeCount != 0U &&
                     !rangeValid(gr.attributesOffset, static_cast<std::size_t>(gr.attributeCount) * sizeof(MeshAttributeRecord)))) {
                    reply.status = 1U;
                    return nullptr;
                }
                const auto* pos = reinterpret_cast<const float*>(basePtr + gr.positionsOffset);
                const auto* idx = reinterpret_cast<const std::uint32_t*>(basePtr + gr.indicesOffset);
                const auto* uvs = gr.uvsOffset == 0U ? nullptr : reinterpret_cast<const float*>(basePtr + gr.uvsOffset);
                const auto* vcols = gr.vertexColorsOffset == 0U ? nullptr : reinterpret_cast<const float*>(basePtr + gr.vertexColorsOffset);
                if (!std::all_of(pos, pos + pCount, [](float p) { return std::isfinite(p); }) ||
                    !std::all_of(idx, idx + iCount, [vCount](std::uint32_t index) { return index < vCount; }) ||
                    (uvs != nullptr && !std::all_of(uvs, uvs + uvCount, [](float uv) { return std::isfinite(uv); })) ||
                    (vcols != nullptr && !std::all_of(vcols, vcols + vcCount, [](float c) { return std::isfinite(c); }))) {
                    reply.status = 1U;
                    return nullptr;
                }
                std::vector<WorkerMeshAttr> meshAttrs;
                if (gr.attributeCount > 0U) {
                    const auto* attrRecs = reinterpret_cast<const MeshAttributeRecord*>(basePtr + gr.attributesOffset);
                    meshAttrs.reserve(gr.attributeCount);
                    for (std::uint32_t ai = 0; ai < gr.attributeCount; ++ai) {
                        const auto& ar = attrRecs[ai];
                        const std::size_t comp = (ar.kind == 0U) ? 1U : ((ar.kind == 1U) ? 3U : ((ar.kind == 2U) ? 4U : 0U));
                        const std::size_t nameLen = strnlen(ar.name, sizeof(ar.name));
                        if (comp == 0U || nameLen == 0U || nameLen >= sizeof(ar.name) ||
                            !rangeValid(ar.dataOffset, static_cast<std::size_t>(vCount) * comp * sizeof(float))) {
                            reply.status = 1U;
                            return nullptr;
                        }
                        const auto* aPtr = reinterpret_cast<const float*>(basePtr + ar.dataOffset);
                        if (!std::all_of(aPtr, aPtr + static_cast<std::size_t>(vCount) * comp,
                                         [](float x) { return std::isfinite(x); })) {
                            reply.status = 1U;
                            return nullptr;
                        }
                        meshAttrs.push_back(WorkerMeshAttr{std::string_view(ar.name, nameLen), ar.kind, aPtr});
                    }
                }
                const std::uint64_t comboHash = (gr.contentHash != 0)
                    ? fnv1a64Worker(&shPtrHash, sizeof(shPtrHash), gr.contentHash)
                    : 0ULL;
                if (comboHash != 0) {
                    if (auto it = cachedMeshes.find(comboHash); it != cachedMeshes.end()) {
                        return it->second;
                    }
                }
                ccl::Mesh* m = scene->create_node<ccl::Mesh>();
                buildCreaseSplitCyclesMesh(m, pos, vCount, idx, tCount, uvs, vcols, meshAttrs, targetSh ? targetSh : fallbackShader);
                m->tag_update(scene, true);
                if (comboHash != 0) {
                    cachedMeshes.emplace(comboHash, m);
                }
                return m;
            };

            // Objects / Instances (reuse existing ccl::Object* slots across frames!)
            if (cachedInstanceObjects.size() > hdr.instanceCount) {
                ccl::set<ccl::Object*> toDelete;
                for (std::size_t k = hdr.instanceCount; k < cachedInstanceObjects.size(); ++k) {
                    toDelete.insert(cachedInstanceObjects[k]);
                }
                scene->delete_nodes(toDelete);
                cachedInstanceObjects.resize(hdr.instanceCount);
            }
            while (cachedInstanceObjects.size() < hdr.instanceCount) {
                ccl::Object* obj = scene->create_node<ccl::Object>();
                obj->set_shadow_terminator_shading_offset(0.05f);
                obj->set_shadow_terminator_geometry_offset(0.0f);
                cachedInstanceObjects.push_back(obj);
            }
            bool anyGeometrySwapped = false;
            for (std::uint32_t ii = 0; ii < hdr.instanceCount; ++ii) {
                const InstanceRecord& ir = instRecs[ii];
                ccl::Object* obj = cachedInstanceObjects[ii];
                ccl::Shader* targetSh = (ir.materialIdx < shaders.size()) ? shaders[ir.materialIdx] : fallbackShader;
                const std::uint64_t shPtrHash = (ir.materialIdx < shaderHashes.size()) ? shaderHashes[ir.materialIdx] : 0ULL;
                ccl::Mesh* m = getOrCreateMeshForShader(ir.meshIdx, targetSh, shPtrHash);
                if (m == nullptr) continue;
                const ccl::Transform newTfm = toCyclesMatrix(ir.modelMatrixCols);
                bool objChanged = false;
                if (obj->get_geometry() != m) {
                    obj->set_geometry(m);
                    objChanged = true;
                    anyGeometrySwapped = true;
                }
                if (std::memcmp(&obj->get_tfm(), &newTfm, sizeof(ccl::Transform)) != 0) {
                    obj->set_tfm(newTfm);
                    objChanged = true;
                }
                const ccl::float3 newColor = ccl::make_float3(ir.objectColor[0], ir.objectColor[1], ir.objectColor[2]);
                const float newAlpha = ir.objectColor[3];
                const int newPassId = static_cast<int>(ir.objectPassId);
                if (!std::isfinite(ir.objectRandomId) || ir.objectRandomId < 0.0f || ir.objectRandomId > 1.0f) {
                    reply.status = 4U;
                    std::snprintf(reply.diagnostic, sizeof(reply.diagnostic),
                                  "instance %u: objectRandomId must be finite and in [0.0, 1.0]", ii);
                    break;
                }
                const unsigned int newRandomId = static_cast<unsigned int>(
                    static_cast<double>(ir.objectRandomId) * 4294967295.0 + 0.5);
                if (obj->get_color() != newColor) {
                    obj->set_color(newColor);
                    objChanged = true;
                }
                if (obj->get_alpha() != newAlpha) {
                    obj->set_alpha(newAlpha);
                    objChanged = true;
                }
                if (obj->get_pass_id() != newPassId) {
                    obj->set_pass_id(newPassId);
                    objChanged = true;
                }
                if (obj->get_random_id() != newRandomId) {
                    obj->set_random_id(newRandomId);
                    objChanged = true;
                }
                if (objChanged) {
                    obj->tag_update(scene);
                }
            }
            if (anyGeometrySwapped) {
                scene->geometry_manager->tag_update(scene, ccl::GeometryManager::UPDATE_ALL);
                scene->object_manager->tag_update(scene, ccl::ObjectManager::UPDATE_ALL);
            }

            // Volumes (OpenVDB / NVIDIA Flow 3D grids rendered with PrincipledVolumeNode)
            if (!transientVolumeObjects.empty()) {
                scene->delete_nodes(transientVolumeObjects);
                transientVolumeObjects.clear();
            }
            if (!transientVolumes.empty()) {
                scene->delete_nodes(transientVolumes);
                transientVolumes.clear();
            }
            if (!transientVolumeShaders.empty()) {
                scene->delete_nodes(transientVolumeShaders);
                transientVolumeShaders.clear();
            }
            if (hdr.volumeCount > 0) {
                std::vector<ccl::Shader*> volShaders;
                volShaders.reserve(hdr.volumeMaterialCount);
                for (std::uint32_t vmi = 0; vmi < hdr.volumeMaterialCount; ++vmi) {
                    const VolumeMaterialRecord& vmr = volMatRecs[vmi];
                    ccl::Shader* vsh = scene->create_node<ccl::Shader>();
                    vsh->set_volume_interpolation_method(ccl::VOLUME_INTERPOLATION_CUBIC);
                    auto graph = std::make_unique<ccl::ShaderGraph>();
                    auto* pv = graph->create_node<ccl::PrincipledVolumeNode>();
                    auto* vinfo = graph->create_node<ccl::VolumeInfoNode>();
                    pv->set_color(ccl::make_float3(vmr.scatteringColor[0], vmr.scatteringColor[1], vmr.scatteringColor[2]));
                    pv->set_absorption_color(ccl::make_float3(vmr.absorptionColor[0], vmr.absorptionColor[1], vmr.absorptionColor[2]));
                    pv->set_density(std::max(0.0f, vmr.densityScale));
                    pv->set_anisotropy(std::clamp(vmr.anisotropy, -0.95f, 0.95f));
                    pv->set_emission_color(ccl::make_float3(vmr.emissionColor[0], vmr.emissionColor[1], vmr.emissionColor[2]));
                    pv->set_blackbody_intensity(std::max(0.0f, vmr.blackbodyIntensity));
                    pv->set_blackbody_tint(ccl::make_float3(vmr.blackbodyTint[0], vmr.blackbodyTint[1], vmr.blackbodyTint[2]));
                    pv->set_density_attribute(ccl::ustring("density"));

                    if (vmr.mode == 1U) {
                        switch (vmr.sampling) {
                        case 1U: vsh->set_volume_sampling_method(ccl::VOLUME_SAMPLING_DISTANCE); break;
                        case 2U: vsh->set_volume_sampling_method(ccl::VOLUME_SAMPLING_EQUIANGULAR); break;
                        default: vsh->set_volume_sampling_method(ccl::VOLUME_SAMPLING_MULTIPLE_IMPORTANCE); break;
                        }
                        vsh->set_volume_interpolation_method(vmr.interpolation == 1U
                            ? ccl::VOLUME_INTERPOLATION_LINEAR : ccl::VOLUME_INTERPOLATION_CUBIC);
                        vsh->set_volume_step_rate(vmr.stepRate);
                        if (vmr.densitySource == 1U) pv->set_density_attribute(ccl::ustring());
                        // Cycles multiplies the Temperature input by the temperature attribute.
                        switch (vmr.temperatureSource) {
                        case 1U:
                            pv->set_temperature(1.0f);
                            pv->set_temperature_attribute(ccl::ustring("temperature"));
                            break;
                        case 2U:
                            pv->set_temperature(vmr.temperatureScaleKelvin);
                            pv->set_temperature_attribute(ccl::ustring("temperature"));
                            break;
                        default:
                            pv->set_temperature(vmr.temperatureKelvin);
                            pv->set_temperature_attribute(ccl::ustring());
                            break;
                        }
                        pv->set_emission_strength(vmr.emissionStrength);
                        if (vmr.emissionStrength > 0.0f && (vmr.emissionSource == 1U || vmr.emissionSource == 2U)) {
                            auto* emissionScale = graph->create_node<ccl::MathNode>();
                            emissionScale->set_math_type(ccl::NODE_MATH_MULTIPLY);
                            emissionScale->set_value2(vmr.emissionStrength);
                            graph->connect(vinfo->output(vmr.emissionSource == 1U ? "Density" : "Flame"),
                                           emissionScale->input("Value1"));
                            graph->connect(emissionScale->output("Value"), pv->input("Emission Strength"));
                        }
                    } else if (vmr.blackbodyIntensity > 0.0f) {
                        pv->set_temperature_attribute(ccl::ustring());
                        // Smooth 3D FBM wisps paired with Flow 2 Temperature + Flame for crisp, grain-free tongues
                        auto* tc = graph->create_node<ccl::TextureCoordinateNode>();
                        auto* noise = graph->create_node<ccl::NoiseTextureNode>();
                        noise->set_dimensions(3);
                        noise->set_scale(3.2f);
                        noise->set_detail(3.0f);
                        noise->set_roughness(0.45f);
                        noise->set_distortion(0.35f);
                        graph->connect(tc->output("Object"), noise->input("Vector"));

                        auto* flameBoost = graph->create_node<ccl::MathNode>();
                        flameBoost->set_math_type(ccl::NODE_MATH_MULTIPLY);
                        flameBoost->set_value2(0.35f);
                        graph->connect(vinfo->output("Flame"), flameBoost->input("Value1"));

                        auto* tempBase = graph->create_node<ccl::MathNode>();
                        tempBase->set_math_type(ccl::NODE_MATH_MULTIPLY);
                        tempBase->set_value2(0.80f);
                        graph->connect(vinfo->output("Temperature"), tempBase->input("Value1"));

                        auto* heatSum = graph->create_node<ccl::MathNode>();
                        heatSum->set_math_type(ccl::NODE_MATH_ADD);
                        graph->connect(tempBase->output("Value"), heatSum->input("Value1"));
                        graph->connect(flameBoost->output("Value"), heatSum->input("Value2"));

                        auto* noiseBias = graph->create_node<ccl::MathNode>();
                        noiseBias->set_math_type(ccl::NODE_MATH_MULTIPLY);
                        noiseBias->set_value2(0.14f);
                        graph->connect(noise->output("Fac"), noiseBias->input("Value1"));

                        auto* baseOffset = graph->create_node<ccl::MathNode>();
                        baseOffset->set_math_type(ccl::NODE_MATH_ADD);
                        baseOffset->set_value1(0.12f);
                        graph->connect(noiseBias->output("Value"), baseOffset->input("Value2"));

                        auto* tempSub = graph->create_node<ccl::MathNode>();
                        tempSub->set_math_type(ccl::NODE_MATH_SUBTRACT);
                        graph->connect(heatSum->output("Value"), tempSub->input("Value1"));
                        graph->connect(baseOffset->output("Value"), tempSub->input("Value2"));

                        // Clamp only below 0 (do not clamp >1.0 hot core)
                        auto* tempPos = graph->create_node<ccl::MathNode>();
                        tempPos->set_math_type(ccl::NODE_MATH_MAXIMUM);
                        tempPos->set_value2(0.0f);
                        graph->connect(tempSub->output("Value"), tempPos->input("Value1"));

                        auto* tempGain = graph->create_node<ccl::MathNode>();
                        tempGain->set_math_type(ccl::NODE_MATH_MULTIPLY);
                        tempGain->set_value2(1.45f);
                        graph->connect(tempPos->output("Value"), tempGain->input("Value1"));

                        auto* tempPow = graph->create_node<ccl::MathNode>();
                        tempPow->set_math_type(ccl::NODE_MATH_POWER);
                        tempPow->set_value2(1.35f);
                        graph->connect(tempGain->output("Value"), tempPow->input("Value1"));

                        auto* tempMul = graph->create_node<ccl::MathNode>();
                        tempMul->set_math_type(ccl::NODE_MATH_MULTIPLY);
                        tempMul->set_value2(std::max(0.0f, vmr.temperatureScaleKelvin));
                        graph->connect(tempPow->output("Value"), tempMul->input("Value1"));
                        graph->connect(tempMul->output("Value"), pv->input("Temperature"));

                        // Modulate smoke density gently with FBM wisps: density * (0.75 + 0.50 * noise)
                        pv->set_density_attribute(ccl::ustring());
                        auto* dNoiseMul = graph->create_node<ccl::MathNode>();
                        dNoiseMul->set_math_type(ccl::NODE_MATH_MULTIPLY);
                        dNoiseMul->set_value2(0.50f);
                        graph->connect(noise->output("Fac"), dNoiseMul->input("Value1"));

                        auto* dNoiseAdd = graph->create_node<ccl::MathNode>();
                        dNoiseAdd->set_math_type(ccl::NODE_MATH_ADD);
                        dNoiseAdd->set_value2(0.75f);
                        graph->connect(dNoiseMul->output("Value"), dNoiseAdd->input("Value1"));

                        auto* dMod = graph->create_node<ccl::MathNode>();
                        dMod->set_math_type(ccl::NODE_MATH_MULTIPLY);
                        graph->connect(vinfo->output("Density"), dMod->input("Value1"));
                        graph->connect(dNoiseAdd->output("Value"), dMod->input("Value2"));

                        auto* dScaled = graph->create_node<ccl::MathNode>();
                        dScaled->set_math_type(ccl::NODE_MATH_MULTIPLY);
                        dScaled->set_value2(std::max(0.0f, vmr.densityScale));
                        graph->connect(dMod->output("Value"), dScaled->input("Value1"));
                        graph->connect(dScaled->output("Value"), pv->input("Density"));
                    } else {
                        pv->set_temperature(std::max(0.0f, vmr.temperatureScaleKelvin));
                        pv->set_temperature_attribute(ccl::ustring("temperature"));
                    }

                    if (vmr.mode != 1U && vmr.emissionStrength > 0.0f) {
                        auto* flamePow = graph->create_node<ccl::MathNode>();
                        flamePow->set_math_type(ccl::NODE_MATH_POWER);
                        flamePow->set_use_clamp(true);
                        flamePow->set_value2(2.2f);
                        graph->connect(vinfo->output("Flame"), flamePow->input("Value1"));

                        auto* flameMul = graph->create_node<ccl::MathNode>();
                        flameMul->set_math_type(ccl::NODE_MATH_MULTIPLY);
                        flameMul->set_value2(std::max(0.0f, vmr.emissionStrength));
                        graph->connect(flamePow->output("Value"), flameMul->input("Value1"));
                        graph->connect(flameMul->output("Value"), pv->input("Emission Strength"));
                    }
                    ccl::ShaderNode* out = graph->output();
                    graph->connect(pv->output("Volume"), out->input("Volume"));
                    vsh->set_graph(std::move(graph));
                    vsh->tag_update(scene);
                    volShaders.push_back(vsh);
                    transientVolumeShaders.insert(vsh);
                }

                for (std::uint32_t vi = 0; vi < hdr.volumeCount; ++vi) {
                    const VolumeRecord& vr = volRecs[vi];
                    const auto planeBytes = rgbaBytes(vr.width, vr.height, sizeof(float));
                    const auto badChannel = [&](std::uint64_t offset) {
                        return offset < fixedTableBytes || offset % alignof(float) != 0U ||
                            offset > hdr.sceneMemfdBytes || planeBytes > (hdr.sceneMemfdBytes - offset) / vr.depth;
                    };
                    bool validBounds = true;
                    for (int axis = 0; axis < 3; ++axis) {
                        validBounds &= std::isfinite(vr.boundsMin[axis]) && std::isfinite(vr.boundsMax[axis]) &&
                            vr.boundsMax[axis] > vr.boundsMin[axis];
                    }
                    if (planeBytes == 0U || vr.depth == 0U || vr.depth > INT32_MAX || !validBounds ||
                        vr.volumeMaterialIdx >= volShaders.size() || badChannel(vr.densityOffset) ||
                        (vr.hasTemperature && badChannel(vr.temperatureOffset)) ||
                        (vr.hasFlame && badChannel(vr.flameOffset))) {
                        reply.status = 1U;
                        std::snprintf(reply.diagnostic, sizeof(reply.diagnostic), "invalid Cycles volume bounds or voxel range");
                        break;
                    }
                    ccl::Volume* vol = scene->create_node<ccl::Volume>();
                    auto* vsh = volShaders[vr.volumeMaterialIdx];
                    const auto* material = &volMatRecs[vr.volumeMaterialIdx];
                    const bool native = material != nullptr && material->mode == 1U;
                    const float stepSizeMeters = native ? material->stepSizeMeters
                        : (material != nullptr ? std::max(0.005f, material->stepSize) : 0.05f);
                    vol->set_step_size(stepSizeMeters);
                    vol->set_object_space(!native || material->objectSpace != 0U);
                    ccl::array<ccl::Node*> usedShaders;
                    usedShaders.push_back_slow(vsh);
                    vol->set_used_shaders(usedShaders);

                    // Bounding box mesh in object space
                    const float x0 = vr.boundsMin[0], y0 = vr.boundsMin[1], z0 = vr.boundsMin[2];
                    const float x1 = vr.boundsMax[0], y1 = vr.boundsMax[1], z1 = vr.boundsMax[2];
                    vol->resize_mesh(8, 12);
                    ccl::packed_float3* verts = vol->get_position_for_write();
                    verts[0] = ccl::make_float3(x0, y0, z0);
                    verts[1] = ccl::make_float3(x1, y0, z0);
                    verts[2] = ccl::make_float3(x1, y1, z0);
                    verts[3] = ccl::make_float3(x0, y1, z0);
                    verts[4] = ccl::make_float3(x0, y0, z1);
                    verts[5] = ccl::make_float3(x1, y0, z1);
                    verts[6] = ccl::make_float3(x1, y1, z1);
                    verts[7] = ccl::make_float3(x0, y1, z1);
                    const int boxTris[12][3] = {
                        {0,2,1},{0,3,2}, {4,5,6},{4,6,7},
                        {0,1,5},{0,5,4}, {2,3,7},{2,7,6},
                        {0,4,7},{0,7,3}, {1,2,6},{1,6,5}
                    };
                    ccl::array<int> tris(12 * 3);
                    ccl::array<int> shaderIdx(12);
                    ccl::array<bool> smooth(12);
                    for (int t = 0; t < 12; ++t) {
                        tris[t * 3 + 0] = boxTris[t][0];
                        tris[t * 3 + 1] = boxTris[t][1];
                        tris[t * 3 + 2] = boxTris[t][2];
                        shaderIdx[t] = 0;
                        smooth[t] = false;
                    }
                    vol->set_triangles(tris);
                    vol->set_shader(shaderIdx);
                    vol->set_smooth(smooth);

                    const float extentX = std::max(1e-4f, x1 - x0);
                    const float extentY = std::max(1e-4f, y1 - y0);
                    const float extentZ = std::max(1e-4f, z1 - z0);
                    const auto gridOrigin = native ? ccl::make_float3(
                        x0 + 0.5f * extentX / static_cast<float>(vr.width),
                        y0 + 0.5f * extentY / static_cast<float>(vr.height),
                        z0 + 0.5f * extentZ / static_cast<float>(vr.depth)) : ccl::make_float3(x0, y0, z0);
                    const ccl::Transform voxTfm = ccl::transform_inverse(
                        ccl::transform_translate(gridOrigin) * ccl::transform_scale(extentX, extentY, extentZ));

                    // OpenVDB Dense<LayoutXYZ> uses offset = x + width * (y + height * z),
                    // which matches our native (z * height + y) * width + x buffer layout directly.
                    ccl::ImageParams voxParams;
                    voxParams.extension = ccl::EXTENSION_CLIP;
                    voxParams.interpolation = native && material->interpolation == 1U
                        ? ccl::INTERPOLATION_LINEAR : ccl::INTERPOLATION_CUBIC;
                    {
                        auto dLoader = std::make_unique<DenseVdbLoader>(
                            vr.width, vr.height, vr.depth,
                            reinterpret_cast<const float*>(basePtr + vr.densityOffset),
                            voxTfm, "density");
                        ccl::Attribute* attr = vol->attributes.add(ccl::ATTR_STD_VOLUME_DENSITY);
                        attr->data_voxel_for_write() = scene->image_manager->add_image(std::move(dLoader), voxParams);
                    }
                    if (vr.hasTemperature) {
                        auto tLoader = std::make_unique<DenseVdbLoader>(
                            vr.width, vr.height, vr.depth,
                            reinterpret_cast<const float*>(basePtr + vr.temperatureOffset),
                            voxTfm, "temperature");
                        ccl::Attribute* attr = vol->attributes.add(ccl::ATTR_STD_VOLUME_TEMPERATURE);
                        attr->data_voxel_for_write() = scene->image_manager->add_image(std::move(tLoader), voxParams);
                    }
                    if (vr.hasFlame) {
                        auto fLoader = std::make_unique<DenseVdbLoader>(
                            vr.width, vr.height, vr.depth,
                            reinterpret_cast<const float*>(basePtr + vr.flameOffset),
                            voxTfm, "flame");
                        ccl::Attribute* attr = vol->attributes.add(ccl::ATTR_STD_VOLUME_FLAME);
                        attr->data_voxel_for_write() = scene->image_manager->add_image(std::move(fLoader), voxParams);
                    }
                    vol->tag_update(scene, true);
                    transientVolumes.insert(vol);

                    ccl::Object* vObj = scene->create_node<ccl::Object>();
                    vObj->set_geometry(vol);
                    vObj->set_tfm(toCyclesMatrix(vr.modelMatrixCols));
                    vObj->tag_update(scene);
                    transientVolumeObjects.insert(vObj);
                }
                scene->geometry_manager->tag_update(scene, ccl::GeometryManager::UPDATE_ALL);
                scene->object_manager->tag_update(scene, ccl::ObjectManager::UPDATE_ALL);
            }

            // Lights (cached by lightRecs content hash)
            const std::uint64_t lightsHash = (hdr.lightCount > 0)
                ? fnv1a64Worker(lightRecs, hdr.lightCount * sizeof(LightRecord))
                : 0ULL;
            if (!hasCachedLights || lightsHash != cachedLightsHash) {
                if (!transientLightObjects.empty()) {
                    scene->delete_nodes(transientLightObjects);
                    transientLightObjects.clear();
                }
                if (!transientLights.empty()) {
                    scene->delete_nodes(transientLights);
                    transientLights.clear();
                }
                if (!transientLightShaders.empty()) {
                    scene->delete_nodes(transientLightShaders);
                    transientLightShaders.clear();
                }

                for (std::uint32_t li = 0; li < hdr.lightCount; ++li) {
                    const LightRecord& lr = lightRecs[li];
                    ccl::Light* l = nullptr;
                    if (lr.kind == 0) {
                        auto* sun = scene->create_node<ccl::SunLight>();
                        sun->set_angle(0.05f);
                        l = sun;
                    } else if (lr.kind == 2) {
                        auto* spot = scene->create_node<ccl::SpotLight>();
                        const float halfOuter = std::clamp(lr.spotOuterConeRad, 0.005f, 1.565f);
                        const float halfInner = std::clamp(lr.spotInnerConeRad, 0.0f, halfOuter);
                        spot->set_angle(2.0f * halfOuter);
                        const float cosOuter = std::cos(halfOuter);
                        const float cosInner = std::cos(halfInner);
                        const float denom = 1.0f - cosOuter;
                        spot->set_smooth(denom > 1e-6f ? std::clamp((cosInner - cosOuter) / denom, 0.0f, 1.0f) : 0.0f);
                        l = spot;
                    } else {
                        auto* pt = scene->create_node<ccl::PointLight>();
                        l = pt;
                    }
                    transientLights.insert(l);

                    ccl::Shader* lsh = scene->create_node<ccl::Shader>();
                    transientLightShaders.insert(lsh);
                    auto lg = std::make_unique<ccl::ShaderGraph>();
                    ccl::EmissionNode* em = lg->create_node<ccl::EmissionNode>();
                    em->set_color(ccl::make_float3(lr.color[0], lr.color[1], lr.color[2]));
                    em->set_strength(lr.intensity);
                    lg->connect(em->output("Emission"), lg->output()->input("Surface"));
                    lsh->set_graph(std::move(lg));
                    lsh->tag_update(scene);

                    ccl::array<ccl::Node*> lused;
                    lused.push_back_slow(lsh);
                    l->set_used_shaders(lused);

                    const ccl::float3 lp = ccl::make_float3(lr.position[0], lr.position[1], lr.position[2]);
                    const ccl::float3 ld = ccl::normalize(ccl::make_float3(lr.direction[0], lr.direction[1], lr.direction[2]));
                    const ccl::float3 lup = (std::fabs(ld.y) < 0.99f)
                        ? ccl::make_float3(0.0f, 1.0f, 0.0f)
                        : ccl::make_float3(1.0f, 0.0f, 0.0f);
                    const ccl::float3 lrgt = ccl::normalize(ccl::cross(ld, lup));
                    const ccl::float3 lcamUp = ccl::cross(lrgt, ld);
                    ccl::Transform ltfm;
                    ltfm.x = ccl::make_float4(lrgt.x, lcamUp.x, -ld.x, lp.x);
                    ltfm.y = ccl::make_float4(lrgt.y, lcamUp.y, -ld.y, lp.y);
                    ltfm.z = ccl::make_float4(lrgt.z, lcamUp.z, -ld.z, lp.z);

                    ccl::Object* lobj = scene->create_node<ccl::Object>();
                    transientLightObjects.insert(lobj);
                    lobj->set_geometry(l);
                    lobj->set_tfm(ltfm);
                    lobj->tag_update(scene);
                }
                cachedLightsHash = lightsHash;
                hasCachedLights = true;
            }
        }

        if (cacheMissDetected || reply.status != 0U) {
            if (sceneMap && sceneMap != MAP_FAILED) ::munmap(sceneMap, hdr.sceneMemfdBytes);
            if (outMap && outMap != MAP_FAILED) ::munmap(outMap, hdr.outputMemfdBytes);
            if (sceneFd >= 0) ::close(sceneFd);
            if (outFd >= 0) ::close(outFd);
            if (reply.status == 0U) {
                reply.status = 3U;
                reply.sessionReset = 1U;
            }
            sendExact(sockFd, &reply, sizeof(reply));
            continue;
        }

        ccl::BufferParams bufParams;
        bufParams.width = static_cast<int>(hdr.width);
        bufParams.height = static_cast<int>(hdr.height);
        bufParams.full_width = static_cast<int>(hdr.width);
        bufParams.full_height = static_cast<int>(hdr.height);

        g_svmCompileFailed.store(false, std::memory_order_release);
        session->reset(sessionParams, bufParams);
        session->start();
        session->wait();

        if (session->device->have_error()) {
            reportGpuFailure(session->device->error_message().c_str());
            return 1;
        }
        if (session->progress.get_error()) {
            reply.status = 1U;
            const auto error = session->progress.get_error_message();
            std::snprintf(reply.diagnostic, sizeof(reply.diagnostic), "%s", error.c_str());
        } else {
            if (g_svmCompileFailed.load(std::memory_order_acquire)) {
                std::lock_guard<std::mutex> lock(g_logErrorMutex);
                reply.status = 1U;
                std::snprintf(reply.diagnostic, sizeof(reply.diagnostic), "%s",
                              g_svmErrorMsg.empty()
                                  ? "Cycles shader compilation failed (SVM stack space exhausted)"
                                  : g_svmErrorMsg.c_str());
            }
            if (reply.status == 0U && !outputDriver->complete()) {
                reply.status = 1U;
                std::snprintf(reply.diagnostic, sizeof(reply.diagnostic), "Cycles did not write the complete requested pass");
            }
        }
        if (sceneMap && sceneMap != MAP_FAILED) ::munmap(sceneMap, hdr.sceneMemfdBytes);
        if (outMap && outMap != MAP_FAILED) ::munmap(outMap, hdr.outputMemfdBytes);
        if (sceneFd >= 0) ::close(sceneFd);
        if (outFd >= 0) ::close(outFd);

        reply.sessionReset = didSessionReset ? 1U : 0U;
        sendExact(sockFd, &reply, sizeof(reply));
    }

    return 0;
}
