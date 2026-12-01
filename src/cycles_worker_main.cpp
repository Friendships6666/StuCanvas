/* Cross-process zero-copy Cycles render worker for StuCanvas-Reborn.
 * Communicates over a Unix domain socket (passing scene_memfd & out_memfd via SCM_RIGHTS)
 * and renders on OptiX -> CUDA -> CPU with zero symbol/ABI overlap with the host process. */

#include "cycles_ipc_protocol.h"

#include "device/device.h"
#include "scene/background.h"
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
#include "scene/volume.h"
#include "session/buffers.h"
#include "session/output_driver.h"
#include "session/session.h"
#include "util/log.h"
#include "util/path.h"
#include "util/transform.h"

#include <sys/mman.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <unordered_map>
#include <vector>

namespace {

using namespace stucanvas::cycles_ipc;

bool recvExact(int fd, void* dst, std::size_t bytes) {
    auto* p = static_cast<std::uint8_t*>(dst);
    std::size_t got = 0;
    while (got < bytes) {
        const ssize_t r = ::recv(fd, p + got, bytes - got, 0);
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
        const ssize_t w = ::send(fd, p + sent, bytes - sent, 0);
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
    iov.iov_base = &hdr;
    iov.iov_len = sizeof(hdr);

    union {
        char buf[CMSG_SPACE(sizeof(int) * 2)];
        struct cmsghdr align;
    } ctrl{};

    struct msghdr msg{};
    msg.msg_iov = &iov;
    msg.msg_iovlen = 1;
    msg.msg_control = ctrl.buf;
    msg.msg_controllen = sizeof(ctrl.buf);

    const ssize_t n = ::recvmsg(sockFd, &msg, MSG_WAITALL);
    if (n <= 0) {
        return false;
    }
    if (static_cast<std::size_t>(n) < sizeof(hdr)) {
        if (!recvExact(sockFd, reinterpret_cast<std::uint8_t*>(&hdr) + n, sizeof(hdr) - static_cast<std::size_t>(n))) {
            return false;
        }
    }

    for (struct cmsghdr* cmsg = CMSG_FIRSTHDR(&msg); cmsg != nullptr; cmsg = CMSG_NXTHDR(&msg, cmsg)) {
        if (cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SCM_RIGHTS) {
            const std::size_t fdCount = (cmsg->cmsg_len - CMSG_LEN(0)) / sizeof(int);
            const auto* fds = reinterpret_cast<const int*>(CMSG_DATA(cmsg));
            if (fdCount >= 1) sceneFd = fds[0];
            if (fdCount >= 2) outFd = fds[1];
        }
    }
    return true;
}

inline std::uint8_t linearToSrgb8(float v) {
    v = std::clamp(v, 0.0f, 1.0f);
    const float s = (v <= 0.0031308f) ? (v * 12.92f) : (1.055f * std::pow(v, 1.0f / 2.4f) - 0.055f);
    return static_cast<std::uint8_t>(std::clamp(std::lround(s * 255.0f), 0L, 255L));
}

class MemfdOutputDriver final : public ccl::OutputDriver {
public:
    MemfdOutputDriver() = default;

    void setTarget(std::uint8_t* dstRgba8, std::uint32_t width, std::uint32_t height) {
        dst_ = dstRgba8;
        width_ = width;
        height_ = height;
    }

    void write_render_tile(const Tile& tile) override {
        const int tw = tile.size.x;
        const int th = tile.size.y;
        if (tw <= 0 || th <= 0 || dst_ == nullptr) {
            return;
        }
        std::vector<float> buf(static_cast<std::size_t>(tw) * static_cast<std::size_t>(th) * 4U);
        if (!tile.get_pass_pixels("combined", 4, buf.data())) {
            return;
        }
        for (int y = 0; y < th; ++y) {
            const int globalY = tile.offset.y + y;
            if (globalY < 0 || globalY >= static_cast<int>(height_)) {
                continue;
            }
            // Cycles origin is bottom-left; flip Y to top-left for Vulkan/Skia
            const std::uint32_t dstY = (height_ - 1U) - static_cast<std::uint32_t>(globalY);
            for (int x = 0; x < tw; ++x) {
                const int globalX = tile.offset.x + x;
                if (globalX < 0 || globalX >= static_cast<int>(width_)) {
                    continue;
                }
                const std::size_t srcIdx = (static_cast<std::size_t>(y) * static_cast<std::size_t>(tw) + static_cast<std::size_t>(x)) * 4U;
                const std::size_t dstIdx = (static_cast<std::size_t>(dstY) * width_ + static_cast<std::size_t>(globalX)) * 4U;
                dst_[dstIdx + 0] = linearToSrgb8(buf[srcIdx + 0]);
                dst_[dstIdx + 1] = linearToSrgb8(buf[srcIdx + 1]);
                dst_[dstIdx + 2] = linearToSrgb8(buf[srcIdx + 2]);
                dst_[dstIdx + 3] = static_cast<std::uint8_t>(std::clamp(std::lround(buf[srcIdx + 3] * 255.0f), 0L, 255L));
            }
        }
    }

private:
    std::uint8_t* dst_{nullptr};
    std::uint32_t width_{0};
    std::uint32_t height_{0};
};

class MemfdImageLoader final : public ccl::ImageLoader {
public:
    MemfdImageLoader(std::uint32_t w, std::uint32_t h, std::uint8_t fmt, const std::uint8_t* data, std::size_t bytes)
        : w_(w), h_(h), fmt_(fmt) {
        if (data != nullptr && bytes > 0) {
            owned_.assign(data, data + bytes);
            std::uint64_t hval = 14695981039346656037ULL;
            for (std::size_t i = 0; i < bytes; i += std::max<std::size_t>(1U, bytes / 2048U)) {
                hval ^= owned_[i];
                hval *= 1099511628211ULL;
            }
            hash_ = hval ^ static_cast<std::uint64_t>(bytes);
        }
    }

    bool load_metadata(ccl::ImageMetaData& metadata,
                       const ccl::ImageLoaderParams& /*params*/,
                       ccl::Progress& /*progress*/) override {
        metadata.width = static_cast<int>(w_);
        metadata.height = static_cast<int>(h_);
        metadata.channels = 4;
        metadata.type = ccl::IMAGE_DATA_TYPE_FLOAT4;
        metadata.colorspace = ccl::ustring("Raw");
        return true;
    }

    bool load_pixels(const ccl::ImageMetaData& /*metadata*/, void* pixels) override {
        if (pixels == nullptr || owned_.empty()) {
            return false;
        }
        auto* dst = static_cast<float*>(pixels);
        const std::size_t pxCount = static_cast<std::size_t>(w_) * static_cast<std::size_t>(h_);
        if (fmt_ == 2) {
            std::memcpy(dst, owned_.data(), std::min(owned_.size(), pxCount * 4U * sizeof(float)));
            return true;
        }
        const auto srgbToLin = [](std::uint8_t u) -> float {
            const float c = static_cast<float>(u) / 255.0f;
            return (c <= 0.04045f) ? (c / 12.92f) : std::pow((c + 0.055f) / 1.055f, 2.4f);
        };
        for (std::size_t i = 0; i < pxCount; ++i) {
            const std::size_t s = i * 4U;
            if (fmt_ == 0) {
                dst[s + 0] = srgbToLin(owned_[s + 0]);
                dst[s + 1] = srgbToLin(owned_[s + 1]);
                dst[s + 2] = srgbToLin(owned_[s + 2]);
            } else {
                dst[s + 0] = static_cast<float>(owned_[s + 0]) / 255.0f;
                dst[s + 1] = static_cast<float>(owned_[s + 1]) / 255.0f;
                dst[s + 2] = static_cast<float>(owned_[s + 2]) / 255.0f;
            }
            dst[s + 3] = static_cast<float>(owned_[s + 3]) / 255.0f;
        }
        return true;
    }

    ccl::string name() const override {
        return "stucanvas_memfd_tex";
    }

    bool equals(const ImageLoader& other) const override {
        const auto* o = dynamic_cast<const MemfdImageLoader*>(&other);
        return o != nullptr && o->w_ == w_ && o->h_ == h_ && o->fmt_ == fmt_ && o->hash_ == hash_;
    }

private:
    std::uint32_t w_{0};
    std::uint32_t h_{0};
    std::uint8_t fmt_{0};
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

    ccl::DeviceInfo chosen{};
    if (reqKind == DeviceKind::OptiX || reqKind == DeviceKind::Auto) {
        if (tryType(ccl::DEVICE_OPTIX, 1U, chosen)) return chosen;
    }
    if (reqKind == DeviceKind::CUDA || reqKind == DeviceKind::Auto) {
        if (tryType(ccl::DEVICE_CUDA, 2U, chosen)) return chosen;
    }
    if (tryType(ccl::DEVICE_CPU, 3U, chosen)) return chosen;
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

std::uint64_t fnv1a64Worker(const void* data, std::size_t bytes, std::uint64_t seed = 14695981039346656037ULL) noexcept {
    const auto* p = static_cast<const std::uint8_t*>(data);
    std::uint64_t h = seed;
    for (std::size_t i = 0; i < bytes; ++i) {
        h ^= static_cast<std::uint64_t>(p[i]);
        h *= 1099511628211ULL;
    }
    return h;
}

// Build a Cycles Mesh with 35-degree crease-angle vertex splitting so CAD flat faces
// stay razor-sharp while cylindrical/curved walls remain smoothly shaded.
void buildCreaseSplitCyclesMesh(
    ccl::Mesh* m,
    const float* pos,
    std::uint32_t vertexCount,
    const std::uint32_t* idx,
    std::uint32_t triangleCount,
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
    outPositions.reserve(vertexCount);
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
    std::fill_n(m->get_smooth().data(), triangleCount, true);
    std::fill_n(m->get_shader().data(), triangleCount, 0);
    ccl::array<ccl::Node*> used;
    used.push_back_slow(defaultShader);
    m->set_used_shaders(used);
}

} // namespace

int main(int argc, char** argv) {
    int sockFd = 3;
    if (argc >= 2) {
        sockFd = std::atoi(argv[1]);
    }

    ccl::log_init(nullptr);
    ccl::path_init();

    // Persistent Cycles Session & scene-level caches across frames (eliminates per-frame OptiX/BVH/texture rebuilds)
    std::unique_ptr<ccl::Session> session;
    MemfdOutputDriver* outputDriver = nullptr;
    std::uint8_t cachedDeviceKind = 255U;
    std::uint32_t cachedActiveKind = 3U;
    struct RawMeshData {
        std::vector<float> pos;
        std::vector<std::uint32_t> idx;
    };
    std::unordered_map<std::uint64_t, ccl::ImageHandle> cachedImages;
    std::unordered_map<std::uint64_t, RawMeshData> cachedRawMeshes;
    std::unordered_map<std::uint64_t, ccl::Mesh*> cachedMeshes;
    std::unordered_map<std::uint64_t, ccl::Shader*> cachedShaders;
    std::vector<ccl::Object*> cachedInstanceObjects;
    ccl::set<ccl::Object*> transientLightObjects;
    ccl::set<ccl::Geometry*> transientLights;
    ccl::set<ccl::Shader*> transientLightShaders;
    std::uint64_t cachedBgHash = 0;
    bool hasCachedBg = false;
    std::uint64_t cachedLightsHash = 0;
    bool hasCachedLights = false;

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

        void* sceneMap = nullptr;
        void* outMap = nullptr;
        if (sceneFd >= 0 && hdr.sceneMemfdBytes > 0) {
            sceneMap = ::mmap(nullptr, hdr.sceneMemfdBytes, PROT_READ, MAP_SHARED, sceneFd, 0);
        }
        if (outFd >= 0 && hdr.outputMemfdBytes > 0) {
            outMap = ::mmap(nullptr, hdr.outputMemfdBytes, PROT_READ | PROT_WRITE, MAP_SHARED, outFd, 0);
        }

        RenderReply reply{};
        reply.width = hdr.width;
        reply.height = hdr.height;

        if (outMap == nullptr || outMap == MAP_FAILED) {
            reply.status = 1;
            sendExact(sockFd, &reply, sizeof(reply));
            if (sceneMap && sceneMap != MAP_FAILED) ::munmap(sceneMap, hdr.sceneMemfdBytes);
            if (sceneFd >= 0) ::close(sceneFd);
            if (outFd >= 0) ::close(outFd);
            continue;
        }

        ccl::SessionParams sessionParams;
        sessionParams.background = true;
        sessionParams.samples = static_cast<int>(std::max(1U, hdr.samples));
        sessionParams.device = pickCyclesDevice(static_cast<DeviceKind>(hdr.deviceKind), cachedActiveKind);
        sessionParams.denoise_device = sessionParams.device;
        reply.activeDeviceKind = cachedActiveKind;

        if (session == nullptr || hdr.deviceKind != cachedDeviceKind) {
            cachedImages.clear();
            cachedRawMeshes.clear();
            cachedMeshes.clear();
            cachedShaders.clear();
            cachedInstanceObjects.clear();
            transientLightObjects.clear();
            transientLights.clear();
            transientLightShaders.clear();
            hasCachedBg = false;
            hasCachedLights = false;
            session.reset();

            ccl::SceneParams sceneParams;
            sceneParams.shadingsystem = ccl::SHADINGSYSTEM_SVM;
            sceneParams.bvh_type = ccl::BVH_TYPE_DYNAMIC;

            session = std::make_unique<ccl::Session>(sessionParams, sceneParams);
            auto drv = std::make_unique<MemfdOutputDriver>();
            outputDriver = drv.get();
            session->set_output_driver(std::move(drv));
            cachedDeviceKind = hdr.deviceKind;

            ccl::Pass* pass = session->scene->create_node<ccl::Pass>();
            pass->set_name(ccl::ustring("combined"));
            pass->set_type(ccl::PASS_COMBINED);
        }

        outputDriver->setTarget(static_cast<std::uint8_t*>(outMap), hdr.width, hdr.height);
        ccl::Scene* scene = session->scene.get();

        // Integrator settings
        scene->integrator->set_max_bounce(static_cast<int>(hdr.maxBounces));
        scene->integrator->set_max_diffuse_bounce(static_cast<int>(std::min(4U, hdr.maxBounces)));
        scene->integrator->set_max_glossy_bounce(static_cast<int>(std::min(4U, hdr.maxBounces)));
        scene->integrator->set_use_adaptive_sampling(true);
        scene->integrator->set_adaptive_threshold(0.02f);
        scene->integrator->set_use_denoise(hdr.useDenoise != 0);
        if ((sessionParams.device.denoisers & ccl::DENOISER_OPTIX) != 0) {
            scene->integrator->set_denoiser_type(ccl::DENOISER_OPTIX);
        } else {
            scene->integrator->set_denoiser_type(ccl::DENOISER_OPENIMAGEDENOISE);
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
        cam->compute_auto_viewplane();
        cam->need_flags_update = true;
        cam->need_device_update = true;

        // World Background Shader (cached by env + clearColor hash):
        // Camera rays see hdr.clearColor (matching Filament viewport background);
        // Reflection/Lighting rays see a studio hemisphere gradient (ground -> horizon -> sky).
        {
            std::uint64_t bgHash = fnv1a64Worker(hdr.envSkyColor, sizeof(hdr.envSkyColor));
            bgHash = fnv1a64Worker(hdr.envHorizonColor, sizeof(hdr.envHorizonColor), bgHash);
            bgHash = fnv1a64Worker(hdr.envGroundColor, sizeof(hdr.envGroundColor), bgHash);
            bgHash = fnv1a64Worker(&hdr.envIblIntensity, sizeof(hdr.envIblIntensity), bgHash);
            bgHash = fnv1a64Worker(hdr.clearColor, sizeof(hdr.clearColor), bgHash);

            if (!hasCachedBg || bgHash != cachedBgHash) {
                ccl::Shader* bgShader = scene->default_background;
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
        }

        const auto* basePtr = static_cast<const std::uint8_t*>(sceneMap);
        if (basePtr != nullptr && sceneMap != MAP_FAILED) {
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

            auto getCachedImage = [&](std::int32_t texIdx) -> ccl::ImageHandle {
                if (texIdx < 0 || static_cast<std::uint32_t>(texIdx) >= hdr.textureCount) {
                    return ccl::ImageHandle{};
                }
                const TextureRecord& tr = texRecs[texIdx];
                if (tr.contentHash != 0) {
                    if (auto it = cachedImages.find(tr.contentHash); it != cachedImages.end()) {
                        return it->second;
                    }
                }
                auto loader = std::make_unique<MemfdImageLoader>(
                    tr.width, tr.height, tr.format, basePtr + tr.dataOffset, tr.dataBytes);
                ccl::ImageParams imgParams;
                imgParams.extension = ccl::EXTENSION_REPEAT;
                imgParams.colorspace = ccl::u_colorspace_scene_linear;
                ccl::ImageHandle handle = scene->image_manager->add_image(std::move(loader), imgParams);
                if (tr.contentHash != 0) {
                    cachedImages.emplace(tr.contentHash, handle);
                }
                return handle;
            };

            // Materials (cached by material params + texture contentHashes; avoids SVM recompile)
            std::vector<ccl::Shader*> shaders;
            shaders.reserve(hdr.materialCount + 1U);
            for (std::uint32_t mi = 0; mi < hdr.materialCount; ++mi) {
                const MaterialRecord& mr = matRecs[mi];
                const std::uint64_t bcHash = (mr.baseColorTexIdx >= 0 && static_cast<std::uint32_t>(mr.baseColorTexIdx) < hdr.textureCount)
                    ? texRecs[mr.baseColorTexIdx].contentHash : 0ULL;
                const std::uint64_t nmHash = (mr.normalTexIdx >= 0 && static_cast<std::uint32_t>(mr.normalTexIdx) < hdr.textureCount)
                    ? texRecs[mr.normalTexIdx].contentHash : 0ULL;
                const std::uint64_t mrHash = (mr.mrTexIdx >= 0 && static_cast<std::uint32_t>(mr.mrTexIdx) < hdr.textureCount)
                    ? texRecs[mr.mrTexIdx].contentHash : 0ULL;
                std::uint64_t shHash = fnv1a64Worker(&mr, offsetof(MaterialRecord, baseColorTexIdx));
                shHash = fnv1a64Worker(&bcHash, sizeof(bcHash), shHash);
                shHash = fnv1a64Worker(&nmHash, sizeof(nmHash), shHash);
                shHash = fnv1a64Worker(&mrHash, sizeof(mrHash), shHash);

                if (auto it = cachedShaders.find(shHash); it != cachedShaders.end()) {
                    shaders.push_back(it->second);
                    continue;
                }

                ccl::Shader* sh = scene->create_node<ccl::Shader>();
                auto g = std::make_unique<ccl::ShaderGraph>();
                ccl::PrincipledBsdfNode* bsdf = g->create_node<ccl::PrincipledBsdfNode>();
                bsdf->set_base_color(ccl::make_float3(mr.baseColor[0], mr.baseColor[1], mr.baseColor[2]));
                bsdf->set_metallic(mr.metallic);
                bsdf->set_roughness(mr.roughness);
                bsdf->set_ior(mr.ior);
                bsdf->set_coat_weight(mr.clearCoat);
                bsdf->set_coat_roughness(mr.clearCoatRoughness);
                bsdf->set_anisotropic(mr.anisotropy);
                bsdf->set_emission_color(ccl::make_float3(mr.emissive[0], mr.emissive[1], mr.emissive[2]));
                bsdf->set_emission_strength(mr.emissiveIntensity);

                ccl::MappingNode* sharedMap = nullptr;
                auto ensureMapping = [&]() -> ccl::MappingNode* {
                    if (sharedMap == nullptr) {
                        ccl::TextureCoordinateNode* tc = g->create_node<ccl::TextureCoordinateNode>();
                        sharedMap = g->create_node<ccl::MappingNode>();
                        sharedMap->set_scale(ccl::make_float3(mr.uvScale[0], mr.uvScale[1], mr.uvScale[0]));
                        g->connect(tc->output("Object"), sharedMap->input("Vector"));
                    }
                    return sharedMap;
                };

                if (mr.baseColorTexIdx >= 0 && static_cast<std::uint32_t>(mr.baseColorTexIdx) < hdr.textureCount) {
                    ccl::ImageTextureNode* texNode = g->create_node<ccl::ImageTextureNode>();
                    texNode->handle = getCachedImage(mr.baseColorTexIdx);
                    texNode->set_projection(ccl::NODE_IMAGE_PROJ_BOX);
                    texNode->set_projection_blend(0.2f);
                    texNode->set_extension(ccl::EXTENSION_REPEAT);
                    texNode->set_colorspace(ccl::ustring("Raw"));
                    g->connect(ensureMapping()->output("Vector"), texNode->input("Vector"));
                    g->connect(texNode->output("Color"), bsdf->input("Base Color"));
                }

                if (mr.mrTexIdx >= 0 && static_cast<std::uint32_t>(mr.mrTexIdx) < hdr.textureCount) {
                    ccl::ImageTextureNode* mrTex = g->create_node<ccl::ImageTextureNode>();
                    mrTex->handle = getCachedImage(mr.mrTexIdx);
                    mrTex->set_projection(ccl::NODE_IMAGE_PROJ_BOX);
                    mrTex->set_projection_blend(0.2f);
                    g->connect(ensureMapping()->output("Vector"), mrTex->input("Vector"));
                    ccl::SeparateColorNode* sepMr = g->create_node<ccl::SeparateColorNode>();
                    g->connect(mrTex->output("Color"), sepMr->input("Color"));
                    g->connect(sepMr->output("Green"), bsdf->input("Roughness"));
                }

                // Note: tangent-space normal maps require UV tangent frames; with triplanar box projection
                // (Object space), NODE_NORMAL_MAP_OBJECT would rotate +Y top faces toward +Z, so we skip it here.

                g->connect(bsdf->output("BSDF"), g->output()->input("Surface"));
                sh->set_graph(std::move(g));
                sh->tag_update(scene);
                cachedShaders.emplace(shHash, sh);
                shaders.push_back(sh);
            }

            // Track per-shader hashes alongside shaders so instanced meshes with different
            // overrideMaterialId values each get their own ccl::Mesh* (avoiding shared used_shaders overwrite).
            std::vector<std::uint64_t> shaderHashes;
            shaderHashes.reserve(shaders.size());
            for (const auto* sPtr : shaders) {
                shaderHashes.push_back(static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(sPtr)));
            }

            ccl::Shader* fallbackShader = shaders.empty() ? scene->default_surface : shaders[0];
            for (std::uint32_t gi = 0; gi < hdr.meshCount; ++gi) {
                const MeshRecord& gr = meshRecs[gi];
                if (gr.contentHash != 0 && gr.vertexCount > 0 && gr.triangleCount > 0) {
                    if (cachedRawMeshes.find(gr.contentHash) == cachedRawMeshes.end()) {
                        const auto* pos = reinterpret_cast<const float*>(basePtr + gr.positionsOffset);
                        const auto* idx = reinterpret_cast<const std::uint32_t*>(basePtr + gr.indicesOffset);
                        RawMeshData raw;
                        raw.pos.assign(pos, pos + static_cast<std::size_t>(gr.vertexCount) * 3U);
                        raw.idx.assign(idx, idx + static_cast<std::size_t>(gr.triangleCount) * 3U);
                        cachedRawMeshes.emplace(gr.contentHash, std::move(raw));
                    }
                }
            }
            auto getOrCreateMeshForShader = [&](std::uint32_t meshIdx, ccl::Shader* targetSh, std::uint64_t shPtrHash) -> ccl::Mesh* {
                if (meshIdx >= hdr.meshCount) return nullptr;
                const MeshRecord& gr = meshRecs[meshIdx];
                const std::uint64_t comboHash = (gr.contentHash != 0)
                    ? fnv1a64Worker(&shPtrHash, sizeof(shPtrHash), gr.contentHash)
                    : 0ULL;
                if (comboHash != 0) {
                    if (auto it = cachedMeshes.find(comboHash); it != cachedMeshes.end()) {
                        return it->second;
                    }
                }
                const float* pos = nullptr;
                const std::uint32_t* idx = nullptr;
                std::uint32_t vCount = gr.vertexCount;
                std::uint32_t tCount = gr.triangleCount;
                if (vCount > 0 && tCount > 0) {
                    pos = reinterpret_cast<const float*>(basePtr + gr.positionsOffset);
                    idx = reinterpret_cast<const std::uint32_t*>(basePtr + gr.indicesOffset);
                } else if (gr.contentHash != 0) {
                    if (auto it = cachedRawMeshes.find(gr.contentHash); it != cachedRawMeshes.end()) {
                        pos = it->second.pos.data();
                        idx = it->second.idx.data();
                        vCount = static_cast<std::uint32_t>(it->second.pos.size() / 3U);
                        tCount = static_cast<std::uint32_t>(it->second.idx.size() / 3U);
                    }
                }
                if (pos == nullptr || idx == nullptr || vCount == 0 || tCount == 0) {
                    return nullptr;
                }
                ccl::Mesh* m = scene->create_node<ccl::Mesh>();
                buildCreaseSplitCyclesMesh(m, pos, vCount, idx, tCount, targetSh ? targetSh : fallbackShader);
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
                if (objChanged) {
                    obj->tag_update(scene);
                }
            }
            if (anyGeometrySwapped) {
                scene->geometry_manager->tag_update(scene, ccl::GeometryManager::UPDATE_ALL);
                scene->object_manager->tag_update(scene, ccl::ObjectManager::UPDATE_ALL);
            }

            // Volumes (OpenVDB / NVIDIA Flow 3D grids rendered with PrincipledVolumeNode)
            static ccl::set<ccl::Geometry*> transientVolumes;
            static ccl::set<ccl::Object*> transientVolumeObjects;
            static ccl::set<ccl::Shader*> transientVolumeShaders;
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
                    auto graph = std::make_unique<ccl::ShaderGraph>();
                    auto* pv = graph->create_node<ccl::PrincipledVolumeNode>();
                    pv->set_color(ccl::make_float3(vmr.scatteringColor[0], vmr.scatteringColor[1], vmr.scatteringColor[2]));
                    pv->set_density(std::max(0.0f, vmr.densityScale));
                    pv->set_anisotropy(std::clamp(vmr.anisotropy, -0.95f, 0.95f));
                    pv->set_emission_strength(std::max(0.0f, vmr.emissionStrength));
                    pv->set_emission_color(ccl::make_float3(vmr.emissionColor[0], vmr.emissionColor[1], vmr.emissionColor[2]));
                    pv->set_blackbody_intensity(std::max(0.0f, vmr.blackbodyIntensity));
                    pv->set_blackbody_tint(ccl::make_float3(vmr.blackbodyTint[0], vmr.blackbodyTint[1], vmr.blackbodyTint[2]));
                    pv->set_temperature(std::max(0.0f, vmr.temperatureScale));
                    pv->set_density_attribute(ccl::ustring("density"));
                    pv->set_temperature_attribute(ccl::ustring("temperature"));
                    ccl::ShaderNode* out = graph->output();
                    graph->connect(pv->output("Volume"), out->input("Volume"));
                    vsh->set_graph(std::move(graph));
                    vsh->tag_update(scene);
                    volShaders.push_back(vsh);
                    transientVolumeShaders.insert(vsh);
                }

                for (std::uint32_t vi = 0; vi < hdr.volumeCount; ++vi) {
                    const VolumeRecord& vr = volRecs[vi];
                    if (vr.width == 0 || vr.height == 0 || vr.depth == 0) continue;
                    ccl::Volume* vol = scene->create_node<ccl::Volume>();
                    const ccl::Shader* vsh = (vr.volumeMaterialIdx < volShaders.size())
                        ? volShaders[vr.volumeMaterialIdx]
                        : fallbackShader;
                    const float stepSz = (vr.volumeMaterialIdx < hdr.volumeMaterialCount)
                        ? std::max(0.005f, volMatRecs[vr.volumeMaterialIdx].stepSize)
                        : 0.05f;
                    vol->set_step_size(stepSz);
                    vol->set_object_space(true);
                    ccl::array<ccl::Node*> usedShaders;
                    usedShaders.push_back_slow(const_cast<ccl::Shader*>(vsh));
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

                    const ccl::Transform voxTfm = ccl::transform_inverse(
                        ccl::transform_translate(ccl::make_float3(x0, y0, z0)) *
                        ccl::transform_scale(std::max(1e-4f, x1 - x0), std::max(1e-4f, y1 - y0), std::max(1e-4f, z1 - z0)));
                    auto transposeZyxToXyz = [&](const float* srcZyx) {
                        const std::size_t n = static_cast<std::size_t>(vr.width) * vr.height * vr.depth;
                        std::vector<float> xyz(n);
                        for (std::uint32_t x = 0; x < vr.width; ++x) {
                            for (std::uint32_t y = 0; y < vr.height; ++y) {
                                for (std::uint32_t z = 0; z < vr.depth; ++z) {
                                    const std::size_t srcIdx = (static_cast<std::size_t>(z) * vr.height + y) * vr.width + x;
                                    const std::size_t dstIdx = (static_cast<std::size_t>(x) * vr.height + y) * vr.depth + z;
                                    xyz[dstIdx] = srcZyx[srcIdx];
                                }
                            }
                        }
                        return xyz;
                    };

                    ccl::ImageParams voxParams;
                    voxParams.extension = ccl::EXTENSION_CLIP;
                    {
                        auto dXyz = transposeZyxToXyz(reinterpret_cast<const float*>(basePtr + vr.densityOffset));
                        auto dLoader = std::make_unique<DenseVdbLoader>(
                            vr.width, vr.height, vr.depth,
                            dXyz.data(),
                            voxTfm, "density");
                        ccl::Attribute* attr = vol->attributes.add(ccl::ATTR_STD_VOLUME_DENSITY);
                        attr->data_voxel_for_write() = scene->image_manager->add_image(std::move(dLoader), voxParams);
                    }
                    if (vr.hasTemperature) {
                        auto tXyz = transposeZyxToXyz(reinterpret_cast<const float*>(basePtr + vr.temperatureOffset));
                        auto tLoader = std::make_unique<DenseVdbLoader>(
                            vr.width, vr.height, vr.depth,
                            tXyz.data(),
                            voxTfm, "temperature");
                        ccl::Attribute* attr = vol->attributes.add(ccl::ATTR_STD_VOLUME_TEMPERATURE);
                        attr->data_voxel_for_write() = scene->image_manager->add_image(std::move(tLoader), voxParams);
                    }
                    if (vr.hasFlame) {
                        auto fXyz = transposeZyxToXyz(reinterpret_cast<const float*>(basePtr + vr.flameOffset));
                        auto fLoader = std::make_unique<DenseVdbLoader>(
                            vr.width, vr.height, vr.depth,
                            fXyz.data(),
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
                        spot->set_angle(lr.spotOuterConeRad);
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

        ccl::BufferParams bufParams;
        bufParams.width = static_cast<int>(hdr.width);
        bufParams.height = static_cast<int>(hdr.height);
        bufParams.full_width = static_cast<int>(hdr.width);
        bufParams.full_height = static_cast<int>(hdr.height);

        session->reset(sessionParams, bufParams);
        session->start();
        session->wait();

        if (sceneMap && sceneMap != MAP_FAILED) ::munmap(sceneMap, hdr.sceneMemfdBytes);
        if (outMap && outMap != MAP_FAILED) ::munmap(outMap, hdr.outputMemfdBytes);
        if (sceneFd >= 0) ::close(sceneFd);
        if (outFd >= 0) ::close(outFd);

        sendExact(sockFd, &reply, sizeof(reply));
    }

    return 0;
}
