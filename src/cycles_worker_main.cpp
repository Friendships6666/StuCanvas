/* Cross-process zero-copy Cycles render worker for StuCanvas-Reborn.
 * Communicates over a Unix domain socket (passing scene_memfd & out_memfd via SCM_RIGHTS)
 * and renders on OptiX -> CUDA -> CPU with zero symbol/ABI overlap with the host process. */

#include "cycles_ipc_protocol.h"

#include "device/device.h"
#include "scene/background.h"
#include "scene/camera.h"
#include "scene/image.h"
#include "scene/image_loader.h"
#include "scene/integrator.h"
#include "scene/light.h"
#include "scene/mesh.h"
#include "scene/object.h"
#include "scene/pass.h"
#include "scene/scene.h"
#include "scene/shader.h"
#include "scene/shader_graph.h"
#include "scene/shader_nodes.h"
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
        : w_(w), h_(h), fmt_(fmt), data_(data), bytes_(bytes) {}

    bool load_metadata(ccl::ImageMetaData& metadata,
                       const ccl::ImageLoaderParams& /*params*/,
                       ccl::Progress& /*progress*/) override {
        metadata.width = static_cast<int>(w_);
        metadata.height = static_cast<int>(h_);
        metadata.channels = 4;
        metadata.type = (fmt_ == 2) ? ccl::IMAGE_DATA_TYPE_FLOAT4 : ccl::IMAGE_DATA_TYPE_BYTE4;
        metadata.colorspace = (fmt_ == 0) ? ccl::u_colorspace_srgb : ccl::ustring("Raw");
        return true;
    }

    bool load_pixels(const ccl::ImageMetaData& /*metadata*/, void* pixels) override {
        if (pixels == nullptr || data_ == nullptr || bytes_ == 0) {
            return false;
        }
        std::memcpy(pixels, data_, bytes_);
        return true;
    }

    ccl::string name() const override {
        return "stucanvas_memfd_tex";
    }

    bool equals(const ImageLoader& other) const override {
        const auto* o = dynamic_cast<const MemfdImageLoader*>(&other);
        return o != nullptr && o->data_ == data_ && o->bytes_ == bytes_;
    }

private:
    std::uint32_t w_{0};
    std::uint32_t h_{0};
    std::uint8_t fmt_{0};
    const std::uint8_t* data_{nullptr};
    std::size_t bytes_{0};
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
    constexpr float kCreaseCos = 0.819152f; // cos(35 deg)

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
    std::unordered_map<std::uint64_t, ccl::ImageHandle> cachedImages;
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
                ccl::ImageHandle handle = scene->image_manager->add_image(std::move(loader), ccl::ImageParams());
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

                if (mr.normalTexIdx >= 0 && static_cast<std::uint32_t>(mr.normalTexIdx) < hdr.textureCount) {
                    ccl::ImageTextureNode* nTex = g->create_node<ccl::ImageTextureNode>();
                    nTex->handle = getCachedImage(mr.normalTexIdx);
                    nTex->set_projection(ccl::NODE_IMAGE_PROJ_BOX);
                    nTex->set_projection_blend(0.2f);
                    g->connect(ensureMapping()->output("Vector"), nTex->input("Vector"));
                    ccl::NormalMapNode* nm = g->create_node<ccl::NormalMapNode>();
                    nm->set_space(ccl::NODE_NORMAL_MAP_OBJECT);
                    nm->set_strength(std::clamp(mr.normalScale * 0.45f, 0.0f, 1.5f));
                    g->connect(nTex->output("Color"), nm->input("Color"));
                    g->connect(nm->output("Normal"), bsdf->input("Normal"));
                }

                g->connect(bsdf->output("BSDF"), g->output()->input("Surface"));
                sh->set_graph(std::move(g));
                sh->tag_update(scene);
                cachedShaders.emplace(shHash, sh);
                shaders.push_back(sh);
            }

            // Meshes (cached by contentHash across frames with 35-deg crease-angle split)
            std::vector<ccl::Mesh*> meshes;
            meshes.reserve(hdr.meshCount);
            ccl::Shader* fallbackShader = shaders.empty() ? scene->default_surface : shaders[0];
            for (std::uint32_t gi = 0; gi < hdr.meshCount; ++gi) {
                const MeshRecord& gr = meshRecs[gi];
                ccl::Mesh* m = nullptr;
                if (gr.contentHash != 0) {
                    if (auto it = cachedMeshes.find(gr.contentHash); it != cachedMeshes.end()) {
                        m = it->second;
                    }
                }
                if (m == nullptr && (gr.vertexCount > 0 || gr.triangleCount > 0)) {
                    m = scene->create_node<ccl::Mesh>();
                    const auto* pos = reinterpret_cast<const float*>(basePtr + gr.positionsOffset);
                    const auto* idx = reinterpret_cast<const std::uint32_t*>(basePtr + gr.indicesOffset);
                    buildCreaseSplitCyclesMesh(m, pos, gr.vertexCount, idx, gr.triangleCount, fallbackShader);
                    m->tag_update(scene, true);
                    if (gr.contentHash != 0) {
                        cachedMeshes.emplace(gr.contentHash, m);
                    }
                }
                meshes.push_back(m);
            }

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
                cachedInstanceObjects.push_back(obj);
            }
            for (std::uint32_t ii = 0; ii < hdr.instanceCount; ++ii) {
                const InstanceRecord& ir = instRecs[ii];
                ccl::Object* obj = cachedInstanceObjects[ii];
                if (ir.meshIdx >= meshes.size() || meshes[ir.meshIdx] == nullptr) continue;
                ccl::Mesh* m = meshes[ir.meshIdx];
                const ccl::Transform newTfm = toCyclesMatrix(ir.modelMatrixCols);
                bool objChanged = false;
                if (obj->get_geometry() != m) {
                    obj->set_geometry(m);
                    objChanged = true;
                }
                if (std::memcmp(&obj->get_tfm(), &newTfm, sizeof(ccl::Transform)) != 0) {
                    obj->set_tfm(newTfm);
                    objChanged = true;
                }
                if (ir.materialIdx < shaders.size()) {
                    ccl::Shader* targetSh = shaders[ir.materialIdx];
                    if (m->get_used_shaders().empty() || m->get_used_shaders()[0] != targetSh) {
                        ccl::array<ccl::Node*> used;
                        used.push_back_slow(targetSh);
                        m->set_used_shaders(used);
                        m->tag_update(scene, false);
                    }
                }
                if (objChanged) {
                    obj->tag_update(scene);
                }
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
