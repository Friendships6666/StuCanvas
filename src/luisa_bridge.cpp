#include "luisa_bridge.h"

#include <luisa-compute.h>
#include <sdl/scene_desc.h>
#include <sdl/scene_node_desc.h>
#include <base/scene.h>
#include <base/pipeline.h>
#include <base/camera.h>
#include <base/film.h>
#include <util/imageio.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <dlfcn.h>
#include <filesystem>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace {

using namespace luisa;
using namespace luisa::compute;
using namespace luisa::render;

struct OidnApi {
    using Device = void*;
    using Filter = void*;
    static constexpr int kDeviceDefault = 0;
    static constexpr int kDeviceCuda = 3;
    static constexpr int kFormatFloat3 = 3;

    void* lib{nullptr};
    Device (*newDevice)(int type){nullptr};
    void (*commitDevice)(Device){nullptr};
    void (*releaseDevice)(Device){nullptr};
    Filter (*newFilter)(Device, const char* type){nullptr};
    void (*setSharedFilterImage)(Filter, const char* name, void* ptr, int format,
                                 std::size_t width, std::size_t height,
                                 std::size_t byteOffset, std::size_t bytePixelStride, std::size_t byteRowStride){nullptr};
    void (*setFilterBool)(Filter, const char* name, bool value){nullptr};
    void (*commitFilter)(Filter){nullptr};
    void (*executeFilter)(Filter){nullptr};
    void (*releaseFilter)(Filter){nullptr};

    Device device{nullptr};
    Filter filter{nullptr};
    bool isCudaGpu{false};

    bool init() noexcept {
        lib = ::dlopen("libOpenImageDenoise.so.2", RTLD_NOW | RTLD_LOCAL);
        if (lib == nullptr) {
            lib = ::dlopen("/usr/lib/libOpenImageDenoise.so.2", RTLD_NOW | RTLD_LOCAL);
        }
        if (lib == nullptr) {
            return false;
        }
        newDevice = reinterpret_cast<decltype(newDevice)>(::dlsym(lib, "oidnNewDevice"));
        commitDevice = reinterpret_cast<decltype(commitDevice)>(::dlsym(lib, "oidnCommitDevice"));
        releaseDevice = reinterpret_cast<decltype(releaseDevice)>(::dlsym(lib, "oidnReleaseDevice"));
        newFilter = reinterpret_cast<decltype(newFilter)>(::dlsym(lib, "oidnNewFilter"));
        setSharedFilterImage = reinterpret_cast<decltype(setSharedFilterImage)>(::dlsym(lib, "oidnSetSharedFilterImage"));
        setFilterBool = reinterpret_cast<decltype(setFilterBool)>(::dlsym(lib, "oidnSetFilterBool"));
        commitFilter = reinterpret_cast<decltype(commitFilter)>(::dlsym(lib, "oidnCommitFilter"));
        executeFilter = reinterpret_cast<decltype(executeFilter)>(::dlsym(lib, "oidnExecuteFilter"));
        releaseFilter = reinterpret_cast<decltype(releaseFilter)>(::dlsym(lib, "oidnReleaseFilter"));
        if (!newDevice || !commitDevice || !releaseDevice || !newFilter ||
            !setSharedFilterImage || !setFilterBool || !commitFilter || !executeFilter || !releaseFilter) {
            return false;
        }
        device = newDevice(kDeviceCuda);
        if (device != nullptr) {
            isCudaGpu = true;
        } else {
            device = newDevice(kDeviceDefault);
        }
        if (device == nullptr) {
            return false;
        }
        commitDevice(device);
        filter = newFilter(device, "RT");
        return filter != nullptr;
    }

    void denoiseHdrRgba32f(float* rgba, std::uint32_t width, std::uint32_t height,
                           std::vector<float>& scratch) noexcept {
        if (filter == nullptr || rgba == nullptr || width == 0 || height == 0) {
            return;
        }
        const std::size_t count = static_cast<std::size_t>(width) * height * 4U;
        scratch.resize(count);
        const std::size_t pixelStride = sizeof(float) * 4U;
        const std::size_t rowStride = static_cast<std::size_t>(width) * pixelStride;
        setSharedFilterImage(filter, "color", rgba, kFormatFloat3, width, height, 0, pixelStride, rowStride);
        setSharedFilterImage(filter, "output", scratch.data(), kFormatFloat3, width, height, 0, pixelStride, rowStride);
        setFilterBool(filter, "hdr", true);
        commitFilter(filter);
        executeFilter(filter);
        for (std::size_t i = 0; i < static_cast<std::size_t>(width) * height; ++i) {
            rgba[i * 4U + 0U] = scratch[i * 4U + 0U];
            rgba[i * 4U + 1U] = scratch[i * 4U + 1U];
            rgba[i * 4U + 2U] = scratch[i * 4U + 2U];
        }
    }

    void shutdown() noexcept {
        if (filter != nullptr && releaseFilter != nullptr) {
            releaseFilter(filter);
            filter = nullptr;
        }
        if (device != nullptr && releaseDevice != nullptr) {
            releaseDevice(device);
            device = nullptr;
        }
    }
};

struct LuisaBridgeContext {
    Context context;
    Device device;
    Stream stream;
    OidnApi oidn;
    std::vector<float> oidnScratch;
    std::mutex mutex;

    explicit LuisaBridgeContext(const char* runtimeDir)
        : context{(std::filesystem::path(runtimeDir) / "libstucanvas_luisa_bridge.so").string().c_str()},
          device{[&] {
              DeviceConfig cfg{};
              cfg.device_index = 0;
              cfg.inqueue_buffer_limit = false;
              return context.create_device("vk", &cfg);
          }()},
          stream{device.create_stream(StreamTag::GRAPHICS)} {
        if (!oidn.init()) {
            throw std::runtime_error("stucanvas_luisa_create: failed to initialize Intel OpenImageDenoise");
        }
    }

    ~LuisaBridgeContext() {
        oidn.shutdown();
    }
};

inline std::uint8_t linearToSrgb8(float v) noexcept {
    if (!std::isfinite(v)) return 0;
    v = std::clamp(v, 0.0f, 1.0f);
    const float s = (v <= 0.0031308f)
        ? (v * 12.92f)
        : (1.055f * std::pow(v, 1.0f / 2.4f) - 0.055f);
    return static_cast<std::uint8_t>(std::clamp(std::lround(s * 255.0f), 0L, 255L));
}

SceneNodeDesc* makeConstantTex(SceneNodeDesc* parent, float r, float g, float b) {
    auto* tex = parent->define_internal("Constant");
    tex->add_property("v", SceneNodeDesc::number_list{r, g, b});
    return tex;
}

SceneNodeDesc* makeConstantScalarTex(SceneNodeDesc* parent, float v) {
    auto* tex = parent->define_internal("Constant");
    tex->add_property("v", SceneNodeDesc::number_list{v});
    return tex;
}

luisa::string makeTextureKey(std::uint64_t contentHash, std::uint32_t texIdx) {
    return luisa::format("mem://{}_{}", contentHash, texIdx);
}

SceneNodeDesc* makeImageTex(
    SceneNodeDesc* parent,
    const StucanvasLuisaTextureDesc& td,
    std::uint32_t texIdx,
    const char* encodingOverride = nullptr) {
    auto* tex = parent->define_internal("Image");
    tex->add_property("file", makeTextureKey(td.contentHash, texIdx));
    const char* enc = encodingOverride ? encodingOverride : (td.srgb ? "sRGB" : "linear");
    tex->add_property("encoding", luisa::string{enc});
    const char* addr = (td.wrapU == 1) ? "edge" : ((td.wrapU == 2) ? "mirror" : "repeat");
    tex->add_property("address", luisa::string{addr});
    const char* flt = (td.filter == 0) ? "point" : "bilinear";
    tex->add_property("filter", luisa::string{flt});
    return tex;
}

SceneNodeDesc* makeSwizzleTex(
    SceneNodeDesc* parent,
    const StucanvasLuisaTextureDesc& td,
    std::uint32_t texIdx,
    const char* channel) {
    auto* swz = parent->define_internal("Swizzle");
    swz->add_property("base", makeImageTex(swz, td, texIdx, "linear"));
    swz->add_property("swizzle", luisa::string{channel});
    return swz;
}

SceneNodeDesc* makeSurfaceNode(
    SceneDesc& sceneDesc,
    std::uint32_t matIdx,
    const StucanvasLuisaMaterialDesc& m,
    const StucanvasLuisaTextureDesc* textures,
    std::uint32_t textureCount) {
    const luisa::string name = luisa::format("mat_{}", matIdx);
    const char* surfType = "Disney";
    switch (m.surfaceModel) {
        case 1: surfType = "Matte"; break;
        case 2: surfType = "Metal"; break;
        case 3: surfType = "Glass"; break;
        case 4: surfType = "Plastic"; break;
        case 5: surfType = "Mirror"; break;
        default: surfType = "Disney"; break;
    }

    auto validTex = [&](std::int32_t idx) -> const StucanvasLuisaTextureDesc* {
        if (textures != nullptr && idx >= 0 && static_cast<std::uint32_t>(idx) < textureCount) {
            return &textures[idx];
        }
        return nullptr;
    };

    auto makeColorOrTex = [&](SceneNodeDesc* surf, const float* rgb, std::int32_t texIdx) -> SceneNodeDesc* {
        if (const auto* td = validTex(texIdx); td != nullptr) {
            auto* img = makeImageTex(surf, *td, static_cast<std::uint32_t>(texIdx));
            if (std::abs(rgb[0] - 1.0f) > 1e-3f || std::abs(rgb[1] - 1.0f) > 1e-3f || std::abs(rgb[2] - 1.0f) > 1e-3f) {
                auto* mul = surf->define_internal("Multiply");
                mul->add_property("a", img);
                mul->add_property("b", makeConstantTex(mul, rgb[0], rgb[1], rgb[2]));
                return mul;
            }
            return img;
        }
        return makeConstantTex(surf, rgb[0], rgb[1], rgb[2]);
    };

    auto* surf = sceneDesc.define(name, SceneNodeTag::SURFACE, surfType);
    const auto* mrTd = validTex(m.metallicRoughnessTexIdx);
    if (m.surfaceModel == 0) {
        surf->add_property("color", makeColorOrTex(surf, m.baseColor, m.baseColorTexIdx));
        surf->add_property("metallic", mrTd
            ? makeSwizzleTex(surf, *mrTd, static_cast<std::uint32_t>(m.metallicRoughnessTexIdx), "b")
            : makeConstantScalarTex(surf, std::clamp(m.metallic, 0.0f, 1.0f)));
        surf->add_property("roughness", mrTd
            ? makeSwizzleTex(surf, *mrTd, static_cast<std::uint32_t>(m.metallicRoughnessTexIdx), "g")
            : makeConstantScalarTex(surf, std::clamp(m.roughness, 0.001f, 1.0f)));
        surf->add_property("eta", makeConstantScalarTex(surf, std::max(1.0f, m.ior)));
        surf->add_property("specular_tint", makeConstantScalarTex(surf, std::clamp(m.specularTint, 0.0f, 1.0f)));
        surf->add_property("anisotropic", makeConstantScalarTex(surf, std::clamp(m.anisotropy, 0.0f, 1.0f)));
        surf->add_property("sheen", makeConstantScalarTex(surf, std::clamp(
            std::max({m.sheenColor[0], m.sheenColor[1], m.sheenColor[2]}), 0.0f, 1.0f)));
        surf->add_property("sheen_tint", makeConstantScalarTex(surf, std::clamp(m.sheenTint, 0.0f, 1.0f)));
        surf->add_property("clearcoat", makeConstantScalarTex(surf, std::clamp(m.clearCoat, 0.0f, 1.0f)));
        surf->add_property("clearcoat_gloss", makeConstantScalarTex(surf, std::clamp(1.0f - m.clearCoatRoughness, 0.0f, 1.0f)));
        surf->add_property("specular_trans", makeConstantScalarTex(surf, std::clamp(m.specularTransmission, 0.0f, 1.0f)));
        surf->add_property("flatness", makeConstantScalarTex(surf, std::clamp(m.flatness, 0.0f, 1.0f)));
        surf->add_property("diffuse_trans", makeConstantScalarTex(surf, std::clamp(m.diffuseTransmission, 0.0f, 1.0f)));
        surf->add_property("thin", SceneNodeDesc::bool_type{m.thin != 0});
        surf->add_property("remap_roughness", SceneNodeDesc::bool_type{m.remapRoughness != 0});
    } else if (m.surfaceModel == 1) {
        surf->add_property("Kd", makeColorOrTex(surf, m.baseColor, m.baseColorTexIdx));
        surf->add_property("sigma", makeConstantScalarTex(surf, std::clamp(m.roughness * 45.0f, 0.0f, 90.0f)));
    } else if (m.surfaceModel == 2) {
        surf->add_property("Kd", makeColorOrTex(surf, m.baseColor, m.baseColorTexIdx));
        surf->add_property("roughness", mrTd
            ? makeSwizzleTex(surf, *mrTd, static_cast<std::uint32_t>(m.metallicRoughnessTexIdx), "g")
            : makeConstantScalarTex(surf, std::clamp(m.roughness, 0.001f, 1.0f)));
        const char* metalEta = "Cu";
        if (std::abs(m.baseColor[0] - m.baseColor[1]) < 0.12f &&
            std::abs(m.baseColor[1] - m.baseColor[2]) < 0.12f) {
            metalEta = "Al";
        } else if (m.baseColor[0] > 0.7f && m.baseColor[1] > 0.55f && m.baseColor[2] < 0.45f) {
            metalEta = "Au";
        }
        surf->add_property("eta", luisa::string{metalEta});
    } else if (m.surfaceModel == 3) {
        surf->add_property("Kr", makeColorOrTex(surf, m.baseColor, m.baseColorTexIdx));
        surf->add_property("Kt", makeColorOrTex(surf, m.baseColor, m.baseColorTexIdx));
        surf->add_property("roughness", mrTd
            ? makeSwizzleTex(surf, *mrTd, static_cast<std::uint32_t>(m.metallicRoughnessTexIdx), "g")
            : makeConstantScalarTex(surf, std::clamp(m.roughness, 0.001f, 1.0f)));
        surf->add_property("eta", makeConstantScalarTex(surf, std::max(1.01f, m.ior)));
    } else if (m.surfaceModel == 4) {
        surf->add_property("Kd", makeColorOrTex(surf, m.baseColor, m.baseColorTexIdx));
        surf->add_property("Ks", makeConstantTex(surf, 0.5f, 0.5f, 0.5f));
        surf->add_property("roughness", mrTd
            ? makeSwizzleTex(surf, *mrTd, static_cast<std::uint32_t>(m.metallicRoughnessTexIdx), "g")
            : makeConstantScalarTex(surf, std::clamp(m.roughness, 0.001f, 1.0f)));
        surf->add_property("eta", makeConstantScalarTex(surf, std::max(1.01f, m.ior)));
    } else if (m.surfaceModel == 5) {
        surf->add_property("color", makeColorOrTex(surf, m.baseColor, m.baseColorTexIdx));
    }

    if (const auto* normTd = validTex(m.normalTexIdx); normTd != nullptr) {
        surf->add_property("normal_map", makeImageTex(surf, *normTd, static_cast<std::uint32_t>(m.normalTexIdx), "linear"));
        surf->add_property("normal_map_strength", static_cast<double>(m.normalScale));
    }
    return surf;
}

} // namespace

extern "C" {

void* stucanvas_luisa_create(const char* runtimeDir) {
    if (runtimeDir == nullptr) {
        return nullptr;
    }
    try {
        log_level_warning();
        return new LuisaBridgeContext(runtimeDir);
    } catch (...) {
        return nullptr;
    }
}

void stucanvas_luisa_destroy(void* ctxPtr) {
    auto* ctx = static_cast<LuisaBridgeContext*>(ctxPtr);
    delete ctx;
}

int stucanvas_luisa_render(
    void* ctxPtr,
    const StucanvasLuisaRenderRequest* req,
    std::uint8_t* outRgba8) {
    if (ctxPtr == nullptr || req == nullptr || outRgba8 == nullptr ||
        req->width == 0 || req->height == 0) {
        return -1;
    }
    auto* ctx = static_cast<LuisaBridgeContext*>(ctxPtr);
    std::lock_guard<std::mutex> lock{ctx->mutex};

    try {
        SceneDesc sceneDesc;
        auto* root = sceneDesc.define_root();

        auto* spec = sceneDesc.define("spec", SceneNodeTag::SPECTRUM, "sRGB");
        root->add_property("spectrum", spec);

        const bool hasVolumes = (req->volumes != nullptr && req->volumeCount > 0U);
        auto* integrator = sceneDesc.define(
            "integrator",
            SceneNodeTag::INTEGRATOR,
            hasVolumes ? "MegaVPTNaive" : "MegaPath");
        integrator->add_property("depth", static_cast<double>(std::max(1u, req->maxBounces)));
        auto* sampler = integrator->define_internal("Independent");
        integrator->add_property("sampler", sampler);
        root->add_property("integrator", integrator);

        auto* env = sceneDesc.define("env", SceneNodeTag::ENVIRONMENT, "Spherical");
        const float skyR = std::max(0.05f, req->clearColor[0] * 1.6f);
        const float skyG = std::max(0.05f, req->clearColor[1] * 1.6f);
        const float skyB = std::max(0.05f, req->clearColor[2] * 1.6f);
        env->add_property("emission", makeConstantTex(env, skyR, skyG, skyB));
        env->add_property("scale", 1.0);
        root->add_property("environment", env);

        auto* cam = sceneDesc.define("cam", SceneNodeTag::CAMERA, "Pinhole");
        cam->add_property("fov", static_cast<double>(std::clamp(req->fovDeg, 5.0f, 150.0f)));
        cam->add_property("spp", static_cast<double>(std::max(1u, req->samples)));

        auto* film = cam->define_internal("Color");
        film->add_property("resolution", SceneNodeDesc::number_list{
            static_cast<double>(req->width),
            static_cast<double>(req->height)});
        cam->add_property("film", film);

        auto* filter = cam->define_internal("Box");
        cam->add_property("filter", filter);

        auto* camTransform = cam->define_internal("View");
        camTransform->add_property("position", SceneNodeDesc::number_list{
            req->cameraEye[0], req->cameraEye[1], req->cameraEye[2]});
        camTransform->add_property("front", SceneNodeDesc::number_list{
            req->cameraTarget[0] - req->cameraEye[0],
            req->cameraTarget[1] - req->cameraEye[1],
            req->cameraTarget[2] - req->cameraEye[2]});
        camTransform->add_property("up", SceneNodeDesc::number_list{
            req->cameraUp[0], req->cameraUp[1], req->cameraUp[2]});
        cam->add_property("transform", camTransform);
        root->add_property("cameras", SceneNodeDesc::node_list{cam});

        // Register any newly uploaded textures into the in-memory texture cache
        for (std::uint32_t i = 0; i < req->textureCount; ++i) {
            const auto& td = req->textures[i];
            const luisa::string key = makeTextureKey(td.contentHash, i);
            if (td.data != nullptr && td.dataBytes > 0 && !has_cached_memory_image(key)) {
                register_cached_memory_image(
                    key, make_uint2(td.width, td.height), td.data, td.format == 1);
            }
        }

        std::vector<SceneNodeDesc*> matNodes(req->materialCount, nullptr);
        for (std::uint32_t i = 0; i < req->materialCount; ++i) {
            matNodes[i] = makeSurfaceNode(
                sceneDesc, i, req->materials[i], req->textures, req->textureCount);
        }

        SceneNodeDesc::node_list shapeNodes;
        shapeNodes.reserve(req->instanceCount);
        for (std::uint32_t i = 0; i < req->instanceCount; ++i) {
            const auto& inst = req->instances[i];
            if (inst.meshIndex >= req->meshCount || inst.materialIndex >= req->materialCount) {
                continue;
            }
            const auto& m = req->meshes[inst.meshIndex];
            if (m.positions == nullptr || m.indices == nullptr || m.vertexCount == 0 || m.triangleCount == 0) {
                continue;
            }

            const luisa::string shapeName = luisa::format("shape_{}", i);
            auto* shape = sceneDesc.define(shapeName, SceneNodeTag::SHAPE, "InlineMesh");

            SceneNodeDesc::number_list posList;
            posList.reserve(static_cast<std::size_t>(m.vertexCount) * 3U);
            for (std::uint32_t v = 0; v < m.vertexCount * 3U; ++v) {
                posList.push_back(static_cast<double>(m.positions[v]));
            }
            shape->add_property("positions", std::move(posList));

            if (m.normals != nullptr) {
                SceneNodeDesc::number_list normList;
                normList.reserve(static_cast<std::size_t>(m.vertexCount) * 3U);
                for (std::uint32_t v = 0; v < m.vertexCount * 3U; ++v) {
                    normList.push_back(static_cast<double>(m.normals[v]));
                }
                shape->add_property("normals", std::move(normList));
            }
            if (m.uvs != nullptr) {
                SceneNodeDesc::number_list uvList;
                uvList.reserve(static_cast<std::size_t>(m.vertexCount) * 2U);
                for (std::uint32_t v = 0; v < m.vertexCount * 2U; ++v) {
                    uvList.push_back(static_cast<double>(m.uvs[v]));
                }
                shape->add_property("uvs", std::move(uvList));
            }

            SceneNodeDesc::number_list idxList;
            idxList.reserve(static_cast<std::size_t>(m.triangleCount) * 3U);
            for (std::uint32_t t = 0; t < m.triangleCount * 3U; ++t) {
                idxList.push_back(static_cast<double>(m.indices[t]));
            }
            shape->add_property("indices", std::move(idxList));

            auto* xf = shape->define_internal("Matrix");
            SceneNodeDesc::number_list matList;
            matList.reserve(16);
            for (int k = 0; k < 16; ++k) {
                matList.push_back(static_cast<double>(inst.modelMatrixRowMajor[k]));
            }
            xf->add_property("m", std::move(matList));
            shape->add_property("transform", xf);

            shape->add_property("surface", matNodes[inst.materialIndex]);

            const auto& matDesc = req->materials[inst.materialIndex];
            if (matDesc.emissiveIntensity > 0.0f &&
                (matDesc.emissive[0] > 0.0f || matDesc.emissive[1] > 0.0f || matDesc.emissive[2] > 0.0f || matDesc.emissiveTexIdx >= 0)) {
                auto* light = shape->define_internal("Diffuse");
                if (req->textures != nullptr && matDesc.emissiveTexIdx >= 0 &&
                    static_cast<std::uint32_t>(matDesc.emissiveTexIdx) < req->textureCount) {
                    auto* emImg = makeImageTex(
                        light, req->textures[matDesc.emissiveTexIdx],
                        static_cast<std::uint32_t>(matDesc.emissiveTexIdx));
                    emImg->add_property("scale", static_cast<double>(matDesc.emissiveIntensity));
                    light->add_property("emission", emImg);
                } else {
                    light->add_property("emission", makeConstantTex(
                        light,
                        matDesc.emissive[0] * matDesc.emissiveIntensity,
                        matDesc.emissive[1] * matDesc.emissiveIntensity,
                        matDesc.emissive[2] * matDesc.emissiveIntensity));
                }
                shape->add_property("light", light);
            }

            shapeNodes.push_back(shape);
        }

        if (req->volumes != nullptr && req->volumeCount > 0U) {
            auto* nullSurf = sceneDesc.define("vol_null_surface", SceneNodeTag::SURFACE, "Null");
            for (std::uint32_t vi = 0; vi < req->volumeCount; ++vi) {
                const auto& vd = req->volumes[vi];
                if (vd.width == 0 || vd.height == 0 || vd.depth == 0) continue;

                const luisa::string voxKey = luisa::format("mem://vol_{}_{}", vd.contentHash, vi);
                if (vd.voxelsRgba != nullptr) {
                    const std::uint32_t totalVoxels = vd.width * vd.height * vd.depth;
                    luisa::render::register_cached_memory_image(
                        voxKey,
                        luisa::make_uint2(totalVoxels, 1U),
                        vd.voxelsRgba,
                        true);
                }

                const luisa::string medName = luisa::format("vol_med_{}", vi);
                auto* med = sceneDesc.define(medName, SceneNodeTag::MEDIUM, "Heterogeneous");
                med->add_property("voxels_key", voxKey);
                med->add_property("dims", SceneNodeDesc::number_list{
                    static_cast<double>(vd.width),
                    static_cast<double>(vd.height),
                    static_cast<double>(vd.depth)});
                med->add_property("bmin", SceneNodeDesc::number_list{
                    static_cast<double>(vd.boundsMin[0]),
                    static_cast<double>(vd.boundsMin[1]),
                    static_cast<double>(vd.boundsMin[2])});
                med->add_property("bmax", SceneNodeDesc::number_list{
                    static_cast<double>(vd.boundsMax[0]),
                    static_cast<double>(vd.boundsMax[1]),
                    static_cast<double>(vd.boundsMax[2])});
                SceneNodeDesc::number_list invList;
                invList.reserve(16);
                for (int k = 0; k < 16; ++k) {
                    invList.push_back(static_cast<double>(vd.invModelMatrixRowMajor[k]));
                }
                med->add_property("inv_tfm", std::move(invList));
                med->add_property("max_density", static_cast<double>(std::max(1e-4f, vd.maxDensity)));
                med->add_property("emission_scale", static_cast<double>(std::max(0.0f, vd.emissionStrength)));
                med->add_property("blackbody_intensity", static_cast<double>(std::max(0.0f, vd.blackbodyIntensity)));

                const float ds = std::max(0.0f, vd.densityScale);
                med->add_property("sigma_a", makeConstantTex(
                    med,
                    std::max(0.001f, vd.absorptionColor[0]) * ds,
                    std::max(0.001f, vd.absorptionColor[1]) * ds,
                    std::max(0.001f, vd.absorptionColor[2]) * ds));
                med->add_property("sigma_s", makeConstantTex(
                    med,
                    std::max(0.001f, vd.scatteringColor[0]) * ds,
                    std::max(0.001f, vd.scatteringColor[1]) * ds,
                    std::max(0.001f, vd.scatteringColor[2]) * ds));
                if (vd.emissionStrength > 0.0f) {
                    med->add_property("Le", makeConstantTex(
                        med,
                        vd.emissionColor[0] * vd.emissionStrength,
                        vd.emissionColor[1] * vd.emissionStrength,
                        vd.emissionColor[2] * vd.emissionStrength));
                }
                auto* pf = med->define_internal("HenyeyGreenstein");
                pf->add_property("g", static_cast<double>(std::clamp(vd.anisotropy, -0.95f, 0.95f)));
                med->add_property("phasefunction", pf);

                const luisa::string volShapeName = luisa::format("vol_shape_{}", vi);
                auto* vShape = sceneDesc.define(volShapeName, SceneNodeTag::SHAPE, "InlineMesh");
                const double x0 = vd.boundsMin[0], y0 = vd.boundsMin[1], z0 = vd.boundsMin[2];
                const double x1 = vd.boundsMax[0], y1 = vd.boundsMax[1], z1 = vd.boundsMax[2];
                vShape->add_property("positions", SceneNodeDesc::number_list{
                    x0, y0, z0,  x1, y0, z0,  x1, y1, z0,  x0, y1, z0,
                    x0, y0, z1,  x1, y0, z1,  x1, y1, z1,  x0, y1, z1
                });
                vShape->add_property("indices", SceneNodeDesc::number_list{
                    0, 2, 1,  0, 3, 2,  4, 5, 6,  4, 6, 7,
                    0, 1, 5,  0, 5, 4,  2, 3, 7,  2, 7, 6,
                    0, 4, 7,  0, 7, 3,  1, 2, 6,  1, 6, 5
                });
                auto* xf = vShape->define_internal("Matrix");
                SceneNodeDesc::number_list matList;
                matList.reserve(16);
                for (int k = 0; k < 16; ++k) {
                    matList.push_back(static_cast<double>(vd.modelMatrixRowMajor[k]));
                }
                xf->add_property("m", std::move(matList));
                vShape->add_property("transform", xf);
                vShape->add_property("surface", nullSurf);
                vShape->add_property("medium", med);
                shapeNodes.push_back(vShape);
            }
        }
        root->add_property("shapes", std::move(shapeNodes));

        auto scene = Scene::create(ctx->context, &sceneDesc);
        auto pipeline = Pipeline::create(ctx->device, ctx->stream, *scene);
        if (pipeline->camera_count() == 0) {
            return -2;
        }

        const std::size_t pixelCount = static_cast<std::size_t>(req->width) * req->height;
        luisa::vector<float4> linearPixels(pixelCount);
        pipeline->camera(0)->film()->set_in_memory_target(linearPixels.data());
        pipeline->render(ctx->stream);
        ctx->stream.synchronize();

        if (req->denoise != 0) {
            ctx->oidn.denoiseHdrRgba32f(
                reinterpret_cast<float*>(linearPixels.data()),
                req->width, req->height, ctx->oidnScratch);
        }

        for (std::size_t i = 0; i < pixelCount; ++i) {
            const float4 p = linearPixels[i];
            outRgba8[i * 4U + 0U] = linearToSrgb8(p.x);
            outRgba8[i * 4U + 1U] = linearToSrgb8(p.y);
            outRgba8[i * 4U + 2U] = linearToSrgb8(p.z);
            outRgba8[i * 4U + 3U] = 255U;
        }
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "[luisa_bridge] exception: " << e.what() << "\n";
        return -3;
    } catch (...) {
        std::cerr << "[luisa_bridge] unknown exception\n";
        return -3;
    }
}

} // extern "C"
