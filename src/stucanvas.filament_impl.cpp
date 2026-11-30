#include "stucanvas.filament_impl.h"

#include <backend/platforms/VulkanPlatform.h>
#include <filamat/MaterialBuilder.h>
#include <filament/Camera.h>
#include <filament/Engine.h>
#include <filament/IndexBuffer.h>
#include <filament/IndirectLight.h>
#include <filament/LightManager.h>
#include <filament/Material.h>
#include <filament/MaterialInstance.h>
#include <filament/Options.h>
#include <filament/RenderableManager.h>
#include <filament/Renderer.h>
#include <filament/Scene.h>
#include <filament/SwapChain.h>
#include <filament/Texture.h>
#include <filament/TextureSampler.h>
#include <filament/TransformManager.h>
#include <filament/VertexBuffer.h>
#include <filament/View.h>
#include <filament/Viewport.h>
#include <math/half.h>
#include <math/mat3.h>
#include <math/mat4.h>
#include <math/quat.h>
#include <math/vec2.h>
#include <math/vec3.h>
#include <math/vec4.h>
#include <utils/EntityManager.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace stucanvas::graphics::filament_bridge {

namespace {

struct ExternalSwapChainTarget {
    VkImage colorImage{VK_NULL_HANDLE};
    VkImage depthImage{VK_NULL_HANDLE};
    std::uint32_t width{0};
    std::uint32_t height{0};
};

struct ExternalSwapChain : public filament::backend::Platform::SwapChain {
    ExternalSwapChainTarget target{};
};

class StuCanvasVulkanPlatform final : public filament::backend::VulkanPlatform {
public:
    Customization getCustomization() const noexcept override {
        Customization cust{};
        cust.isSRGBSwapChainSupported = false;
        cust.flushAndWaitOnWindowResize = false;
        cust.transitionSwapChainImageLayoutForPresent = false;
        return cust;
    }

    SwapChainPtr createSwapChain(void* nativeWindow,
                                 uint64_t /*flags*/,
                                 VkExtent2D extent) override {
        auto* sc = new ExternalSwapChain();
        if (nativeWindow != nullptr) {
            sc->target = *static_cast<const ExternalSwapChainTarget*>(nativeWindow);
        } else {
            sc->target.width = extent.width;
            sc->target.height = extent.height;
        }
        return sc;
    }

    void destroy(SwapChainPtr handle) override {
        delete static_cast<ExternalSwapChain*>(handle);
    }

    SwapChainBundle getSwapChainBundle(SwapChainPtr handle) override {
        const auto* sc = static_cast<const ExternalSwapChain*>(handle);
        SwapChainBundle bundle{};
        bundle.colors = utils::FixedCapacityVector<VkImage>(1, sc->target.colorImage);
        bundle.depth = sc->target.depthImage;
        bundle.colorFormat = VK_FORMAT_R8G8B8A8_UNORM;
        bundle.depthFormat = sc->target.depthImage != VK_NULL_HANDLE
            ? VK_FORMAT_D32_SFLOAT
            : VK_FORMAT_UNDEFINED;
        bundle.extent = {sc->target.width, sc->target.height};
        bundle.layerCount = 1;
        bundle.isProtected = false;
        return bundle;
    }

    VkResult acquire(SwapChainPtr /*handle*/, ImageSyncData* outImageSyncData) override {
        outImageSyncData->imageIndex = 0;
        outImageSyncData->imageReadySemaphore = VK_NULL_HANDLE;
        return VK_SUCCESS;
    }

    VkResult present(SwapChainPtr /*handle*/, uint32_t /*index*/, VkSemaphore /*finishedDrawing*/) override {
        return VK_SUCCESS;
    }

    bool hasResized(SwapChainPtr /*handle*/) override { return false; }
    bool isProtected(SwapChainPtr /*handle*/) override { return false; }
    VkResult recreate(SwapChainPtr /*handle*/) override { return VK_SUCCESS; }

    ExtensionSet getSwapchainInstanceExtensions() const override { return {}; }
    SurfaceBundle createVkSurfaceKHR(void* /*nativeWindow*/,
                                       VkInstance /*instance*/,
                                       uint64_t /*flags*/) const noexcept override {
        return {VK_NULL_HANDLE, {0, 0}};
    }
};

filament::math::double3 transformPointColMajor(const std::array<double, 16>& cols,
                                                 double x,
                                                 double y,
                                                 double z) noexcept {
    return {
        cols[0] * x + cols[4] * y + cols[8] * z + cols[12],
        cols[1] * x + cols[5] * y + cols[9] * z + cols[13],
        cols[2] * x + cols[6] * y + cols[10] * z + cols[14],
    };
}

filament::math::mat3 transformNormalMatrixColMajor(const std::array<double, 16>& cols) noexcept {
    const filament::math::mat3 m(
        filament::math::double3{cols[0], cols[1], cols[2]},
        filament::math::double3{cols[4], cols[5], cols[6]},
        filament::math::double3{cols[8], cols[9], cols[10]});
    return transpose(inverse(m));
}

filament::TextureSampler::WrapMode toWrapMode(std::uint8_t w) noexcept {
    switch (w) {
        case 1: return filament::TextureSampler::WrapMode::CLAMP_TO_EDGE;
        case 2: return filament::TextureSampler::WrapMode::MIRRORED_REPEAT;
        default: return filament::TextureSampler::WrapMode::REPEAT;
    }
}

filament::Texture* createSolid1x1Texture(filament::Engine* engine,
                                         std::uint8_t r,
                                         std::uint8_t g,
                                         std::uint8_t b,
                                         std::uint8_t a) {
    auto* tex = filament::Texture::Builder()
                    .width(1)
                    .height(1)
                    .levels(1)
                    .sampler(filament::Texture::Sampler::SAMPLER_2D)
                    .format(filament::Texture::InternalFormat::RGBA8)
                    .build(*engine);
    auto* bytes = new std::array<std::uint8_t, 4>{r, g, b, a};
    tex->setImage(
        *engine, 0,
        filament::Texture::PixelBufferDescriptor(
            bytes->data(), 4,
            filament::Texture::Format::RGBA,
            filament::Texture::Type::UBYTE,
            [](void*, size_t, void* user) {
                delete static_cast<std::array<std::uint8_t, 4>*>(user);
            },
            bytes));
    return tex;
}

filament::Texture* uploadTextureInput(filament::Engine* engine, const FilamentTextureInput& in) {
    const bool isFloat = (in.format == 2);
    const auto internalFmt = isFloat
        ? filament::Texture::InternalFormat::RGBA32F
        : (in.format == 0 ? filament::Texture::InternalFormat::SRGB8_A8
                          : filament::Texture::InternalFormat::RGBA8);

    auto* tex = filament::Texture::Builder()
                    .width(in.width)
                    .height(in.height)
                    .levels(1)
                    .sampler(filament::Texture::Sampler::SAMPLER_2D)
                    .format(internalFmt)
                    .build(*engine);

    if (isFloat) {
        auto* buf = new std::vector<float>(in.floatPixels);
        tex->setImage(
            *engine, 0,
            filament::Texture::PixelBufferDescriptor(
                buf->data(), buf->size() * sizeof(float),
                filament::Texture::Format::RGBA,
                filament::Texture::Type::FLOAT,
                [](void*, size_t, void* user) {
                    delete static_cast<std::vector<float>*>(user);
                },
                buf));
    } else {
        auto* buf = new std::vector<std::uint8_t>(in.rgbaBytes);
        tex->setImage(
            *engine, 0,
            filament::Texture::PixelBufferDescriptor(
                buf->data(), buf->size(),
                filament::Texture::Format::RGBA,
                filament::Texture::Type::UBYTE,
                [](void*, size_t, void* user) {
                    delete static_cast<std::vector<std::uint8_t>*>(user);
                },
                buf));
    }
    return tex;
}

filament::math::float3 cubemapFaceDirection(std::uint32_t face, float u, float v) noexcept {
    filament::math::float3 dir{0.0f, 0.0f, 1.0f};
    switch (face) {
        case 0: dir = { 1.0f, -v, -u}; break; // +X
        case 1: dir = {-1.0f, -v,  u}; break; // -X
        case 2: dir = { u,  1.0f,  v}; break; // +Y
        case 3: dir = { u, -1.0f, -v}; break; // -Y
        case 4: dir = { u, -v,  1.0f}; break; // +Z
        default: dir = {-u, -v, -1.0f}; break; // -Z
    }
    return normalize(dir);
}

filament::Texture* createHemisphereIblCubemap(
    filament::Engine* engine,
    const filament::math::float3& sky,
    const filament::math::float3& hor,
    const filament::math::float3& gnd,
    const filament::math::float3& amb) {
    constexpr std::uint32_t kBaseSize = 64;
    constexpr std::uint8_t kLevels = 7; // 64 -> 1

    auto* tex = filament::Texture::Builder()
                    .width(kBaseSize)
                    .height(kBaseSize)
                    .levels(kLevels)
                    .sampler(filament::Texture::Sampler::SAMPLER_CUBEMAP)
                    .format(filament::Texture::InternalFormat::RGBA16F)
                    .build(*engine);

    const filament::math::float3 avgEnv = (sky + 2.0f * hor + gnd) * 0.25f + amb * 0.25f;
    const filament::math::float3 keyDir = normalize(filament::math::float3{0.45f, 0.80f, 0.40f});
    const filament::math::float3 rimDir = normalize(filament::math::float3{-0.65f, 0.45f, -0.50f});

    for (std::uint8_t level = 0; level < kLevels; ++level) {
        const std::uint32_t dim = std::max(1u, kBaseSize >> level);
        const float roughness = static_cast<float>(level) / static_cast<float>(kLevels - 1);
        const float blurMix = roughness * 0.88f;
        const float keyExp = 24.0f * (1.0f - roughness) + 1.5f * roughness;
        const float rimExp = 12.0f * (1.0f - roughness) + 1.2f * roughness;
        const float keyGain = 2.0f * (1.0f - roughness * 0.75f);
        const float rimGain = 0.75f * (1.0f - roughness * 0.75f);

        auto* buf = new std::vector<filament::math::half>(
            static_cast<std::size_t>(6) * dim * dim * 4);

        for (std::uint32_t face = 0; face < 6; ++face) {
            const std::size_t faceOffset = static_cast<std::size_t>(face) * dim * dim * 4;
            for (std::uint32_t y = 0; y < dim; ++y) {
                const float v = ((static_cast<float>(y) + 0.5f) / static_cast<float>(dim)) * 2.0f - 1.0f;
                for (std::uint32_t x = 0; x < dim; ++x) {
                    const float u = ((static_cast<float>(x) + 0.5f) / static_cast<float>(dim)) * 2.0f - 1.0f;
                    const filament::math::float3 dir = cubemapFaceDirection(face, u, v);

                    filament::math::float3 hemi = hor;
                    if (dir.y >= 0.0f) {
                        const float t = std::pow(std::min(dir.y, 1.0f), 0.65f);
                        hemi = hor * (1.0f - t) + sky * t;
                    } else {
                        const float t = std::pow(std::min(-dir.y, 1.0f), 0.65f);
                        hemi = hor * (1.0f - t) + gnd * t;
                    }
                    hemi += amb * 0.25f;

                    // Soft studio key/rim lobes give metallic surfaces crisp specular reflections.
                    const float keyNdotL = std::max(dot(dir, keyDir), 0.0f);
                    const float rimNdotL = std::max(dot(dir, rimDir), 0.0f);
                    const filament::math::float3 specularLobe =
                        filament::math::float3{1.0f, 0.98f, 0.94f} * (std::pow(keyNdotL, keyExp) * keyGain) +
                        filament::math::float3{0.82f, 0.90f, 1.0f} * (std::pow(rimNdotL, rimExp) * rimGain);

                    const filament::math::float3 color =
                        hemi * (1.0f - blurMix) + avgEnv * blurMix + specularLobe;

                    const std::size_t idx = faceOffset + (static_cast<std::size_t>(y) * dim + x) * 4;
                    (*buf)[idx + 0] = filament::math::half(std::max(color.r, 0.0f));
                    (*buf)[idx + 1] = filament::math::half(std::max(color.g, 0.0f));
                    (*buf)[idx + 2] = filament::math::half(std::max(color.b, 0.0f));
                    (*buf)[idx + 3] = filament::math::half(1.0f);
                }
            }
        }

        tex->setImage(
            *engine, level, 0, 0, 0, dim, dim, 6,
            filament::Texture::PixelBufferDescriptor(
                buf->data(),
                buf->size() * sizeof(filament::math::half),
                filament::Texture::Format::RGBA,
                filament::Texture::Type::HALF,
                [](void*, size_t, void* user) {
                    delete static_cast<std::vector<filament::math::half>*>(user);
                },
                buf));
    }

    return tex;
}

std::uint64_t fnv1aHashBytes(const void* data, std::size_t bytes, std::uint64_t seed = 14695981039346656037ULL) noexcept {
    const auto* p = static_cast<const std::uint8_t*>(data);
    std::uint64_t h = seed;
    for (std::size_t i = 0; i < bytes; ++i) {
        h ^= p[i];
        h *= 1099511628211ULL;
    }
    return h;
}

std::uint64_t hashTextureInput(const FilamentTextureInput& in) noexcept {
    if (in.contentHash != 0) {
        return in.contentHash;
    }
    std::uint64_t h = fnv1aHashBytes(&in.width, sizeof(in.width));
    h = fnv1aHashBytes(&in.height, sizeof(in.height), h);
    h = fnv1aHashBytes(&in.format, sizeof(in.format), h);
    if (in.format == 2) {
        h = fnv1aHashBytes(in.floatPixels.data(), in.floatPixels.size() * sizeof(float), h);
    } else {
        h = fnv1aHashBytes(in.rgbaBytes.data(), in.rgbaBytes.size(), h);
    }
    return h;
}

std::uint64_t hashMeshGeometry(const FilamentMeshInput& m) noexcept {
    std::uint64_t h = fnv1aHashBytes(&m.vertexCount, sizeof(m.vertexCount));
    h = fnv1aHashBytes(&m.indexCount, sizeof(m.indexCount), h);
    h = fnv1aHashBytes(m.positions, m.vertexCount * 3U * sizeof(double), h);
    if (m.normals != nullptr) {
        h = fnv1aHashBytes(m.normals, m.vertexCount * 3U * sizeof(double), h);
    }
    if (m.uvs != nullptr) {
        h = fnv1aHashBytes(m.uvs, m.vertexCount * 2U * sizeof(float), h);
    }
    h = fnv1aHashBytes(m.indices, m.indexCount * sizeof(std::uint32_t), h);
    return h;
}

struct CachedMeshEntry {
    filament::VertexBuffer* vb{nullptr};
    filament::IndexBuffer* ib{nullptr};
    filament::math::double3 localCenter{0.0, 0.0, 0.0};
    filament::math::float3 boxCenter{0.0f, 0.0f, 0.0f};
    filament::math::float3 boxHalf{1.0f, 1.0f, 1.0f};
};

} // namespace

struct FilamentContext::Impl {
    StuCanvasVulkanPlatform platform;
    filament::Engine* engine{nullptr};
    filament::Material* pbrMaterial{nullptr};
    filament::Texture* dummyWhiteTex{nullptr};
    filament::Texture* dummyNormalTex{nullptr};
    filament::Texture* ambientIblCubemap{nullptr};
    filament::IndirectLight* ambientIbl{nullptr};
    std::uint64_t ambientIblKey{0};
    filament::Renderer* renderer{nullptr};
    filament::Scene* scene{nullptr};
    filament::View* view{nullptr};
    utils::Entity cameraEntity{};
    filament::Camera* camera{nullptr};
    std::unordered_map<std::uint64_t, filament::Texture*> textureCache;
    std::unordered_map<std::uint64_t, CachedMeshEntry> meshCache;

    explicit Impl(const FilamentInitInfo& info) {
        filament::backend::VulkanPlatform::VulkanSharedContext sharedCtx{};
        sharedCtx.instance = static_cast<VkInstance>(info.instance);
        sharedCtx.physicalDevice = static_cast<VkPhysicalDevice>(info.physicalDevice);
        sharedCtx.logicalDevice = static_cast<VkDevice>(info.device);
        sharedCtx.graphicsQueueFamilyIndex = info.graphicsQueueFamily;
        sharedCtx.graphicsQueueIndex = info.graphicsQueueIndex;
        sharedCtx.debugUtilsEnabled = info.debugUtilsEnabled;

        engine = filament::Engine::Builder()
                     .backend(filament::backend::Backend::VULKAN)
                     .platform(&platform)
                     .sharedContext(&sharedCtx)
                     .build();
        if (engine == nullptr) {
            throw std::runtime_error("FilamentContext: Engine::Builder::build failed");
        }

        filamat::MaterialBuilder::init();
        filamat::Package pkg = filamat::MaterialBuilder()
                                   .name("StuCanvasArtPBR")
                                   .material(R"(
                                       vec2 stucanvasTransformUv(vec2 rawUv) {
                                           vec2 s = rawUv * materialParams.uvScale;
                                           float c = materialParams.uvRotCosSin.x;
                                           float sn = materialParams.uvRotCosSin.y;
                                           return vec2(s.x * c - s.y * sn, s.x * sn + s.y * c) + materialParams.uvOffset;
                                       }

                                       void stucanvasComputeSmartUvs(vec3 wp, vec3 wn,
                                                                     out vec2 uvX, out vec2 uvY, out vec2 uvZ,
                                                                     out vec3 weights) {
                                           int mode = materialParams.mappingMode;
                                           if (mode == 0) {
                                               weights = pow(max(abs(wn), vec3(1e-4)), vec3(materialParams.triplanarSharpness));
                                               weights /= (weights.x + weights.y + weights.z);
                                               uvX = stucanvasTransformUv(wp.zy * 0.5 + 0.5);
                                               uvY = stucanvasTransformUv(wp.xz * 0.5 + 0.5);
                                               uvZ = stucanvasTransformUv(wp.xy * 0.5 + 0.5);
                                           } else if (mode == 1) {
                                               vec3 an = abs(wn);
                                               uvX = stucanvasTransformUv(wp.zy * 0.5 + 0.5);
                                               uvY = stucanvasTransformUv(wp.xz * 0.5 + 0.5);
                                               uvZ = stucanvasTransformUv(wp.xy * 0.5 + 0.5);
                                               if (an.x >= an.y && an.x >= an.z) {
                                                   weights = vec3(1.0, 0.0, 0.0);
                                               } else if (an.y >= an.x && an.y >= an.z) {
                                                   weights = vec3(0.0, 1.0, 0.0);
                                               } else {
                                                   weights = vec3(0.0, 0.0, 1.0);
                                               }
                                           } else if (mode == 2) {
                                               float u = atan(wp.z, wp.x) * 0.15915494 + 0.5;
                                               uvX = stucanvasTransformUv(vec2(u, wp.y * 0.5 + 0.5));
                                               uvY = uvX;
                                               uvZ = uvX;
                                               weights = vec3(1.0, 0.0, 0.0);
                                           } else if (mode == 3) {
                                               vec3 d = normalize(wp + vec3(0.0, 0.0, 1e-6));
                                               float u = atan(d.z, d.x) * 0.15915494 + 0.5;
                                               float v = asin(clamp(d.y, -1.0, 1.0)) * 0.31830989 + 0.5;
                                               uvX = stucanvasTransformUv(vec2(u, v));
                                               uvY = uvX;
                                               uvZ = uvX;
                                               weights = vec3(1.0, 0.0, 0.0);
                                           } else if (mode == 4) {
                                               uvX = stucanvasTransformUv(wp.xy * 0.5 + 0.5);
                                               uvY = uvX;
                                               uvZ = uvX;
                                               weights = vec3(1.0, 0.0, 0.0);
                                           } else {
                                               uvX = stucanvasTransformUv(getUV0());
                                               uvY = uvX;
                                               uvZ = uvX;
                                               weights = vec3(1.0, 0.0, 0.0);
                                           }
                                       }

                                       vec4 stucanvasSampleSmart(sampler2D tex, vec2 uvX, vec2 uvY, vec2 uvZ, vec3 w) {
                                           if (materialParams.mappingMode == 0) {
                                               return texture(tex, uvX) * w.x +
                                                      texture(tex, uvY) * w.y +
                                                      texture(tex, uvZ) * w.z;
                                           }
                                           if (w.x > 0.5) return texture(tex, uvX);
                                           if (w.y > 0.5) return texture(tex, uvY);
                                           return texture(tex, uvZ);
                                       }

                                       void material(inout MaterialInputs material) {
                                           vec3 lp = vec3(getUV0(), getUV1().x);
                                           vec3 dpdx = dFdx(lp);
                                           vec3 dpdy = dFdy(lp);
                                           vec3 cp = cross(dpdx, dpdy);
                                           vec3 ln = dot(cp, cp) > 1e-12 ? normalize(cp) : vec3(0.0, 1.0, 0.0);
                                           vec2 uvX, uvY, uvZ;
                                           vec3 w;
                                           stucanvasComputeSmartUvs(lp, ln, uvX, uvY, uvZ, w);

                                           if (materialParams.hasMaps.y != 0) {
                                               vec3 n = stucanvasSampleSmart(materialParams_normalMap, uvX, uvY, uvZ, w).xyz * 2.0 - 1.0;
                                               n.xy *= materialParams.normalScale;
                                               material.normal = normalize(n);
                                           }
                                           prepareMaterial(material);
                                           vec4 bc = materialParams.baseColor;
                                           if (materialParams.hasMaps.x != 0) {
                                               bc *= stucanvasSampleSmart(materialParams_baseColorMap, uvX, uvY, uvZ, w);
                                           }
                                           material.baseColor = bc;
                                           float met = materialParams.metallic;
                                           float rgh = materialParams.roughness;
                                           if (materialParams.hasMaps.z != 0) {
                                               vec4 mr = stucanvasSampleSmart(materialParams_mrMap, uvX, uvY, uvZ, w);
                                               rgh *= mr.g;
                                               met *= mr.b;
                                           }
                                           material.metallic = met;
                                           material.roughness = rgh;
                                           material.reflectance = materialParams.reflectance;
                                           material.clearCoat = materialParams.clearCoat;
                                           material.clearCoatRoughness = materialParams.clearCoatRoughness;
                                           material.sheenColor = materialParams.sheenColor;
                                           material.sheenRoughness = materialParams.sheenRoughness;
                                           material.anisotropy = materialParams.anisotropy;
                                           material.anisotropyDirection = materialParams.anisotropyDirection;
                                           if (materialParams.hasMaps.w != 0) {
                                               material.ambientOcclusion = stucanvasSampleSmart(materialParams_aoMap, uvX, uvY, uvZ, w).r;
                                           }
                                           vec4 em = vec4(materialParams.emissiveFactor.rgb * materialParams.emissiveFactor.a, 0.0);
                                           if (materialParams.hasEmissiveMap != 0) {
                                               em.rgb *= stucanvasSampleSmart(materialParams_emissiveMap, uvX, uvY, uvZ, w).rgb;
                                           }
                                           material.emissive = em;
                                       }
                                   )")
                                   .require(filament::VertexAttribute::UV0)
                                   .require(filament::VertexAttribute::UV1)
                                   .parameter("baseColor", filamat::MaterialBuilder::UniformType::FLOAT4)
                                   .parameter("metallic", filamat::MaterialBuilder::UniformType::FLOAT)
                                   .parameter("roughness", filamat::MaterialBuilder::UniformType::FLOAT)
                                   .parameter("reflectance", filamat::MaterialBuilder::UniformType::FLOAT)
                                   .parameter("clearCoat", filamat::MaterialBuilder::UniformType::FLOAT)
                                   .parameter("clearCoatRoughness", filamat::MaterialBuilder::UniformType::FLOAT)
                                   .parameter("sheenColor", filamat::MaterialBuilder::UniformType::FLOAT3)
                                   .parameter("sheenRoughness", filamat::MaterialBuilder::UniformType::FLOAT)
                                   .parameter("anisotropy", filamat::MaterialBuilder::UniformType::FLOAT)
                                   .parameter("anisotropyDirection", filamat::MaterialBuilder::UniformType::FLOAT3)
                                   .parameter("emissiveFactor", filamat::MaterialBuilder::UniformType::FLOAT4)
                                   .parameter("normalScale", filamat::MaterialBuilder::UniformType::FLOAT)
                                   .parameter("uvScale", filamat::MaterialBuilder::UniformType::FLOAT2)
                                   .parameter("uvOffset", filamat::MaterialBuilder::UniformType::FLOAT2)
                                   .parameter("uvRotCosSin", filamat::MaterialBuilder::UniformType::FLOAT2)
                                   .parameter("mappingMode", filamat::MaterialBuilder::UniformType::INT)
                                   .parameter("triplanarSharpness", filamat::MaterialBuilder::UniformType::FLOAT)
                                   .parameter("hasMaps", filamat::MaterialBuilder::UniformType::INT4)
                                   .parameter("hasEmissiveMap", filamat::MaterialBuilder::UniformType::INT)
                                   .parameter("baseColorMap",
                                              filamat::MaterialBuilder::SamplerType::SAMPLER_2D,
                                              filamat::MaterialBuilder::SamplerFormat::FLOAT)
                                   .parameter("normalMap",
                                              filamat::MaterialBuilder::SamplerType::SAMPLER_2D,
                                              filamat::MaterialBuilder::SamplerFormat::FLOAT)
                                   .parameter("mrMap",
                                              filamat::MaterialBuilder::SamplerType::SAMPLER_2D,
                                              filamat::MaterialBuilder::SamplerFormat::FLOAT)
                                   .parameter("aoMap",
                                              filamat::MaterialBuilder::SamplerType::SAMPLER_2D,
                                              filamat::MaterialBuilder::SamplerFormat::FLOAT)
                                   .parameter("emissiveMap",
                                              filamat::MaterialBuilder::SamplerType::SAMPLER_2D,
                                              filamat::MaterialBuilder::SamplerFormat::FLOAT)
                                   .shading(filament::Shading::LIT)
                                   .doubleSided(true)
                                   .targetApi(filamat::MaterialBuilder::TargetApi::VULKAN)
                                   .platform(filamat::MaterialBuilder::Platform::DESKTOP)
                                   .build(engine->getJobSystem());
        filamat::MaterialBuilder::shutdown();

        if (!pkg.isValid()) {
            cleanup();
            throw std::runtime_error("FilamentContext: MaterialBuilder failed to compile Art PBR material");
        }

        pbrMaterial = filament::Material::Builder()
                          .package(pkg.getData(), pkg.getSize())
                          .build(*engine);
        dummyWhiteTex = createSolid1x1Texture(engine, 255, 255, 255, 255);
        dummyNormalTex = createSolid1x1Texture(engine, 128, 128, 255, 255);

        renderer = engine->createRenderer();
        scene = engine->createScene();
        view = engine->createView();
        view->setScene(scene);

        auto& em = utils::EntityManager::get();
        cameraEntity = em.create();
        camera = engine->createCamera(cameraEntity);
        view->setCamera(camera);
    }

    ~Impl() {
        cleanup();
    }

    void cleanup() noexcept {
        if (engine != nullptr) {
            engine->flushAndWait();
            if (scene != nullptr) {
                engine->destroy(scene);
                scene = nullptr;
            }
            if (view != nullptr) {
                engine->destroy(view);
                view = nullptr;
            }
            if (renderer != nullptr) {
                engine->destroy(renderer);
                renderer = nullptr;
            }
            if (!cameraEntity.isNull()) {
                engine->destroyCameraComponent(cameraEntity);
                utils::EntityManager::get().destroy(cameraEntity);
                cameraEntity.clear();
                camera = nullptr;
            }
            if (ambientIbl != nullptr) {
                engine->destroy(ambientIbl);
                ambientIbl = nullptr;
            }
            if (ambientIblCubemap != nullptr) {
                engine->destroy(ambientIblCubemap);
                ambientIblCubemap = nullptr;
            }
            for (auto& [k, tex] : textureCache) {
                if (tex != nullptr) {
                    engine->destroy(tex);
                }
            }
            textureCache.clear();
            for (auto& [k, mc] : meshCache) {
                if (mc.vb != nullptr) engine->destroy(mc.vb);
                if (mc.ib != nullptr) engine->destroy(mc.ib);
            }
            meshCache.clear();
            if (dummyWhiteTex != nullptr) {
                engine->destroy(dummyWhiteTex);
                dummyWhiteTex = nullptr;
            }
            if (dummyNormalTex != nullptr) {
                engine->destroy(dummyNormalTex);
                dummyNormalTex = nullptr;
            }
            if (pbrMaterial != nullptr) {
                engine->destroy(pbrMaterial);
                pbrMaterial = nullptr;
            }
            filament::Engine::destroy(&engine);
        }
    }
};

FilamentContext::FilamentContext(const FilamentInitInfo& info)
    : impl_(new Impl(info)) {}

FilamentContext::~FilamentContext() {
    delete impl_;
}

bool FilamentContext::hasCachedTexture(std::uint64_t contentHash) const noexcept {
    if (impl_ == nullptr || contentHash == 0) {
        return false;
    }
    return impl_->textureCache.find(contentHash) != impl_->textureCache.end();
}

FilamentNormalizationResult FilamentContext::render(const FilamentRenderRequest& req) {
    if (impl_ == nullptr || impl_->engine == nullptr || req.width == 0 || req.height == 0) {
        throw std::runtime_error("FilamentContext::render: invalid request");
    }

    // 1. f64 -> f32 Global Similarity Normalization
    filament::math::double3 minPt{
        std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::infinity()};
    filament::math::double3 maxPt{
        -std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity()};
    bool hasAnyVertex = false;

    for (const auto& mesh : req.meshes) {
        if (mesh.positions == nullptr || mesh.vertexCount == 0) {
            continue;
        }
        hasAnyVertex = true;
        for (std::size_t i = 0; i < mesh.vertexCount; ++i) {
            const auto wp = transformPointColMajor(
                mesh.modelCols,
                mesh.positions[i * 3 + 0],
                mesh.positions[i * 3 + 1],
                mesh.positions[i * 3 + 2]);
            minPt.x = std::min(minPt.x, wp.x);
            minPt.y = std::min(minPt.y, wp.y);
            minPt.z = std::min(minPt.z, wp.z);
            maxPt.x = std::max(maxPt.x, wp.x);
            maxPt.y = std::max(maxPt.y, wp.y);
            maxPt.z = std::max(maxPt.z, wp.z);
        }
    }

    FilamentNormalizationResult norm{};
    if (req.useLockedNormalization) {
        norm.center = req.lockedCenter;
        norm.scale = req.lockedScale > 0.0 ? req.lockedScale : 1.0;
    } else if (req.enableGlobalNormalization && hasAnyVertex) {
        const filament::math::double3 center = 0.5 * (minPt + maxPt);
        const filament::math::double3 halfExt = 0.5 * (maxPt - minPt);
        const double maxHalf = std::max({halfExt.x, halfExt.y, halfExt.z, 1e-12});
        norm.center = {center.x, center.y, center.z};
        norm.scale = 1.0 / maxHalf;
    }

    const filament::math::double3 normCenter{norm.center[0], norm.center[1], norm.center[2]};
    const double normScale = norm.scale;

    // 2. Environment IBL (3-band Hemisphere SH irradiance + prefiltered reflection cubemap)
    std::uint64_t envKey = fnv1aHashBytes(&req.environment.skyColor, sizeof(req.environment.skyColor));
    envKey = fnv1aHashBytes(&req.environment.horizonColor, sizeof(req.environment.horizonColor), envKey);
    envKey = fnv1aHashBytes(&req.environment.groundColor, sizeof(req.environment.groundColor), envKey);
    envKey = fnv1aHashBytes(&req.environment.ambientColor, sizeof(req.environment.ambientColor), envKey);
    envKey = fnv1aHashBytes(&req.environment.iblIntensity, sizeof(req.environment.iblIntensity), envKey);
    envKey = fnv1aHashBytes(&req.environment.iblRotationRad, sizeof(req.environment.iblRotationRad), envKey);

    if (impl_->ambientIbl == nullptr || impl_->ambientIblKey != envKey) {
        if (impl_->ambientIbl != nullptr) {
            impl_->scene->setIndirectLight(nullptr);
            impl_->engine->destroy(impl_->ambientIbl);
            impl_->ambientIbl = nullptr;
        }
        if (impl_->ambientIblCubemap != nullptr) {
            impl_->engine->destroy(impl_->ambientIblCubemap);
            impl_->ambientIblCubemap = nullptr;
        }

        const filament::math::float3 sky{
            req.environment.skyColor[0], req.environment.skyColor[1], req.environment.skyColor[2]};
        const filament::math::float3 hor{
            req.environment.horizonColor[0], req.environment.horizonColor[1], req.environment.horizonColor[2]};
        const filament::math::float3 gnd{
            req.environment.groundColor[0], req.environment.groundColor[1], req.environment.groundColor[2]};
        const filament::math::float3 amb{
            req.environment.ambientColor[0], req.environment.ambientColor[1], req.environment.ambientColor[2]};
        const filament::math::float3 sh[9] = {
            (sky + 2.0f * hor + gnd) * 0.25f + amb * 0.25f,
            (sky - gnd) * 0.45f,
            {0.0f, 0.0f, 0.0f},
            {0.0f, 0.0f, 0.0f},
            {0.0f, 0.0f, 0.0f},
            {0.0f, 0.0f, 0.0f},
            (sky - 2.0f * hor + gnd) * 0.15f,
            {0.0f, 0.0f, 0.0f},
            {0.0f, 0.0f, 0.0f},
        };
        impl_->ambientIblCubemap = createHemisphereIblCubemap(impl_->engine, sky, hor, gnd, amb);
        impl_->ambientIbl = filament::IndirectLight::Builder()
                                .reflections(impl_->ambientIblCubemap)
                                .irradiance(3, sh)
                                .intensity(req.environment.iblIntensity)
                                .rotation(filament::math::mat3f::rotation(
                                    req.environment.iblRotationRad,
                                    filament::math::float3{0.0f, 1.0f, 0.0f}))
                                .build(*impl_->engine);
        impl_->scene->setIndirectLight(impl_->ambientIbl);
        impl_->ambientIblKey = envKey;
    }

    // 3. Configure ClearOptions, Viewport, MSAA, Camera
    filament::Renderer::ClearOptions clearOpts{};
    clearOpts.clearColor = {req.clearColor[0], req.clearColor[1], req.clearColor[2], req.clearColor[3]};
    clearOpts.clear = true;
    clearOpts.discard = true;
    impl_->renderer->setClearOptions(clearOpts);

    impl_->view->setBlendMode(req.clearColor[3] < 1.0f
                                  ? filament::View::BlendMode::TRANSLUCENT
                                  : filament::View::BlendMode::OPAQUE);
    impl_->view->setViewport({0, 0, req.width, req.height});
    filament::MultiSampleAntiAliasingOptions msaaOpts{};
    msaaOpts.enabled = req.msaaSamples > 1;
    msaaOpts.sampleCount = req.msaaSamples > 1 ? req.msaaSamples : 1;
    impl_->view->setMultiSampleAntiAliasingOptions(msaaOpts);

    const filament::math::double3 eyeNorm =
        (filament::math::double3{req.camera.eye[0], req.camera.eye[1], req.camera.eye[2]} - normCenter) * normScale;
    const filament::math::double3 targetNorm =
        (filament::math::double3{req.camera.target[0], req.camera.target[1], req.camera.target[2]} - normCenter) * normScale;
    const filament::math::double3 upVec{req.camera.up[0], req.camera.up[1], req.camera.up[2]};

    const double aspect = static_cast<double>(req.width) / static_cast<double>(req.height);
    const double nearNorm = std::max(1e-4, req.camera.nearPlane * normScale);
    const double farNorm = std::max(nearNorm * 10.0, req.camera.farPlane * normScale);

    if (req.camera.orthographic) {
        impl_->camera->setProjection(
            filament::Camera::Projection::ORTHO,
            req.camera.orthoLeft * normScale,
            req.camera.orthoRight * normScale,
            req.camera.orthoBottom * normScale,
            req.camera.orthoTop * normScale,
            nearNorm,
            farNorm);
    } else {
        impl_->camera->setProjection(
            req.camera.fovDegrees,
            aspect,
            nearNorm,
            farNorm,
            filament::Camera::Fov::VERTICAL);
    }
    impl_->camera->lookAt(eyeNorm, targetNorm, upVec);
    impl_->camera->setExposure(
        static_cast<float>(req.camera.exposureAperture),
        static_cast<float>(req.camera.exposureShutterSpeed),
        static_cast<float>(req.camera.exposureIso));

    // 4. Upload / Reuse Cached ART Textures (evict only if cache grows large and never drop current frame's hits)
    if (impl_->textureCache.size() > 256) {
        bool anyZeroBytes = false;
        for (const auto& t : req.textures) {
            if (t.rgbaBytes.empty() && t.floatPixels.empty()) {
                anyZeroBytes = true;
                break;
            }
        }
        if (!anyZeroBytes) {
            for (auto& [k, tex] : impl_->textureCache) {
                if (tex != nullptr) impl_->engine->destroy(tex);
            }
            impl_->textureCache.clear();
        }
    }
    struct TempTex {
        filament::Texture* tex{nullptr};
        filament::TextureSampler sampler{};
    };
    std::vector<TempTex> tempTextures;
    tempTextures.reserve(req.textures.size());
    for (const auto& t : req.textures) {
        const std::uint64_t key = hashTextureInput(t);
        auto it = impl_->textureCache.find(key);
        filament::Texture* texPtr = nullptr;
        if (it != impl_->textureCache.end()) {
            texPtr = it->second;
        } else {
            texPtr = uploadTextureInput(impl_->engine, t);
            impl_->textureCache.emplace(key, texPtr);
        }
        TempTex tt{};
        tt.tex = texPtr;
        tt.sampler = filament::TextureSampler(
            t.minFilter == 1 ? filament::TextureSampler::MinFilter::NEAREST
                             : filament::TextureSampler::MinFilter::LINEAR,
            t.magFilter == 1 ? filament::TextureSampler::MagFilter::NEAREST
                             : filament::TextureSampler::MagFilter::LINEAR,
            toWrapMode(t.wrapU),
            toWrapMode(t.wrapV),
            filament::TextureSampler::WrapMode::CLAMP_TO_EDGE);
        tempTextures.push_back(tt);
    }
    const filament::TextureSampler defaultSampler(
        filament::TextureSampler::MinFilter::LINEAR,
        filament::TextureSampler::MagFilter::LINEAR);

    // 5. Spawn Lights (Directional, Point, Spot with f64->f32 normalization)
    auto& em = utils::EntityManager::get();
    std::vector<utils::Entity> tempLights;
    bool anyShadowLight = false;
    if (req.lights.empty()) {
        utils::Entity sun = em.create();
        const filament::math::float3 dir = normalize(filament::math::float3{
            static_cast<float>(req.sunDirection[0]),
            static_cast<float>(req.sunDirection[1]),
            static_cast<float>(req.sunDirection[2])});
        filament::LightManager::Builder(filament::LightManager::Type::DIRECTIONAL)
            .color({req.sunColor[0], req.sunColor[1], req.sunColor[2]})
            .intensity(req.sunIntensity)
            .direction(dir)
            .castShadows(false)
            .build(*impl_->engine, sun);
        impl_->scene->addEntity(sun);
        tempLights.push_back(sun);
    } else {
        tempLights.reserve(req.lights.size());
        for (const auto& l : req.lights) {
            if (l.castShadows) {
                anyShadowLight = true;
            }
            utils::Entity le = em.create();
            auto type = filament::LightManager::Type::DIRECTIONAL;
            if (l.kind == 1) type = filament::LightManager::Type::POINT;
            else if (l.kind == 2) type = filament::LightManager::Type::SPOT;

            const bool isPositional = (l.kind == 1 || l.kind == 2);
            const filament::math::double3 posNorm = l.studioSpace
                ? filament::math::double3{l.position[0], l.position[1], l.position[2]}
                : (filament::math::double3{l.position[0], l.position[1], l.position[2]} - normCenter) * normScale;
            const filament::math::float3 fPos{
                static_cast<float>(posNorm.x),
                static_cast<float>(posNorm.y),
                static_cast<float>(posNorm.z)};
            const filament::math::float3 fDir = normalize(filament::math::float3{
                static_cast<float>(l.direction[0]),
                static_cast<float>(l.direction[1]),
                static_cast<float>(l.direction[2])});
            const double falloffNorm = l.studioSpace
                ? l.falloff
                : (l.falloff * normScale);
            // Filament Point/Spot lights obey inverse-square law E ~ I / d^2.
            // Scaling world distances by normScale requires scaling intensity by normScale^2.
            const double intensityNorm = (isPositional && !l.studioSpace)
                ? static_cast<double>(l.intensity) * (normScale * normScale)
                : static_cast<double>(l.intensity);

            filament::LightManager::Builder builder(type);
            builder.color({l.color[0], l.color[1], l.color[2]})
                .intensity(static_cast<float>(intensityNorm))
                .position(fPos)
                .direction(fDir)
                .falloff(static_cast<float>(std::max(0.01, falloffNorm)))
                .castShadows(l.castShadows);
            if (l.kind == 2) {
                builder.spotLightCone(l.spotInnerConeRad, l.spotOuterConeRad);
            }
            builder.build(*impl_->engine, le);
            impl_->scene->addEntity(le);
            tempLights.push_back(le);
        }
    }
    impl_->view->setShadowingEnabled(anyShadowLight);

    // 6. Build / Reuse Cached GPU Meshes + Mounted MaterialInstances + TransformManager
    if (impl_->meshCache.size() > 128) {
        for (auto& [k, mc] : impl_->meshCache) {
            if (mc.vb != nullptr) impl_->engine->destroy(mc.vb);
            if (mc.ib != nullptr) impl_->engine->destroy(mc.ib);
        }
        impl_->meshCache.clear();
    }
    struct TempMesh {
        utils::Entity entity{};
        filament::MaterialInstance* mi{nullptr};
    };
    std::vector<TempMesh> tempMeshes;
    tempMeshes.reserve(req.meshes.size());
    auto& tcm = impl_->engine->getTransformManager();

    for (const auto& mesh : req.meshes) {
        if (mesh.positions == nullptr || mesh.vertexCount == 0 ||
            mesh.indices == nullptr || mesh.indexCount < 3) {
            continue;
        }

        const std::uint64_t meshKey = hashMeshGeometry(mesh);
        CachedMeshEntry cached{};
        if (auto mit = impl_->meshCache.find(meshKey); mit != impl_->meshCache.end()) {
            cached = mit->second;
        } else {
            filament::math::double3 lmin{
                std::numeric_limits<double>::infinity(),
                std::numeric_limits<double>::infinity(),
                std::numeric_limits<double>::infinity()};
            filament::math::double3 lmax{
                -std::numeric_limits<double>::infinity(),
                -std::numeric_limits<double>::infinity(),
                -std::numeric_limits<double>::infinity()};
            for (std::size_t i = 0; i < mesh.vertexCount; ++i) {
                lmin.x = std::min(lmin.x, mesh.positions[i * 3 + 0]);
                lmin.y = std::min(lmin.y, mesh.positions[i * 3 + 1]);
                lmin.z = std::min(lmin.z, mesh.positions[i * 3 + 2]);
                lmax.x = std::max(lmax.x, mesh.positions[i * 3 + 0]);
                lmax.y = std::max(lmax.y, mesh.positions[i * 3 + 1]);
                lmax.z = std::max(lmax.z, mesh.positions[i * 3 + 2]);
            }
            const filament::math::double3 lCenter = 0.5 * (lmin + lmax);
            const filament::math::double3 lHalf = 0.5 * (lmax - lmin);
            const double lScale = 1.0 / std::max({lHalf.x, lHalf.y, lHalf.z, 1e-12});

            auto* posData = new std::vector<filament::math::float3>();
            auto* tanData = new std::vector<filament::math::quatf>();
            auto* uv0Data = new std::vector<filament::math::float2>();
            auto* uv1Data = new std::vector<filament::math::float2>();
            auto* idxData = new std::vector<std::uint32_t>();

            auto emitVertex = [&](std::size_t srcIdx, const filament::math::double3& nDouble) {
                const filament::math::double3 lpRaw{
                    mesh.positions[srcIdx * 3 + 0],
                    mesh.positions[srcIdx * 3 + 1],
                    mesh.positions[srcIdx * 3 + 2]};
                const filament::math::double3 lpRel = lpRaw - lCenter;
                const filament::math::float3 fp{
                    static_cast<float>(lpRel.x),
                    static_cast<float>(lpRel.y),
                    static_cast<float>(lpRel.z)};
                posData->push_back(fp);

                const filament::math::float3 fn{
                    static_cast<float>(nDouble.x),
                    static_cast<float>(nDouble.y),
                    static_cast<float>(nDouble.z)};
                const filament::math::float3 ref =
                    std::abs(fn.y) < 0.9999f ? filament::math::float3{0.0f, 1.0f, 0.0f}
                                             : filament::math::float3{1.0f, 0.0f, 0.0f};
                const filament::math::float3 tangent = normalize(cross(ref, fn));
                const filament::math::float3 bitangent = cross(fn, tangent);
                tanData->push_back(filament::math::mat3f::packTangentFrame(
                    filament::math::mat3f{tangent, bitangent, fn}, sizeof(float)));

                const auto lpNorm = lpRel * lScale;
                if (mesh.uvs != nullptr) {
                    uv0Data->push_back({mesh.uvs[srcIdx * 2 + 0], mesh.uvs[srcIdx * 2 + 1]});
                } else {
                    uv0Data->push_back({static_cast<float>(lpNorm.x), static_cast<float>(lpNorm.y)});
                }
                uv1Data->push_back({static_cast<float>(lpNorm.z), 0.0f});
            };

            if (mesh.normals != nullptr) {
                posData->reserve(mesh.vertexCount);
                tanData->reserve(mesh.vertexCount);
                uv0Data->reserve(mesh.vertexCount);
                uv1Data->reserve(mesh.vertexCount);
                idxData->assign(mesh.indices, mesh.indices + mesh.indexCount);
                for (std::size_t i = 0; i < mesh.vertexCount; ++i) {
                    const filament::math::double3 nLocal{
                        mesh.normals[i * 3 + 0],
                        mesh.normals[i * 3 + 1],
                        mesh.normals[i * 3 + 2]};
                    const double len = length(nLocal);
                    const auto nNorm = len > 1e-12 ? (nLocal / len) : filament::math::double3{0.0, 1.0, 0.0};
                    emitVertex(i, nNorm);
                }
            } else {
                // Crease-angle split (> 35 deg) preserves crisp CAD hard edges & smooth curved surfaces
                constexpr double kCosCrease = 0.8191520442889918; // cos(35 deg)
                const std::size_t triCount = mesh.indexCount / 3U;
                std::vector<filament::math::double3> faceNormals(triCount, {0.0, 1.0, 0.0});
                std::vector<std::vector<std::uint32_t>> vertFaces(mesh.vertexCount);
                for (std::size_t t = 0; t < triCount; ++t) {
                    const std::uint32_t i0 = mesh.indices[t * 3 + 0];
                    const std::uint32_t i1 = mesh.indices[t * 3 + 1];
                    const std::uint32_t i2 = mesh.indices[t * 3 + 2];
                    if (i0 >= mesh.vertexCount || i1 >= mesh.vertexCount || i2 >= mesh.vertexCount) {
                        continue;
                    }
                    const filament::math::double3 p0{mesh.positions[i0 * 3], mesh.positions[i0 * 3 + 1], mesh.positions[i0 * 3 + 2]};
                    const filament::math::double3 p1{mesh.positions[i1 * 3], mesh.positions[i1 * 3 + 1], mesh.positions[i1 * 3 + 2]};
                    const filament::math::double3 p2{mesh.positions[i2 * 3], mesh.positions[i2 * 3 + 1], mesh.positions[i2 * 3 + 2]};
                    const auto cr = cross(p1 - p0, p2 - p0);
                    const double clen = length(cr);
                    faceNormals[t] = clen > 1e-12 ? (cr / clen) : filament::math::double3{0.0, 1.0, 0.0};
                    vertFaces[i0].push_back(static_cast<std::uint32_t>(t));
                    vertFaces[i1].push_back(static_cast<std::uint32_t>(t));
                    vertFaces[i2].push_back(static_cast<std::uint32_t>(t));
                }

                posData->reserve(mesh.indexCount);
                tanData->reserve(mesh.indexCount);
                uv0Data->reserve(mesh.indexCount);
                uv1Data->reserve(mesh.indexCount);
                idxData->reserve(mesh.indexCount);
                std::unordered_map<std::uint64_t, std::uint32_t> splitCache;
                splitCache.reserve(mesh.vertexCount * 2U);

                for (std::size_t t = 0; t < triCount; ++t) {
                    const auto& fnT = faceNormals[t];
                    for (std::size_t c = 0; c < 3U; ++c) {
                        const std::uint32_t v = mesh.indices[t * 3 + c];
                        if (v >= mesh.vertexCount) {
                            continue;
                        }
                        filament::math::double3 accum{0.0, 0.0, 0.0};
                        for (std::uint32_t adjT : vertFaces[v]) {
                            const auto& fnAdj = faceNormals[adjT];
                            if (dot(fnAdj, fnT) >= kCosCrease) {
                                accum += fnAdj;
                            }
                        }
                        const double alen = length(accum);
                        const auto nFinal = alen > 1e-12 ? (accum / alen) : fnT;

                        const auto qx = static_cast<std::int64_t>(std::llround(nFinal.x * 1000.0)) & 0xFFFLL;
                        const auto qy = static_cast<std::int64_t>(std::llround(nFinal.y * 1000.0)) & 0xFFFLL;
                        const auto qz = static_cast<std::int64_t>(std::llround(nFinal.z * 1000.0)) & 0xFFFLL;
                        const std::uint64_t key =
                            (static_cast<std::uint64_t>(v) << 36U) |
                            (static_cast<std::uint64_t>(qx) << 24U) |
                            (static_cast<std::uint64_t>(qy) << 12U) |
                            static_cast<std::uint64_t>(qz);
                        auto it = splitCache.find(key);
                        if (it != splitCache.end()) {
                            idxData->push_back(it->second);
                        } else {
                            const auto newIdx = static_cast<std::uint32_t>(posData->size());
                            emitVertex(v, nFinal);
                            splitCache.emplace(key, newIdx);
                            idxData->push_back(newIdx);
                        }
                    }
                }
            }

            filament::math::float3 bmin{
                std::numeric_limits<float>::max(),
                std::numeric_limits<float>::max(),
                std::numeric_limits<float>::max()};
            filament::math::float3 bmax{
                std::numeric_limits<float>::lowest(),
                std::numeric_limits<float>::lowest(),
                std::numeric_limits<float>::lowest()};
            for (const auto& fp : *posData) {
                bmin = min(bmin, fp);
                bmax = max(bmax, fp);
            }

            auto* vb = filament::VertexBuffer::Builder()
                           .vertexCount(static_cast<uint32_t>(posData->size()))
                           .bufferCount(4)
                           .attribute(filament::VertexAttribute::POSITION, 0,
                                      filament::VertexBuffer::AttributeType::FLOAT3, 0, sizeof(filament::math::float3))
                           .attribute(filament::VertexAttribute::TANGENTS, 1,
                                      filament::VertexBuffer::AttributeType::FLOAT4, 0, sizeof(filament::math::quatf))
                           .attribute(filament::VertexAttribute::UV0, 2,
                                      filament::VertexBuffer::AttributeType::FLOAT2, 0, sizeof(filament::math::float2))
                           .attribute(filament::VertexAttribute::UV1, 3,
                                      filament::VertexBuffer::AttributeType::FLOAT2, 0, sizeof(filament::math::float2))
                           .build(*impl_->engine);
            vb->setBufferAt(*impl_->engine, 0,
                            filament::VertexBuffer::BufferDescriptor(
                                posData->data(), posData->size() * sizeof(filament::math::float3),
                                [](void*, size_t, void* user) {
                                    delete static_cast<std::vector<filament::math::float3>*>(user);
                                },
                                posData));
            vb->setBufferAt(*impl_->engine, 1,
                            filament::VertexBuffer::BufferDescriptor(
                                tanData->data(), tanData->size() * sizeof(filament::math::quatf),
                                [](void*, size_t, void* user) {
                                    delete static_cast<std::vector<filament::math::quatf>*>(user);
                                },
                                tanData));
            vb->setBufferAt(*impl_->engine, 2,
                            filament::VertexBuffer::BufferDescriptor(
                                uv0Data->data(), uv0Data->size() * sizeof(filament::math::float2),
                                [](void*, size_t, void* user) {
                                    delete static_cast<std::vector<filament::math::float2>*>(user);
                                },
                                uv0Data));
            vb->setBufferAt(*impl_->engine, 3,
                            filament::VertexBuffer::BufferDescriptor(
                                uv1Data->data(), uv1Data->size() * sizeof(filament::math::float2),
                                [](void*, size_t, void* user) {
                                    delete static_cast<std::vector<filament::math::float2>*>(user);
                                },
                                uv1Data));

            auto* ib = filament::IndexBuffer::Builder()
                           .indexCount(static_cast<uint32_t>(idxData->size()))
                           .bufferType(filament::IndexBuffer::IndexType::UINT)
                           .build(*impl_->engine);
            ib->setBuffer(*impl_->engine,
                          filament::IndexBuffer::BufferDescriptor(
                              idxData->data(), idxData->size() * sizeof(std::uint32_t),
                              [](void*, size_t, void* user) {
                                  delete static_cast<std::vector<std::uint32_t>*>(user);
                              },
                              idxData));

            cached.vb = vb;
            cached.ib = ib;
            cached.localCenter = lCenter;
            cached.boxCenter = 0.5f * (bmin + bmax);
            cached.boxHalf = max(0.5f * (bmax - bmin), filament::math::float3{1e-4f});
            impl_->meshCache.emplace(meshKey, cached);
        }

        auto* mi = impl_->pbrMaterial->createInstance();
        const auto& mat = mesh.material;
        mi->setParameter("baseColor", filament::math::float4{
                                          mat.baseColor[0], mat.baseColor[1],
                                          mat.baseColor[2], mat.baseColor[3]});
        mi->setParameter("metallic", mat.metallic);
        mi->setParameter("roughness", mat.roughness);
        mi->setParameter("reflectance", mat.reflectance);
        mi->setParameter("clearCoat", mat.clearCoat);
        mi->setParameter("clearCoatRoughness", mat.clearCoatRoughness);
        mi->setParameter("sheenColor", filament::math::float3{
                                           mat.sheenColor[0], mat.sheenColor[1], mat.sheenColor[2]});
        mi->setParameter("sheenRoughness", mat.sheenRoughness);
        mi->setParameter("anisotropy", mat.anisotropy);
        mi->setParameter("anisotropyDirection", filament::math::float3{
                                                    mat.anisotropyDirection[0],
                                                    mat.anisotropyDirection[1],
                                                    mat.anisotropyDirection[2]});
        mi->setParameter("emissiveFactor", filament::math::float4{
                                               mat.emissive[0], mat.emissive[1],
                                               mat.emissive[2], mat.emissiveIntensity});
        mi->setParameter("normalScale", mat.normalScale);
        mi->setParameter("uvScale", filament::math::float2{mat.uvScaleX, mat.uvScaleY});
        mi->setParameter("uvOffset", filament::math::float2{mat.uvOffsetX, mat.uvOffsetY});
        mi->setParameter("uvRotCosSin", filament::math::float2{
                                            std::cos(mat.uvRotationRad),
                                            std::sin(mat.uvRotationRad)});
        mi->setParameter("mappingMode", static_cast<std::int32_t>(mat.mappingMode));
        mi->setParameter("triplanarSharpness", std::max(0.5f, mat.triplanarSharpness));

        auto bindTex = [&](const char* paramName, std::int32_t idx, filament::Texture* fallback) -> std::int32_t {
            if (idx >= 0 && static_cast<std::size_t>(idx) < tempTextures.size()) {
                mi->setParameter(paramName, tempTextures[idx].tex, tempTextures[idx].sampler);
                return 1;
            }
            mi->setParameter(paramName, fallback, defaultSampler);
            return 0;
        };

        const int hasBc = bindTex("baseColorMap", mat.baseColorMapIdx, impl_->dummyWhiteTex);
        const int hasNm = bindTex("normalMap", mat.normalMapIdx, impl_->dummyNormalTex);
        const int hasMr = bindTex("mrMap", mat.metallicRoughnessMapIdx, impl_->dummyWhiteTex);
        const int hasAo = bindTex("aoMap", mat.aoMapIdx, impl_->dummyWhiteTex);
        const int hasEm = bindTex("emissiveMap", mat.emissiveMapIdx, impl_->dummyWhiteTex);
        mi->setParameter("hasMaps", filament::math::int4{hasBc, hasNm, hasMr, hasAo});
        mi->setParameter("hasEmissiveMap", hasEm);

        utils::Entity ent = em.create();
        filament::RenderableManager::Builder(1)
            .boundingBox({cached.boxCenter, cached.boxHalf})
            .material(0, mi)
            .geometry(0, filament::RenderableManager::PrimitiveType::TRIANGLES, cached.vb, cached.ib)
            .culling(false)
            .castShadows(mesh.castShadows)
            .receiveShadows(mesh.receiveShadows)
            .build(*impl_->engine, ent);

        const filament::math::mat4 modelD(
            filament::math::double4{mesh.modelCols[0], mesh.modelCols[1], mesh.modelCols[2], mesh.modelCols[3]},
            filament::math::double4{mesh.modelCols[4], mesh.modelCols[5], mesh.modelCols[6], mesh.modelCols[7]},
            filament::math::double4{mesh.modelCols[8], mesh.modelCols[9], mesh.modelCols[10], mesh.modelCols[11]},
            filament::math::double4{mesh.modelCols[12], mesh.modelCols[13], mesh.modelCols[14], mesh.modelCols[15]});
        const filament::math::mat4 normXform =
            filament::math::mat4::scaling(normScale) *
            filament::math::mat4::translation(-normCenter) *
            modelD *
            filament::math::mat4::translation(cached.localCenter);
        const filament::math::mat4f normXformF(normXform);
        auto ti = tcm.getInstance(ent);
        if (!ti.isValid()) {
            tcm.create(ent, filament::TransformManager::Instance{}, normXformF);
        } else {
            tcm.setTransform(ti, normXformF);
        }

        impl_->scene->addEntity(ent);
        tempMeshes.push_back({ent, mi});
    }

    // 7. Render into external SwapChain wrapping target VkImage
    ExternalSwapChainTarget targetDesc{
        reinterpret_cast<VkImage>(req.colorImageHandle),
        reinterpret_cast<VkImage>(req.depthImageHandle),
        req.width,
        req.height};
    filament::SwapChain* swapChain = impl_->engine->createSwapChain(&targetDesc);

    if (impl_->renderer->beginFrame(swapChain)) {
        impl_->renderer->render(impl_->view);
        impl_->renderer->endFrame();
    }
    impl_->engine->flushAndWait();

    // 8. Clean up per-frame entities & swapchain (VB/IB/Textures stay cached!)
    for (const auto& tm : tempMeshes) {
        impl_->scene->remove(tm.entity);
        impl_->engine->destroy(tm.entity);
        em.destroy(tm.entity);
        impl_->engine->destroy(tm.mi);
    }
    for (const auto& le : tempLights) {
        impl_->scene->remove(le);
        impl_->engine->destroy(le);
        em.destroy(le);
    }
    impl_->engine->destroy(swapChain);

    return norm;
}

} // namespace stucanvas::graphics::filament_bridge
