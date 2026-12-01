#pragma once

#include <cstdint>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct StucanvasLuisaTextureDesc {
    std::uint32_t width;
    std::uint32_t height;
    std::uint8_t format; // 0=Rgba8, 1=Float32Rgba
    std::uint8_t srgb;
    std::uint8_t wrapU;  // 0=Repeat, 1=ClampToEdge, 2=MirroredRepeat
    std::uint8_t wrapV;
    std::uint8_t filter; // 0=Nearest, 1=Linear
    std::uint64_t contentHash;
    const void* data;
    std::uint64_t dataBytes;
} StucanvasLuisaTextureDesc;

typedef struct StucanvasLuisaMaterialDesc {
    float baseColor[4];
    float metallic;
    float roughness;
    float ior;
    float emissive[3];
    float emissiveIntensity;
    float normalScale;
    float clearCoat;
    float clearCoatRoughness;
    float sheenColor[3];
    float sheenRoughness;
    float anisotropy;
    float specularTransmission;
    float diffuseTransmission;
    float specularTint;
    float sheenTint;
    float flatness;
    std::int32_t baseColorTexIdx;
    std::int32_t normalTexIdx;
    std::int32_t metallicRoughnessTexIdx;
    std::int32_t aoTexIdx;
    std::int32_t emissiveTexIdx;
    std::uint8_t surfaceModel; // 0=Disney, 1=Matte, 2=Metal, 3=Glass, 4=Plastic, 5=Mirror
    std::uint8_t thin;
    std::uint8_t remapRoughness;
    std::uint8_t doubleSided;
    std::uint8_t mappingMode; // 0=UV, 1=TriplanarSmart
    float triplanarSharpness;
    float uvScaleX;
    float uvScaleY;
    float uvOffsetX;
    float uvOffsetY;
    float uvRotationRad;
} StucanvasLuisaMaterialDesc;

typedef struct StucanvasLuisaMeshDesc {
    const float* positions; // 3 * vertexCount floats
    const float* normals;   // 3 * vertexCount floats (optional, may be nullptr)
    const float* uvs;       // 2 * vertexCount floats (optional, may be nullptr)
    const std::uint32_t* indices; // 3 * triangleCount uint32
    std::uint32_t vertexCount;
    std::uint32_t triangleCount;
} StucanvasLuisaMeshDesc;

typedef struct StucanvasLuisaInstanceDesc {
    std::uint32_t meshIndex;
    std::uint32_t materialIndex;
    float modelMatrixRowMajor[16]; // row-major 4x4 affine transform
} StucanvasLuisaInstanceDesc;

typedef struct StucanvasLuisaVolumeDesc {
    std::uint32_t width;
    std::uint32_t height;
    std::uint32_t depth;
    float boundsMin[3];
    float boundsMax[3];
    float modelMatrixRowMajor[16];
    float invModelMatrixRowMajor[16];
    const float* voxelsRgba; // 4 * width * height * depth floats (density, temp, flame, 0); nullptr if cached
    std::uint64_t contentHash;
    float scatteringColor[3];
    float absorptionColor[3];
    float densityScale;
    float anisotropy;
    float emissionStrength;
    float emissionColor[3];
    float blackbodyIntensity;
    float maxDensity;
} StucanvasLuisaVolumeDesc;

typedef struct StucanvasLuisaRenderRequest {
    std::uint32_t width;
    std::uint32_t height;
    std::uint32_t samples;
    std::uint32_t maxBounces;
    std::uint8_t denoise;
    float cameraEye[3];
    float cameraTarget[3];
    float cameraUp[3];
    float fovDeg;
    float clearColor[4];
    const StucanvasLuisaTextureDesc* textures;
    std::uint32_t textureCount;
    const StucanvasLuisaMeshDesc* meshes;
    std::uint32_t meshCount;
    const StucanvasLuisaMaterialDesc* materials;
    std::uint32_t materialCount;
    const StucanvasLuisaInstanceDesc* instances;
    std::uint32_t instanceCount;
    const StucanvasLuisaVolumeDesc* volumes;
    std::uint32_t volumeCount;
} StucanvasLuisaRenderRequest;

typedef void* (*PFN_stucanvas_luisa_create)(const char* runtimeDir);
typedef void (*PFN_stucanvas_luisa_destroy)(void* ctx);
typedef int (*PFN_stucanvas_luisa_render)(
    void* ctx,
    const StucanvasLuisaRenderRequest* req,
    std::uint8_t* outRgba8);

#ifdef __cplusplus
}
#endif
