#pragma once

#include <cstdint>

namespace stucanvas::cycles_ipc {

constexpr std::uint32_t kIpcMagic = 0x53434359U; // "SCCY"
constexpr std::uint32_t kIpcVersion = 1U;

enum class DeviceKind : std::uint8_t {
    Auto = 0, // OptiX -> CUDA -> CPU
    OptiX = 1,
    CUDA = 2,
    CPU = 3
};

enum class LightKind : std::uint8_t {
    Directional = 0,
    Point = 1,
    Spot = 2
};

struct RenderRequestHeader {
    std::uint32_t magic{kIpcMagic};
    std::uint32_t version{kIpcVersion};
    std::uint32_t width{1280};
    std::uint32_t height{720};
    std::uint32_t samples{32};
    std::uint32_t maxBounces{6};
    std::uint8_t deviceKind{static_cast<std::uint8_t>(DeviceKind::Auto)};
    std::uint8_t useDenoise{1};
    std::uint8_t shutdown{0};
    std::uint8_t reserved{0};
    float exposure{1.0f};

    double cameraEye[3]{0.0, 2.0, 5.0};
    double cameraTarget[3]{0.0, 0.0, 0.0};
    double cameraUp[3]{0.0, 1.0, 0.0};
    double fovDegrees{40.0};

    float envSkyColor[3]{0.55f, 0.70f, 0.90f};
    float envHorizonColor[3]{0.65f, 0.72f, 0.82f};
    float envGroundColor[3]{0.22f, 0.25f, 0.30f};
    float envIblIntensity{1.0f};
    float clearColor[4]{0.07f, 0.11f, 0.19f, 1.0f};

    std::uint32_t textureCount{0};
    std::uint32_t materialCount{0};
    std::uint32_t meshCount{0};
    std::uint32_t instanceCount{0};
    std::uint32_t lightCount{0};
    std::uint32_t volumeMaterialCount{0};
    std::uint32_t volumeCount{0};

    std::uint64_t sceneMemfdBytes{0};
    std::uint64_t outputMemfdBytes{0};
};

struct TextureRecord {
    std::uint32_t width{0};
    std::uint32_t height{0};
    std::uint8_t format{0}; // 0=Rgba8Srgb, 1=Rgba8Linear, 2=Float32Rgba
    std::uint8_t pad[3]{0, 0, 0};
    std::uint64_t contentHash{0};
    std::uint64_t dataOffset{0};
    std::uint64_t dataBytes{0};
};

struct MaterialRecord {
    float baseColor[4]{0.8f, 0.8f, 0.85f, 1.0f};
    float metallic{0.0f};
    float roughness{0.4f};
    float ior{1.5f};
    float emissive[3]{0.0f, 0.0f, 0.0f};
    float emissiveIntensity{0.0f};
    float clearCoat{0.0f};
    float clearCoatRoughness{0.05f};
    float sheenColor[3]{0.0f, 0.0f, 0.0f};
    float sheenRoughness{0.4f};
    float anisotropy{0.0f};
    float normalScale{1.0f};
    float uvScale[2]{1.0f, 1.0f};
    std::int32_t baseColorTexIdx{-1};
    std::int32_t normalTexIdx{-1};
    std::int32_t mrTexIdx{-1};
};

struct MeshRecord {
    std::uint32_t vertexCount{0};
    std::uint32_t triangleCount{0};
    std::uint64_t contentHash{0};
    std::uint64_t positionsOffset{0}; // float[3 * vertexCount]
    std::uint64_t indicesOffset{0};   // uint32_t[3 * triangleCount]
};

struct InstanceRecord {
    std::uint32_t meshIdx{0};
    std::uint32_t materialIdx{0};
    float modelMatrixCols[16]{
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f};
};

struct LightRecord {
    std::uint8_t kind{0};
    std::uint8_t pad[3]{0, 0, 0};
    float position[3]{0.0f, 5.0f, 5.0f};
    float direction[3]{-0.5f, -1.0f, -0.6f};
    float color[3]{1.0f, 1.0f, 1.0f};
    float intensity{1.0f};
    float spotInnerConeRad{0.35f};
    float spotOuterConeRad{0.65f};
};

struct VolumeMaterialRecord {
    float scatteringColor[4]{0.85f, 0.87f, 0.92f, 1.0f};
    float absorptionColor[3]{0.15f, 0.15f, 0.18f};
    float densityScale{1.5f};
    float anisotropy{0.25f};
    float emissionStrength{0.0f};
    float emissionColor[3]{1.0f, 0.55f, 0.12f};
    float blackbodyIntensity{1.0f};
    float blackbodyTint[3]{1.0f, 0.90f, 0.78f};
    float temperatureScale{1400.0f};
    float stepSize{0.05f};
};

struct VolumeRecord {
    std::uint32_t width{0};
    std::uint32_t height{0};
    std::uint32_t depth{0};
    std::uint32_t volumeMaterialIdx{0};
    float boundsMin[3]{-1.0f, -1.0f, -1.0f};
    float boundsMax[3]{1.0f, 1.0f, 1.0f};
    float modelMatrixCols[16]{
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f};
    std::uint8_t hasTemperature{0};
    std::uint8_t hasFlame{0};
    std::uint8_t pad[2]{0, 0};
    std::uint64_t contentHash{0};
    std::uint64_t densityOffset{0};
    std::uint64_t temperatureOffset{0};
    std::uint64_t flameOffset{0};
};

struct RenderReply {
    std::uint32_t status{0}; // 0 = OK, non-zero = error
    std::uint32_t width{0};
    std::uint32_t height{0};
    std::uint32_t activeDeviceKind{0}; // 1=OptiX, 2=CUDA, 3=CPU
};

} // namespace stucanvas::cycles_ipc
