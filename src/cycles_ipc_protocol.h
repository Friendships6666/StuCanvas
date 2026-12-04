#pragma once

#include <cstdint>

namespace stucanvas::cycles_ipc {

constexpr std::uint32_t kIpcMagic = 0x53434359U; // "SCCY"
// v4 adds outputFormat (0=Rgba8Srgb, 1=Rgba32fLinear for GPU zero-copy resolve).
// Each request includes the complete scene payload, independent of worker caches.
// v5 adds native material graphs, mesh UVs and extended surface/volume properties.
// v7 sends typed shader graphs and GPU-resolved linear render passes only.
// v8 adds independent sceneFrame, panoramic/DOF camera params, objectMaterialIndex, and alpha/float32 contract fixes.
// v9 adds MeshRecord vertexColors and named MeshAttributeRecord transport for vertex_color & attribute nodes.
constexpr std::uint32_t kIpcVersion = 9U;

constexpr std::uint32_t kStatusGpuUnavailable = 5U;

enum class DeviceKind : std::uint8_t {
    Auto = 0, // GPU only
    OptiX = 1,
    CUDA = 2,
    HIP = 4,
    OneAPI = 5
};

constexpr bool isGpuDeviceKind(std::uint32_t kind) noexcept {
    return kind == 1U || kind == 2U || kind == 4U || kind == 5U;
}

enum class LightKind : std::uint8_t {
    Directional = 0,
    Point = 1,
    Spot = 2
};

enum class RenderPassKind : std::uint8_t {
    Combined = 0,
    Normal = 1,
    Depth = 2,
    Albedo = 3,
    Emission = 4,
    AovColor = 5,
    AovValue = 6
};

constexpr std::uint32_t passComponents(std::uint8_t kind) noexcept {
    switch (static_cast<RenderPassKind>(kind)) {
    case RenderPassKind::Combined: case RenderPassKind::AovColor: return 4U;
    case RenderPassKind::Normal: case RenderPassKind::Albedo: case RenderPassKind::Emission: return 3U;
    case RenderPassKind::Depth: case RenderPassKind::AovValue: return 1U;
    }
    return 0U;
}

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
    std::uint8_t cameraOrthographic{0};
    std::uint8_t passKind{0};     // RenderPassKind
    std::uint8_t transparentFilm{0};
    std::uint8_t cameraPanoramic{0};
    std::uint8_t padOut{0};
    float exposure{1.0f};
    float sceneTime{0.0f};
    float sceneFrame{0.0f};
    float dofApertureRadius{0.0f};
    float dofFocusDistance{10.0f};
    float padCamFloat{0.0f};

    double cameraEye[3]{0.0, 2.0, 5.0};
    double cameraTarget[3]{0.0, 0.0, 0.0};
    double cameraUp[3]{0.0, 1.0, 0.0};
    double fovDegrees{40.0};
    double cameraNearPlane{0.05};
    double cameraFarPlane{1000.0};
    double orthoLeft{-5.0};
    double orthoRight{5.0};
    double orthoBottom{-5.0};
    double orthoTop{5.0};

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
    std::uint64_t worldGraphOffset{0};
    std::uint64_t worldGraphBytes{0};
    char aovName[64]{};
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
    std::uint64_t graphOffset{0};
    std::uint64_t graphBytes{0};
    std::uint8_t displacementMethod{0}; // 0=Bump, 1=True, 2=Both
    std::uint8_t pad[3]{0, 0, 0};
    std::int32_t materialPassId{0};
};

struct MeshAttributeRecord {
    char name[64]{};
    std::uint8_t kind{0}; // 0=Float (1/vert), 1=Float3 (3/vert), 2=ColorRgba (4/vert)
    std::uint8_t pad[7]{0, 0, 0, 0, 0, 0, 0};
    std::uint64_t dataOffset{0};
};

struct MeshRecord {
    std::uint32_t vertexCount{0};
    std::uint32_t triangleCount{0};
    std::uint64_t contentHash{0};
    std::uint64_t positionsOffset{0};    // float[3 * vertexCount]
    std::uint64_t indicesOffset{0};      // uint32_t[3 * triangleCount]
    std::uint64_t uvsOffset{0};          // float[2 * vertexCount], or zero when absent
    std::uint64_t vertexColorsOffset{0}; // float[4 * vertexCount], or zero when absent
    std::uint64_t attributesOffset{0};   // MeshAttributeRecord[attributeCount], or zero when absent
    std::uint32_t attributeCount{0};
    std::uint32_t padMeshAttr{0};
};

struct InstanceRecord {
    std::uint32_t meshIdx{0};
    std::uint32_t materialIdx{0};
    float modelMatrixCols[16]{
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f};
    float objectColor[4]{1.0f, 1.0f, 1.0f, 1.0f};
    std::uint32_t objectPassId{0};
    float objectRandomId{0.0f};
    std::int32_t objectMaterialIndex{0};
    std::uint32_t padInstAlign{0};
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
    std::uint32_t padAlign{0};
};

static_assert(sizeof(TextureRecord) % 8 == 0, "TextureRecord must be 8-byte aligned");
static_assert(sizeof(MaterialRecord) % 8 == 0, "MaterialRecord must be 8-byte aligned");
static_assert(sizeof(MeshAttributeRecord) % 8 == 0, "MeshAttributeRecord must be 8-byte aligned");
static_assert(sizeof(MeshRecord) % 8 == 0, "MeshRecord must be 8-byte aligned");
static_assert(sizeof(InstanceRecord) % 8 == 0, "InstanceRecord must be 8-byte aligned");
static_assert(sizeof(LightRecord) % 8 == 0, "LightRecord must be 8-byte aligned");

struct VolumeMaterialRecord {
    float scatteringColor[4]{0.85f, 0.87f, 0.92f, 1.0f};
    float absorptionColor[3]{0.15f, 0.15f, 0.18f};
    float densityScale{1.5f};
    float anisotropy{0.25f};
    float emissionStrength{0.0f};
    float emissionColor[3]{1.0f, 0.55f, 0.12f};
    float blackbodyIntensity{1.0f};
    float blackbodyTint[3]{1.0f, 0.90f, 0.78f};
    float temperatureScaleKelvin{1400.0f};
    float stepSize{0.05f};
    std::uint8_t mode{0}; // 0: artistic preset; 1: native principled.
    std::uint8_t densitySource{0}; // 0: density grid; 1: uniform.
    std::uint8_t temperatureSource{0}; // 0: constant Kelvin; 1: grid Kelvin; 2: grid * scale Kelvin.
    std::uint8_t emissionSource{0}; // 0: uniform; 1: density grid; 2: flame grid.
    std::uint8_t sampling{0}; // 0: MIS; 1: distance; 2: equiangular.
    std::uint8_t interpolation{0}; // 0: cubic; 1: linear.
    std::uint8_t objectSpace{1};
    std::uint8_t padAlign{0};
    float temperatureKelvin{1000.0f};
    float stepSizeMeters{0.0f};
    float stepRate{1.0f};
};

static_assert(sizeof(VolumeMaterialRecord) % 8 == 0, "VolumeMaterialRecord must be 8-byte aligned");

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

static_assert(sizeof(VolumeRecord) % 8 == 0, "VolumeRecord must be 8-byte aligned");

struct RenderReply {
    std::uint32_t status{0}; // 0 = OK, 2 = unsupported protocol, 3 = incomplete scene, other = error
    std::uint32_t width{0};
    std::uint32_t height{0};
    std::uint32_t activeDeviceKind{0}; // A concrete GPU DeviceKind, or 0 on failure.
    std::uint32_t sessionReset{0};     // 1 if worker evicted/reset session cache
    std::uint32_t padAlign{0};
    char diagnostic[256]{};
};

} // namespace stucanvas::cycles_ipc
