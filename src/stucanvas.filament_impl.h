#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace stucanvas::graphics::filament_bridge {

struct FilamentInitInfo {
    void* instance{nullptr};
    void* physicalDevice{nullptr};
    void* device{nullptr};
    std::uint32_t graphicsQueueFamily{0};
    std::uint32_t graphicsQueueIndex{0};
    bool debugUtilsEnabled{false};
};

struct FilamentTextureInput {
    std::uint32_t width{0};
    std::uint32_t height{0};
    std::uint8_t format{0}; // 0=Rgba8Srgb, 1=Rgba8Linear, 2=Float32Rgba
    std::uint8_t wrapU{0};  // 0=Repeat, 1=ClampToEdge, 2=MirroredRepeat
    std::uint8_t wrapV{0};
    std::uint8_t minFilter{0}; // 0=Linear, 1=Nearest
    std::uint8_t magFilter{0}; // 0=Linear, 1=Nearest
    std::vector<std::uint8_t> rgbaBytes{};
    std::vector<float> floatPixels{};
    std::uint64_t contentHash{0};
};

struct FilamentMaterialInput {
    std::array<float, 4> baseColor{0.8f, 0.8f, 0.85f, 1.0f};
    float metallic{0.0f};
    float roughness{0.45f};
    float reflectance{0.5f};
    std::array<float, 3> emissive{0.0f, 0.0f, 0.0f};
    float emissiveIntensity{0.0f};
    float normalScale{1.0f};
    float clearCoat{0.0f};
    float clearCoatRoughness{0.05f};
    std::array<float, 3> sheenColor{0.0f, 0.0f, 0.0f};
    float sheenRoughness{0.4f};
    float anisotropy{0.0f};
    std::array<float, 3> anisotropyDirection{1.0f, 0.0f, 0.0f};
    float ior{1.5f};
    float uvScaleX{1.0f};
    float uvScaleY{1.0f};
    float uvOffsetX{0.0f};
    float uvOffsetY{0.0f};
    float uvRotationRad{0.0f};
    std::uint8_t mappingMode{0};
    float triplanarSharpness{6.0f};
    std::int32_t baseColorMapIdx{-1};
    std::int32_t normalMapIdx{-1};
    std::int32_t metallicRoughnessMapIdx{-1};
    std::int32_t aoMapIdx{-1};
    std::int32_t emissiveMapIdx{-1};
};

struct FilamentLightInput {
    std::uint8_t kind{0}; // 0=Directional, 1=Point, 2=Spot
    std::array<double, 3> position{0.0, 5.0, 5.0};
    std::array<double, 3> direction{-0.5, -1.0, -0.6};
    std::array<float, 3> color{1.0f, 1.0f, 1.0f};
    float intensity{100000.0f};
    double falloff{10.0};
    float spotInnerConeRad{0.35f};
    float spotOuterConeRad{0.65f};
    bool castShadows{false};
    bool studioSpace{false};
};

struct FilamentEnvironmentInput {
    std::array<float, 3> skyColor{0.25f, 0.36f, 0.55f};
    float skyAlpha{0.0f};
    std::array<float, 3> horizonColor{0.25f, 0.28f, 0.34f};
    std::array<float, 3> groundColor{0.12f, 0.11f, 0.10f};
    std::array<float, 3> ambientColor{0.35f, 0.35f, 0.38f};
    float iblIntensity{30000.0f};
    float iblRotationRad{0.0f};
};

struct FilamentMeshInput {
    const double* positions{nullptr}; // 3 * vertexCount
    std::size_t vertexCount{0};
    const double* normals{nullptr}; // optional 3 * vertexCount
    const float* uvs{nullptr};      // optional 2 * vertexCount (UV0)
    const std::uint32_t* indices{nullptr};
    std::size_t indexCount{0};
    std::array<double, 16> modelCols{}; // column-major
    FilamentMaterialInput material{};
    bool castShadows{true};
    bool receiveShadows{true};
};

struct FilamentCameraInput {
    bool orthographic{false};
    std::array<double, 3> eye{0.0, 0.0, 3.0};
    std::array<double, 3> target{0.0, 0.0, 0.0};
    std::array<double, 3> up{0.0, 1.0, 0.0};
    double fovDegrees{45.0};
    double nearPlane{0.05};
    double farPlane{1000.0};
    double orthoLeft{-1.0};
    double orthoRight{1.0};
    double orthoBottom{-1.0};
    double orthoTop{1.0};
    double exposureAperture{16.0};
    double exposureShutterSpeed{1.0 / 125.0};
    double exposureIso{100.0};
};

struct FilamentRenderRequest {
    std::uint64_t colorImageHandle{0};
    std::uint64_t depthImageHandle{0};
    std::uint32_t width{0};
    std::uint32_t height{0};
    std::uint8_t msaaSamples{1};
    bool enableGlobalNormalization{true};
    bool useLockedNormalization{false};
    std::array<double, 3> lockedCenter{0.0, 0.0, 0.0};
    double lockedScale{1.0};
    std::array<float, 4> clearColor{0.0f, 0.0f, 0.0f, 0.0f};
    std::array<double, 3> sunDirection{-0.5, -1.0, -0.6};
    std::array<float, 3> sunColor{1.0f, 1.0f, 1.0f};
    float sunIntensity{100000.0f};
    FilamentCameraInput camera{};
    FilamentEnvironmentInput environment{};
    std::vector<FilamentLightInput> lights{};
    std::vector<FilamentTextureInput> textures{};
    std::vector<FilamentMeshInput> meshes{};
};

struct FilamentNormalizationResult {
    std::array<double, 3> center{0.0, 0.0, 0.0};
    double scale{1.0};
};

class FilamentContext {
public:
    explicit FilamentContext(const FilamentInitInfo& info);
    ~FilamentContext();

    FilamentContext(const FilamentContext&) = delete;
    FilamentContext& operator=(const FilamentContext&) = delete;

    [[nodiscard]] bool hasCachedTexture(std::uint64_t contentHash) const noexcept;
    [[nodiscard]] FilamentNormalizationResult render(const FilamentRenderRequest& req);

private:
    struct Impl;
    Impl* impl_{nullptr};
};

} // namespace stucanvas::graphics::filament_bridge
