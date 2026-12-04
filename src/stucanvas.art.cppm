module;

#include "cycles_graph_data.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <variant>
#include <vector>

export module stucanvas.art;

export namespace stucanvas::art {

enum class TextureFormat : std::uint8_t {
    Rgba8Srgb = 0,
    Rgba8Linear = 1,
    Float32Rgba = 2
};

enum class TextureWrap : std::uint8_t {
    Repeat = 0,
    ClampToEdge = 1,
    MirroredRepeat = 2
};

enum class TextureFilter : std::uint8_t {
    Linear = 0,
    Nearest = 1
};

enum class NormalPatternKind : std::uint8_t {
    Ripple = 0,
    Knurled = 1,
    Brushed = 2,
    HexGrid = 3
};

enum class TextureMappingMode : std::uint8_t {
    TriplanarSmart = 0,
    BoxSmart = 1,
    Cylindrical = 2,
    Spherical = 3,
    PlanarXY = 4,
    ExplicitUV = 5
};

enum class PointShape : std::uint8_t {
    Sphere = 0,
    Diamond = 1,
    Cross = 2,
    HaloSphere = 3
};

struct PointStyle {
    PointShape shape{PointShape::Sphere};
    double radius{0.06};
    std::array<float, 4> color{1.0f, 0.35f, 0.2f, 1.0f};
    std::array<float, 3> haloColor{1.0f, 0.85f, 0.4f};
    float glowIntensity{1.5f};
    bool useCustomColor{false};
    bool operator==(const PointStyle&) const = default;
};

enum class CurvePattern : std::uint8_t {
    Solid = 0,
    Dashed = 1,
    Dotted = 2
};

struct CurveStyle {
    CurvePattern pattern{CurvePattern::Solid};
    double thickness{0.02};
    double infiniteExtent{12.0};
    double dashLength{0.25};
    double gapLength{0.15};
    bool arrowHead{false};
    std::uint32_t curveSegments{48};
    bool operator==(const CurveStyle&) const = default;
};

struct PlaneStyle {
    double halfExtent{6.0};
    bool gridOverlay{true};
    std::array<float, 4> tintColor{0.25f, 0.65f, 0.95f, 0.45f};
    bool operator==(const PlaneStyle&) const = default;
};

struct TextureAsset {
    std::uint32_t id{0};
    std::uint32_t width{0};
    std::uint32_t height{0};
    TextureFormat format{TextureFormat::Rgba8Srgb};
    TextureWrap wrapU{TextureWrap::Repeat};
    TextureWrap wrapV{TextureWrap::Repeat};
    TextureFilter minFilter{TextureFilter::Linear};
    TextureFilter magFilter{TextureFilter::Linear};
    std::vector<std::uint8_t> rgbaBytes{};
    std::vector<float> floatPixels{};
    std::uint64_t contentHash{0};
};

struct MaterialNode {
    std::uint32_t id{0};
    std::array<float, 4> baseColor{0.8f, 0.8f, 0.85f, 1.0f};
    float metallic{0.0f};
    float roughness{0.45f};
    float reflectance{0.5f};
    float ambientOcclusion{1.0f};
    std::array<float, 3> emissive{0.0f, 0.0f, 0.0f};
    float emissiveIntensity{0.0f};
    float normalScale{1.0f};

    // Advanced Blender Principled BSDF lobes
    float clearCoat{0.0f};
    float clearCoatRoughness{0.05f};
    std::array<float, 3> sheenColor{0.0f, 0.0f, 0.0f};
    float sheenRoughness{0.4f};
    float anisotropy{0.0f};
    std::array<float, 3> anisotropyDirection{1.0f, 0.0f, 0.0f};
    float ior{1.5f};

    // UV Mapping node parameters
    TextureMappingMode mappingMode{TextureMappingMode::TriplanarSmart};
    float triplanarSharpness{6.0f};
    float uvScaleX{1.0f};
    float uvScaleY{1.0f};
    float uvOffsetX{0.0f};
    float uvOffsetY{0.0f};
    float uvRotationRad{0.0f};
    bool doubleSided{true};

    // Texture bindings (0 = unbound)
    std::uint32_t baseColorMapId{0};
    std::uint32_t normalMapId{0};
    std::uint32_t metallicRoughnessMapId{0}; // G=Roughness, B=Metallic
    std::uint32_t aoMapId{0};
    std::uint32_t emissiveMapId{0};

    // Dedicated styles for non-mesh GeoGebra-style geometric entities
    PointStyle pointStyle{};
    CurveStyle curveStyle{};
    PlaneStyle planeStyle{};
    bool operator==(const MaterialNode&) const = default;
};

struct FilamentMaterialNode {
    std::uint32_t id{0};
    std::array<float, 4> baseColor{0.8f, 0.8f, 0.85f, 1.0f};
    float metallic{0.0f};
    float roughness{0.45f};
    float reflectance{0.5f};
    float ambientOcclusion{1.0f};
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

    TextureMappingMode mappingMode{TextureMappingMode::TriplanarSmart};
    float triplanarSharpness{6.0f};
    float uvScaleX{1.0f};
    float uvScaleY{1.0f};
    float uvOffsetX{0.0f};
    float uvOffsetY{0.0f};
    float uvRotationRad{0.0f};
    bool doubleSided{true};

    std::uint32_t baseColorMapId{0};
    std::uint32_t normalMapId{0};
    std::uint32_t metallicRoughnessMapId{0};
    std::uint32_t aoMapId{0};
    std::uint32_t emissiveMapId{0};

    PointStyle pointStyle{};
    CurveStyle curveStyle{};
    PlaneStyle planeStyle{};

    // Filament-specific extensions
    bool castShadows{true};
    bool receiveShadows{true};
    bool operator==(const FilamentMaterialNode&) const = default;

    [[nodiscard]] MaterialNode toMaterialNode() const noexcept {
        return MaterialNode{
            id, baseColor, metallic, roughness, reflectance, ambientOcclusion,
            emissive, emissiveIntensity, normalScale, clearCoat, clearCoatRoughness,
            sheenColor, sheenRoughness, anisotropy, anisotropyDirection, ior,
            mappingMode, triplanarSharpness, uvScaleX, uvScaleY, uvOffsetX, uvOffsetY,
            uvRotationRad, doubleSided, baseColorMapId, normalMapId, metallicRoughnessMapId,
            aoMapId, emissiveMapId, pointStyle, curveStyle, planeStyle,
        };
    }

    [[nodiscard]] static FilamentMaterialNode fromMaterialNode(const MaterialNode& m) noexcept {
        return FilamentMaterialNode{
            m.id, m.baseColor, m.metallic, m.roughness, m.reflectance, m.ambientOcclusion,
            m.emissive, m.emissiveIntensity, m.normalScale, m.clearCoat, m.clearCoatRoughness,
            m.sheenColor, m.sheenRoughness, m.anisotropy, m.anisotropyDirection, m.ior,
            m.mappingMode, m.triplanarSharpness, m.uvScaleX, m.uvScaleY, m.uvOffsetX, m.uvOffsetY,
            m.uvRotationRad, m.doubleSided, m.baseColorMapId, m.normalMapId, m.metallicRoughnessMapId,
            m.aoMapId, m.emissiveMapId, m.pointStyle, m.curveStyle, m.planeStyle, true, true,
        };
    }
};

using CyclesShaderValue = cycles_graph::Value;
using CyclesShaderInput = cycles_graph::Input;
using CyclesShaderNode = cycles_graph::Node;
using CyclesShaderLink = cycles_graph::Link;
using CyclesShaderGraph = cycles_graph::Graph;

enum class CyclesDisplacementMethod : std::uint8_t {
    Bump = 0,
    True = 1,
    Both = 2
};

struct CyclesMaterialNode {
    std::uint32_t id{0};
    CyclesShaderGraph graph{};
    CyclesDisplacementMethod displacementMethod{CyclesDisplacementMethod::Bump};
    std::int32_t materialPassId{0};
    bool operator==(const CyclesMaterialNode&) const = default;
};

struct CyclesPrincipledDesc {
    std::array<float, 4> baseColor{0.8f, 0.8f, 0.85f, 1.0f};
    float metallic{0.0f};
    float roughness{0.45f};
    float reflectance{0.5f};
    float ambientOcclusion{1.0f};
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

    TextureMappingMode mappingMode{TextureMappingMode::TriplanarSmart};
    float triplanarSharpness{6.0f};
    float uvScaleX{1.0f};
    float uvScaleY{1.0f};
    float uvOffsetX{0.0f};
    float uvOffsetY{0.0f};
    float uvRotationRad{0.0f};
    bool doubleSided{true};

    std::uint32_t baseColorMapId{0};
    std::uint32_t normalMapId{0};
    std::uint32_t metallicRoughnessMapId{0};
    std::uint32_t aoMapId{0};
    std::uint32_t emissiveMapId{0};

    PointStyle pointStyle{};
    CurveStyle curveStyle{};
    PlaneStyle planeStyle{};

    // Cycles-specific extensions
    float transmissionWeight{0.0f};
    float shadowTerminatorShadingOffset{0.05f};
    float shadowTerminatorGeometryOffset{0.0f};
    float subsurfaceWeight{0.0f};
    float subsurfaceScale{0.05f};
    std::array<float, 3> subsurfaceRadius{1.0f, 0.2f, 0.1f};
    float thinFilmThicknessNm{0.0f};
    float thinFilmIor{1.33f};
    float dispersionScale{0.0f};
    float dispersionAbbeNumber{20.0f};
    float coatIor{1.5f};
    std::array<float, 3> coatTint{1.0f, 1.0f, 1.0f};
    float specularLevel{0.5f};
    std::array<float, 3> specularTint{1.0f, 1.0f, 1.0f};
    float alpha{1.0f};
    float anisotropicRotation{0.0f};
    float sheenWeight{0.0f};
    std::uint32_t bumpMapId{0};
    float bumpStrength{0.35f};
    float bumpDistance{0.02f};
    float diffuseRoughness{0.0f};
    float subsurfaceIor{1.4f};
    float subsurfaceAnisotropy{0.0f};
    bool thinWall{false};
    bool normalMapDirectX{false};
    std::uint32_t coatNormalMapId{0};
    std::uint32_t alphaMapId{0};
    [[nodiscard]] static CyclesPrincipledDesc fromMaterialNode(const MaterialNode& m) noexcept {
        CyclesPrincipledDesc out{};
        out.baseColor = m.baseColor;
        out.metallic = m.metallic;
        out.roughness = m.roughness;
        out.reflectance = m.reflectance;
        out.ambientOcclusion = m.ambientOcclusion;
        out.emissive = m.emissive;
        out.emissiveIntensity = m.emissiveIntensity;
        out.normalScale = m.normalScale;
        out.clearCoat = m.clearCoat;
        out.clearCoatRoughness = m.clearCoatRoughness;
        out.sheenColor = m.sheenColor;
        out.sheenRoughness = m.sheenRoughness;
        out.anisotropy = m.anisotropy;
        out.anisotropyDirection = m.anisotropyDirection;
        out.ior = m.ior;
        out.mappingMode = m.mappingMode;
        out.triplanarSharpness = m.triplanarSharpness;
        out.uvScaleX = m.uvScaleX;
        out.uvScaleY = m.uvScaleY;
        out.uvOffsetX = m.uvOffsetX;
        out.uvOffsetY = m.uvOffsetY;
        out.uvRotationRad = m.uvRotationRad;
        out.doubleSided = m.doubleSided;
        out.baseColorMapId = m.baseColorMapId;
        out.normalMapId = m.normalMapId;
        out.metallicRoughnessMapId = m.metallicRoughnessMapId;
        out.aoMapId = m.aoMapId;
        out.emissiveMapId = m.emissiveMapId;
        out.pointStyle = m.pointStyle;
        out.curveStyle = m.curveStyle;
        out.planeStyle = m.planeStyle;
        return out;
    }
};

enum class LightKind : std::uint8_t {
    Directional = 0,
    Point = 1,
    Spot = 2
};

struct LightNode {
    std::uint32_t id{0};
    LightKind kind{LightKind::Directional};
    std::array<double, 3> position{0.0, 5.0, 5.0};
    std::array<double, 3> direction{-0.5, -1.0, -0.6};
    std::array<float, 3> color{1.0f, 1.0f, 1.0f};
    double intensity{100000.0};
    double falloff{10.0};
    float spotInnerConeRad{0.35f};
    float spotOuterConeRad{0.65f};
    bool castShadows{false};
    bool studioSpace{false}; // true: coordinates/falloff/intensity already in normalized [-1,1] studio space
};

struct EnvironmentNode {
    std::array<float, 3> skyColor{0.25f, 0.36f, 0.55f};
    float skyAlpha{0.0f};
    std::array<float, 3> horizonColor{0.25f, 0.28f, 0.34f};
    std::array<float, 3> groundColor{0.12f, 0.11f, 0.10f};
    std::array<float, 3> ambientColor{0.35f, 0.35f, 0.38f};
    float iblIntensity{30000.0f};
    float iblRotationRad{0.0f};
    CyclesShaderGraph worldGraph{};
};

enum class VectorColorMode : std::uint8_t {
    Solid = 0,
    LinearGradientU = 1,
    LinearGradientV = 2,
    RadialGradient = 3,
};

enum class VectorPointShape : std::uint8_t {
    Circle = 0,
    Ring = 1,
    Diamond = 2,
    Cross = 3,
    TargetNode = 4,
};

enum class VectorLinePattern : std::uint8_t {
    Solid = 0,
    Dashed = 1,
    Dotted = 2,
};

enum class VectorShadingMode : std::uint8_t {
    Lit = 0,
    TwoSided = 1,
    Unlit = 2,
    Toon = 3,
};

struct VectorArtNode {
    std::array<float, 4> primaryColor{0.25f, 0.85f, 1.0f, 1.0f};
    std::array<float, 4> secondaryColor{0.95f, 0.45f, 0.90f, 1.0f};
    std::array<float, 4> accentColor{1.0f, 1.0f, 1.0f, 1.0f};
    VectorColorMode colorMode{VectorColorMode::Solid};
    VectorPointShape pointShape{VectorPointShape::Circle};
    VectorLinePattern linePattern{VectorLinePattern::Solid};
    VectorShadingMode shadingMode{VectorShadingMode::TwoSided};
    float strokeWidthPx{4.0f};
    float aaFeatherPx{1.5f};
    float glowIntensity{0.0f};
    float ringThicknessRatio{0.32f};
    float outlineWidthPx{0.0f};
    float dashPeriodPx{18.0f};
    float dashDuty{0.55f};
    float dashPhase{0.0f};
    float pulsePhase{0.0f};
    float pulseWidth{0.18f};
    float pulseIntensity{0.0f};
    bool enableLighting{true};
    float ambientStrength{0.35f};
    float diffuseStrength{0.65f};
    float specularStrength{0.25f};
    float shininess{32.0f};
    float emissiveIntensity{0.0f};
    float backlightWrap{0.35f};
    float fresnelStrength{0.25f};
    float fresnelPower{3.0f};
    float gridScale{8.0f};
    bool wireframeOverlay{false};
    bool depthTest{true};
    bool depthWrite{true};
    bool operator==(const VectorArtNode&) const = default;
};

struct CustomShaderArtNode {
    std::string slangSource{};
    bool fullModule{false}; // false -> auto-wraps float4 shadeCustom(CustomFragIn input)
    std::array<float, 8> params{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    std::array<float, 4> primaryColor{0.25f, 0.85f, 1.0f, 1.0f};
    std::array<float, 4> secondaryColor{0.95f, 0.45f, 0.90f, 1.0f};
    float timeSec{0.0f};
    bool depthTest{true};
    bool depthWrite{true};
    bool alphaBlend{true};
};

enum class CyclesVolumeMode : std::uint8_t { ArtisticPreset, NativePrincipled };
enum class CyclesVolumeDensitySource : std::uint8_t { Grid, Uniform };
enum class CyclesVolumeTemperatureSource : std::uint8_t { ConstantKelvin, GridKelvin, GridTimesScaleKelvin };
enum class CyclesVolumeEmissionSource : std::uint8_t { Uniform, DensityGrid, FlameGrid };
enum class CyclesVolumeSampling : std::uint8_t { MultipleImportance, Distance, Equiangular };
enum class CyclesVolumeInterpolation : std::uint8_t { Cubic, Linear };

struct VolumeMaterialNode {
    std::uint32_t id{0};
    std::array<float, 4> scatteringColor{0.85f, 0.87f, 0.92f, 1.0f};
    std::array<float, 3> absorptionColor{0.15f, 0.15f, 0.18f};
    float densityScale{1.5f};
    float anisotropy{0.25f};
    float emissionStrength{0.0f};
    std::array<float, 3> emissionColor{1.0f, 0.55f, 0.12f};
    float blackbodyIntensity{1.0f};
    std::array<float, 3> blackbodyTint{1.0f, 0.90f, 0.78f};
    float temperatureScaleKelvin{1400.0f};
    float stepSize{0.05f}; // Legacy artistic step size.
    CyclesVolumeMode mode{CyclesVolumeMode::ArtisticPreset};
    CyclesVolumeDensitySource densitySource{CyclesVolumeDensitySource::Grid};
    // A missing temperature grid falls back to temperatureKelvin.
    CyclesVolumeTemperatureSource temperatureSource{CyclesVolumeTemperatureSource::ConstantKelvin};
    CyclesVolumeEmissionSource emissionSource{CyclesVolumeEmissionSource::Uniform};
    CyclesVolumeSampling sampling{CyclesVolumeSampling::MultipleImportance};
    CyclesVolumeInterpolation interpolation{CyclesVolumeInterpolation::Cubic};
    bool objectSpace{true};
    float temperatureKelvin{1000.0f};
    float stepSizeMeters{0.0f}; // Native mode: zero lets Cycles use the voxel size.
    float stepRate{1.0f};
    bool operator==(const VolumeMaterialNode&) const = default;
};

using ArtPayload = std::variant<FilamentMaterialNode, CyclesMaterialNode, VolumeMaterialNode, VectorArtNode, CustomShaderArtNode>;

struct ArtMemoryStats {
    std::size_t totalSlots{0};
    std::size_t uniquePayloads{0};
    std::size_t mergedHits{0};
    std::size_t cowForks{0};
};

class ArtStore {
public:
    ArtStore();
    ~ArtStore();
    ArtStore(const ArtStore&) = delete;
    ArtStore& operator=(const ArtStore&) = delete;
    ArtStore(ArtStore&&) noexcept;
    ArtStore& operator=(ArtStore&&) noexcept;

    [[nodiscard]] std::uint32_t addTextureRgba8(std::uint32_t width,
                                                std::uint32_t height,
                                                std::vector<std::uint8_t> rgba,
                                                bool srgb = true,
                                                TextureWrap wrapU = TextureWrap::Repeat,
                                                TextureWrap wrapV = TextureWrap::Repeat,
                                                TextureFilter minFilter = TextureFilter::Linear,
                                                TextureFilter magFilter = TextureFilter::Linear);
    [[nodiscard]] std::uint32_t addTextureFloat32(std::uint32_t width,
                                                  std::uint32_t height,
                                                  std::vector<float> rgbaFloat,
                                                  TextureWrap wrapU = TextureWrap::Repeat,
                                                  TextureWrap wrapV = TextureWrap::Repeat,
                                                  TextureFilter minFilter = TextureFilter::Linear,
                                                  TextureFilter magFilter = TextureFilter::Linear);

    // Procedural texture generators
    [[nodiscard]] std::uint32_t addCheckerTexture(std::uint32_t width,
                                                  std::uint32_t height,
                                                  std::array<std::uint8_t, 4> colorA,
                                                  std::array<std::uint8_t, 4> colorB,
                                                  std::uint32_t cellsX = 8,
                                                  std::uint32_t cellsY = 8,
                                                  TextureWrap wrapU = TextureWrap::Repeat,
                                                  TextureWrap wrapV = TextureWrap::Repeat);
    [[nodiscard]] std::uint32_t addGridTexture(std::uint32_t width,
                                               std::uint32_t height,
                                               std::array<std::uint8_t, 4> bgColor,
                                               std::array<std::uint8_t, 4> lineColor,
                                               std::uint32_t cellsX = 8,
                                               std::uint32_t cellsY = 8,
                                               std::uint32_t lineWidthPx = 2,
                                               TextureWrap wrapU = TextureWrap::Repeat,
                                               TextureWrap wrapV = TextureWrap::Repeat);
    [[nodiscard]] std::uint32_t addBrushedMetalTexture(std::uint32_t width,
                                                       std::uint32_t height,
                                                       std::array<std::uint8_t, 4> baseColor,
                                                       float streakStrength = 0.22f,
                                                       TextureWrap wrapU = TextureWrap::Repeat,
                                                       TextureWrap wrapV = TextureWrap::Repeat);
    [[nodiscard]] std::uint32_t addGradientTexture(std::uint32_t width,
                                                   std::uint32_t height,
                                                   std::array<std::uint8_t, 4> colorA,
                                                   std::array<std::uint8_t, 4> colorB,
                                                   bool radial = false,
                                                   TextureWrap wrapU = TextureWrap::ClampToEdge,
                                                   TextureWrap wrapV = TextureWrap::ClampToEdge);
    [[nodiscard]] std::uint32_t addProceduralNormalMap(std::uint32_t width,
                                                       std::uint32_t height,
                                                       NormalPatternKind pattern,
                                                       float amplitude = 0.28f,
                                                       float frequency = 6.0f,
                                                       TextureWrap wrapU = TextureWrap::Repeat,
                                                       TextureWrap wrapV = TextureWrap::Repeat);
    [[nodiscard]] std::uint32_t addNoiseTexture(std::uint32_t width,
                                                std::uint32_t height,
                                                std::array<std::uint8_t, 4> colorA,
                                                std::array<std::uint8_t, 4> colorB,
                                                float scale = 6.0f,
                                                std::uint32_t octaves = 4,
                                                std::uint32_t seed = 42,
                                                TextureWrap wrapU = TextureWrap::Repeat,
                                                TextureWrap wrapV = TextureWrap::Repeat);
    [[nodiscard]] std::uint32_t addVoronoiTexture(std::uint32_t width,
                                                  std::uint32_t height,
                                                  std::array<std::uint8_t, 4> colorA,
                                                  std::array<std::uint8_t, 4> colorB,
                                                  float scale = 6.0f,
                                                  float randomness = 1.0f,
                                                  std::uint32_t seed = 42,
                                                  TextureWrap wrapU = TextureWrap::Repeat,
                                                  TextureWrap wrapV = TextureWrap::Repeat);
    [[nodiscard]] std::uint32_t addWaveTexture(std::uint32_t width,
                                               std::uint32_t height,
                                               std::array<std::uint8_t, 4> colorA,
                                               std::array<std::uint8_t, 4> colorB,
                                               float scale = 6.0f,
                                               float distortion = 2.0f,
                                               bool rings = false,
                                               TextureWrap wrapU = TextureWrap::Repeat,
                                               TextureWrap wrapV = TextureWrap::Repeat);
    [[nodiscard]] std::uint32_t addBrickTexture(std::uint32_t width,
                                                std::uint32_t height,
                                                std::array<std::uint8_t, 4> brickColor,
                                                std::array<std::uint8_t, 4> mortarColor,
                                                std::uint32_t rows = 6,
                                                std::uint32_t cols = 4,
                                                float mortarThickness = 0.06f,
                                                TextureWrap wrapU = TextureWrap::Repeat,
                                                TextureWrap wrapV = TextureWrap::Repeat);

    [[nodiscard]] std::uint32_t addMaterial(MaterialNode material);
    [[nodiscard]] std::uint32_t addFilamentMaterial(FilamentMaterialNode material);
    [[nodiscard]] std::uint32_t addCyclesMaterial(CyclesMaterialNode material);
    [[nodiscard]] std::uint32_t addVolumeMaterial(VolumeMaterialNode material);
    [[nodiscard]] std::uint32_t addVectorArt(VectorArtNode vectorArt);
    [[nodiscard]] std::uint32_t addCustomShaderArt(CustomShaderArtNode customArt);
    [[nodiscard]] std::uint32_t addArt(ArtPayload payload);
    std::uint32_t addLight(LightNode light);
    void clearLights() noexcept;
    void setEnvironment(EnvironmentNode env) noexcept;

    void bindMaterialToGeometry(std::uint32_t geometryNodeId, std::uint32_t materialId);
    [[nodiscard]] std::uint32_t boundMaterialForGeometry(std::uint32_t geometryNodeId) const noexcept;

    [[nodiscard]] const TextureAsset* findTexture(std::uint32_t id) const noexcept;
    [[nodiscard]] const MaterialNode* findMaterial(std::uint32_t id) const noexcept;
    [[nodiscard]] const FilamentMaterialNode* findFilamentMaterial(std::uint32_t id) const noexcept;
    [[nodiscard]] const CyclesMaterialNode* findCyclesMaterial(std::uint32_t id) const noexcept;
    [[nodiscard]] const VolumeMaterialNode* findVolumeMaterial(std::uint32_t id) const noexcept;
    [[nodiscard]] const VectorArtNode* findVectorArt(std::uint32_t id) const noexcept;
    [[nodiscard]] const CustomShaderArtNode* findCustomShaderArt(std::uint32_t id) const noexcept;
    [[nodiscard]] std::optional<ArtPayload> findArt(std::uint32_t id) const;
    [[nodiscard]] std::span<const LightNode> lights() const noexcept;
    [[nodiscard]] const EnvironmentNode& environment() const noexcept;

    [[nodiscard]] std::size_t textureCount() const noexcept;
    [[nodiscard]] std::size_t materialCount() const noexcept;
    [[nodiscard]] std::size_t vectorArtCount() const noexcept;
    [[nodiscard]] std::size_t lightCount() const noexcept;

    // Prototype-chain + Copy-on-Write + Content-Addressed Memory Merging
    [[nodiscard]] std::uint32_t cowFork(std::uint32_t artId);
    void cowMutate(std::uint32_t artId, const std::function<void(ArtPayload&)>& mutator);
    [[nodiscard]] std::uint32_t prototypeOf(std::uint32_t artId) const noexcept;
    [[nodiscard]] bool isCowShared(std::uint32_t artId) const noexcept;
    [[nodiscard]] ArtMemoryStats memoryStats() const noexcept;

private:
    struct Impl;
    Impl* impl_{nullptr};
};

// Material & Lighting Rig Presets
[[nodiscard]] MaterialNode makeBrushedAluminum(std::uint32_t normalMapId = 0);
[[nodiscard]] MaterialNode makeAnodizedCopper(std::uint32_t normalMapId = 0);
[[nodiscard]] MaterialNode makeCarPaint(std::array<float, 4> baseColor = {0.06f, 0.24f, 0.72f, 1.0f});
[[nodiscard]] MaterialNode makeMattePlastic(std::array<float, 4> baseColor = {0.82f, 0.22f, 0.18f, 1.0f});
[[nodiscard]] MaterialNode makeRubber(std::array<float, 4> baseColor = {0.08f, 0.08f, 0.09f, 1.0f});
[[nodiscard]] MaterialNode makeEmissiveNeon(std::array<float, 3> color = {0.15f, 0.85f, 1.0f}, float intensity = 8.0f);
[[nodiscard]] MaterialNode makeCeramic(std::array<float, 4> baseColor = {0.94f, 0.93f, 0.90f, 1.0f});

void applyThreePointStudioLighting(ArtStore& store);
void applyOutdoorSunLighting(ArtStore& store);

// Cycles & Native Volume Presets
[[nodiscard]] CyclesMaterialNode makeCyclesPrincipled(CyclesPrincipledDesc desc = {});
[[nodiscard]] CyclesMaterialNode makeCyclesGlass(std::array<float, 3> color = {0.96f, 0.99f, 1.0f},
                                                 float roughness = 0.02f,
                                                 float ior = 1.52f,
                                                 float dispersionScale = 0.0f);
[[nodiscard]] CyclesMaterialNode makeCyclesIridescent(std::array<float, 4> baseColor = {0.10f, 0.14f, 0.22f, 1.0f},
                                                      float thinFilmThicknessNm = 420.0f,
                                                      float thinFilmIor = 1.38f);
[[nodiscard]] CyclesMaterialNode makeCyclesSubsurfaceWax(std::array<float, 4> baseColor = {0.92f, 0.78f, 0.65f, 1.0f},
                                                         float subsurfaceWeight = 0.85f,
                                                         float subsurfaceScale = 0.04f);
[[nodiscard]] CyclesMaterialNode makeCyclesProceduralMarble(std::array<float, 3> veinColor = {0.18f, 0.20f, 0.24f},
                                                            std::array<float, 3> baseColor = {0.92f, 0.91f, 0.88f},
                                                            float scale = 4.5f,
                                                            float roughness = 0.18f);
[[nodiscard]] VolumeMaterialNode makeCyclesNativeSmoke(float densityScale = 1.8f,
                                                       std::array<float, 4> scatteringColor = {0.82f, 0.85f, 0.90f, 1.0f},
                                                       float anisotropy = 0.25f);
[[nodiscard]] VolumeMaterialNode makeCyclesNativeFire(float densityScale = 1.2f,
                                                      float blackbodyIntensity = 1.4f,
                                                      float temperatureScaleKelvin = 1800.0f);

// Blender-style Shader Node Graph (compiles into ArtStore TextureAssets + MaterialNode / CyclesMaterialNode)
enum class ArtShaderNodeKind : std::uint8_t {
    PrincipledBSDF = 0,
    ImageTexture = 1,
    CheckerTexture = 2,
    BrushedMetalTexture = 3,
    GradientTexture = 4,
    NormalMap = 5,
    Mapping = 6,
    ColorRamp = 7,
    MixColor = 8,
    NoiseTexture = 9,
    VoronoiTexture = 10,
    WaveTexture = 11,
    BrickTexture = 12,
    BumpMap = 13,
    HueSaturationValue = 14,
    InvertColor = 15,
    BrightnessContrast = 16,
    GlassBSDF = 17,
    EmissionShader = 18,
    SubsurfaceBSDF = 19,
    ThinFilmBSDF = 20,
    AOVOutput = 21
};

enum class ArtSocket : std::uint8_t {
    Output = 0,
    BaseColor = 1,
    Metallic = 2,
    Roughness = 3,
    ClearCoat = 4,
    Normal = 5,
    Emissive = 6,
    AO = 7,
    UV = 8,
    ColorA = 9,
    ColorB = 10,
    Factor = 11,
    Subsurface = 12,
    Transmission = 13,
    Bump = 14
};

struct ArtShaderNode {
    std::uint32_t id{0};
    ArtShaderNodeKind kind{ArtShaderNodeKind::PrincipledBSDF};
    std::array<float, 4> colorA{0.8f, 0.8f, 0.85f, 1.0f};
    std::array<float, 4> colorB{0.15f, 0.15f, 0.18f, 1.0f};
    float scalarA{1.0f};
    float scalarB{0.0f};
    float scalarC{0.0f};
    std::uint32_t integerA{8};
    std::uint32_t integerB{8};
    std::uint32_t textureId{0};
    NormalPatternKind normalPattern{NormalPatternKind::Ripple};
    std::array<float, 2> uvScale{1.0f, 1.0f};
    std::array<float, 2> uvOffset{0.0f, 0.0f};
    float uvRotationRad{0.0f};
    MaterialNode baseMaterial{};
    std::string textParam{};
};

struct ArtNodeLink {
    std::uint32_t fromNode{0};
    ArtSocket fromSocket{ArtSocket::Output};
    std::uint32_t toNode{0};
    ArtSocket toSocket{ArtSocket::BaseColor};
};

class ArtNodeGraph {
public:
    [[nodiscard]] std::uint32_t addNode(ArtShaderNode node);
    void connect(std::uint32_t fromNode, ArtSocket fromSocket,
                 std::uint32_t toNode, ArtSocket toSocket);
    [[nodiscard]] std::uint32_t compileToMaterial(ArtStore& store,
                                                  std::uint32_t bsdfNodeId,
                                                  std::uint32_t proceduralTexRes = 128) const;
    [[nodiscard]] std::uint32_t compileToCyclesMaterial(ArtStore& store, std::uint32_t shaderNodeId) const;

private:
    std::vector<ArtShaderNode> nodes_;
    std::vector<ArtNodeLink> links_;
};

} // namespace stucanvas::art
