module;

#include "designated_init_only.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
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
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<PointStyle> designatedInitOnly{};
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
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<CurveStyle> designatedInitOnly{};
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
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<PlaneStyle> designatedInitOnly{};
    double halfExtent{6.0};
    bool gridOverlay{true};
    std::array<float, 4> tintColor{0.25f, 0.65f, 0.95f, 0.45f};
    bool operator==(const PlaneStyle&) const = default;
};

struct TextureAsset {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<TextureAsset> designatedInitOnly{};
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

struct OpenPbrMaterialNode {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<OpenPbrMaterialNode> designatedInitOnly{};
    std::uint32_t id{0};

    // Base layer
    std::array<float, 4> baseColor{0.8f, 0.8f, 0.85f, 1.0f};
    float baseWeight{1.0f};
    float diffuseRoughness{0.0f};
    float metallic{0.0f};

    // Specular
    float specularWeight{1.0f};
    std::array<float, 3> specularColor{1.0f, 1.0f, 1.0f};
    float roughness{0.3f};
    float anisotropy{0.0f};
    float anisotropyRotation{0.0f};
    float ior{1.5f};

    // Coat
    float coatWeight{0.0f};
    std::array<float, 3> coatColor{1.0f, 1.0f, 1.0f};
    float coatRoughness{0.0f};
    float coatIor{1.5f};
    float coatDarkening{1.0f};

    // Fuzz
    float fuzzWeight{0.0f};
    std::array<float, 3> fuzzColor{1.0f, 1.0f, 1.0f};
    float fuzzRoughness{0.5f};

    // Subsurface
    float subsurfaceWeight{0.0f};
    std::array<float, 3> subsurfaceColor{0.8f, 0.8f, 0.8f};
    float subsurfaceRadius{1.0f};
    std::array<float, 3> subsurfaceRadiusScale{1.0f, 0.5f, 0.25f};
    float subsurfaceAnisotropy{0.0f};

    // Transmission / Volume
    float transmissionWeight{0.0f};
    std::array<float, 3> transmissionColor{1.0f, 1.0f, 1.0f};
    float transmissionDepth{0.0f};
    std::array<float, 3> transmissionScatter{0.0f, 0.0f, 0.0f};
    float transmissionAnisotropy{0.0f};
    float dispersionScale{0.0f};
    float dispersionAbbeNumber{20.0f};

    // Thin-film
    float thinFilmWeight{0.0f};
    float thinFilmThicknessNm{0.0f};
    float thinFilmIor{1.4f};

    // Emission
    float emissionLuminance{0.0f};
    std::array<float, 3> emissionColor{1.0f, 1.0f, 1.0f};

    // Surface & glTF 2.0 controls
    float opacity{1.0f};
    bool thinWalled{false};
    bool doubleSided{true};
    bool unlit{false};
    bool alphaBlend{false};
    float diffuseTransmissionWeight{0.0f};
    std::array<float, 3> diffuseTransmissionColor{1.0f, 1.0f, 1.0f};

    // Textures (0 = none)
    std::uint32_t baseColorMapId{0};
    std::uint32_t roughnessMapId{0};
    std::uint32_t metallicMapId{0};
    std::uint32_t normalMapId{0};
    std::uint32_t coatNormalMapId{0};
    std::uint32_t occlusionMapId{0};
    std::uint32_t emissiveMapId{0};
    std::uint32_t transmissionMapId{0};
    float normalScale{1.0f};
    float uvScaleX{1.0f};
    float uvScaleY{1.0f};
    float uvOffsetX{0.0f};
    float uvOffsetY{0.0f};
    float uvRotationRad{0.0f};

    // Extended OpenPBR controls aligned with Vortex OpenPbrShader.
    float coatRoughnessAnisotropy{0.0f};
    float coatAnisotropyRotation{0.0f};
    float coatNormalScale{1.0f};
    float occlusionStrength{1.0f};
    float thinFilmThicknessMinNm{0.0f};
    bool alphaMask{false};
    float alphaCutoff{0.5f};
    std::uint8_t uvSet{0};
    std::uint8_t roughnessMapChannel{1};
    std::uint8_t metallicMapChannel{2};
    std::uint32_t baseWeightMapId{0};
    std::uint32_t specularWeightMapId{0};
    std::uint32_t specularColorMapId{0};
    std::uint32_t specularAnisotropyMapId{0};
    std::uint32_t coatWeightMapId{0};
    std::uint32_t coatRoughnessMapId{0};
    std::uint32_t fuzzWeightMapId{0};
    std::uint32_t fuzzColorMapId{0};
    std::uint32_t fuzzRoughnessMapId{0};
    std::uint32_t transmissionColorMapId{0};
    std::uint32_t thinFilmWeightMapId{0};
    std::uint32_t thinFilmThicknessMapId{0};
    std::uint32_t diffuseTransmissionWeightMapId{0};
    std::uint32_t diffuseTransmissionColorMapId{0};

    // FBIP chainable modifiers (Vortex OpenPBR)
    [[nodiscard]] OpenPbrMaterialNode withBaseColor(this OpenPbrMaterialNode self, std::array<float, 4> rgba) noexcept {
        self.baseColor = rgba;
        return self;
    }
    [[nodiscard]] OpenPbrMaterialNode withMetallic(this OpenPbrMaterialNode self, float value) noexcept {
        self.metallic = value < 0.0f ? 0.0f : (value > 1.0f ? 1.0f : value);
        return self;
    }
    [[nodiscard]] OpenPbrMaterialNode withRoughness(this OpenPbrMaterialNode self, float value) noexcept {
        self.roughness = value < 0.0f ? 0.0f : (value > 1.0f ? 1.0f : value);
        return self;
    }
    [[nodiscard]] OpenPbrMaterialNode withEmissive(this OpenPbrMaterialNode self, std::array<float, 3> rgb, float luminance = 1.0f) noexcept {
        self.emissionColor = rgb;
        self.emissionLuminance = luminance > 0.0f ? luminance : 0.0f;
        return self;
    }
    [[nodiscard]] OpenPbrMaterialNode withTransmission(this OpenPbrMaterialNode self, float weight) noexcept {
        self.transmissionWeight = weight < 0.0f ? 0.0f : (weight > 1.0f ? 1.0f : weight);
        return self;
    }
    [[nodiscard]] OpenPbrMaterialNode withClearCoat(this OpenPbrMaterialNode self, float weight, float coatRough = 0.05f) noexcept {
        self.coatWeight = weight < 0.0f ? 0.0f : (weight > 1.0f ? 1.0f : weight);
        self.coatRoughness = coatRough < 0.0f ? 0.0f : (coatRough > 1.0f ? 1.0f : coatRough);
        return self;
    }
    [[nodiscard]] OpenPbrMaterialNode withOpacity(this OpenPbrMaterialNode self, float alpha) noexcept {
        const float a = alpha < 0.0f ? 0.0f : (alpha > 1.0f ? 1.0f : alpha);
        self.opacity = a;
        self.baseColor[3] = a;
        return self;
    }
    [[nodiscard]] OpenPbrMaterialNode lerpTo(this OpenPbrMaterialNode self, const OpenPbrMaterialNode& target, float t) noexcept;

    bool operator==(const OpenPbrMaterialNode&) const = default;
};

[[nodiscard]] OpenPbrMaterialNode lerpOpenPbrMaterial(const OpenPbrMaterialNode& a, const OpenPbrMaterialNode& b, float t) noexcept;

struct AnimeMaterialNode {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<AnimeMaterialNode> designatedInitOnly{};
    std::uint32_t id{0};
    std::array<float, 3> baseColor{1.0f, 1.0f, 1.0f};
    std::array<float, 3> shadowColor{0.42f, 0.38f, 0.52f};
    std::array<float, 3> deepShadowColor{0.22f, 0.19f, 0.30f};
    float threshold{0.5f};
    float opacity{1.0f};
    float shadowSoftness{0.04f};
    float deepShadowThreshold{0.22f};

    std::array<float, 3> sssColor{1.0f, 0.35f, 0.22f};
    float sssWidth{0.12f};
    float sssIntensity{0.35f};

    float metalness{0.0f};
    float roughness{0.35f};
    std::array<float, 3> specularColor{1.0f, 1.0f, 1.0f};
    float specularIntensity{0.45f};
    float specularSize{0.18f};
    float specularSoftness{0.05f};
    bool enableHairAngelRing{false};
    float hairRingShift{0.15f};
    float hairRingWidth{0.18f};

    std::array<float, 3> rimColor{0.75f, 0.88f, 1.0f};
    float rimIntensity{0.65f};
    float rimPower{3.5f};
    float rimThreshold{0.45f};
    float rimSoftness{0.08f};
    float rimLightMask{0.6f};
    std::array<float, 3> outlineColor{0.08f, 0.06f, 0.10f};
    float outlineWidth{0.18f};

    std::array<float, 3> emissionColor{0.0f, 0.0f, 0.0f};
    float emissionIntensity{0.0f};
    float giReceiveStrength{0.35f};
    bool doubleSided{false};
    std::uint32_t baseColorMapId{0};
    std::uint32_t normalMapId{0};

    // Extended Anime controls aligned with Vortex AnimeShader.
    float matcapIntensity{0.0f};
    bool alphaMask{false};
    float alphaCutoff{0.5f};
    std::uint8_t uvSet{0};
    float uvScaleX{1.0f};
    float uvScaleY{1.0f};
    float uvOffsetX{0.0f};
    float uvOffsetY{0.0f};
    float uvRotationRad{0.0f};
    std::uint32_t shadowColorMapId{0};
    std::uint32_t deepShadowColorMapId{0};
    std::uint32_t thresholdMapId{0};
    std::uint32_t metalnessMapId{0};
    std::uint32_t roughnessMapId{0};
    std::uint32_t emissionColorMapId{0};
    std::uint32_t rampTextureId{0};
    std::uint32_t sdfFaceShadowMapId{0};
    std::uint32_t matcapTextureId{0};
    std::uint32_t opacityMapId{0};

    // FBIP chainable modifiers (Vortex Anime)
    [[nodiscard]] AnimeMaterialNode withBaseColor(this AnimeMaterialNode self, std::array<float, 3> rgb) noexcept {
        self.baseColor = rgb;
        return self;
    }
    [[nodiscard]] AnimeMaterialNode withShadowColor(this AnimeMaterialNode self, std::array<float, 3> rgb) noexcept {
        self.shadowColor = rgb;
        return self;
    }
    [[nodiscard]] AnimeMaterialNode withRim(this AnimeMaterialNode self, std::array<float, 3> rgb, float intensity = 0.65f) noexcept {
        self.rimColor = rgb;
        self.rimIntensity = intensity > 0.0f ? intensity : 0.0f;
        return self;
    }
    [[nodiscard]] AnimeMaterialNode withOutline(this AnimeMaterialNode self, std::array<float, 3> rgb, float width = 0.18f) noexcept {
        self.outlineColor = rgb;
        self.outlineWidth = width > 0.0f ? width : 0.0f;
        return self;
    }
    [[nodiscard]] AnimeMaterialNode withEmission(this AnimeMaterialNode self, std::array<float, 3> rgb, float intensity = 1.0f) noexcept {
        self.emissionColor = rgb;
        self.emissionIntensity = intensity > 0.0f ? intensity : 0.0f;
        return self;
    }
    [[nodiscard]] AnimeMaterialNode withOpacity(this AnimeMaterialNode self, float alpha) noexcept {
        self.opacity = alpha < 0.0f ? 0.0f : (alpha > 1.0f ? 1.0f : alpha);
        return self;
    }
    [[nodiscard]] AnimeMaterialNode lerpTo(this AnimeMaterialNode self, const AnimeMaterialNode& target, float t) noexcept;

    bool operator==(const AnimeMaterialNode&) const = default;
};

[[nodiscard]] AnimeMaterialNode lerpAnimeMaterial(const AnimeMaterialNode& a, const AnimeMaterialNode& b, float t) noexcept;

enum class VectorColorMode : std::uint8_t {
    Solid = 0,
    LinearGradientU = 1,
    LinearGradientV = 2,
    RadialGradient = 3,
    VertexColor = 4,
    HeightY = 5,
    NormalMap = 6,
    Heatmap = 7,
    FresnelGradient = 8,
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
    MatCap = 4,
    Blueprint = 5,
    NormalDebug = 6,
    Hologram = 7,
    XRay = 8,
    Metallic = 9,
    Gooch = 10,
    Sketch = 11,
};

struct VectorArtNode {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorArtNode> designatedInitOnly{};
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
    bool contourLines{false};
    float contourSpacingMeters{0.25f};
    float contourLineWidthPx{1.2f};
    bool flatShading{false};
    bool depthTest{true};
    bool depthWrite{true};

    // FBIP chainable style modifiers
    [[nodiscard]] VectorArtNode primary(this VectorArtNode self, std::array<float, 4> rgba) noexcept {
        self.primaryColor = rgba;
        return self;
    }
    [[nodiscard]] VectorArtNode secondary(this VectorArtNode self, std::array<float, 4> rgba) noexcept {
        self.secondaryColor = rgba;
        return self;
    }
    [[nodiscard]] VectorArtNode accent(this VectorArtNode self, std::array<float, 4> rgba) noexcept {
        self.accentColor = rgba;
        return self;
    }
    [[nodiscard]] VectorArtNode colorModeOf(this VectorArtNode self, VectorColorMode mode) noexcept {
        self.colorMode = mode;
        return self;
    }
    [[nodiscard]] VectorArtNode shading(this VectorArtNode self, VectorShadingMode mode) noexcept {
        self.shadingMode = mode;
        return self;
    }
    [[nodiscard]] VectorArtNode pointShapeOf(this VectorArtNode self, VectorPointShape shape) noexcept {
        self.pointShape = shape;
        return self;
    }
    [[nodiscard]] VectorArtNode linePatternOf(this VectorArtNode self, VectorLinePattern pat) noexcept {
        self.linePattern = pat;
        return self;
    }
    [[nodiscard]] VectorArtNode strokeWidth(this VectorArtNode self, float px) noexcept {
        self.strokeWidthPx = px > 0.0f ? px : 0.0f;
        return self;
    }
    [[nodiscard]] VectorArtNode glow(this VectorArtNode self, float intensity) noexcept {
        self.glowIntensity = intensity > 0.0f ? intensity : 0.0f;
        return self;
    }
    [[nodiscard]] VectorArtNode opacity(this VectorArtNode self, float alpha) noexcept {
        const float a = alpha < 0.0f ? 0.0f : (alpha > 1.0f ? 1.0f : alpha);
        self.primaryColor[3] = a;
        self.secondaryColor[3] = a;
        return self;
    }
    [[nodiscard]] VectorArtNode emissive(this VectorArtNode self, float intensity) noexcept {
        self.emissiveIntensity = intensity > 0.0f ? intensity : 0.0f;
        return self;
    }
    [[nodiscard]] VectorArtNode lighting(this VectorArtNode self, bool enabled) noexcept {
        self.enableLighting = enabled;
        return self;
    }
    [[nodiscard]] VectorArtNode wireframe(this VectorArtNode self, bool enabled, float scale = 8.0f) noexcept {
        self.wireframeOverlay = enabled;
        self.gridScale = scale > 0.1f ? scale : 0.1f;
        return self;
    }
    [[nodiscard]] VectorArtNode contours(this VectorArtNode self, bool enabled, float spacingMeters = 0.25f, float widthPx = 1.2f) noexcept {
        self.contourLines = enabled;
        self.contourSpacingMeters = spacingMeters > 1e-4f ? spacingMeters : 1e-4f;
        self.contourLineWidthPx = widthPx > 0.25f ? widthPx : 0.25f;
        return self;
    }
    [[nodiscard]] VectorArtNode flat(this VectorArtNode self, bool enabled) noexcept {
        self.flatShading = enabled;
        return self;
    }
    [[nodiscard]] VectorArtNode dash(this VectorArtNode self, float periodPx, float duty = 0.55f, float phase = 0.0f) noexcept {
        self.linePattern = VectorLinePattern::Dashed;
        self.dashPeriodPx = periodPx > 1.0f ? periodPx : 1.0f;
        self.dashDuty = duty < 0.05f ? 0.05f : (duty > 0.95f ? 0.95f : duty);
        self.dashPhase = phase;
        return self;
    }
    [[nodiscard]] VectorArtNode pulse(this VectorArtNode self, float phase, float width = 0.18f, float intensity = 1.5f) noexcept {
        self.pulsePhase = phase;
        self.pulseWidth = width > 0.01f ? width : 0.01f;
        self.pulseIntensity = intensity > 0.0f ? intensity : 0.0f;
        return self;
    }
    [[nodiscard]] VectorArtNode fresnel(this VectorArtNode self, float strength, float power = 3.0f) noexcept {
        self.fresnelStrength = strength > 0.0f ? strength : 0.0f;
        self.fresnelPower = power > 0.2f ? power : 0.2f;
        return self;
    }
    [[nodiscard]] VectorArtNode lerpTo(this VectorArtNode self, const VectorArtNode& target, float t) noexcept;

    bool operator==(const VectorArtNode&) const = default;
};

[[nodiscard]] VectorArtNode lerpVectorArt(const VectorArtNode& a, const VectorArtNode& b, float t) noexcept;

struct CustomShaderArtNode {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<CustomShaderArtNode> designatedInitOnly{};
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

enum class VolumeKind : std::uint8_t { Homogeneous = 0, Heterogeneous = 1 };

struct VolumeMaterialNode {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VolumeMaterialNode> designatedInitOnly{};
    std::uint32_t id{0};
    VolumeKind kind{VolumeKind::Heterogeneous};
    std::array<float, 4> scatteringColorLinearRgb{0.85f, 0.87f, 0.92f, 1.0f};
    std::array<float, 3> absorptionColorLinearRgb{0.15f, 0.15f, 0.18f};
    float densityPerMeter{1.5f};
    float henyeyGreensteinG{0.25f};
    float emissionIntensityScale{0.0f};
    std::array<float, 3> emissionColorLinearRgb{1.0f, 0.55f, 0.12f};
    bool blackbodyTemperatureEnabled{false};
    float blackbodyEmissionScale{1.0f};
    float temperatureScaleKelvin{2800.0f};
    float temperatureOffsetKelvin{800.0f};
    float noiseStrength01{0.0f};
    float noiseFrequencyPerMeter{2.0f};
    std::uint32_t noiseOctaves{3};
    float heightFalloffPerMeter{0.0f};
    float baseHeightMeters{0.0f};
    float multiScatterBoostFactor{0.25f};
    float rayleighPhaseMixWeight{0.0f};

    // FBIP chainable modifiers (Vortex Volume)
    [[nodiscard]] VolumeMaterialNode withDensity(this VolumeMaterialNode self, float density) noexcept {
        self.densityPerMeter = density > 0.0f ? density : 0.0f;
        return self;
    }
    [[nodiscard]] VolumeMaterialNode withScattering(this VolumeMaterialNode self, std::array<float, 4> rgba) noexcept {
        self.scatteringColorLinearRgb = rgba;
        return self;
    }
    [[nodiscard]] VolumeMaterialNode withAbsorption(this VolumeMaterialNode self, std::array<float, 3> rgb) noexcept {
        self.absorptionColorLinearRgb = rgb;
        return self;
    }
    [[nodiscard]] VolumeMaterialNode withEmission(this VolumeMaterialNode self, std::array<float, 3> rgb, float intensity = 1.0f) noexcept {
        self.emissionColorLinearRgb = rgb;
        self.emissionIntensityScale = intensity > 0.0f ? intensity : 0.0f;
        return self;
    }
    [[nodiscard]] VolumeMaterialNode withBlackbody(this VolumeMaterialNode self, float scale, float tempScaleKelvin = 2800.0f) noexcept {
        self.blackbodyTemperatureEnabled = scale > 0.0f;
        self.blackbodyEmissionScale = scale > 0.0f ? scale : 0.0f;
        self.temperatureScaleKelvin = tempScaleKelvin > 0.0f ? tempScaleKelvin : 0.0f;
        return self;
    }
    [[nodiscard]] VolumeMaterialNode lerpTo(this VolumeMaterialNode self, const VolumeMaterialNode& target, float t) noexcept;

    bool operator==(const VolumeMaterialNode&) const = default;
};

[[nodiscard]] VolumeMaterialNode lerpVolumeMaterial(const VolumeMaterialNode& a, const VolumeMaterialNode& b, float t) noexcept;

using ArtPayload = std::variant<OpenPbrMaterialNode, AnimeMaterialNode, VolumeMaterialNode, VectorArtNode, CustomShaderArtNode>;

struct TextureRgba8Desc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<TextureRgba8Desc> designatedInitOnly{};
    std::uint32_t width{};
    std::uint32_t height{};
    std::vector<std::uint8_t> rgba{};
    bool srgb{true};
    TextureWrap wrapU{TextureWrap::Repeat};
    TextureWrap wrapV{TextureWrap::Repeat};
    TextureFilter minFilter{TextureFilter::Linear};
    TextureFilter magFilter{TextureFilter::Linear};
};

struct TextureFloat32Desc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<TextureFloat32Desc> designatedInitOnly{};
    std::uint32_t width{};
    std::uint32_t height{};
    std::vector<float> rgbaFloat{};
    TextureWrap wrapU{TextureWrap::Repeat};
    TextureWrap wrapV{TextureWrap::Repeat};
    TextureFilter minFilter{TextureFilter::Linear};
    TextureFilter magFilter{TextureFilter::Linear};
};

struct CheckerTextureDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<CheckerTextureDesc> designatedInitOnly{};
    std::uint32_t width{};
    std::uint32_t height{};
    std::array<std::uint8_t, 4> colorA{};
    std::array<std::uint8_t, 4> colorB{};
    std::uint32_t cellsX{8};
    std::uint32_t cellsY{8};
    TextureWrap wrapU{TextureWrap::Repeat};
    TextureWrap wrapV{TextureWrap::Repeat};
};

struct GridTextureDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<GridTextureDesc> designatedInitOnly{};
    std::uint32_t width{};
    std::uint32_t height{};
    std::array<std::uint8_t, 4> bgColor{};
    std::array<std::uint8_t, 4> lineColor{};
    std::uint32_t cellsX{8};
    std::uint32_t cellsY{8};
    std::uint32_t lineWidthPx{2};
    TextureWrap wrapU{TextureWrap::Repeat};
    TextureWrap wrapV{TextureWrap::Repeat};
};

struct BrushedMetalTextureDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<BrushedMetalTextureDesc> designatedInitOnly{};
    std::uint32_t width{};
    std::uint32_t height{};
    std::array<std::uint8_t, 4> baseColor{};
    float streakStrength{0.22f};
    TextureWrap wrapU{TextureWrap::Repeat};
    TextureWrap wrapV{TextureWrap::Repeat};
};

struct GradientTextureDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<GradientTextureDesc> designatedInitOnly{};
    std::uint32_t width{};
    std::uint32_t height{};
    std::array<std::uint8_t, 4> colorA{};
    std::array<std::uint8_t, 4> colorB{};
    bool radial{false};
    TextureWrap wrapU{TextureWrap::ClampToEdge};
    TextureWrap wrapV{TextureWrap::ClampToEdge};
};

struct ProceduralNormalMapDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<ProceduralNormalMapDesc> designatedInitOnly{};
    std::uint32_t width{};
    std::uint32_t height{};
    NormalPatternKind pattern{};
    float amplitude{0.28f};
    float frequency{6.0f};
    TextureWrap wrapU{TextureWrap::Repeat};
    TextureWrap wrapV{TextureWrap::Repeat};
};

struct NoiseTextureDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<NoiseTextureDesc> designatedInitOnly{};
    std::uint32_t width{};
    std::uint32_t height{};
    std::array<std::uint8_t, 4> colorA{};
    std::array<std::uint8_t, 4> colorB{};
    float scale{6.0f};
    std::uint32_t octaves{4};
    std::uint32_t seed{42};
    TextureWrap wrapU{TextureWrap::Repeat};
    TextureWrap wrapV{TextureWrap::Repeat};
};

struct VoronoiTextureDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VoronoiTextureDesc> designatedInitOnly{};
    std::uint32_t width{};
    std::uint32_t height{};
    std::array<std::uint8_t, 4> colorA{};
    std::array<std::uint8_t, 4> colorB{};
    float scale{6.0f};
    float randomness{1.0f};
    std::uint32_t seed{42};
    TextureWrap wrapU{TextureWrap::Repeat};
    TextureWrap wrapV{TextureWrap::Repeat};
};

struct WaveTextureDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<WaveTextureDesc> designatedInitOnly{};
    std::uint32_t width{};
    std::uint32_t height{};
    std::array<std::uint8_t, 4> colorA{};
    std::array<std::uint8_t, 4> colorB{};
    float scale{6.0f};
    float distortion{2.0f};
    bool rings{false};
    TextureWrap wrapU{TextureWrap::Repeat};
    TextureWrap wrapV{TextureWrap::Repeat};
};

struct BrickTextureDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<BrickTextureDesc> designatedInitOnly{};
    std::uint32_t width{};
    std::uint32_t height{};
    std::array<std::uint8_t, 4> brickColor{};
    std::array<std::uint8_t, 4> mortarColor{};
    std::uint32_t rows{6};
    std::uint32_t cols{4};
    float mortarThickness{0.06f};
    TextureWrap wrapU{TextureWrap::Repeat};
    TextureWrap wrapV{TextureWrap::Repeat};
};

class ArtStore {
public:
    ArtStore();
    ~ArtStore();
    ArtStore(const ArtStore&) = delete;
    ArtStore& operator=(const ArtStore&) = delete;
    ArtStore(ArtStore&&) noexcept;
    ArtStore& operator=(ArtStore&&) noexcept;

    [[nodiscard]] std::uint32_t addTextureRgba8(TextureRgba8Desc desc);
    [[nodiscard]] std::uint32_t addTextureFloat32(TextureFloat32Desc desc);
    [[nodiscard]] std::uint32_t addTextureCanvas(const class TextureCanvas& canvas, bool srgb = true, TextureWrap wrap = TextureWrap::Repeat);

    // Procedural texture generators
    [[nodiscard]] std::uint32_t addCheckerTexture(CheckerTextureDesc desc);
    [[nodiscard]] std::uint32_t addGridTexture(GridTextureDesc desc);
    [[nodiscard]] std::uint32_t addBrushedMetalTexture(BrushedMetalTextureDesc desc);
    [[nodiscard]] std::uint32_t addGradientTexture(GradientTextureDesc desc);
    [[nodiscard]] std::uint32_t addProceduralNormalMap(ProceduralNormalMapDesc desc);
    [[nodiscard]] std::uint32_t addNoiseTexture(NoiseTextureDesc desc);
    [[nodiscard]] std::uint32_t addVoronoiTexture(VoronoiTextureDesc desc);
    [[nodiscard]] std::uint32_t addWaveTexture(WaveTextureDesc desc);
    [[nodiscard]] std::uint32_t addBrickTexture(BrickTextureDesc desc);

    [[nodiscard]] std::uint32_t addOpenPbrMaterial(OpenPbrMaterialNode material);
    [[nodiscard]] std::uint32_t addAnimeMaterial(AnimeMaterialNode material);
    [[nodiscard]] std::uint32_t addVolumeMaterial(VolumeMaterialNode material);
    [[nodiscard]] std::uint32_t addVectorArt(VectorArtNode vectorArt);
    [[nodiscard]] std::uint32_t addCustomShaderArt(CustomShaderArtNode customArt);
    [[nodiscard]] std::uint32_t addArt(ArtPayload payload);

    void bindMaterialToGeometry(std::uint32_t geometryNodeId, std::uint32_t materialId);
    void unbindGeometry(std::uint32_t geometryNodeId);
    [[nodiscard]] std::uint32_t boundMaterialForGeometry(std::uint32_t geometryNodeId) const noexcept;
    [[nodiscard]] std::vector<std::uint32_t> boundGeometriesForArt(std::uint32_t artId) const;
    bool updateOpenPbrMaterial(std::uint32_t materialId, OpenPbrMaterialNode material);
    bool updateAnimeMaterial(std::uint32_t materialId, AnimeMaterialNode material);
    bool updateVolumeMaterial(std::uint32_t materialId, VolumeMaterialNode material);
    bool updateVectorArt(std::uint32_t artId, VectorArtNode vectorArt);
    bool updateCustomShaderArt(std::uint32_t artId, CustomShaderArtNode customArt);

    [[nodiscard]] const TextureAsset* findTexture(std::uint32_t id) const noexcept;
    [[nodiscard]] const OpenPbrMaterialNode* findOpenPbrMaterial(std::uint32_t id) const noexcept;
    [[nodiscard]] const AnimeMaterialNode* findAnimeMaterial(std::uint32_t id) const noexcept;
    [[nodiscard]] const VolumeMaterialNode* findVolumeMaterial(std::uint32_t id) const noexcept;
    [[nodiscard]] const VectorArtNode* findVectorArt(std::uint32_t id) const noexcept;
    [[nodiscard]] const CustomShaderArtNode* findCustomShaderArt(std::uint32_t id) const noexcept;
    [[nodiscard]] std::optional<ArtPayload> findArt(std::uint32_t id) const;

    [[nodiscard]] std::size_t textureCount() const noexcept;
    [[nodiscard]] std::size_t materialCount() const noexcept;
    [[nodiscard]] std::size_t vectorArtCount() const noexcept;

private:
    struct Impl;
    Impl* impl_{nullptr};
};

struct OpenPbrPrincipledDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<OpenPbrPrincipledDesc> designatedInitOnly{};
    std::array<float, 4> baseColor{0.8f, 0.8f, 0.85f, 1.0f};
    float metallic{0.0f};
    float roughness{0.35f};
    float ior{1.5f};
    float clearCoat{0.0f};
    float clearCoatRoughness{0.05f};
    float coatIor{1.5f};
    float transmissionWeight{0.0f};
    float dispersionScale{0.0f};
    float subsurfaceWeight{0.0f};
    float thinFilmThicknessNm{0.0f};
    float thinFilmIor{1.4f};
    std::array<float, 3> emissive{0.0f, 0.0f, 0.0f};
    float emissiveIntensity{0.0f};
    bool doubleSided{true};
    bool alphaBlend{false};
    std::uint32_t baseColorMapId{0};
    std::uint32_t roughnessMapId{0};
    std::uint32_t metallicMapId{0};
    std::uint32_t normalMapId{0};
    std::uint32_t emissiveMapId{0};

    // Full OpenPBR coverage (aligned with OpenPbrMaterialNode and Vortex OpenPbrShader).
    float baseWeight{1.0f};
    float diffuseRoughness{0.0f};
    float specularWeight{1.0f};
    std::array<float, 3> specularColor{1.0f, 1.0f, 1.0f};
    float anisotropy{0.0f};
    float anisotropyRotation{0.0f};
    std::array<float, 3> coatColor{1.0f, 1.0f, 1.0f};
    float coatDarkening{1.0f};
    float coatRoughnessAnisotropy{0.0f};
    float coatAnisotropyRotation{0.0f};
    float coatNormalScale{1.0f};
    float fuzzWeight{0.0f};
    std::array<float, 3> fuzzColor{1.0f, 1.0f, 1.0f};
    float fuzzRoughness{0.5f};
    std::array<float, 3> subsurfaceColor{0.8f, 0.8f, 0.8f};
    float subsurfaceRadius{1.0f};
    std::array<float, 3> subsurfaceRadiusScale{1.0f, 0.5f, 0.25f};
    float subsurfaceAnisotropy{0.0f};
    std::array<float, 3> transmissionColor{1.0f, 1.0f, 1.0f};
    float transmissionDepth{0.0f};
    std::array<float, 3> transmissionScatter{0.0f, 0.0f, 0.0f};
    float transmissionAnisotropy{0.0f};
    float dispersionAbbeNumber{20.0f};
    float thinFilmWeight{0.0f};
    float thinFilmThicknessMinNm{0.0f};
    float opacity{1.0f};
    bool thinWalled{false};
    bool unlit{false};
    float diffuseTransmissionWeight{0.0f};
    std::array<float, 3> diffuseTransmissionColor{1.0f, 1.0f, 1.0f};
    float occlusionStrength{1.0f};
    bool alphaMask{false};
    float alphaCutoff{0.5f};
    float normalScale{1.0f};
    float uvScaleX{1.0f};
    float uvScaleY{1.0f};
    float uvOffsetX{0.0f};
    float uvOffsetY{0.0f};
    float uvRotationRad{0.0f};
    std::uint8_t uvSet{0};
    std::uint8_t roughnessMapChannel{1};
    std::uint8_t metallicMapChannel{2};
    std::uint32_t transmissionMapId{0};
    std::uint32_t coatNormalMapId{0};
    std::uint32_t occlusionMapId{0};
    std::uint32_t baseWeightMapId{0};
    std::uint32_t specularWeightMapId{0};
    std::uint32_t specularColorMapId{0};
    std::uint32_t specularAnisotropyMapId{0};
    std::uint32_t coatWeightMapId{0};
    std::uint32_t coatRoughnessMapId{0};
    std::uint32_t fuzzWeightMapId{0};
    std::uint32_t fuzzColorMapId{0};
    std::uint32_t fuzzRoughnessMapId{0};
    std::uint32_t transmissionColorMapId{0};
    std::uint32_t thinFilmWeightMapId{0};
    std::uint32_t thinFilmThicknessMapId{0};
    std::uint32_t diffuseTransmissionWeightMapId{0};
    std::uint32_t diffuseTransmissionColorMapId{0};
};

struct GlassMaterialDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<GlassMaterialDesc> designatedInitOnly{};
    std::array<float, 3> color{0.96f, 0.99f, 1.0f};
    float roughness{0.02f};
    float ior{1.52f};
    float dispersionScale{0.0f};
};

struct IridescentMaterialDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<IridescentMaterialDesc> designatedInitOnly{};
    std::array<float, 4> baseColor{0.10f, 0.14f, 0.22f, 1.0f};
    float thinFilmThicknessNm{420.0f};
    float thinFilmIor{1.38f};
};

struct SubsurfaceWaxDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SubsurfaceWaxDesc> designatedInitOnly{};
    std::array<float, 4> baseColor{0.92f, 0.78f, 0.65f, 1.0f};
    float subsurfaceWeight{0.85f};
    float subsurfaceRadius{0.04f};
};

struct SmokeVolumeDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SmokeVolumeDesc> designatedInitOnly{};
    float densityPerMeter{1.8f};
    std::array<float, 4> scatteringColorLinearRgb{0.82f, 0.85f, 0.90f, 1.0f};
    float henyeyGreensteinG{0.25f};
    float rayleighPhaseMixWeight{0.0f};
    // Full VolumeMaterialNode coverage: no hidden defaults in the preset factory.
    std::array<float, 3> absorptionColorLinearRgb{0.18f, 0.19f, 0.21f};
    float emissionIntensityScale{0.0f};
    std::array<float, 3> emissionColorLinearRgb{1.0f, 0.55f, 0.12f};
    bool blackbodyTemperatureEnabled{false};
    float blackbodyEmissionScale{1.0f};
    float temperatureScaleKelvin{2800.0f};
    float temperatureOffsetKelvin{800.0f};
    float noiseStrength01{0.0f};
    float noiseFrequencyPerMeter{2.0f};
    std::uint32_t noiseOctaves{3};
    float heightFalloffPerMeter{0.0f};
    float baseHeightMeters{0.0f};
    float multiScatterBoostFactor{0.25f};
};

struct FireVolumeDesc {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<FireVolumeDesc> designatedInitOnly{};
    float densityPerMeter{1.2f};
    float blackbodyEmissionScale{1.4f};
    float temperatureScaleKelvin{1800.0f};
    std::array<float, 4> scatteringColorLinearRgb{0.55f, 0.55f, 0.58f, 1.0f};
    std::array<float, 3> absorptionColorLinearRgb{0.20f, 0.18f, 0.16f};
    float henyeyGreensteinG{0.15f};
    float rayleighPhaseMixWeight{0.0f};
    float emissionIntensityScale{0.25f};
    std::array<float, 3> emissionColorLinearRgb{1.0f, 0.48f, 0.10f};
    bool blackbodyTemperatureEnabled{true};
    float temperatureOffsetKelvin{800.0f};
    float noiseStrength01{0.0f};
    float noiseFrequencyPerMeter{2.0f};
    std::uint32_t noiseOctaves{3};
    float heightFalloffPerMeter{0.0f};
    float baseHeightMeters{0.0f};
    float multiScatterBoostFactor{0.25f};
};

// Vortex-aligned OpenPBR, Anime & Volume Presets
[[nodiscard]] OpenPbrMaterialNode makeOpenPbrMaterial(OpenPbrPrincipledDesc desc = {});
[[nodiscard]] OpenPbrMaterialNode makeGlassMaterial(GlassMaterialDesc desc = {});
[[nodiscard]] OpenPbrMaterialNode makeIridescentMaterial(IridescentMaterialDesc desc = {});
[[nodiscard]] OpenPbrMaterialNode makeSubsurfaceWaxMaterial(SubsurfaceWaxDesc desc = {});
[[nodiscard]] VolumeMaterialNode makeSmokeVolume(SmokeVolumeDesc desc = {});
[[nodiscard]] VolumeMaterialNode makeFireVolume(FireVolumeDesc desc = {});

// ============================================================================
// TextureCanvas: Generic Offscreen Procedural Texture Painter (FBIP)
// ============================================================================

class TextureCanvas {
public:
    TextureCanvas() = default;
    TextureCanvas(std::uint32_t widthPx, std::uint32_t heightPx, std::array<float, 4> clearRgba = {0.0f, 0.0f, 0.0f, 1.0f});

    [[nodiscard]] TextureCanvas fill(this TextureCanvas self, std::array<float, 4> rgba);
    [[nodiscard]] TextureCanvas fillRect(this TextureCanvas self, float xPx, float yPx, float widthPx, float heightPx, std::array<float, 4> rgba);
    [[nodiscard]] TextureCanvas strokeRect(this TextureCanvas self, float xPx, float yPx, float widthPx, float heightPx, float thicknessPx, std::array<float, 4> rgba);
    [[nodiscard]] TextureCanvas fillCircle(this TextureCanvas self, float cxPx, float cyPx, float radiusPx, std::array<float, 4> rgba);
    [[nodiscard]] TextureCanvas drawLine(this TextureCanvas self, float x0Px, float y0Px, float x1Px, float y1Px, float thicknessPx, std::array<float, 4> rgba);
    [[nodiscard]] TextureCanvas fillGradientY(this TextureCanvas self, std::array<float, 4> topRgba, std::array<float, 4> bottomRgba);
    [[nodiscard]] TextureCanvas fillNoise(this TextureCanvas self, float scale, std::uint32_t octaves, std::uint32_t seed, std::array<float, 4> lowRgba, std::array<float, 4> highRgba);
    [[nodiscard]] TextureCanvas setPixel(this TextureCanvas self, std::uint32_t x, std::uint32_t y, std::array<float, 4> rgba);

    [[nodiscard]] std::array<float, 4> sampleBilinear(float u, float v) const noexcept;
    [[nodiscard]] std::uint32_t width() const noexcept { return width_; }
    [[nodiscard]] std::uint32_t height() const noexcept { return height_; }
    [[nodiscard]] const std::vector<std::uint8_t>& rgbaBytes() const noexcept;
    [[nodiscard]] TextureRgba8Desc toRgba8Desc(bool srgb = true, TextureWrap wrap = TextureWrap::Repeat) const;

private:
    struct Storage;
    std::uint8_t* writePixel(std::uint32_t x, std::uint32_t y);
    void blendPixel(int x, int y, const std::array<float, 4>& rgba);
    std::uint32_t width_{0};
    std::uint32_t height_{0};
    std::shared_ptr<Storage> storage_{};
};

} // namespace stucanvas::art
