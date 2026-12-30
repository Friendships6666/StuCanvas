module;

#include "designated_init_only.h"

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

export module stucanvas.graphics;

export import stucanvas.svgx;
export import stucanvas.modeling;
export import stucanvas.art;

export namespace stucanvas::graphics {

struct GraphicsHubConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<GraphicsHubConfig> designatedInitOnly{};
    bool enableValidation{true};
    bool enableShaderBinaryCache{true};
    bool enableWindowPresentation{false};
    std::uint32_t vulkanApiVersion{0}; // 0 -> auto up to VK_API_VERSION_1_4
    std::string vortexOptixIrPath{};
    std::string cacheDirectory{};
    std::uint32_t maxFramesInFlight{8}; // TBB bounded producer-consumer pipeline depth
    std::uint8_t msaaSamples{8}; // Default 8x MSAA for all rasterizers (auto-clamped to GPU max: 1/2/4/8)
};

struct VramStats {
    std::uint64_t activeImages{0};
    std::uint64_t pooledImages{0};
    std::uint64_t activeBuffers{0};
    std::uint64_t pooledBuffers{0};
    std::uint64_t allocationCount{0};
    std::uint64_t allocationBytes{0};
    std::uint64_t validationErrors{0};
};

struct GpuImageHandle {
    std::uint32_t slot{0};
    std::uint32_t generation{0};
    std::shared_ptr<const void> owner{};

    explicit operator bool() const noexcept { return slot != 0 && owner != nullptr; }
    friend bool operator==(const GpuImageHandle& a, const GpuImageHandle& b) noexcept {
        return a.slot == b.slot && a.generation == b.generation;
    }
};

struct Vec3d {
    double x{0.0};
    double y{0.0};
    double z{0.0};
};

// Explicit 4x4 COLUMN-MAJOR matrix matching GLSL mat4.
// Storage order: cols[col * 4 + row], so translation is (cols[12], cols[13], cols[14]).
struct Mat4dColMajor {
    std::array<double, 16> cols;

    [[nodiscard]] static constexpr Mat4dColMajor identity() noexcept {
        return Mat4dColMajor{.cols = {
            1.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            0.0, 0.0, 0.0, 1.0
        }};
    }
    [[nodiscard]] constexpr double at(std::size_t row, std::size_t col) const noexcept {
        if (row >= 4U || col >= 4U) return 0.0;
        return cols[col * 4U + row];
    }
    constexpr void set(std::size_t row, std::size_t col, double value) noexcept {
        if (row >= 4U || col >= 4U) return;
        cols[col * 4U + row] = value;
    }
};

enum class CameraProjection : std::uint8_t {
    Perspective = 0,
    Orthographic = 1,
    Equirectangular = 2,
    Fisheye = 3
};

struct CameraDepthOfField3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<CameraDepthOfField3D> designatedInitOnly{};
    bool enabled{false};
    double focusDistanceMeters{1.0};
    double apertureFStop{2.8};
    std::uint32_t apertureBladeCount{0};
    double bladeRotationRad{0.0};
};

struct CameraLens3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<CameraLens3D> designatedInitOnly{};
    double focalLengthMm{50.0};
    double sensorWidthMm{36.0};
    bool physicalFovEnabled{false};
    double radialDistortionK1{0.0};
    double radialDistortionK2{0.0};
    double anamorphicSqueezeRatio{1.0};
    double vignettingStrength{0.0};
};

struct CameraMotion3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<CameraMotion3D> designatedInitOnly{};
    bool enabled{false};
    Vec3d endEyePositionMeters{0.0, 0.0, 3.0};
    Vec3d endTargetMeters{0.0, 0.0, 0.0};
    Vec3d endUpDirection{0.0, 1.0, 0.0};
    double rollingShutterFraction{0.0};
};

struct Camera3DConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<Camera3DConfig> designatedInitOnly{};
    CameraProjection projection{CameraProjection::Perspective};
    Vec3d eyePositionMeters{0.0, 0.0, 3.0};
    Vec3d targetPositionMeters{0.0, 0.0, 0.0};
    Vec3d upDirection{0.0, 1.0, 0.0};
    double verticalFovDegrees{45.0};
    double nearClipPlaneMeters{0.05};
    double farClipPlaneMeters{1000.0};
    double orthoLeftMeters{-1.0};
    double orthoRightMeters{1.0};
    double orthoBottomMeters{-1.0};
    double orthoTopMeters{1.0};
    double orthographicViewHeightMeters{2.0};
    double exposureApertureFStop{16.0};
    double exposureShutterSpeedSeconds{1.0 / 125.0};
    double exposureIsoSensitivity{100.0};
    double exposureOffsetEv{0.0};

    // Extended camera controls aligned with Vortex SceneCamera.
    CameraDepthOfField3D depthOfField{};
    CameraLens3D lens{};
    CameraMotion3D motion{};
};

// ---------------------------------------------------------------------------
// SceneSettings: global per-draw scene configuration.
// Lights, environment, integrator, denoiser, DLSS and AI generation are
// scene-global state, so they live in the Graphics draw configuration and
// never in the per-object ArtStore (Asset -> Art -> Binding model).
// Every aggregate mirrors the matching Vortex SceneSettings structure.
// ---------------------------------------------------------------------------

enum class LightKind : std::uint8_t {
    Directional = 0,
    Point = 1,
    Spot = 2,
    Area = 3,
    Laser = 4
};

enum class LightUnit : std::uint8_t {
    Radiant = 0,
    Luminous = 1,
    Nit = 2,
    EV = 3
};

enum class LightAreaShape : std::uint8_t {
    Rectangle = 0,
    Disk = 1,
    Sphere = 2,
    Cylinder = 3
};

struct SceneLight3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SceneLight3D> designatedInitOnly{};
    std::uint32_t id{0};
    LightKind kind{LightKind::Directional};
    std::array<double, 3> positionMeters{0.0, 5.0, 5.0};
    std::array<double, 3> travelDirection{-0.5, -1.0, -0.6};
    std::array<float, 3> colorLinearRgb{1.0f, 1.0f, 1.0f};
    double intensityInSelectedUnit{1.0};
    float radiusMeters{0.0f};
    float spotInnerConeRad{0.35f};
    float spotOuterConeRad{0.65f};
    std::array<float, 2> areaSizeXyMeters{1.0f, 1.0f};
    bool castShadows{true};

    // Extended light controls aligned with Vortex Light.
    LightUnit unit{LightUnit::Radiant};
    bool useColorTemperature{false};
    float temperatureKelvin{6500.0f};
    bool normalizeByAreaEnabled{true};
    std::uint32_t textureId{0};
    std::uint32_t iesId{0};
    bool misEnabled{true};
    bool visibleToCamera{true};
    bool visibleToDiffuse{true};
    bool visibleToGlossy{true};
    bool visibleToTransmission{true};
    bool visibleToVolume{true};
    std::uint32_t lightGroupAov{0};
    LightAreaShape areaShape{LightAreaShape::Rectangle};
    float areaSpreadAngleDeg{180.0f};
    float directionalAngularDiameterDeg{0.53f};
    float laserBeamRadiusMeters{0.01f};
    float laserDivergenceDeg{0.0f};
    bool useMotion{false};
    std::array<double, 3> endPositionMeters{0.0, 5.0, 5.0};
    std::array<double, 3> endTravelDirection{-0.5, -1.0, -0.6};
};

enum class EnvironmentKind : std::uint8_t {
    ConstantColor = 0,
    HdriMap = 1,
    PhysicalSky = 2,
    Procedural = 3
};

struct SceneEnvironment3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SceneEnvironment3D> designatedInitOnly{};
    EnvironmentKind kind{EnvironmentKind::ConstantColor};
    std::array<float, 3> zenithColorLinearRgb{0.25f, 0.36f, 0.55f};
    std::array<float, 3> horizonColorLinearRgb{0.25f, 0.28f, 0.34f};
    std::array<float, 3> groundColorLinearRgb{0.12f, 0.11f, 0.10f};
    float environmentIntensityScale{1.0f};
    float environmentRotationYawRad{0.0f};
    std::uint32_t hdriTextureId{0};
    float sunElevationDeg{30.0f};
    float sunAzimuthDeg{0.0f};
    float physicalSunRadianceScale{1.0f};

    // Extended environment controls aligned with Vortex SceneEnvironment.
    std::array<float, 3> tintLinearRgb{1.0f, 1.0f, 1.0f};
    float hdriUvOffsetU{0.0f};
    float hdriUvOffsetV{0.0f};
    bool hdriMisEnabled{true};
    float hdriMaxLuminanceClamp{0.0f};
    float sunAngularRadiusDeg{0.53f};
    float skyTurbidityFactor{2.2f};
    float skyOzoneAbsorptionFactor{0.35f};
    std::array<float, 3> skyGroundAlbedoLinearRgb{0.2f, 0.2f, 0.2f};
    bool analyticAtmosphereEnabled{false};
    std::array<float, 3> analyticAtmosphereScatterColorLinearRgb{1.0f, 1.0f, 1.0f};
    std::array<float, 3> analyticAtmosphereAbsorptionColorLinearRgb{0.0f, 0.0f, 0.0f};
    float analyticAtmosphereDensityPerMeter{0.0f};
    float analyticAtmosphereHenyeyGreensteinG{0.0f};
    float analyticAtmosphereHeightFalloffPerMeter{0.0f};
    float analyticAtmosphereBaseHeightMeters{0.0f};
    bool visibleToCamera{true};
    bool visibleToGlossy{true};
    bool visibleToDiffuse{true};
    bool overrideCameraBackgroundEnabled{false};
    std::array<float, 3> cameraBackgroundColorLinearRgb{0.0f, 0.0f, 0.0f};
};

enum class IntegratorKind : std::uint8_t {
    PathTracing = 0,
    DirectLighting = 1,
    DebugAlbedo = 2,
    DebugNormal = 3,
    DebugHeatmap = 4
};

enum class SamplerKind : std::uint8_t {
    Pcg = 0,
    Sobol = 1,
    Halton = 2
};

struct IntegratorBounces3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<IntegratorBounces3D> designatedInitOnly{};
    // StuCanvas keeps the historical 6-bounce default (Vortex SceneIntegrator defaults to 4).
    std::uint32_t maxTotalBounces{6};
    std::uint32_t maxDiffuseBounces{4};
    std::uint32_t maxGlossyBounces{4};
    std::uint32_t maxTransmissionBounces{4};
    std::uint32_t maxVolumeScatterBounces{2};
    std::uint32_t maxTransparentBounces{8};
};

struct IntegratorSampling3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<IntegratorSampling3D> designatedInitOnly{};
    SamplerKind sampler{SamplerKind::Sobol};
    bool adaptiveSamplingEnabled{false};
    float adaptiveRelativeErrorThreshold{0.01f};
    std::uint32_t adaptiveMinSamplesPerPixel{16};
    std::uint32_t russianRouletteStartBounce{3};
    float russianRouletteMinSurvivalProbability{0.25f};
};

struct IntegratorClamping3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<IntegratorClamping3D> designatedInitOnly{};
    float directRadianceClampMax{0.0f};
    float indirectRadianceClampMax{10.0f};
    bool reflectiveCausticsEnabled{true};
    bool refractiveCausticsEnabled{true};
    float subpixelJitterScale{1.0f};
};

struct IntegratorVolume3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<IntegratorVolume3D> designatedInitOnly{};
    float stepRateScale{1.0f};
    std::uint32_t maxIntegrationSteps{256};
    bool homogeneousAnalyticShortcutEnabled{true};
    float nullScatteringBiasingFactor{0.0f};
};

struct IntegratorAcceleration3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<IntegratorAcceleration3D> designatedInitOnly{};
    // OptiX Shader Execution Reordering: bit-identical results, ~2x faster
    // divergent stochastic rays on supported Ada/Blackwell GPUs.
    bool shaderExecutionReorderingEnabled{true};
    bool lightTreeEnabled{true};
    bool restirDiEnabled{false};
    bool restirGiEnabled{false};
    bool pathGuidingEnabled{false};
    bool neuralRadianceCacheEnabled{false};
    bool megaGeometryEnabled{false};
};

struct SceneIntegrator3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SceneIntegrator3D> designatedInitOnly{};
    IntegratorKind kind{IntegratorKind::PathTracing};
    std::uint32_t samplesPerPixel{64};
    std::uint32_t samplingRandomSeed{1337};
    bool animatedSeedPerFrame{false};
    IntegratorBounces3D bounces{};
    IntegratorSampling3D sampling{};
    IntegratorClamping3D clamping{};
    IntegratorVolume3D volume{};
    IntegratorAcceleration3D acceleration{};
};

enum class DenoiserBackend : std::uint8_t {
    None = 0,
    OptiX = 1,
    OidnCuda = 2
};

enum class OptixModelKind : std::uint8_t {
    Ldr = 0,
    Hdr = 1,
    Aov = 2,
    Temporal = 3,
    Upscale2x = 4
};

enum class OptixAlphaMode : std::uint8_t {
    Copy = 0,
    AlphaAsAov = 1,
    FullDenoisePass = 2
};

enum class OidnQuality : std::uint8_t {
    Default = 0,
    Balanced = 1,
    High = 2
};

struct DenoiserGuides3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<DenoiserGuides3D> designatedInitOnly{};
    bool albedoGuideEnabled{true};
    bool normalGuideEnabled{true};
    bool specularAlbedoGuideEnabled{false};
    bool guidePrefilterEnabled{false};
};

struct DenoiserTemporal3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<DenoiserTemporal3D> designatedInitOnly{};
    bool enabled{false};
    bool motionVectorsEnabled{true};
    bool flowTrustworthinessEnabled{false};
    bool previousOutputEnabled{true};
    float historyBlendWeight{0.2f};
};

struct DenoiserOptixSettings3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<DenoiserOptixSettings3D> designatedInitOnly{};
    OptixModelKind modelKind{OptixModelKind::Hdr};
    OptixAlphaMode alphaMode{OptixAlphaMode::Copy};
    bool denoiseAovLayersEnabled{false};
    bool upscale2xEnabled{false};
};

struct DenoiserOidnSettings3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<DenoiserOidnSettings3D> designatedInitOnly{};
    OidnQuality quality{OidnQuality::High};
    bool hdrInputEnabled{true};
    bool cleanAuxiliaryImages{true};
    float inputRadianceScale{1.0f};
};

struct SceneDenoiser3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SceneDenoiser3D> designatedInitOnly{};
    // StuCanvas enables the denoiser by default (historical DrawRequest::rayTraceDenoiseEnabledOverride = true).
    bool enabled{true};
    DenoiserBackend backend{DenoiserBackend::None};
    float denoisedOutputWeight{1.0f};
    std::uint32_t startDenoisingAfterSample{0};
    bool keepNoisyPassEnabled{false};
    DenoiserGuides3D guides{};
    DenoiserTemporal3D temporal{};
    DenoiserOptixSettings3D optix{};
    DenoiserOidnSettings3D oidn{};
};

enum class DlssMode : std::uint8_t {
    Off = 0,
    SuperResolution = 1,
    RayReconstruction = 2,
    NeuralRendering = 3,
    GuidedNeural3D = 4,
    MultiFrameGen = 5
};

enum class DlssQuality : std::uint8_t {
    DLAA = 0,
    Quality = 1,
    Balanced = 2,
    Performance = 3,
    UltraPerformance = 4,
    CustomScale = 5
};

enum class DlssPreset : std::uint8_t {
    Default = 0,
    A = 1, B = 2, C = 3, D = 4, E = 5, F = 6, J = 7, K = 8,
    L = 9, M = 10, TransformerGen2 = 11
};

enum class NeuralPrecision : std::uint8_t {
    FP16 = 0,
    BF16 = 1,
    FP8 = 2,
    INT8 = 3,
    FP4 = 4
};

enum class MultiFrameGenMode : std::uint8_t {
    Off = 0,
    X2 = 1,
    X3 = 2,
    X4 = 3,
    X6 = 4,
    Dynamic = 5
};

enum class ReflexMode : std::uint8_t {
    Off = 0,
    On = 1,
    OnPlusBoost = 2
};

struct DlssTemporalInputs3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<DlssTemporalInputs3D> designatedInitOnly{};
    float customRenderScaleFactor{1.0f};
    bool subpixelJitterEnabled{true};
    std::array<float, 2> motionVectorScaleXy{1.0f, 1.0f};
    bool depthInvertedEnabled{false};
    bool jitteredMotionVectorsEnabled{false};
};

struct DlssRayReconGuides3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<DlssRayReconGuides3D> designatedInitOnly{};
    bool outputDiffuseAlbedoEnabled{true};
    bool outputSpecularAlbedoEnabled{true};
    bool outputNormalsRoughnessEnabled{true};
    bool outputSpecularHitDistEnabled{true};
    bool outputMotionVectorsEnabled{true};
};

struct DlssControls3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<DlssControls3D> designatedInitOnly{};
    DlssPreset modelPreset{DlssPreset::Default};
    bool autoExposureEnabled{true};
    float preExposureScale{1.0f};
    bool requireVulkanInteropEnabled{false};
    bool showDebugWatermarkEnabled{false};
};

struct DlssNeuralRendering3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<DlssNeuralRendering3D> designatedInitOnly{};
    float neuralRenderingStrength{1.0f};
    bool lockGeometryEdgesEnabled{true};
    bool feedMaterialBuffersEnabled{true};
    bool temporalConsistencyEnabled{true};
    NeuralPrecision precision{NeuralPrecision::FP16};
};

struct DlssFrameGen3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<DlssFrameGen3D> designatedInitOnly{};
    MultiFrameGenMode mode{MultiFrameGenMode::Off};
    std::uint32_t targetFramesPerSecond{120};
    std::uint32_t frameSubIndex{0};
    bool opticalFlowEnabled{true};
    ReflexMode reflexMode{ReflexMode::On};
};

enum class Dlss5StylePreset : std::uint8_t {
    Default = 0,
    Cinema = 1,
    Natural = 2
};

struct Dlss3DGuidedNeural3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<Dlss3DGuidedNeural3D> designatedInitOnly{};
    // Layer 1: model & style preset
    Dlss5StylePreset style{Dlss5StylePreset::Default};
    // Layer 2: dual-core intensity sliders (high-freq structure vs low-freq tone)
    float structureIntensity{0.65f};
    float toneIntensity{0.25f};
    // Layer 3: conditioning scalars & diffusion noise feed
    float skinIntensity{0.35f};
    float automaskWeight{0.85f};
    float noiseInjectionStrength{0.15f};
    float artisticIntentLock{0.85f};
    float contactShadowBoost{0.35f};
    float microDetailSynthesis{0.45f};
    // Layer 4: two-level spatial masking (semantic AI mask + engine mask)
    bool enableSemanticAiMask{true};
    bool useObjectIdSemantics{true};
    float semanticPreservation{0.9f};
    std::uint32_t engineMaskTextureId{0};
    std::vector<std::uint32_t> bypassObjectIds{};
};

struct SceneDlss3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SceneDlss3D> designatedInitOnly{};
    bool enabled{false};
    DlssMode mode{DlssMode::Off};
    DlssQuality quality{DlssQuality::Quality};
    DlssTemporalInputs3D temporal{};
    DlssRayReconGuides3D rayReconGuides{};
    DlssControls3D controls{};
    DlssNeuralRendering3D neuralRendering{};
    DlssFrameGen3D frameGen{};
    Dlss3DGuidedNeural3D guidedNeural3d{};
};

enum class AiGenMode : std::uint8_t {
    Off = 0,
    ControlNet3D = 1,
    StyleTransfer = 2,
    NeuralUpscaleRepaint = 3
};

struct SceneAiGen3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SceneAiGen3D> designatedInitOnly{};
    bool enabled{false};
    AiGenMode mode{AiGenMode::Off};
    float denoiseStrength01{0.35f};
    float classifierFreeGuidanceScale{5.0f};
    float depthControlWeight{0.8f};
    float normalControlWeight{0.8f};
    float albedoControlWeight{0.6f};
    std::array<float, 3> styleTintLinearRgb{1.0f, 1.0f, 1.0f};
    float styleContrast{1.0f};
    std::uint32_t randomSeed{42};
    bool temporalCoherenceEnabled{true};
};

enum class AntiAliasingMode3D : std::uint8_t {
    Off = 0,
    SubpixelFis = 1,
    ModernHybrid = 2
};

enum class PixelFilterKind3D : std::uint8_t {
    Box = 0,
    Gaussian = 1,
    Mitchell = 2,
    BlackmanHarris = 3
};

struct AntiAliasingSettings3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<AntiAliasingSettings3D> designatedInitOnly{};
    AntiAliasingMode3D mode{AntiAliasingMode3D::ModernHybrid};
    PixelFilterKind3D pixelFilterKind{PixelFilterKind3D::BlackmanHarris};
    float filterWidthPixels{1.5f};
    bool blueNoiseEnabled{true};
    bool rayConesEnabled{true};
    float mipBias{0.0f};
    bool roughnessAntialiasingEnabled{true};
};

enum class ToneMapOperator : std::uint8_t {
    AgX = 0,
    ACES = 1,
    Reinhard = 2,
    Filmic = 3,
    LinearClamp = 4
};

struct PostProcessConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<PostProcessConfig> designatedInitOnly{};
    bool enabled{false};
    float exposureEv{0.0f};
    ToneMapOperator tonemap{ToneMapOperator::AgX};
    float bloomIntensity{0.0f};
    float bloomThreshold{1.0f};
    float bloomRadiusPx{16.0f};
    float glareIntensity{0.0f};
    float glareThreshold{2.0f};
    float vignetteStrength{0.0f};
    float chromaticAberration{0.0f};
    float filmGrainStrength{0.0f};
    std::uint32_t filmGrainSeed{42U};
    float contrast{1.0f};
    float saturation{1.0f};
    float temperature{0.0f};
    float tint{0.0f};

    [[nodiscard]] PostProcessConfig withExposure(this PostProcessConfig self, float ev) noexcept {
        self.enabled = true;
        self.exposureEv = ev;
        return self;
    }
    [[nodiscard]] PostProcessConfig withTonemap(this PostProcessConfig self, ToneMapOperator op) noexcept {
        self.enabled = true;
        self.tonemap = op;
        return self;
    }
    [[nodiscard]] PostProcessConfig withBloom(this PostProcessConfig self,
                                              float intensity,
                                              float threshold = 1.0f,
                                              float radiusPx = 16.0f) noexcept {
        self.enabled = true;
        self.bloomIntensity = intensity;
        self.bloomThreshold = threshold;
        self.bloomRadiusPx = radiusPx;
        return self;
    }
    [[nodiscard]] PostProcessConfig withGlare(this PostProcessConfig self,
                                              float intensity,
                                              float threshold = 2.0f) noexcept {
        self.enabled = true;
        self.glareIntensity = intensity;
        self.glareThreshold = threshold;
        return self;
    }
    [[nodiscard]] PostProcessConfig withVignette(this PostProcessConfig self, float strength) noexcept {
        self.enabled = true;
        self.vignetteStrength = strength;
        return self;
    }
    [[nodiscard]] PostProcessConfig withChromaticAberration(this PostProcessConfig self, float strength) noexcept {
        self.enabled = true;
        self.chromaticAberration = strength;
        return self;
    }
    [[nodiscard]] PostProcessConfig withFilmGrain(this PostProcessConfig self,
                                                  float strength,
                                                  std::uint32_t seed = 42U) noexcept {
        self.enabled = true;
        self.filmGrainStrength = strength;
        self.filmGrainSeed = seed;
        return self;
    }
    [[nodiscard]] PostProcessConfig withColorGrade(this PostProcessConfig self,
                                                   float contrastVal,
                                                   float saturationVal = 1.0f,
                                                   float temperatureVal = 0.0f,
                                                   float tintVal = 0.0f) noexcept {
        self.enabled = true;
        self.contrast = contrastVal;
        self.saturation = saturationVal;
        self.temperature = temperatureVal;
        self.tint = tintVal;
        return self;
    }
};

struct SceneSettings3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<SceneSettings3D> designatedInitOnly{};
    SceneEnvironment3D environment{};
    std::vector<SceneLight3D> lights{};
    SceneIntegrator3D integrator{};
    SceneDenoiser3D denoiser{};
    SceneDlss3D dlss{};
    SceneAiGen3D aiGen{};
    AntiAliasingSettings3D antiAliasing{};
    PostProcessConfig postProcess{};
};

// Lighting rig presets operating on global Graphics scene settings.
void applyThreePointStudioLighting(SceneSettings3D& settings);
void applyOutdoorSunLighting(SceneSettings3D& settings);

struct Mesh3DInstance {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<Mesh3DInstance> designatedInitOnly{};
    std::vector<double> positions{};
    std::vector<double> normals{};
    std::vector<float> uvs{};
    std::vector<std::uint32_t> indices{};
    Mat4dColMajor modelMatrixColMajor{Mat4dColMajor::identity()};
    std::array<float, 4> baseColor{0.8f, 0.8f, 0.85f, 1.0f};
    float metallic{0.0f};
    float roughness{0.45f};
    bool castShadows{true};
    bool receiveShadows{true};
};

struct DirectionalLight3D {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<DirectionalLight3D> designatedInitOnly{};
    Vec3d direction{-0.5, -1.0, -0.6};
    std::array<float, 3> color{1.0f, 1.0f, 1.0f};
    float intensity{100000.0f};
};

struct Scene3DConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<Scene3DConfig> designatedInitOnly{};
    Camera3DConfig camera{};
    std::vector<Mesh3DInstance> meshes{};
    DirectionalLight3D sunLight{};
    std::array<float, 4> clearColor{0.0f, 0.0f, 0.0f, 0.0f};
    std::uint8_t msaaSamples{0}; // 0 -> inherit target GpuImageHandle msaaSamples
};

enum class RenderPayloadFormat : std::uint8_t {
    Auto = 0,
    Mesh3d = 1,
    Volume3d = 2,
    Brep3d = 3,
    PointCloud3d = 4,
    Polyline3d = 5
};

using DrawGeometryVariant = std::variant<
    std::monostate,
    stucanvas::modeling::Mesh3d,
    stucanvas::modeling::Brep3d,
    stucanvas::modeling::Volume3d,
    stucanvas::modeling::SvgX2d,
    stucanvas::modeling::Vector,
    stucanvas::modeling::PointCloud3d,
    stucanvas::modeling::Polyline3d>;

struct GeometryRenderItem {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<GeometryRenderItem> designatedInitOnly{};
    DrawGeometryVariant geometry{};
    Mat4dColMajor modelMatrixColMajor{Mat4dColMajor::identity()};
    std::uint32_t overrideMaterialId{0}; // 0 -> use GeometryNode.artMaterialId or ArtStore binding
    RenderPayloadFormat formatHint{RenderPayloadFormat::Auto};
    bool castShadows{true};
    bool receiveShadows{true};
    // Visibility controls aligned with Vortex RenderInstanceVisibility.
    bool visibleToCamera{true};
    bool visibleToDiffuse{true};
    bool visibleToGlossy{true};
    bool visibleToTransmission{true};
    bool visibleToVolume{true};
    bool isShadowCatcher{false};
    std::vector<float> customUvs{};
    std::vector<float> customNormals{};
    std::vector<float> customVertexColors{};
    std::vector<stucanvas::modeling::MeshNamedAttribute> customAttributes{};
    std::array<float, 4> objectColor{1.0f, 1.0f, 1.0f, 1.0f};
    std::uint32_t objectPassId{0};
    float objectRandomId{0.0f};
};

enum class Scene3DBackend : std::uint8_t {
    Vortex = 1,
    Vector = 2
};

struct ArtScene3DConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<ArtScene3DConfig> designatedInitOnly{};
    Camera3DConfig camera{};
    std::vector<GeometryRenderItem> items{};
    std::array<float, 4> clearColor{0.0f, 0.0f, 0.0f, 0.0f};
    std::uint8_t msaaSamples{0};
    Scene3DBackend backend{Scene3DBackend::Vortex};

    // Convenience overrides applied onto sceneSettings during lowering.
    // 0 / nullopt -> keep the value from sceneSettings.
    std::uint32_t rayTraceSamplesPerPixelOverride{0};
    std::uint32_t rayTraceMaxTotalBouncesOverride{0};
    std::optional<bool> rayTraceDenoiseEnabledOverride{};

    // Global per-draw scene settings: environment, lights, integrator, denoiser, DLSS, AI gen.
    SceneSettings3D sceneSettings{};
};

enum class BlendMode : std::uint32_t {
    Normal = 0,
    Multiply = 1,
    Screen = 2,
    Overlay = 3,
    Add = 4,
    Darken = 5,
    Lighten = 6,
    ColorDodge = 7,
    ColorBurn = 8,
    SoftLight = 9,
    HardLight = 10,
    Difference = 11,
    Exclusion = 12,
    Subtract = 13,
    DstIn = 14,
    DstOut = 15
};

enum class BlendMaskMode : std::uint32_t {
    None = 0,
    Alpha = 1,
    InvertedAlpha = 2,
    Luminance = 3,
    InvertedLuminance = 4
};

struct BlendFilterParams {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<BlendFilterParams> designatedInitOnly{};
    float exposure{0.0f};
    float contrast{1.0f};
    float saturation{1.0f};
    float gamma{1.0f};
    float temperature{0.0f};
    float tint{0.0f};
    float hueShiftRad{0.0f};
    float invert{0.0f};
    float grayscale{0.0f};
    float vignette{0.0f};
    float blurRadius{0.0f};
    float chromaticAberration{0.0f};
    bool chromaKeyEnabled{false};
    std::array<float, 3> chromaKeyColor{0.0f, 1.0f, 0.0f};
    float chromaKeySimilarity{0.25f};
    float chromaKeySmoothness{0.08f};
};

struct BlendCustomShader {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<BlendCustomShader> designatedInitOnly{};
    std::string slangSource{};
    std::vector<std::uint8_t> userParams{};
    float timeSeconds{0.0f};
    float progress{0.0f};
};

struct BlendLayer {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<BlendLayer> designatedInitOnly{};
    GpuImageHandle image{};
    float destTopLeftX{0.0f};
    float destTopLeftY{0.0f};
    float scaleX{1.0f};
    float scaleY{1.0f};
    float opacity{1.0f};
    BlendMode blendMode{BlendMode::Normal};
    float borderRadius{0.0f};
    float borderWidth{0.0f};
    std::array<float, 4> borderColor{1.0f, 1.0f, 1.0f, 1.0f};
    std::array<float, 4> shadowColor{0.0f, 0.0f, 0.0f, 0.0f};
    float shadowBlur{0.0f};
    std::uint64_t waitTimelineValue{0};

    // Motion, Ordering & Pseudo-3D
    std::int32_t zIndex{0};
    float localPivotRatioX{0.5f};
    float localPivotRatioY{0.5f};
    float rotationRad{0.0f};
    float skewX{0.0f};
    float skewY{0.0f};
    float pitchRad{0.0f};
    float yawRad{0.0f};
    float perspectiveDistance{900.0f};
    bool useCustomHomography{false};
    std::array<float, 9> customInvHomography{
        1.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 1.0f};

    // Source Crop & Optional Mask
    std::array<float, 4> uvRect{0.0f, 0.0f, 1.0f, 1.0f};
    GpuImageHandle maskImage{};
    BlendMaskMode maskMode{BlendMaskMode::None};

    // Per-Layer Filter & Color Grading
    BlendFilterParams filter{};
};

struct GpuTimelineSync {
    std::uint64_t timelineValue{0};
};

enum class VideoCodecKind : std::uint8_t {
    H264 = 0,
    HEVC = 1,
    AV1 = 2
};

struct VideoEncoderHandle {
    std::uint32_t sessionId{0};
};

class VideoEncoder {
public:
    VideoEncoder() = default;
    [[nodiscard]] bool valid() const noexcept { return sessionId_ != 0 && static_cast<bool>(lifetime_); }
    [[nodiscard]] std::uint32_t sessionId() const noexcept { return sessionId_; }
private:
    friend class GraphicsHub;
    std::uint32_t sessionId_{0};
    std::shared_ptr<void> lifetime_{};
};

struct VideoEncodeConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VideoEncodeConfig> designatedInitOnly{};
    std::string outputPath{};
    std::uint32_t width{0};
    std::uint32_t height{0};
    std::uint32_t fps{30};
    std::uint64_t bitrate{8000000};
    std::uint32_t gopSize{30};
    VideoCodecKind codec{VideoCodecKind::H264};
    bool enableAudio{false};
    std::uint32_t audioSampleRate{48000};
    std::uint32_t audioChannels{2};
    std::uint64_t audioBitrate{192000};
};

enum class WindowPresentMode : std::uint8_t {
    VSync = 0,
    Mailbox = 1,
    Immediate = 2
};

struct PresentWindowHandle {
    std::uint32_t windowId{0};
    friend bool operator==(PresentWindowHandle a, PresentWindowHandle b) noexcept {
        return a.windowId == b.windowId;
    }
};

struct PresentWindowConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<PresentWindowConfig> designatedInitOnly{};
    std::string title{"StuCanvas Window"};
    std::uint32_t width{1280};
    std::uint32_t height{720};
    bool resizable{true};
    WindowPresentMode presentMode{WindowPresentMode::VSync};
};

struct WindowEvent {
    PresentWindowHandle window{};
    bool closed{false};
    bool resized{false};
    std::uint32_t width{0};
    std::uint32_t height{0};
};

struct VectorSceneItem {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorSceneItem> designatedInitOnly{};
    DrawGeometryVariant geometry{};
    Mat4dColMajor modelMatrixColMajor{Mat4dColMajor::identity()};
    std::uint32_t overrideVectorArtId{0};
};

enum class VectorLightKind : std::uint8_t {
    Directional = 0,
    Point = 1,
};

struct VectorLight {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorLight> designatedInitOnly{};
    VectorLightKind kind{VectorLightKind::Directional};
    Vec3d position{0.0, 4.0, 4.0};
    Vec3d direction{-0.45, -0.80, -0.45};
    std::array<float, 3> color{1.0f, 0.98f, 0.95f};
    float intensity{1.0f};
    float range{12.0f};
};

struct VectorSceneConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorSceneConfig> designatedInitOnly{};
    Mat4dColMajor viewProjectionMatrixColMajor{Mat4dColMajor::identity()};
    Vec3d cameraPosition{0.0, 2.0, 5.0};
    Vec3d lightDirection{-0.45, -0.80, -0.45};
    std::array<float, 3> ambientColorLinearRgb{0.25f, 0.30f, 0.42f};
    float ambientIntensityScale{1.0f};
    std::vector<VectorLight> lights{};
    std::array<float, 4> clearColor{0.03f, 0.05f, 0.10f, 1.0f};
    std::uint8_t msaaSamples{0}; // 0 -> inherit GraphicsHub default MSAA (8x)
    std::vector<VectorSceneItem> items{};
};

enum class CompositeOpKind : std::uint8_t {
    LeafImage = 0,
    Blend = 1,
    DrawSvgX = 2,
    DrawGeometry3D = 3,
    VideoEncode = 4,
    PresentWindow = 5,
    DrawImGui = 6
};

struct CompositeNode {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<CompositeNode> designatedInitOnly{};
    std::uint32_t nodeId{0};
    CompositeOpKind kind{CompositeOpKind::LeafImage};
    GpuImageHandle leafImage{};
    std::uint32_t backgroundNodeId{0};
    std::vector<std::uint32_t> layerNodeIds{};
    std::vector<BlendLayer> layerDescs{};
    std::uint8_t outputMsaaSamples{1};
    std::uint32_t outputWidth{0};
    std::uint32_t outputHeight{0};
    stucanvas::svgx::SvgXDocument svgDoc{};
    const stucanvas::art::ArtStore* art{nullptr};
    ArtScene3DConfig scene3dConfig{};
    VideoEncoderHandle videoEncoder{};
    std::int64_t videoPts{0};
    PresentWindowHandle presentWindow{};
};

struct DrawItem {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<DrawItem> designatedInitOnly{};
    DrawGeometryVariant geometry{};
    Mat4dColMajor modelMatrixColMajor{Mat4dColMajor::identity()};
    Mat4dColMajor perspectiveMatrixColMajor{Mat4dColMajor::identity()};
    std::uint8_t msaaSamples{0}; // 0 -> inherit DrawRequest / GraphicsHub default MSAA (8x)
    RenderPayloadFormat formatHint{RenderPayloadFormat::Auto};
    bool castShadows{true};
    bool receiveShadows{true};
    std::uint32_t overrideMaterialId{0};
    std::vector<float> customUvs{};
    std::vector<float> customNormals{};
    std::vector<float> customVertexColors{};
    std::vector<stucanvas::modeling::MeshNamedAttribute> customAttributes{};
    std::array<float, 4> objectColor{1.0f, 1.0f, 1.0f, 1.0f};
    std::uint32_t objectPassId{0};
    float objectRandomId{0.0f};
};

struct DrawRequest {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<DrawRequest> designatedInitOnly{};
    std::uint32_t width{1280};
    std::uint32_t height{720};
    const stucanvas::art::ArtStore* art{nullptr};
    std::vector<DrawItem> items{};
    // Resource-Art-Binding render objects produced by FBIP animation/deform APIs.
    std::vector<stucanvas::modeling::RenderObject> objects{};

    Camera3DConfig camera{};
    Mat4dColMajor viewProjectionMatrixColMajor{Mat4dColMajor::identity()};
    bool useExplicitViewProjection{false};
    Vec3d lightDirection{-0.45, -0.80, -0.45};
    std::array<float, 3> ambientColorLinearRgb{0.25f, 0.30f, 0.42f};
    float ambientIntensityScale{1.0f};
    std::vector<VectorLight> vectorLights{};
    std::array<float, 4> clearColor{0.03f, 0.05f, 0.10f, 1.0f};
    std::uint8_t msaaSamples{0}; // 0 -> inherit GraphicsHub default MSAA (8x); 1/2/4/8 to override per draw

    // Convenience overrides applied onto sceneSettings during lowering.
    // 0 / nullopt -> keep the value from sceneSettings.
    std::uint32_t rayTraceSamplesPerPixelOverride{0};
    std::uint32_t rayTraceMaxTotalBouncesOverride{0};
    std::optional<bool> rayTraceDenoiseEnabledOverride{};

    // Global per-draw scene settings: environment, lights, integrator, denoiser, DLSS, AI gen.
    SceneSettings3D sceneSettings{};

    // Optional ImGui UI overlay rendered inside cmdDraw (blended on top if items/objects is non-empty).
    PresentWindowHandle imguiWindow{};
    std::function<void()> imguiCallback{};
};

class GraphicsHub {
public:
    explicit GraphicsHub(GraphicsHubConfig config = {});
    GraphicsHub(const GraphicsHub&) = delete;
    GraphicsHub& operator=(const GraphicsHub&) = delete;
    GraphicsHub(GraphicsHub&&) noexcept;
    GraphicsHub& operator=(GraphicsHub&&) noexcept;
    ~GraphicsHub();

    // Async GPU commands (queued and executed on submitAndReclaim)
    [[nodiscard]] GpuImageHandle cmdDraw(const DrawRequest& request);
    [[nodiscard]] GpuImageHandle cmdBlendImages(GpuImageHandle background,
                                                const std::vector<BlendLayer>& layers,
                                                std::uint32_t width = 0,
                                                std::uint32_t height = 0,
                                                std::uint8_t msaaSamples = 1,
                                                const BlendCustomShader* customShader = nullptr);
    [[nodiscard]] GpuImageHandle cmdPostProcess(GpuImageHandle input, const PostProcessConfig& config);
    void cmdPresentImage(PresentWindowHandle window, GpuImageHandle image);
    void cmdEncodeVideoFrame(const VideoEncoder& encoder, GpuImageHandle frameImage, std::int64_t pts);

    // Synchronous execution, lifecycle & host I/O
    // Submit all queued GPU work to the bounded TBB pipeline and reclaim completed GPU resources.
    void submitAndReclaim();

    // Rasterizer MSAA settings (default 8x, user-adjustable 1/2/4/8, auto-clamped to GPU max)
    [[nodiscard]] std::uint8_t defaultMsaaSamples() const noexcept;
    void setDefaultMsaaSamples(std::uint8_t samples) noexcept;
    [[nodiscard]] std::uint8_t maxSupportedMsaaSamples() const noexcept;
    [[nodiscard]] VramStats vramStats() const;

    [[nodiscard]] PresentWindowHandle createPresentWindow(const PresentWindowConfig& config);
    [[nodiscard]] bool presentWindowAlive(PresentWindowHandle window) const noexcept;
    [[nodiscard]] std::vector<WindowEvent> pollWindowEvents();

    [[nodiscard]] VideoEncoder createVideoEncoder(const VideoEncodeConfig& config);

    [[nodiscard]] std::vector<std::uint8_t> readbackRgba(GpuImageHandle target);
    [[nodiscard]] std::vector<float> readbackRgba32f(GpuImageHandle target);
    void exportPng(GpuImageHandle target, std::string_view filePath);
    static void exportRgbaToPng(std::uint32_t width,
                                std::uint32_t height,
                                const std::uint8_t* rgbaPixels,
                                std::string_view filePath);

    using AudioFrameHook = std::function<void(std::uint32_t videoSessionId,
                                              std::uint32_t videoFps,
                                              std::int64_t videoPts,
                                              PresentWindowHandle presentWindow)>;
    void setAudioFrameHook(AudioFrameHook hook);
    void submitVideoEncoderAudioSamples(std::uint32_t videoSessionId,
                                        const float* interleavedSamples,
                                        std::size_t frameCount,
                                        std::uint32_t sampleRate,
                                        std::uint32_t channels);
    void pushSdlAudioSamples(const float* interleavedSamples,
                             std::size_t frameCount,
                             std::uint32_t sampleRate,
                             std::uint32_t channels);

private:
    struct Impl;
    explicit GraphicsHub(std::shared_ptr<Impl> existingImpl) noexcept;
    [[nodiscard]] bool validationLayerActive() const noexcept;
    [[nodiscard]] bool debugMessengerActive() const noexcept;
    [[nodiscard]] bool shaderObjectActive() const noexcept;
    [[nodiscard]] bool hardwareVideoEncodeActive() const noexcept;
    [[nodiscard]] std::string_view deviceName() const noexcept;
    [[nodiscard]] std::string_view shaderCacheDir() const noexcept;

    [[nodiscard]] GpuImageHandle draw(const DrawRequest& request);
    [[nodiscard]] std::size_t pendingTaskCount() const noexcept;
    void waitIdle();
    [[nodiscard]] std::uint64_t currentTimelineValue() const noexcept;
    void waitTimeline(std::uint64_t value);
    [[nodiscard]] GpuImageHandle blendImages(GpuImageHandle background,
                                             const std::vector<BlendLayer>& layers,
                                             std::uint32_t width = 0,
                                             std::uint32_t height = 0,
                                             std::uint8_t msaaSamples = 1,
                                             const BlendCustomShader* customShader = nullptr);
    [[nodiscard]] GpuImageHandle reduceCompositeDag(const std::vector<CompositeNode>& nodes,
                                                      std::uint32_t rootNodeId);
    void encodeVideoFrame(VideoEncoderHandle encoder, GpuImageHandle frameImage, std::int64_t pts);
    void finishVideoEncoder(VideoEncoderHandle encoder);
    [[nodiscard]] std::uint64_t encodedVideoFrameCount(VideoEncoderHandle encoder) const noexcept;
    [[nodiscard]] bool windowPresentationActive() const noexcept;
    void destroyPresentWindow(PresentWindowHandle window);
    void presentImage(PresentWindowHandle window, GpuImageHandle image);
    [[nodiscard]] GpuImageHandle drawImGui(PresentWindowHandle window,
                                           std::uint32_t width,
                                           std::uint32_t height,
                                           std::function<void()> uiCallback,
                                           std::uint8_t msaaSamples = 0);
    [[nodiscard]] GpuImageHandle renderSvgX(std::uint32_t width,
                                            std::uint32_t height,
                                            const stucanvas::svgx::SvgXDocument& doc,
                                            std::uint8_t msaaSamples = 0,
                                            const Mat4dColMajor& perspectiveMatrixColMajor = Mat4dColMajor::identity());
    [[nodiscard]] GpuImageHandle drawSvgX(std::uint32_t width,
                                          std::uint32_t height,
                                          const stucanvas::svgx::SvgXDocument& doc,
                                          const Mat4dColMajor& perspectiveMatrixColMajor = Mat4dColMajor::identity(),
                                          std::uint8_t msaaSamples = 0);
    [[nodiscard]] GpuImageHandle renderScene3D(std::uint32_t width,
                                               std::uint32_t height,
                                               const Scene3DConfig& scene);
    [[nodiscard]] GpuImageHandle renderGeometryScene3D(
        std::uint32_t width,
        std::uint32_t height,
        const stucanvas::art::ArtStore* art,
        const ArtScene3DConfig& config);
    [[nodiscard]] GpuImageHandle drawScene3D(
        std::uint32_t width,
        std::uint32_t height,
        const stucanvas::art::ArtStore* art,
        const ArtScene3DConfig& config);
    [[nodiscard]] GpuImageHandle drawVector(
        std::uint32_t width,
        std::uint32_t height,
        const stucanvas::art::ArtStore* art,
        const VectorSceneConfig& config);

    std::shared_ptr<Impl> impl_{};
};

} // namespace stucanvas::graphics
