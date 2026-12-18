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
export import stucanvas.geometry;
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
    Orthographic = 1
};

struct Camera3DConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<Camera3DConfig> designatedInitOnly{};
    CameraProjection projection{CameraProjection::Perspective};
    Vec3d eye{0.0, 0.0, 3.0};
    Vec3d target{0.0, 0.0, 0.0};
    Vec3d up{0.0, 1.0, 0.0};
    double fovDegrees{45.0};
    double nearPlane{0.05};
    double farPlane{1000.0};
    double orthoLeft{-1.0};
    double orthoRight{1.0};
    double orthoBottom{-1.0};
    double orthoTop{1.0};
    double exposureAperture{16.0};
    double exposureShutterSpeedSeconds{1.0 / 125.0};
    double exposureIso{100.0};
};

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
    stucanvas::geometry::Mesh3d,
    stucanvas::geometry::Brep3d,
    stucanvas::geometry::Volume3d,
    stucanvas::geometry::SvgX2d,
    stucanvas::geometry::SCanvas,
    stucanvas::geometry::PointCloud3d,
    stucanvas::geometry::Polyline3d>;

struct GeometryRenderItem {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<GeometryRenderItem> designatedInitOnly{};
    DrawGeometryVariant geometry{};
    Mat4dColMajor modelMatrixColMajor{Mat4dColMajor::identity()};
    std::uint32_t overrideMaterialId{0}; // 0 -> use GeometryNode.artMaterialId or ArtStore binding
    RenderPayloadFormat formatHint{RenderPayloadFormat::Auto};
    bool castShadows{true};
    bool receiveShadows{true};
    std::vector<float> customUvs{};
    std::vector<float> customNormals{};
    std::vector<float> customVertexColors{};
    std::vector<stucanvas::geometry::MeshNamedAttribute> customAttributes{};
    std::array<float, 4> objectColor{1.0f, 1.0f, 1.0f, 1.0f};
    std::uint32_t objectPassId{0};
    float objectRandomId{0.0f};
};

enum class Scene3DBackend : std::uint8_t {
    Vortex = 1
};

struct VortexRenderConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VortexRenderConfig> designatedInitOnly{};
    float exposureEv{0.0f};
    bool dofEnabled{false};
    float dofFocusDistance{10.0f};
    float dofFStop{2.8f};
    std::uint32_t volumeBounces{2};
    std::uint32_t volumeMaxSteps{256};
    bool volumeHomogeneousShortcut{true};
};

struct ArtScene3DConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<ArtScene3DConfig> designatedInitOnly{};
    Camera3DConfig camera{};
    std::vector<GeometryRenderItem> items{};
    std::array<float, 4> clearColor{0.0f, 0.0f, 0.0f, 0.0f};
    std::uint8_t msaaSamples{0};
    Scene3DBackend backend{Scene3DBackend::Vortex};
    std::uint32_t rayTraceSamples{32};
    std::uint32_t rayTraceMaxBounces{6};
    bool rayTraceDenoise{true};
    VortexRenderConfig vortexConfig{};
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

struct VectorScene3DItem {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorScene3DItem> designatedInitOnly{};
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

struct VectorScene3DConfig {
    [[no_unique_address]] stucanvas::detail::DesignatedInitOnly<VectorScene3DConfig> designatedInitOnly{};
    Mat4dColMajor viewProjectionMatrixColMajor{Mat4dColMajor::identity()};
    Vec3d cameraPosition{0.0, 2.0, 5.0};
    Vec3d lightDirection{-0.45, -0.80, -0.45};
    std::array<float, 3> ambientColor{0.25f, 0.30f, 0.42f};
    float ambientIntensity{1.0f};
    std::vector<VectorLight> lights{};
    std::array<float, 4> clearColor{0.03f, 0.05f, 0.10f, 1.0f};
    std::vector<VectorScene3DItem> items{};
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
    std::uint8_t msaaSamples{1};
    RenderPayloadFormat formatHint{RenderPayloadFormat::Auto};
    bool castShadows{true};
    bool receiveShadows{true};
    std::uint32_t overrideMaterialId{0};
    std::vector<float> customUvs{};
    std::vector<float> customNormals{};
    std::vector<float> customVertexColors{};
    std::vector<stucanvas::geometry::MeshNamedAttribute> customAttributes{};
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

    Camera3DConfig camera{};
    Mat4dColMajor viewProjectionMatrixColMajor{Mat4dColMajor::identity()};
    bool useExplicitViewProjection{false};
    Vec3d lightDirection{-0.45, -0.80, -0.45};
    std::array<float, 3> ambientColor{0.25f, 0.30f, 0.42f};
    float ambientIntensity{1.0f};
    std::vector<VectorLight> vectorLights{};
    std::array<float, 4> clearColor{0.03f, 0.05f, 0.10f, 1.0f};

    std::uint32_t rayTraceSamples{64};
    std::uint32_t rayTraceMaxBounces{6};
    bool rayTraceDenoise{true};
    std::optional<VortexRenderConfig> vortexConfig{};

    // Optional ImGui UI overlay rendered inside cmdDraw (blended on top if items is non-empty).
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
    void cmdPresentImage(PresentWindowHandle window, GpuImageHandle image);
    void cmdEncodeVideoFrame(const VideoEncoder& encoder, GpuImageHandle frameImage, std::int64_t pts);

    // Synchronous execution, lifecycle & host I/O
    // Submit all queued GPU work to the bounded TBB pipeline and reclaim completed GPU resources.
    void submitAndReclaim();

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
    [[nodiscard]] VramStats vramStats() const;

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
                                           std::function<void()> uiCallback);
    [[nodiscard]] GpuImageHandle renderSvgX(std::uint32_t width,
                                            std::uint32_t height,
                                            const stucanvas::svgx::SvgXDocument& doc,
                                            std::uint8_t msaaSamples = 1,
                                            const Mat4dColMajor& perspectiveMatrixColMajor = Mat4dColMajor::identity());
    [[nodiscard]] GpuImageHandle drawSvgX(std::uint32_t width,
                                          std::uint32_t height,
                                          const stucanvas::svgx::SvgXDocument& doc,
                                          const Mat4dColMajor& perspectiveMatrixColMajor = Mat4dColMajor::identity(),
                                          std::uint8_t msaaSamples = 1);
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
    [[nodiscard]] GpuImageHandle drawVector3D(
        std::uint32_t width,
        std::uint32_t height,
        const stucanvas::art::ArtStore* art,
        const VectorScene3DConfig& config);

    std::shared_ptr<Impl> impl_{};
};

} // namespace stucanvas::graphics
