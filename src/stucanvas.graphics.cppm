module;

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
    bool enableValidation{true};
    bool enableShaderBinaryCache{true};
    bool enableWindowPresentation{false};
    std::uint32_t vulkanApiVersion{0}; // 0 -> auto up to VK_API_VERSION_1_4
    std::string cyclesWorkerPath{};
    std::string cacheDirectory{};
    std::uint32_t cyclesReplyTimeoutMs{120000U}; // 0 = wait without timeout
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

// Explicit 4x4 COLUMN-MAJOR matrix matching filament::math::mat4 and GLSL mat4.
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
    Vec3d direction{-0.5, -1.0, -0.6};
    std::array<float, 3> color{1.0f, 1.0f, 1.0f};
    float intensity{100000.0f};
};

struct Scene3DConfig {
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

struct GeometryRenderItem {
    std::uint32_t geometryNodeId{0};
    Mat4dColMajor modelMatrixColMajor{Mat4dColMajor::identity()};
    std::uint32_t overrideMaterialId{0}; // 0 -> use GeometryNode.artMaterialId or ArtStore binding
    RenderPayloadFormat formatHint{RenderPayloadFormat::Auto};
    bool castShadows{true};
    bool receiveShadows{true};
    std::vector<float> customUvs{};
    std::vector<float> customVertexColors{};
    std::vector<stucanvas::geometry::MeshNamedAttribute> customAttributes{};
    std::array<float, 4> objectColor{1.0f, 1.0f, 1.0f, 1.0f};
    std::uint32_t objectPassId{0};
    float objectRandomId{0.0f};
};

enum class Scene3DBackend : std::uint8_t {
    Filament = 0,
    Cycles = 1
};

enum class CyclesPassKind : std::uint8_t {
    Combined = 0,
    Normal = 1,
    Depth = 2,
    Albedo = 3,
    Emission = 4,
    AovColor = 5,
    AovValue = 6
};

enum class CyclesCameraType : std::uint8_t {
    Perspective = 0,
    Orthographic = 1,
    PanoramicEquirectangular = 2
};

struct CyclesRenderConfig {
    bool transparentFilm{false};
    float sceneTime{0.0f};
    float sceneFrame{0.0f};
    CyclesPassKind passKind{CyclesPassKind::Combined};
    std::string aovName{};
    CyclesCameraType cameraType{CyclesCameraType::Perspective};
    float dofApertureRadius{0.0f};
    float dofFocusDistance{10.0f};
};

struct ArtScene3DConfig {
    Camera3DConfig camera{};
    std::vector<GeometryRenderItem> items{};
    std::array<float, 4> clearColor{0.0f, 0.0f, 0.0f, 0.0f};
    std::uint8_t msaaSamples{0};
    Scene3DBackend backend{Scene3DBackend::Filament};
    std::uint32_t rayTraceSamples{32};
    std::uint32_t rayTraceMaxBounces{6};
    bool rayTraceDenoise{true};
    CyclesPassKind cyclesPass{CyclesPassKind::Combined};
    std::string cyclesAovName{};
    bool cyclesTransparentFilm{false};
    float cyclesSceneTime{0.0f};
    float cyclesSceneFrame{0.0f};
    CyclesCameraType cyclesCameraType{CyclesCameraType::Perspective};
    float cyclesDofApertureRadius{0.0f};
    float cyclesDofFocusDistance{10.0f};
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
    std::string slangSource{};
    std::vector<std::uint8_t> userParams{};
    float timeSeconds{0.0f};
    float progress{0.0f};
};

struct BlendLayer {
    GpuImageHandle image{};
    float posX{0.0f};
    float posY{0.0f};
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
    float anchorX{0.5f};
    float anchorY{0.5f};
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
    std::string outputPath{};
    std::uint32_t width{0};
    std::uint32_t height{0};
    std::uint32_t fps{30};
    std::uint64_t bitrate{8000000};
    std::uint32_t gopSize{30};
    VideoCodecKind codec{VideoCodecKind::H264};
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
    std::uint32_t geometryNodeId{0};
    Mat4dColMajor modelMatrixColMajor{Mat4dColMajor::identity()};
    std::uint32_t overrideVectorArtId{0}; // 0 -> use GeometryNode::vectorArtId
};

enum class VectorLightKind : std::uint8_t {
    Directional = 0,
    Point = 1,
};

struct VectorLight {
    VectorLightKind kind{VectorLightKind::Directional};
    Vec3d position{0.0, 4.0, 4.0};
    Vec3d direction{-0.45, -0.80, -0.45};
    std::array<float, 3> color{1.0f, 0.98f, 0.95f};
    float intensity{1.0f};
    float range{12.0f};
};

struct VectorScene3DConfig {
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
    const stucanvas::geometry::GeometryGraph* geometry{nullptr};
    const stucanvas::art::ArtStore* art{nullptr};
    ArtScene3DConfig scene3dConfig{};
    VideoEncoderHandle videoEncoder{};
    std::int64_t videoPts{0};
    PresentWindowHandle presentWindow{};
};

struct DrawItem {
    std::uint32_t nodeId{0};
    Mat4dColMajor modelMatrixColMajor{Mat4dColMajor::identity()};
    Mat4dColMajor perspectiveMatrixColMajor{Mat4dColMajor::identity()};
    std::uint8_t msaaSamples{1};
    RenderPayloadFormat formatHint{RenderPayloadFormat::Auto};
    bool castShadows{true};
    bool receiveShadows{true};
    std::uint32_t overrideMaterialId{0};
    std::vector<float> customUvs{};
    std::vector<float> customVertexColors{};
    std::vector<stucanvas::geometry::MeshNamedAttribute> customAttributes{};
    std::array<float, 4> objectColor{1.0f, 1.0f, 1.0f, 1.0f};
    std::uint32_t objectPassId{0};
    float objectRandomId{0.0f};
};

struct DrawRequest {
    std::uint32_t width{1280};
    std::uint32_t height{720};
    const stucanvas::geometry::GeoArtDag* dag{nullptr};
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
    CyclesPassKind cyclesPass{CyclesPassKind::Combined};
    std::string cyclesAovName{};
    bool cyclesTransparentFilm{false};
    float cyclesSceneTime{0.0f};
    float cyclesSceneFrame{0.0f};
    std::optional<CyclesRenderConfig> cyclesConfig{};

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
        const stucanvas::geometry::GeometryGraph& geometry,
        const stucanvas::art::ArtStore& art,
        const ArtScene3DConfig& config);
    [[nodiscard]] GpuImageHandle drawScene3D(
        std::uint32_t width,
        std::uint32_t height,
        const stucanvas::geometry::GeometryGraph& geometry,
        const stucanvas::art::ArtStore& art,
        const ArtScene3DConfig& config);
    [[nodiscard]] GpuImageHandle drawVector3D(
        std::uint32_t width,
        std::uint32_t height,
        const stucanvas::geometry::GeometryGraph& geometry,
        const stucanvas::art::ArtStore& art,
        const VectorScene3DConfig& config);
    [[nodiscard]] GpuImageHandle drawVector3D(
        std::uint32_t width,
        std::uint32_t height,
        const stucanvas::geometry::GeometryGraph& geometry,
        const stucanvas::art::ArtStore& art,
        std::uint32_t geometryNodeId,
        const Mat4dColMajor& viewProjectionMatrixColMajor,
        const Mat4dColMajor& modelMatrixColMajor = Mat4dColMajor::identity(),
        std::uint32_t overrideVectorArtId = 0,
        std::array<float, 4> clearColor = {0.03f, 0.05f, 0.10f, 1.0f});

    std::shared_ptr<Impl> impl_{};
};

} // namespace stucanvas::graphics
