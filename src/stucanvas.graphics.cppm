module;

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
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
    friend bool operator==(GpuImageHandle a, GpuImageHandle b) noexcept { return a.slot == b.slot; }
};

struct Vec3d {
    double x{0.0};
    double y{0.0};
    double z{0.0};
};

// Explicit 4x4 COLUMN-MAJOR matrix matching filament::math::mat4 and GLSL mat4.
// Storage order: cols[col * 4 + row], so translation is (cols[12], cols[13], cols[14]).
struct Mat4d {
    std::array<double, 16> cols{
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0
    };

    [[nodiscard]] static constexpr Mat4d identity() noexcept { return Mat4d{}; }
    [[nodiscard]] constexpr double at(std::size_t row, std::size_t col) const noexcept {
        return cols[col * 4U + row];
    }
    constexpr void set(std::size_t row, std::size_t col, double value) noexcept {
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
    double exposureShutterSpeed{1.0 / 125.0};
    double exposureIso{100.0};
};

struct Mesh3DInstance {
    std::vector<double> positions{};
    std::vector<double> normals{};
    std::vector<float> uvs{};
    std::vector<std::uint32_t> indices{};
    Mat4d modelMatrix{Mat4d::identity()};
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

struct NormalizationFrame3D {
    Vec3d center{};
    double scale{1.0};
};

struct Scene3DConfig {
    Camera3DConfig camera{};
    std::vector<Mesh3DInstance> meshes{};
    DirectionalLight3D sunLight{};
    std::array<float, 4> clearColor{0.0f, 0.0f, 0.0f, 0.0f};
    std::uint8_t msaaSamples{0}; // 0 -> inherit target GpuImageHandle msaaSamples
    bool enableGlobalNormalization{true};
    bool useLockedNormalization{false};
    NormalizationFrame3D lockedNormalization{};
};

struct GeometryRenderItem {
    std::uint32_t geometryNodeId{0};
    Mat4d modelMatrix{Mat4d::identity()};
    std::uint32_t overrideMaterialId{0}; // 0 -> use GeometryNode.artMaterialId or ArtStore binding
    bool castShadows{true};
    bool receiveShadows{true};
    std::vector<float> customUvs{};
};

enum class Scene3DBackend : std::uint8_t {
    Filament = 0,
    Cycles = 1
};

struct ArtScene3DConfig {
    Camera3DConfig camera{};
    std::vector<GeometryRenderItem> items{};
    std::array<float, 4> clearColor{0.0f, 0.0f, 0.0f, 0.0f};
    std::uint8_t msaaSamples{0};
    bool enableGlobalNormalization{true};
    bool useLockedNormalization{false};
    NormalizationFrame3D lockedNormalization{};
    Scene3DBackend backend{Scene3DBackend::Filament};
    std::uint32_t rayTraceSamples{32};
    std::uint32_t rayTraceMaxBounces{6};
    bool rayTraceDenoise{true};
};

enum class BlendMode : std::uint32_t {
    Normal = 0,
    Multiply = 1,
    Screen = 2,
    Overlay = 3,
    Add = 4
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

enum class CompositeOpKind : std::uint8_t {
    LeafImage = 0,
    Blend = 1,
    DrawSvgX = 2,
    DrawGeometry3D = 3,
    VideoEncode = 4,
    PresentWindow = 5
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

class GraphicsHub {
public:
    explicit GraphicsHub(GraphicsHubConfig config = {});
    GraphicsHub(const GraphicsHub&) = delete;
    GraphicsHub& operator=(const GraphicsHub&) = delete;
    GraphicsHub(GraphicsHub&&) noexcept;
    GraphicsHub& operator=(GraphicsHub&&) noexcept;
    ~GraphicsHub();

    [[nodiscard]] bool validationLayerActive() const noexcept;
    [[nodiscard]] bool debugMessengerActive() const noexcept;
    [[nodiscard]] bool shaderObjectActive() const noexcept;
    [[nodiscard]] bool hardwareVideoEncodeActive() const noexcept;
    [[nodiscard]] std::string_view deviceName() const noexcept;
    [[nodiscard]] std::string_view shaderCacheDir() const noexcept;
    [[nodiscard]] VramStats vramStats() const;

    [[nodiscard]] GpuImageHandle renderSvgX(std::uint32_t width,
                                            std::uint32_t height,
                                            const stucanvas::svgx::SvgXDocument& doc,
                                            std::uint8_t msaaSamples = 1);
    [[nodiscard]] GpuImageHandle renderScene3D(std::uint32_t width,
                                               std::uint32_t height,
                                               const Scene3DConfig& scene,
                                               NormalizationFrame3D* outNormalization = nullptr);
    [[nodiscard]] GpuImageHandle renderGeometryScene3D(
        std::uint32_t width,
        std::uint32_t height,
        const stucanvas::geometry::GeometryGraph& geometry,
        const stucanvas::art::ArtStore& art,
        const ArtScene3DConfig& config,
        NormalizationFrame3D* outNormalization = nullptr);
    [[nodiscard]] GpuImageHandle drawScene3D(
        std::uint32_t width,
        std::uint32_t height,
        const stucanvas::geometry::GeometryGraph& geometry,
        const stucanvas::art::ArtStore& art,
        const ArtScene3DConfig& config,
        NormalizationFrame3D* outNormalization = nullptr);

    [[nodiscard]] std::size_t pendingTaskCount() const noexcept;
    GpuTimelineSync submit();
    void waitIdle();

    [[nodiscard]] std::uint64_t currentTimelineValue() const noexcept;
    void waitTimeline(std::uint64_t value);
    [[nodiscard]] GpuImageHandle blendImages(GpuImageHandle background,
                                             const std::vector<BlendLayer>& layers,
                                             std::uint32_t width = 0,
                                             std::uint32_t height = 0,
                                             std::uint8_t msaaSamples = 1);
    [[nodiscard]] GpuImageHandle reduceCompositeDag(const std::vector<CompositeNode>& nodes,
                                                      std::uint32_t rootNodeId);

    [[nodiscard]] VideoEncoderHandle createVideoEncoder(const VideoEncodeConfig& config);
    void encodeVideoFrame(VideoEncoderHandle encoder, GpuImageHandle frameImage, std::int64_t pts);
    void finishVideoEncoder(VideoEncoderHandle encoder);
    [[nodiscard]] std::uint64_t encodedVideoFrameCount(VideoEncoderHandle encoder) const noexcept;

    [[nodiscard]] bool windowPresentationActive() const noexcept;
    [[nodiscard]] PresentWindowHandle createPresentWindow(const PresentWindowConfig& config);
    void destroyPresentWindow(PresentWindowHandle window);
    [[nodiscard]] bool presentWindowAlive(PresentWindowHandle window) const noexcept;
    [[nodiscard]] std::vector<WindowEvent> pollWindowEvents();
    void presentImage(PresentWindowHandle window, GpuImageHandle image);

    [[nodiscard]] std::vector<std::uint8_t> readbackRgba(GpuImageHandle target);
    void exportPng(GpuImageHandle target, std::string_view filePath);
    static void exportRgbaToPng(std::uint32_t width,
                                std::uint32_t height,
                                const std::uint8_t* rgbaPixels,
                                std::string_view filePath);

private:
    struct Impl;
    Impl* impl_{nullptr};
};

} // namespace stucanvas::graphics
