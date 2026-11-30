module;

#include <array>
#include <cstddef>
#include <cstdint>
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
    float intensity{100000.0f};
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

    [[nodiscard]] std::uint32_t addMaterial(MaterialNode material);
    [[nodiscard]] std::uint32_t addLight(LightNode light);
    void clearLights() noexcept;
    void setEnvironment(EnvironmentNode env) noexcept;

    void bindMaterialToGeometry(std::uint32_t geometryNodeId, std::uint32_t materialId);
    [[nodiscard]] std::uint32_t boundMaterialForGeometry(std::uint32_t geometryNodeId) const noexcept;

    [[nodiscard]] const TextureAsset* findTexture(std::uint32_t id) const noexcept;
    [[nodiscard]] const MaterialNode* findMaterial(std::uint32_t id) const noexcept;
    [[nodiscard]] const std::vector<LightNode>& lights() const noexcept;
    [[nodiscard]] const EnvironmentNode& environment() const noexcept;

    [[nodiscard]] std::size_t textureCount() const noexcept;
    [[nodiscard]] std::size_t materialCount() const noexcept;
    [[nodiscard]] std::size_t lightCount() const noexcept;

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

// Blender-style Shader Node Graph (compiles into ArtStore TextureAssets + MaterialNode)
enum class ArtShaderNodeKind : std::uint8_t {
    PrincipledBSDF = 0,
    ImageTexture = 1,
    CheckerTexture = 2,
    BrushedMetalTexture = 3,
    GradientTexture = 4,
    NormalMap = 5,
    Mapping = 6,
    ColorRamp = 7,
    MixColor = 8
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
    Factor = 11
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

private:
    std::vector<ArtShaderNode> nodes_;
    std::vector<ArtNodeLink> links_;
};

} // namespace stucanvas::art
