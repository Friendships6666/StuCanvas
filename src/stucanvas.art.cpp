module;

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

module stucanvas.art;

namespace stucanvas::art {

namespace {

std::uint8_t floatToByte(float v) noexcept {
    const float clamped = std::clamp(v, 0.0f, 1.0f);
    return static_cast<std::uint8_t>(std::lround(clamped * 255.0f));
}

std::array<std::uint8_t, 4> colorFloatToByte(const std::array<float, 4>& c) noexcept {
    return {floatToByte(c[0]), floatToByte(c[1]), floatToByte(c[2]), floatToByte(c[3])};
}

} // namespace

struct ArtStore::Impl {
    std::vector<TextureAsset> textures;
    std::vector<MaterialNode> materials;
    std::vector<FilamentMaterialNode> filamentMaterials;
    std::vector<CyclesMaterialNode> cyclesMaterials;
    std::vector<MaterialNode> cyclesMaterialViews;
    std::vector<LuisaMaterialNode> luisaMaterials;
    std::vector<MaterialNode> luisaMaterialViews;
    std::vector<VolumeMaterialNode> volumeMaterials;
    std::vector<VectorArtNode> vectorArts;
    std::vector<CustomShaderArtNode> customShaderArts;
    std::vector<LightNode> lights;
    EnvironmentNode environment{};
    std::unordered_map<std::uint32_t, std::uint32_t> geometryBindings;
};

ArtStore::ArtStore()
    : impl_(new Impl()) {}

ArtStore::~ArtStore() {
    delete impl_;
}

ArtStore::ArtStore(ArtStore&& other) noexcept
    : impl_(std::exchange(other.impl_, nullptr)) {}

ArtStore& ArtStore::operator=(ArtStore&& other) noexcept {
    if (this != &other) {
        delete impl_;
        impl_ = std::exchange(other.impl_, nullptr);
    }
    return *this;
}

namespace {

std::uint64_t computeTextureContentHash(const TextureAsset& tex) noexcept {
    auto fnv1a = [](const void* data, std::size_t bytes, std::uint64_t seed) noexcept {
        const auto* p = static_cast<const std::uint8_t*>(data);
        std::uint64_t h = seed;
        for (std::size_t i = 0; i < bytes; ++i) {
            h ^= p[i];
            h *= 1099511628211ULL;
        }
        return h;
    };
    const std::uint8_t fmt = static_cast<std::uint8_t>(tex.format);
    std::uint64_t h = 14695981039346656037ULL;
    h = fnv1a(&tex.width, sizeof(tex.width), h);
    h = fnv1a(&tex.height, sizeof(tex.height), h);
    h = fnv1a(&fmt, sizeof(fmt), h);
    if (!tex.floatPixels.empty()) {
        h = fnv1a(tex.floatPixels.data(), tex.floatPixels.size() * sizeof(float), h);
    } else {
        h = fnv1a(tex.rgbaBytes.data(), tex.rgbaBytes.size(), h);
    }
    return h != 0 ? h : 1ULL;
}

} // namespace

std::uint32_t ArtStore::addTextureRgba8(std::uint32_t width,
                                        std::uint32_t height,
                                        std::vector<std::uint8_t> rgba,
                                        bool srgb,
                                        TextureWrap wrapU,
                                        TextureWrap wrapV,
                                        TextureFilter minFilter,
                                        TextureFilter magFilter) {
    if (impl_ == nullptr || width == 0 || height == 0 ||
        rgba.size() != static_cast<std::size_t>(width) * height * 4U) {
        throw std::runtime_error("ArtStore::addTextureRgba8: invalid dimensions or byte size");
    }
    TextureAsset tex{};
    tex.id = static_cast<std::uint32_t>(impl_->textures.size() + 1U);
    tex.width = width;
    tex.height = height;
    tex.format = srgb ? TextureFormat::Rgba8Srgb : TextureFormat::Rgba8Linear;
    tex.wrapU = wrapU;
    tex.wrapV = wrapV;
    tex.minFilter = minFilter;
    tex.magFilter = magFilter;
    tex.rgbaBytes = std::move(rgba);
    tex.contentHash = computeTextureContentHash(tex);
    impl_->textures.push_back(std::move(tex));
    return impl_->textures.back().id;
}

std::uint32_t ArtStore::addTextureFloat32(std::uint32_t width,
                                          std::uint32_t height,
                                          std::vector<float> rgbaFloat,
                                          TextureWrap wrapU,
                                          TextureWrap wrapV,
                                          TextureFilter minFilter,
                                          TextureFilter magFilter) {
    if (impl_ == nullptr || width == 0 || height == 0 ||
        rgbaFloat.size() != static_cast<std::size_t>(width) * height * 4U) {
        throw std::runtime_error("ArtStore::addTextureFloat32: invalid dimensions or float count");
    }
    TextureAsset tex{};
    tex.id = static_cast<std::uint32_t>(impl_->textures.size() + 1U);
    tex.width = width;
    tex.height = height;
    tex.format = TextureFormat::Float32Rgba;
    tex.wrapU = wrapU;
    tex.wrapV = wrapV;
    tex.minFilter = minFilter;
    tex.magFilter = magFilter;
    tex.floatPixels = std::move(rgbaFloat);
    tex.contentHash = computeTextureContentHash(tex);
    impl_->textures.push_back(std::move(tex));
    return impl_->textures.back().id;
}

std::uint32_t ArtStore::addCheckerTexture(std::uint32_t width,
                                          std::uint32_t height,
                                          std::array<std::uint8_t, 4> colorA,
                                          std::array<std::uint8_t, 4> colorB,
                                          std::uint32_t cellsX,
                                          std::uint32_t cellsY,
                                          TextureWrap wrapU,
                                          TextureWrap wrapV) {
    if (width == 0 || height == 0) {
        throw std::runtime_error("ArtStore::addCheckerTexture: invalid dimensions");
    }
    const std::uint32_t cx = std::max<std::uint32_t>(cellsX, 1U);
    const std::uint32_t cy = std::max<std::uint32_t>(cellsY, 1U);
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(width) * height * 4U);
    for (std::uint32_t y = 0; y < height; ++y) {
        const std::uint32_t cellY = (y * cy) / height;
        for (std::uint32_t x = 0; x < width; ++x) {
            const std::uint32_t cellX = (x * cx) / width;
            const auto& c = ((cellX + cellY) & 1U) == 0U ? colorA : colorB;
            const std::size_t idx = (static_cast<std::size_t>(y) * width + x) * 4U;
            rgba[idx + 0] = c[0];
            rgba[idx + 1] = c[1];
            rgba[idx + 2] = c[2];
            rgba[idx + 3] = c[3];
        }
    }
    return addTextureRgba8(width, height, std::move(rgba), true, wrapU, wrapV);
}

std::uint32_t ArtStore::addGridTexture(std::uint32_t width,
                                       std::uint32_t height,
                                       std::array<std::uint8_t, 4> bgColor,
                                       std::array<std::uint8_t, 4> lineColor,
                                       std::uint32_t cellsX,
                                       std::uint32_t cellsY,
                                       std::uint32_t lineWidthPx,
                                       TextureWrap wrapU,
                                       TextureWrap wrapV) {
    if (width == 0 || height == 0) {
        throw std::runtime_error("ArtStore::addGridTexture: invalid dimensions");
    }
    const std::uint32_t stepX = std::max<std::uint32_t>(width / std::max<std::uint32_t>(cellsX, 1U), 1U);
    const std::uint32_t stepY = std::max<std::uint32_t>(height / std::max<std::uint32_t>(cellsY, 1U), 1U);
    const std::uint32_t lw = std::max<std::uint32_t>(lineWidthPx, 1U);
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(width) * height * 4U);
    for (std::uint32_t y = 0; y < height; ++y) {
        const bool onY = (y % stepY) < lw;
        for (std::uint32_t x = 0; x < width; ++x) {
            const bool onX = (x % stepX) < lw;
            const auto& c = (onX || onY) ? lineColor : bgColor;
            const std::size_t idx = (static_cast<std::size_t>(y) * width + x) * 4U;
            rgba[idx + 0] = c[0];
            rgba[idx + 1] = c[1];
            rgba[idx + 2] = c[2];
            rgba[idx + 3] = c[3];
        }
    }
    return addTextureRgba8(width, height, std::move(rgba), true, wrapU, wrapV);
}

std::uint32_t ArtStore::addBrushedMetalTexture(std::uint32_t width,
                                               std::uint32_t height,
                                               std::array<std::uint8_t, 4> baseColor,
                                               float streakStrength,
                                               TextureWrap wrapU,
                                               TextureWrap wrapV) {
    if (width == 0 || height == 0) {
        throw std::runtime_error("ArtStore::addBrushedMetalTexture: invalid dimensions");
    }
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(width) * height * 4U);
    for (std::uint32_t y = 0; y < height; ++y) {
        const float fy = static_cast<float>(y);
        const float rowHash = std::sin(fy * 12.9898f) * 43758.5453f;
        const float rowNoise = (rowHash - std::floor(rowHash)) * 2.0f - 1.0f;
        for (std::uint32_t x = 0; x < width; ++x) {
            const float fx = static_cast<float>(x) / static_cast<float>(width);
            const float fine = std::sin(fx * 18.8495f + fy * 0.35f) * 0.3f + rowNoise * 0.7f;
            const float factor = std::clamp(1.0f + fine * streakStrength, 0.1f, 1.5f);
            const std::size_t idx = (static_cast<std::size_t>(y) * width + x) * 4U;
            rgba[idx + 0] = static_cast<std::uint8_t>(std::min(255.0f, static_cast<float>(baseColor[0]) * factor));
            rgba[idx + 1] = static_cast<std::uint8_t>(std::min(255.0f, static_cast<float>(baseColor[1]) * factor));
            rgba[idx + 2] = static_cast<std::uint8_t>(std::min(255.0f, static_cast<float>(baseColor[2]) * factor));
            rgba[idx + 3] = baseColor[3];
        }
    }
    return addTextureRgba8(width, height, std::move(rgba), true, wrapU, wrapV);
}

std::uint32_t ArtStore::addGradientTexture(std::uint32_t width,
                                           std::uint32_t height,
                                           std::array<std::uint8_t, 4> colorA,
                                           std::array<std::uint8_t, 4> colorB,
                                           bool radial,
                                           TextureWrap wrapU,
                                           TextureWrap wrapV) {
    if (width == 0 || height == 0) {
        throw std::runtime_error("ArtStore::addGradientTexture: invalid dimensions");
    }
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(width) * height * 4U);
    for (std::uint32_t y = 0; y < height; ++y) {
        const float v = static_cast<float>(y) / static_cast<float>(std::max<std::uint32_t>(height - 1U, 1U));
        for (std::uint32_t x = 0; x < width; ++x) {
            const float u = static_cast<float>(x) / static_cast<float>(std::max<std::uint32_t>(width - 1U, 1U));
            float t = u;
            if (radial) {
                const float dx = (u - 0.5f) * 2.0f;
                const float dy = (v - 0.5f) * 2.0f;
                t = std::clamp(std::sqrt(dx * dx + dy * dy), 0.0f, 1.0f);
            }
            const std::size_t idx = (static_cast<std::size_t>(y) * width + x) * 4U;
            for (std::size_t c = 0; c < 4U; ++c) {
                const float a = static_cast<float>(colorA[c]);
                const float b = static_cast<float>(colorB[c]);
                rgba[idx + c] = static_cast<std::uint8_t>(std::clamp(a + (b - a) * t, 0.0f, 255.0f));
            }
        }
    }
    return addTextureRgba8(width, height, std::move(rgba), true, wrapU, wrapV);
}

std::uint32_t ArtStore::addProceduralNormalMap(std::uint32_t width,
                                               std::uint32_t height,
                                               NormalPatternKind pattern,
                                               float amplitude,
                                               float frequency,
                                               TextureWrap wrapU,
                                               TextureWrap wrapV) {
    if (width == 0 || height == 0) {
        throw std::runtime_error("ArtStore::addProceduralNormalMap: invalid dimensions");
    }
    constexpr float kTwoPi = 6.28318530718f;
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(width) * height * 4U);
    for (std::uint32_t y = 0; y < height; ++y) {
        const float v = static_cast<float>(y) / static_cast<float>(height);
        for (std::uint32_t x = 0; x < width; ++x) {
            const float u = static_cast<float>(x) / static_cast<float>(width);
            float nx = 0.0f;
            float ny = 0.0f;
            switch (pattern) {
                case NormalPatternKind::Ripple: {
                    nx = amplitude * std::sin(u * kTwoPi * frequency);
                    ny = amplitude * std::cos(v * kTwoPi * frequency);
                    break;
                }
                case NormalPatternKind::Knurled: {
                    const float d1 = std::sin((u + v) * kTwoPi * frequency);
                    const float d2 = std::sin((u - v) * kTwoPi * frequency);
                    nx = amplitude * (d1 + d2) * 0.5f;
                    ny = amplitude * (d1 - d2) * 0.5f;
                    break;
                }
                case NormalPatternKind::Brushed: {
                    nx = amplitude * 0.12f * std::sin(u * kTwoPi * frequency);
                    ny = amplitude * std::sin(v * kTwoPi * frequency * 4.0f);
                    break;
                }
                case NormalPatternKind::HexGrid: {
                    const float s1 = std::sin(u * kTwoPi * frequency);
                    const float s2 = std::sin((0.5f * u + 0.8660254f * v) * kTwoPi * frequency);
                    const float s3 = std::sin((-0.5f * u + 0.8660254f * v) * kTwoPi * frequency);
                    nx = amplitude * (s1 + 0.5f * (s2 - s3)) * 0.5f;
                    ny = amplitude * 0.8660254f * (s2 + s3) * 0.5f;
                    break;
                }
            }
            const float nz = std::sqrt(std::max(0.001f, 1.0f - nx * nx - ny * ny));
            const float invLen = 1.0f / std::sqrt(nx * nx + ny * ny + nz * nz);
            const std::size_t idx = (static_cast<std::size_t>(y) * width + x) * 4U;
            rgba[idx + 0] = floatToByte((nx * invLen) * 0.5f + 0.5f);
            rgba[idx + 1] = floatToByte((ny * invLen) * 0.5f + 0.5f);
            rgba[idx + 2] = floatToByte((nz * invLen) * 0.5f + 0.5f);
            rgba[idx + 3] = 255;
        }
    }
    return addTextureRgba8(width, height, std::move(rgba), false, wrapU, wrapV);
}

std::uint32_t ArtStore::addMaterial(MaterialNode material) {
    if (impl_ == nullptr) {
        throw std::runtime_error("ArtStore::addMaterial: null store");
    }
    material.id = static_cast<std::uint32_t>(impl_->materials.size() + 1U);
    impl_->filamentMaterials.push_back(FilamentMaterialNode::fromMaterialNode(material));
    impl_->materials.push_back(std::move(material));
    return impl_->materials.back().id;
}

std::uint32_t ArtStore::addFilamentMaterial(FilamentMaterialNode material) {
    if (impl_ == nullptr) {
        throw std::runtime_error("ArtStore::addFilamentMaterial: null store");
    }
    material.id = static_cast<std::uint32_t>(impl_->materials.size() + 1U);
    impl_->materials.push_back(material.toMaterialNode());
    impl_->filamentMaterials.push_back(std::move(material));
    return impl_->materials.back().id;
}

std::uint32_t ArtStore::addCyclesMaterial(CyclesMaterialNode material) {
    if (impl_ == nullptr) {
        throw std::runtime_error("ArtStore::addCyclesMaterial: null store");
    }
    const std::uint32_t idx = static_cast<std::uint32_t>(impl_->cyclesMaterials.size() + 1U);
    const std::uint32_t taggedId = kCyclesArtIdTag | idx;
    material.id = taggedId;
    impl_->cyclesMaterialViews.push_back(material.toMaterialNode());
    impl_->cyclesMaterials.push_back(std::move(material));
    return taggedId;
}

std::uint32_t ArtStore::addLuisaMaterial(LuisaMaterialNode material) {
    if (impl_ == nullptr) {
        throw std::runtime_error("ArtStore::addLuisaMaterial: null store");
    }
    const std::uint32_t idx = static_cast<std::uint32_t>(impl_->luisaMaterials.size() + 1U);
    const std::uint32_t taggedId = kLuisaArtIdTag | idx;
    material.id = taggedId;
    impl_->luisaMaterialViews.push_back(material.toMaterialNode());
    impl_->luisaMaterials.push_back(std::move(material));
    return taggedId;
}

std::uint32_t ArtStore::addVolumeMaterial(VolumeMaterialNode material) {
    if (impl_ == nullptr) {
        throw std::runtime_error("ArtStore::addVolumeMaterial: null store");
    }
    const std::uint32_t idx = static_cast<std::uint32_t>(impl_->volumeMaterials.size() + 1U);
    const std::uint32_t taggedId = kVolumeArtIdTag | idx;
    material.id = taggedId;
    impl_->volumeMaterials.push_back(std::move(material));
    return taggedId;
}

std::uint32_t ArtStore::addLight(LightNode light) {
    if (impl_ == nullptr) {
        throw std::runtime_error("ArtStore::addLight: null store");
    }
    light.id = static_cast<std::uint32_t>(impl_->lights.size() + 1U);
    impl_->lights.push_back(std::move(light));
    return impl_->lights.back().id;
}

void ArtStore::clearLights() noexcept {
    if (impl_ != nullptr) {
        impl_->lights.clear();
    }
}

void ArtStore::setEnvironment(EnvironmentNode env) noexcept {
    if (impl_ != nullptr) {
        impl_->environment = env;
    }
}

void ArtStore::bindMaterialToGeometry(std::uint32_t geometryNodeId, std::uint32_t materialId) {
    if (impl_ == nullptr || geometryNodeId == 0) {
        return;
    }
    if (materialId == 0) {
        impl_->geometryBindings.erase(geometryNodeId);
    } else {
        impl_->geometryBindings[geometryNodeId] = materialId;
    }
}

std::uint32_t ArtStore::boundMaterialForGeometry(std::uint32_t geometryNodeId) const noexcept {
    if (impl_ == nullptr) {
        return 0;
    }
    if (auto it = impl_->geometryBindings.find(geometryNodeId); it != impl_->geometryBindings.end()) {
        return it->second;
    }
    return 0;
}

const TextureAsset* ArtStore::findTexture(std::uint32_t id) const noexcept {
    if (impl_ == nullptr || id == 0 || id > impl_->textures.size()) {
        return nullptr;
    }
    return &impl_->textures[id - 1U];
}

const MaterialNode* ArtStore::findMaterial(std::uint32_t id) const noexcept {
    if (impl_ == nullptr || id == 0) {
        return nullptr;
    }
    if ((id & kCyclesArtIdTag) != 0) {
        const std::uint32_t idx = id & ~kCyclesArtIdTag;
        if (idx == 0 || idx > impl_->cyclesMaterialViews.size()) {
            return nullptr;
        }
        return &impl_->cyclesMaterialViews[idx - 1U];
    }
    if ((id & kLuisaArtIdTag) != 0) {
        const std::uint32_t idx = id & ~kLuisaArtIdTag;
        if (idx == 0 || idx > impl_->luisaMaterialViews.size()) {
            return nullptr;
        }
        return &impl_->luisaMaterialViews[idx - 1U];
    }
    if ((id & (kVectorArtIdTag | kCustomShaderArtIdTag)) != 0 || id > impl_->materials.size()) {
        return nullptr;
    }
    return &impl_->materials[id - 1U];
}

const FilamentMaterialNode* ArtStore::findFilamentMaterial(std::uint32_t id) const noexcept {
    if (impl_ == nullptr || id == 0 ||
        (id & (kVectorArtIdTag | kCustomShaderArtIdTag | kCyclesArtIdTag | kLuisaArtIdTag)) != 0 ||
        id > impl_->filamentMaterials.size()) {
        return nullptr;
    }
    return &impl_->filamentMaterials[id - 1U];
}

const CyclesMaterialNode* ArtStore::findCyclesMaterial(std::uint32_t id) const noexcept {
    if (impl_ == nullptr || (id & kCyclesArtIdTag) == 0) {
        return nullptr;
    }
    const std::uint32_t idx = id & ~kCyclesArtIdTag;
    if (idx == 0 || idx > impl_->cyclesMaterials.size()) {
        return nullptr;
    }
    return &impl_->cyclesMaterials[idx - 1U];
}

const LuisaMaterialNode* ArtStore::findLuisaMaterial(std::uint32_t id) const noexcept {
    if (impl_ == nullptr || (id & kLuisaArtIdTag) == 0) {
        return nullptr;
    }
    const std::uint32_t idx = id & ~kLuisaArtIdTag;
    if (idx == 0 || idx > impl_->luisaMaterials.size()) {
        return nullptr;
    }
    return &impl_->luisaMaterials[idx - 1U];
}

const VolumeMaterialNode* ArtStore::findVolumeMaterial(std::uint32_t id) const noexcept {
    if (impl_ == nullptr || (id & kVolumeArtIdTag) == 0) {
        return nullptr;
    }
    const std::uint32_t idx = id & ~kVolumeArtIdTag;
    if (idx == 0 || idx > impl_->volumeMaterials.size()) {
        return nullptr;
    }
    return &impl_->volumeMaterials[idx - 1U];
}

const std::vector<LightNode>& ArtStore::lights() const noexcept {
    static const std::vector<LightNode> kEmpty;
    return impl_ != nullptr ? impl_->lights : kEmpty;
}

const EnvironmentNode& ArtStore::environment() const noexcept {
    static const EnvironmentNode kDefault{};
    return impl_ != nullptr ? impl_->environment : kDefault;
}

std::size_t ArtStore::textureCount() const noexcept {
    return impl_ != nullptr ? impl_->textures.size() : 0U;
}

std::size_t ArtStore::materialCount() const noexcept {
    return impl_ != nullptr ? impl_->materials.size() : 0U;
}

std::size_t ArtStore::lightCount() const noexcept {
    return impl_ != nullptr ? impl_->lights.size() : 0U;
}

MaterialNode makeBrushedAluminum(std::uint32_t normalMapId) {
    MaterialNode m{};
    m.baseColor = {0.82f, 0.85f, 0.89f, 1.0f};
    m.metallic = 0.96f;
    m.roughness = 0.24f;
    m.anisotropy = 0.65f;
    m.anisotropyDirection = {1.0f, 0.0f, 0.0f};
    m.normalMapId = normalMapId;
    m.normalScale = 0.8f;
    return m;
}

MaterialNode makeAnodizedCopper(std::uint32_t normalMapId) {
    MaterialNode m{};
    m.baseColor = {0.92f, 0.52f, 0.30f, 1.0f};
    m.metallic = 0.92f;
    m.roughness = 0.22f;
    m.clearCoat = 0.35f;
    m.clearCoatRoughness = 0.08f;
    m.normalMapId = normalMapId;
    return m;
}

MaterialNode makeCarPaint(std::array<float, 4> baseColor) {
    MaterialNode m{};
    m.baseColor = baseColor;
    m.metallic = 0.45f;
    m.roughness = 0.22f;
    m.clearCoat = 1.0f;
    m.clearCoatRoughness = 0.04f;
    m.reflectance = 0.65f;
    return m;
}

MaterialNode makeMattePlastic(std::array<float, 4> baseColor) {
    MaterialNode m{};
    m.baseColor = baseColor;
    m.metallic = 0.0f;
    m.roughness = 0.58f;
    m.reflectance = 0.45f;
    return m;
}

MaterialNode makeRubber(std::array<float, 4> baseColor) {
    MaterialNode m{};
    m.baseColor = baseColor;
    m.metallic = 0.0f;
    m.roughness = 0.85f;
    m.reflectance = 0.35f;
    m.sheenColor = {0.18f, 0.18f, 0.20f};
    m.sheenRoughness = 0.7f;
    return m;
}

MaterialNode makeEmissiveNeon(std::array<float, 3> color, float intensity) {
    MaterialNode m{};
    m.baseColor = {color[0] * 0.25f, color[1] * 0.25f, color[2] * 0.25f, 1.0f};
    m.metallic = 0.0f;
    m.roughness = 0.25f;
    m.emissive = color;
    m.emissiveIntensity = intensity;
    return m;
}

MaterialNode makeCeramic(std::array<float, 4> baseColor) {
    MaterialNode m{};
    m.baseColor = baseColor;
    m.metallic = 0.0f;
    m.roughness = 0.14f;
    m.clearCoat = 0.85f;
    m.clearCoatRoughness = 0.03f;
    m.reflectance = 0.6f;
    return m;
}

std::uint32_t ArtStore::addVectorArt(VectorArtNode vectorArt) {
    impl_->vectorArts.push_back(std::move(vectorArt));
    return kVectorArtIdTag | static_cast<std::uint32_t>(impl_->vectorArts.size());
}

std::uint32_t ArtStore::addCustomShaderArt(CustomShaderArtNode customArt) {
    impl_->customShaderArts.push_back(std::move(customArt));
    return kCustomShaderArtIdTag | static_cast<std::uint32_t>(impl_->customShaderArts.size());
}

std::uint32_t ArtStore::addArt(ArtPayload payload) {
    return std::visit(
        [this](auto&& node) -> std::uint32_t {
            using T = std::decay_t<decltype(node)>;
            if constexpr (std::is_same_v<T, FilamentMaterialNode>) {
                return addFilamentMaterial(std::forward<decltype(node)>(node));
            } else if constexpr (std::is_same_v<T, CyclesMaterialNode>) {
                return addCyclesMaterial(std::forward<decltype(node)>(node));
            } else if constexpr (std::is_same_v<T, LuisaMaterialNode>) {
                return addLuisaMaterial(std::forward<decltype(node)>(node));
            } else if constexpr (std::is_same_v<T, VolumeMaterialNode>) {
                return addVolumeMaterial(std::forward<decltype(node)>(node));
            } else if constexpr (std::is_same_v<T, VectorArtNode>) {
                return addVectorArt(std::forward<decltype(node)>(node));
            } else {
                return addCustomShaderArt(std::forward<decltype(node)>(node));
            }
        },
        std::move(payload));
}

const VectorArtNode* ArtStore::findVectorArt(std::uint32_t id) const noexcept {
    if ((id & kVectorArtIdTag) == 0) {
        return nullptr;
    }
    const std::uint32_t idx = id & ~kVectorArtIdTag;
    if (idx == 0 || idx > impl_->vectorArts.size()) {
        return nullptr;
    }
    return &impl_->vectorArts[idx - 1U];
}

const CustomShaderArtNode* ArtStore::findCustomShaderArt(std::uint32_t id) const noexcept {
    if ((id & kCustomShaderArtIdTag) == 0) {
        return nullptr;
    }
    const std::uint32_t idx = id & ~kCustomShaderArtIdTag;
    if (idx == 0 || idx > impl_->customShaderArts.size()) {
        return nullptr;
    }
    return &impl_->customShaderArts[idx - 1U];
}

std::optional<ArtPayload> ArtStore::findArt(std::uint32_t id) const {
    if (id == 0) {
        return std::nullopt;
    }
    if ((id & kVectorArtIdTag) != 0) {
        if (const auto* va = findVectorArt(id); va != nullptr) {
            return ArtPayload{*va};
        }
        return std::nullopt;
    }
    if ((id & kCustomShaderArtIdTag) != 0) {
        if (const auto* ca = findCustomShaderArt(id); ca != nullptr) {
            return ArtPayload{*ca};
        }
        return std::nullopt;
    }
    if ((id & kCyclesArtIdTag) != 0) {
        if (const auto* cm = findCyclesMaterial(id); cm != nullptr) {
            return ArtPayload{*cm};
        }
        return std::nullopt;
    }
    if ((id & kLuisaArtIdTag) != 0) {
        if (const auto* lm = findLuisaMaterial(id); lm != nullptr) {
            return ArtPayload{*lm};
        }
        return std::nullopt;
    }
    if ((id & kVolumeArtIdTag) != 0) {
        if (const auto* vm = findVolumeMaterial(id); vm != nullptr) {
            return ArtPayload{*vm};
        }
        return std::nullopt;
    }
    if (const auto* fm = findFilamentMaterial(id); fm != nullptr) {
        return ArtPayload{*fm};
    }
    return std::nullopt;
}

std::size_t ArtStore::vectorArtCount() const noexcept {
    return impl_->vectorArts.size();
}

void applyThreePointStudioLighting(ArtStore& store) {
    store.clearLights();

    LightNode key{};
    key.kind = LightKind::Directional;
    key.direction = {-0.6, -1.0, -0.5};
    key.color = {1.0f, 0.97f, 0.92f};
    key.intensity = 115000.0f;
    key.castShadows = true;
    key.studioSpace = true;
    static_cast<void>(store.addLight(key));

    LightNode fill{};
    fill.kind = LightKind::Point;
    fill.position = {-3.0, 1.8, 2.8};
    fill.color = {0.55f, 0.78f, 1.0f};
    fill.intensity = 75000.0f;
    fill.falloff = 14.0;
    fill.studioSpace = true;
    static_cast<void>(store.addLight(fill));

    LightNode rim{};
    rim.kind = LightKind::Spot;
    rim.position = {2.5, 2.6, -2.8};
    rim.direction = {-0.6, -0.5, 0.65};
    rim.color = {1.0f, 0.82f, 0.65f};
    rim.intensity = 95000.0f;
    rim.falloff = 16.0;
    rim.spotInnerConeRad = 0.30f;
    rim.spotOuterConeRad = 0.72f;
    rim.studioSpace = true;
    static_cast<void>(store.addLight(rim));

    EnvironmentNode env{};
    env.skyColor = {0.36f, 0.48f, 0.68f};
    env.horizonColor = {0.26f, 0.30f, 0.36f};
    env.groundColor = {0.14f, 0.12f, 0.11f};
    env.ambientColor = {0.35f, 0.38f, 0.44f};
    env.iblIntensity = 38000.0f;
    store.setEnvironment(env);
}

void applyOutdoorSunLighting(ArtStore& store) {
    store.clearLights();

    LightNode sun{};
    sun.kind = LightKind::Directional;
    sun.direction = {-0.45, -0.88, -0.35};
    sun.color = {1.0f, 0.95f, 0.86f};
    sun.intensity = 130000.0f;
    sun.castShadows = true;
    static_cast<void>(store.addLight(sun));

    EnvironmentNode env{};
    env.skyColor = {0.42f, 0.66f, 0.98f};
    env.horizonColor = {0.68f, 0.78f, 0.90f};
    env.groundColor = {0.22f, 0.20f, 0.16f};
    env.ambientColor = {0.45f, 0.56f, 0.72f};
    env.iblIntensity = 45000.0f;
    store.setEnvironment(env);
}

std::uint32_t ArtNodeGraph::addNode(ArtShaderNode node) {
    node.id = static_cast<std::uint32_t>(nodes_.size() + 1U);
    nodes_.push_back(std::move(node));
    return nodes_.back().id;
}

void ArtNodeGraph::connect(std::uint32_t fromNode, ArtSocket fromSocket,
                           std::uint32_t toNode, ArtSocket toSocket) {
    if (fromNode == 0 || fromNode > nodes_.size() || toNode == 0 || toNode > nodes_.size()) {
        throw std::runtime_error("ArtNodeGraph::connect: invalid node id");
    }
    links_.push_back(ArtNodeLink{fromNode, fromSocket, toNode, toSocket});
}

std::uint32_t ArtNodeGraph::compileToMaterial(ArtStore& store,
                                              std::uint32_t bsdfNodeId,
                                              std::uint32_t proceduralTexRes) const {
    if (bsdfNodeId == 0 || bsdfNodeId > nodes_.size()) {
        throw std::runtime_error("ArtNodeGraph::compileToMaterial: invalid bsdfNodeId");
    }
    const ArtShaderNode& bsdf = nodes_[bsdfNodeId - 1U];
    if (bsdf.kind != ArtShaderNodeKind::PrincipledBSDF) {
        throw std::runtime_error("ArtNodeGraph::compileToMaterial: target node must be PrincipledBSDF");
    }

    auto findIncoming = [&](std::uint32_t targetId, ArtSocket socket) -> const ArtNodeLink* {
        for (const auto& l : links_) {
            if (l.toNode == targetId && l.toSocket == socket) {
                return &l;
            }
        }
        return nullptr;
    };

    MaterialNode mat = bsdf.baseMaterial;
    std::uint32_t mappingNodeId = 0;

    auto evalColorOrTexture = [&](auto& self, std::uint32_t nodeId) -> std::uint32_t {
        const ArtShaderNode& n = nodes_[nodeId - 1U];
        if (mappingNodeId == 0) {
            if (const auto* uvLink = findIncoming(nodeId, ArtSocket::UV)) {
                mappingNodeId = uvLink->fromNode;
            }
        }
        switch (n.kind) {
            case ArtShaderNodeKind::ImageTexture:
                return n.textureId;
            case ArtShaderNodeKind::CheckerTexture:
                return store.addCheckerTexture(
                    proceduralTexRes, proceduralTexRes,
                    colorFloatToByte(n.colorA), colorFloatToByte(n.colorB),
                    std::max<std::uint32_t>(n.integerA, 1U),
                    std::max<std::uint32_t>(n.integerB, 1U));
            case ArtShaderNodeKind::BrushedMetalTexture:
                return store.addBrushedMetalTexture(
                    proceduralTexRes, proceduralTexRes,
                    colorFloatToByte(n.colorA), n.scalarA);
            case ArtShaderNodeKind::GradientTexture:
                return store.addGradientTexture(
                    proceduralTexRes, proceduralTexRes,
                    colorFloatToByte(n.colorA), colorFloatToByte(n.colorB),
                    n.scalarA > 0.5f);
            case ArtShaderNodeKind::ColorRamp: {
                return store.addGradientTexture(
                    proceduralTexRes, proceduralTexRes,
                    colorFloatToByte(n.colorA), colorFloatToByte(n.colorB),
                    false);
            }
            case ArtShaderNodeKind::MixColor: {
                std::uint32_t texIdA = 0;
                std::uint32_t texIdB = 0;
                if (const auto* linkA = findIncoming(nodeId, ArtSocket::ColorA)) {
                    texIdA = self(self, linkA->fromNode);
                }
                if (const auto* linkB = findIncoming(nodeId, ArtSocket::ColorB)) {
                    texIdB = self(self, linkB->fromNode);
                }
                const TextureAsset* ta = store.findTexture(texIdA);
                const TextureAsset* tb = store.findTexture(texIdB);
                const float f = std::clamp(n.scalarA, 0.0f, 1.0f);
                const bool hasTexA = (ta != nullptr && ta->width > 0 && ta->height > 0 && !ta->rgbaBytes.empty());
                const bool hasTexB = (tb != nullptr && tb->width > 0 && tb->height > 0 && !tb->rgbaBytes.empty());
                if (!hasTexA && !hasTexB) {
                    std::array<std::uint8_t, 4> mixed{};
                    for (std::size_t c = 0; c < 4U; ++c) {
                        mixed[c] = floatToByte(n.colorA[c] + (n.colorB[c] - n.colorA[c]) * f);
                    }
                    return store.addTextureRgba8(
                        1, 1, std::vector<std::uint8_t>{mixed[0], mixed[1], mixed[2], mixed[3]}, true);
                }

                const std::uint32_t outW = std::max(hasTexA ? ta->width : 1U, hasTexB ? tb->width : 1U);
                const std::uint32_t outH = std::max(hasTexA ? ta->height : 1U, hasTexB ? tb->height : 1U);
                std::vector<std::uint8_t> outBytes(static_cast<std::size_t>(outW) * outH * 4U);
                auto sampleTexOrConst = [](const TextureAsset* tex, bool hasTex,
                                           const std::array<float, 4>& fallback,
                                           std::uint32_t x, std::uint32_t y,
                                           std::uint32_t w, std::uint32_t h) -> std::array<float, 4> {
                    if (!hasTex) {
                        return fallback;
                    }
                    const std::uint32_t sx = (x * tex->width) / w;
                    const std::uint32_t sy = (y * tex->height) / h;
                    const std::size_t idx = (static_cast<std::size_t>(sy) * tex->width + sx) * 4U;
                    return {
                        tex->rgbaBytes[idx + 0] / 255.0f,
                        tex->rgbaBytes[idx + 1] / 255.0f,
                        tex->rgbaBytes[idx + 2] / 255.0f,
                        tex->rgbaBytes[idx + 3] / 255.0f,
                    };
                };
                for (std::uint32_t y = 0; y < outH; ++y) {
                    for (std::uint32_t x = 0; x < outW; ++x) {
                        const auto ca = sampleTexOrConst(ta, hasTexA, n.colorA, x, y, outW, outH);
                        const auto cb = sampleTexOrConst(tb, hasTexB, n.colorB, x, y, outW, outH);
                        const std::size_t dst = (static_cast<std::size_t>(y) * outW + x) * 4U;
                        for (std::size_t c = 0; c < 4U; ++c) {
                            outBytes[dst + c] = floatToByte(ca[c] + (cb[c] - ca[c]) * f);
                        }
                    }
                }
                return store.addTextureRgba8(outW, outH, std::move(outBytes), true);
            }
            default:
                return 0;
        }
    };

    if (const auto* bcLink = findIncoming(bsdfNodeId, ArtSocket::BaseColor)) {
        mat.baseColorMapId = evalColorOrTexture(evalColorOrTexture, bcLink->fromNode);
    }
    if (const auto* normLink = findIncoming(bsdfNodeId, ArtSocket::Normal)) {
        const ArtShaderNode& nn = nodes_[normLink->fromNode - 1U];
        if (nn.kind == ArtShaderNodeKind::NormalMap) {
            mat.normalScale = nn.scalarA;
            if (nn.textureId != 0) {
                mat.normalMapId = nn.textureId;
            } else {
                mat.normalMapId = store.addProceduralNormalMap(
                    proceduralTexRes, proceduralTexRes, nn.normalPattern,
                    nn.scalarB > 0.0f ? nn.scalarB : 0.25f,
                    nn.scalarC > 0.0f ? nn.scalarC : 6.0f);
            }
            if (mappingNodeId == 0) {
                if (const auto* uvLink = findIncoming(nn.id, ArtSocket::UV)) {
                    mappingNodeId = uvLink->fromNode;
                }
            }
        } else if (nn.kind == ArtShaderNodeKind::ImageTexture) {
            mat.normalMapId = nn.textureId;
        }
    }
    if (const auto* emLink = findIncoming(bsdfNodeId, ArtSocket::Emissive)) {
        mat.emissiveMapId = evalColorOrTexture(evalColorOrTexture, emLink->fromNode);
    }
    if (const auto* aoLink = findIncoming(bsdfNodeId, ArtSocket::AO)) {
        mat.aoMapId = evalColorOrTexture(evalColorOrTexture, aoLink->fromNode);
    }
    if (const auto* mrLink = findIncoming(bsdfNodeId, ArtSocket::Roughness)) {
        const ArtShaderNode& mn = nodes_[mrLink->fromNode - 1U];
        if (mn.kind == ArtShaderNodeKind::ImageTexture) {
            mat.metallicRoughnessMapId = mn.textureId;
        }
    }

    if (mappingNodeId != 0) {
        const ArtShaderNode& mapNode = nodes_[mappingNodeId - 1U];
        if (mapNode.kind == ArtShaderNodeKind::Mapping) {
            mat.uvScaleX = mapNode.uvScale[0];
            mat.uvScaleY = mapNode.uvScale[1];
            mat.uvOffsetX = mapNode.uvOffset[0];
            mat.uvOffsetY = mapNode.uvOffset[1];
            mat.uvRotationRad = mapNode.uvRotationRad;
        }
    }

    return store.addMaterial(std::move(mat));
}

} // namespace stucanvas::art
