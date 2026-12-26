module;

#include "utils/pinned_vector.hpp"
#include <boost/unordered/unordered_flat_map.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <tuple>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

module stucanvas.art;

namespace stucanvas::art {

namespace {

inline constexpr std::uint32_t kVectorArtIdTag = 0x80000000U;
inline constexpr std::uint32_t kCustomShaderArtIdTag = 0x40000000U;
inline constexpr std::uint32_t kOpenPbrArtIdTag = 0x20000000U;
inline constexpr std::uint32_t kAnimeArtIdTag = 0x10000000U;
inline constexpr std::uint32_t kVolumeArtIdTag = 0x08000000U;

std::uint8_t floatToByte(float v) noexcept {
    const float clamped = std::clamp(v, 0.0f, 1.0f);
    return static_cast<std::uint8_t>(std::lround(clamped * 255.0f));
}

bool texturesEqual(const TextureAsset& a, const TextureAsset& b) noexcept {
    return a.width == b.width && a.height == b.height && a.format == b.format &&
           a.wrapU == b.wrapU && a.wrapV == b.wrapV &&
           a.minFilter == b.minFilter && a.magFilter == b.magFilter &&
           a.rgbaBytes == b.rgbaBytes && a.floatPixels == b.floatPixels;
}

template <typename T>
void validateSurfaceMaterial(T& material) {
    const T defaults{};
    auto bounded = [](float value, float lo, float hi, float fallback) {
        return std::isnan(value) ? fallback : std::clamp(value, lo, hi);
    };
    const auto finiteArray = [](auto& values, const auto& fallback) {
        for (std::size_t i = 0; i < values.size(); ++i) {
            if (!std::isfinite(values[i])) values[i] = fallback[i];
        }
    };
    const auto finite = [](float& value, float fallback) {
        if (!std::isfinite(value)) value = fallback;
    };
    finiteArray(material.baseColor, defaults.baseColor);
    finiteArray(material.emissive, defaults.emissive);
    finiteArray(material.sheenColor, defaults.sheenColor);
    finiteArray(material.anisotropyDirection, defaults.anisotropyDirection);
    finite(material.normalScale, defaults.normalScale);
    finite(material.triplanarSharpness, defaults.triplanarSharpness);
    finite(material.uvScaleX, defaults.uvScaleX);
    finite(material.uvScaleY, defaults.uvScaleY);
    finite(material.uvOffsetX, defaults.uvOffsetX);
    finite(material.uvOffsetY, defaults.uvOffsetY);
    finite(material.uvRotationRad, defaults.uvRotationRad);
    if (material.mappingMode > TextureMappingMode::ExplicitUV) material.mappingMode = defaults.mappingMode;
    material.metallic = bounded(material.metallic, 0.0f, 1.0f, defaults.metallic);
    material.roughness = bounded(material.roughness, 0.0f, 1.0f, defaults.roughness);
    material.clearCoat = bounded(material.clearCoat, 0.0f, 1.0f, defaults.clearCoat);
    material.clearCoatRoughness = bounded(material.clearCoatRoughness, 0.0f, 1.0f, defaults.clearCoatRoughness);
    material.anisotropy = bounded(material.anisotropy, -0.95f, 0.95f, defaults.anisotropy);
}

void validateVolumeMaterial(VolumeMaterialNode& material) {
    const VolumeMaterialNode defaults{};
    auto atLeast = [](float value, float lo, float fallback) {
        return std::isfinite(value) ? std::max(lo, value) : fallback;
    };
    material.densityPerMeter = atLeast(material.densityPerMeter, 0.0f, defaults.densityPerMeter);
    material.henyeyGreensteinG = std::isnan(material.henyeyGreensteinG)
        ? defaults.henyeyGreensteinG : std::clamp(material.henyeyGreensteinG, -0.95f, 0.95f);
    material.emissionIntensityScale = atLeast(material.emissionIntensityScale, 0.0f, defaults.emissionIntensityScale);
    material.blackbodyEmissionScale = atLeast(material.blackbodyEmissionScale, 0.0f, defaults.blackbodyEmissionScale);
    material.temperatureScaleKelvin = atLeast(material.temperatureScaleKelvin, 0.0f, defaults.temperatureScaleKelvin);
    material.temperatureOffsetKelvin = atLeast(material.temperatureOffsetKelvin, 0.0f, defaults.temperatureOffsetKelvin);
    material.noiseStrength01 = atLeast(material.noiseStrength01, 0.0f, defaults.noiseStrength01);
    material.noiseFrequencyPerMeter = atLeast(material.noiseFrequencyPerMeter, 0.01f, defaults.noiseFrequencyPerMeter);
    material.multiScatterBoostFactor = atLeast(material.multiScatterBoostFactor, 0.0f, defaults.multiScatterBoostFactor);
    if (static_cast<std::uint8_t>(material.kind) > static_cast<std::uint8_t>(VolumeKind::Heterogeneous)) {
        material.kind = defaults.kind;
    }
    auto validateColor = [&](auto& color, const auto& fallback) {
        for (std::size_t i = 0; i < color.size(); ++i) color[i] = atLeast(color[i], 0.0f, fallback[i]);
    };
    validateColor(material.scatteringColorLinearRgb, defaults.scatteringColorLinearRgb);
    validateColor(material.absorptionColorLinearRgb, defaults.absorptionColorLinearRgb);
    validateColor(material.emissionColorLinearRgb, defaults.emissionColorLinearRgb);
}

} // namespace

struct ArtStore::Impl {
    StuCanvas::utils::PinnedVector<TextureAsset, 1> textures;
    StuCanvas::utils::PinnedVector<OpenPbrMaterialNode, 1> openPbrMaterials;
    StuCanvas::utils::PinnedVector<AnimeMaterialNode, 1> animeMaterials;
    StuCanvas::utils::PinnedVector<VolumeMaterialNode, 1> volumeMaterials;
    StuCanvas::utils::PinnedVector<VectorArtNode, 1> vectorArts;
    StuCanvas::utils::PinnedVector<CustomShaderArtNode, 1> customShaderArts;
    boost::unordered_flat_map<std::uint32_t, std::uint32_t> geometryBindings;
    boost::unordered_flat_map<std::uint32_t, std::vector<std::uint32_t>> artToGeometries;
    boost::unordered_flat_map<std::uint64_t, std::vector<std::uint32_t>> textureBuckets;

    std::uint32_t insertOrReuseTexture(TextureAsset tex) {
        auto& bucket = textureBuckets[tex.contentHash];
        for (const std::uint32_t existingId : bucket) {
            if (texturesEqual(textures[existingId - 1U], tex)) {
                return existingId;
            }
        }
        const std::uint32_t outId = static_cast<std::uint32_t>(textures.size() + 1U);
        tex.id = outId;
        textures.push_back(std::move(tex));
        bucket.push_back(outId);
        return outId;
    }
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

std::uint32_t ArtStore::addTextureRgba8(TextureRgba8Desc desc) {
    auto& [designatedInitOnly, width, height, rgba, srgb, wrapU, wrapV, minFilter, magFilter] = desc;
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
    return impl_->insertOrReuseTexture(std::move(tex));
}

std::uint32_t ArtStore::addTextureFloat32(TextureFloat32Desc desc) {
    auto& [designatedInitOnly, width, height, rgbaFloat, wrapU, wrapV, minFilter, magFilter] = desc;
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
    return impl_->insertOrReuseTexture(std::move(tex));
}

std::uint32_t ArtStore::addCheckerTexture(CheckerTextureDesc desc) {
    auto& [designatedInitOnly, width, height, colorA, colorB, cellsX, cellsY, wrapU, wrapV] = desc;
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
    return addTextureRgba8({
        .width = width,
        .height = height,
        .rgba = std::move(rgba),
        .srgb = true,
        .wrapU = wrapU,
        .wrapV = wrapV,
    });
}

std::uint32_t ArtStore::addGridTexture(GridTextureDesc desc) {
    auto& [designatedInitOnly, width, height, bgColor, lineColor, cellsX, cellsY, lineWidthPx, wrapU, wrapV] = desc;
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
    return addTextureRgba8({
        .width = width,
        .height = height,
        .rgba = std::move(rgba),
        .srgb = true,
        .wrapU = wrapU,
        .wrapV = wrapV,
    });
}

std::uint32_t ArtStore::addBrushedMetalTexture(BrushedMetalTextureDesc desc) {
    auto& [designatedInitOnly, width, height, baseColor, streakStrength, wrapU, wrapV] = desc;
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
    return addTextureRgba8({
        .width = width,
        .height = height,
        .rgba = std::move(rgba),
        .srgb = true,
        .wrapU = wrapU,
        .wrapV = wrapV,
    });
}

std::uint32_t ArtStore::addGradientTexture(GradientTextureDesc desc) {
    auto& [designatedInitOnly, width, height, colorA, colorB, radial, wrapU, wrapV] = desc;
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
    return addTextureRgba8({
        .width = width,
        .height = height,
        .rgba = std::move(rgba),
        .srgb = true,
        .wrapU = wrapU,
        .wrapV = wrapV,
    });
}

std::uint32_t ArtStore::addProceduralNormalMap(ProceduralNormalMapDesc desc) {
    auto& [designatedInitOnly, width, height, pattern, amplitude, frequency, wrapU, wrapV] = desc;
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
    return addTextureRgba8({
        .width = width,
        .height = height,
        .rgba = std::move(rgba),
        .srgb = false,
        .wrapU = wrapU,
        .wrapV = wrapV,
    });
}

namespace {
float artHash2D(int ix, int iy, std::uint32_t seed) noexcept {
    std::uint64_t h = static_cast<std::uint64_t>(ix) * 374761393ULL ^
                      static_cast<std::uint64_t>(iy) * 668265263ULL ^
                      static_cast<std::uint64_t>(seed) * 1597334677ULL;
    h ^= h >> 33;
    h *= 0xff51afd7ed558ccdULL;
    h ^= h >> 33;
    return static_cast<float>(h & 0xFFFFFFULL) / static_cast<float>(0xFFFFFFULL);
}

float artValueNoise2D(float x, float y, std::uint32_t seed) noexcept {
    const int ix = static_cast<int>(std::floor(x));
    const int iy = static_cast<int>(std::floor(y));
    const float fx = x - static_cast<float>(ix);
    const float fy = y - static_cast<float>(iy);
    const float ux = fx * fx * (3.0f - 2.0f * fx);
    const float uy = fy * fy * (3.0f - 2.0f * fy);
    const float n00 = artHash2D(ix, iy, seed);
    const float n10 = artHash2D(ix + 1, iy, seed);
    const float n01 = artHash2D(ix, iy + 1, seed);
    const float n11 = artHash2D(ix + 1, iy + 1, seed);
    const float nx0 = n00 + (n10 - n00) * ux;
    const float nx1 = n01 + (n11 - n01) * ux;
    return nx0 + (nx1 - nx0) * uy;
}
} // namespace

std::uint32_t ArtStore::addNoiseTexture(NoiseTextureDesc desc) {
    auto& [designatedInitOnly, width, height, colorA, colorB, scale, octaves, seed, wrapU, wrapV] = desc;
    if (impl_ == nullptr || width == 0 || height == 0) {
        throw std::runtime_error("ArtStore::addNoiseTexture: invalid dimensions");
    }
    const std::uint32_t oct = std::clamp(octaves, 1U, 8U);
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(width) * height * 4U, 255);
    for (std::uint32_t y = 0; y < height; ++y) {
        const float v = static_cast<float>(y) / static_cast<float>(height);
        for (std::uint32_t x = 0; x < width; ++x) {
            const float u = static_cast<float>(x) / static_cast<float>(width);
            float sum = 0.0f, amp = 0.5f, norm = 0.0f, freq = scale;
            for (std::uint32_t o = 0; o < oct; ++o) {
                sum += amp * artValueNoise2D(u * freq, v * freq, seed + o * 101U);
                norm += amp;
                amp *= 0.5f;
                freq *= 2.0f;
            }
            const float t = std::clamp(sum / std::max(norm, 1e-5f), 0.0f, 1.0f);
            const std::size_t idx = (static_cast<std::size_t>(y) * width + x) * 4U;
            for (std::size_t c = 0; c < 4U; ++c) {
                rgba[idx + c] = static_cast<std::uint8_t>(
                    static_cast<float>(colorA[c]) + (static_cast<float>(colorB[c]) - static_cast<float>(colorA[c])) * t);
            }
        }
    }
    return addTextureRgba8({
        .width = width,
        .height = height,
        .rgba = std::move(rgba),
        .srgb = true,
        .wrapU = wrapU,
        .wrapV = wrapV,
    });
}

std::uint32_t ArtStore::addVoronoiTexture(VoronoiTextureDesc desc) {
    auto& [designatedInitOnly, width, height, colorA, colorB, scale, randomness, seed, wrapU, wrapV] = desc;
    if (impl_ == nullptr || width == 0 || height == 0) {
        throw std::runtime_error("ArtStore::addVoronoiTexture: invalid dimensions");
    }
    const float rnd = std::clamp(randomness, 0.0f, 1.0f);
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(width) * height * 4U, 255);
    for (std::uint32_t y = 0; y < height; ++y) {
        const float py = (static_cast<float>(y) / static_cast<float>(height)) * scale;
        const int iy = static_cast<int>(std::floor(py));
        for (std::uint32_t x = 0; x < width; ++x) {
            const float px = (static_cast<float>(x) / static_cast<float>(width)) * scale;
            const int ix = static_cast<int>(std::floor(px));
            float minD2 = 10.0f;
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    const float rx = 0.5f + (artHash2D(ix + dx, iy + dy, seed) - 0.5f) * rnd;
                    const float ry = 0.5f + (artHash2D(ix + dx, iy + dy, seed + 997U) - 0.5f) * rnd;
                    const float fx = static_cast<float>(ix + dx) + rx - px;
                    const float fy = static_cast<float>(iy + dy) + ry - py;
                    minD2 = std::min(minD2, fx * fx + fy * fy);
                }
            }
            const float t = std::clamp(std::sqrt(minD2), 0.0f, 1.0f);
            const std::size_t idx = (static_cast<std::size_t>(y) * width + x) * 4U;
            for (std::size_t c = 0; c < 4U; ++c) {
                rgba[idx + c] = static_cast<std::uint8_t>(
                    static_cast<float>(colorA[c]) + (static_cast<float>(colorB[c]) - static_cast<float>(colorA[c])) * t);
            }
        }
    }
    return addTextureRgba8({
        .width = width,
        .height = height,
        .rgba = std::move(rgba),
        .srgb = true,
        .wrapU = wrapU,
        .wrapV = wrapV,
    });
}

std::uint32_t ArtStore::addWaveTexture(WaveTextureDesc desc) {
    auto& [designatedInitOnly, width, height, colorA, colorB, scale, distortion, rings, wrapU, wrapV] = desc;
    if (impl_ == nullptr || width == 0 || height == 0) {
        throw std::runtime_error("ArtStore::addWaveTexture: invalid dimensions");
    }
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(width) * height * 4U, 255);
    for (std::uint32_t y = 0; y < height; ++y) {
        const float v = static_cast<float>(y) / static_cast<float>(height);
        for (std::uint32_t x = 0; x < width; ++x) {
            const float u = static_cast<float>(x) / static_cast<float>(width);
            const float n = artValueNoise2D(u * scale * 0.8f, v * scale * 0.8f, 77U) * distortion;
            const float coord = rings ? std::hypot(u - 0.5f, v - 0.5f) : (u + v) * 0.7071f;
            const float t = 0.5f + 0.5f * std::sin((coord * scale + n) * 6.2831853f);
            const std::size_t idx = (static_cast<std::size_t>(y) * width + x) * 4U;
            for (std::size_t c = 0; c < 4U; ++c) {
                rgba[idx + c] = static_cast<std::uint8_t>(
                    static_cast<float>(colorA[c]) + (static_cast<float>(colorB[c]) - static_cast<float>(colorA[c])) * t);
            }
        }
    }
    return addTextureRgba8({
        .width = width,
        .height = height,
        .rgba = std::move(rgba),
        .srgb = true,
        .wrapU = wrapU,
        .wrapV = wrapV,
    });
}

std::uint32_t ArtStore::addBrickTexture(BrickTextureDesc desc) {
    auto& [designatedInitOnly, width, height, brickColor, mortarColor, rows, cols, mortarThickness, wrapU, wrapV] = desc;
    if (impl_ == nullptr || width == 0 || height == 0) {
        throw std::runtime_error("ArtStore::addBrickTexture: invalid dimensions");
    }
    const float rCount = static_cast<float>(std::max(1U, rows));
    const float cCount = static_cast<float>(std::max(1U, cols));
    const float mt = std::clamp(mortarThickness, 0.0f, 0.45f);
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(width) * height * 4U, 255);
    for (std::uint32_t y = 0; y < height; ++y) {
        const float fy = (static_cast<float>(y) / static_cast<float>(height)) * rCount;
        const int row = static_cast<int>(std::floor(fy));
        const float ty = fy - static_cast<float>(row);
        const float rowShift = (row % 2 != 0) ? 0.5f : 0.0f;
        for (std::uint32_t x = 0; x < width; ++x) {
            const float fx = (static_cast<float>(x) / static_cast<float>(width)) * cCount + rowShift;
            const float tx = fx - std::floor(fx);
            const bool isMortar = (tx < mt || tx > 1.0f - mt || ty < mt || ty > 1.0f - mt);
            const auto& col = isMortar ? mortarColor : brickColor;
            const std::size_t idx = (static_cast<std::size_t>(y) * width + x) * 4U;
            for (std::size_t c = 0; c < 4U; ++c) rgba[idx + c] = col[c];
        }
    }
    return addTextureRgba8({
        .width = width,
        .height = height,
        .rgba = std::move(rgba),
        .srgb = true,
        .wrapU = wrapU,
        .wrapV = wrapV,
    });
}

std::uint32_t ArtStore::addOpenPbrMaterial(OpenPbrMaterialNode material) {
    if (impl_ == nullptr) {
        throw std::runtime_error("ArtStore::addOpenPbrMaterial: null store");
    }
    material.id = kOpenPbrArtIdTag | static_cast<std::uint32_t>(impl_->openPbrMaterials.size() + 1U);
    impl_->openPbrMaterials.push_back(std::move(material));
    return impl_->openPbrMaterials.back().id;
}

std::uint32_t ArtStore::addAnimeMaterial(AnimeMaterialNode material) {
    if (impl_ == nullptr) {
        throw std::runtime_error("ArtStore::addAnimeMaterial: null store");
    }
    material.id = kAnimeArtIdTag | static_cast<std::uint32_t>(impl_->animeMaterials.size() + 1U);
    impl_->animeMaterials.push_back(std::move(material));
    return impl_->animeMaterials.back().id;
}

std::uint32_t ArtStore::addVolumeMaterial(VolumeMaterialNode material) {
    if (impl_ == nullptr) {
        throw std::runtime_error("ArtStore::addVolumeMaterial: null store");
    }
    validateVolumeMaterial(material);
    material.id = kVolumeArtIdTag | static_cast<std::uint32_t>(impl_->volumeMaterials.size() + 1U);
    impl_->volumeMaterials.push_back(std::move(material));
    return impl_->volumeMaterials.back().id;
}

void ArtStore::bindMaterialToGeometry(std::uint32_t geometryNodeId, std::uint32_t materialId) {
    if (impl_ == nullptr || geometryNodeId == 0) {
        return;
    }
    if (const auto prevIt = impl_->geometryBindings.find(geometryNodeId); prevIt != impl_->geometryBindings.end()) {
        const std::uint32_t oldArtId = prevIt->second;
        if (oldArtId == materialId) {
            return;
        }
        if (const auto revIt = impl_->artToGeometries.find(oldArtId); revIt != impl_->artToGeometries.end()) {
            std::erase(revIt->second, geometryNodeId);
            if (revIt->second.empty()) {
                impl_->artToGeometries.erase(revIt);
            }
        }
    }
    if (materialId == 0) {
        impl_->geometryBindings.erase(geometryNodeId);
    } else {
        impl_->geometryBindings[geometryNodeId] = materialId;
        auto& vec = impl_->artToGeometries[materialId];
        if (std::find(vec.begin(), vec.end(), geometryNodeId) == vec.end()) {
            vec.push_back(geometryNodeId);
        }
    }
}

void ArtStore::unbindGeometry(std::uint32_t geometryNodeId) {
    bindMaterialToGeometry(geometryNodeId, 0U);
}

std::vector<std::uint32_t> ArtStore::boundGeometriesForArt(std::uint32_t artId) const {
    if (impl_ == nullptr || artId == 0) {
        return {};
    }
    if (const auto it = impl_->artToGeometries.find(artId); it != impl_->artToGeometries.end()) {
        return it->second;
    }
    return {};
}

bool ArtStore::updateOpenPbrMaterial(std::uint32_t materialId, OpenPbrMaterialNode material) {
    if (!impl_ || (materialId & kOpenPbrArtIdTag) == 0U) {
        return false;
    }
    const std::uint32_t idx = materialId & ~kOpenPbrArtIdTag;
    if (idx == 0U || idx > impl_->openPbrMaterials.size()) {
        return false;
    }
    material.id = materialId;
    impl_->openPbrMaterials[idx - 1U] = std::move(material);
    return true;
}

bool ArtStore::updateAnimeMaterial(std::uint32_t materialId, AnimeMaterialNode material) {
    if (!impl_ || (materialId & kAnimeArtIdTag) == 0U) {
        return false;
    }
    const std::uint32_t idx = materialId & ~kAnimeArtIdTag;
    if (idx == 0U || idx > impl_->animeMaterials.size()) {
        return false;
    }
    material.id = materialId;
    impl_->animeMaterials[idx - 1U] = std::move(material);
    return true;
}

bool ArtStore::updateVolumeMaterial(std::uint32_t materialId, VolumeMaterialNode material) {
    if (!impl_ || (materialId & kVolumeArtIdTag) == 0U) {
        return false;
    }
    const std::uint32_t idx = materialId & ~kVolumeArtIdTag;
    if (idx == 0U || idx > impl_->volumeMaterials.size()) {
        return false;
    }
    validateVolumeMaterial(material);
    material.id = materialId;
    impl_->volumeMaterials[idx - 1U] = std::move(material);
    return true;
}

bool ArtStore::updateVectorArt(std::uint32_t artId, VectorArtNode vectorArt) {
    if (!impl_ || (artId & kVectorArtIdTag) == 0U) {
        return false;
    }
    const std::uint32_t idx = artId & ~kVectorArtIdTag;
    if (idx == 0U || idx > impl_->vectorArts.size()) {
        return false;
    }
    impl_->vectorArts[idx - 1U] = std::move(vectorArt);
    return true;
}

bool ArtStore::updateCustomShaderArt(std::uint32_t artId, CustomShaderArtNode customArt) {
    if (!impl_ || (artId & kCustomShaderArtIdTag) == 0U) {
        return false;
    }
    const std::uint32_t idx = artId & ~kCustomShaderArtIdTag;
    if (idx == 0U || idx > impl_->customShaderArts.size()) {
        return false;
    }
    impl_->customShaderArts[idx - 1U] = std::move(customArt);
    return true;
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

const OpenPbrMaterialNode* ArtStore::findOpenPbrMaterial(std::uint32_t id) const noexcept {
    if (impl_ == nullptr || (id & kOpenPbrArtIdTag) == 0) {
        return nullptr;
    }
    const std::uint32_t idx = id & ~kOpenPbrArtIdTag;
    if (idx == 0 || idx > impl_->openPbrMaterials.size()) {
        return nullptr;
    }
    return &impl_->openPbrMaterials[idx - 1U];
}

const AnimeMaterialNode* ArtStore::findAnimeMaterial(std::uint32_t id) const noexcept {
    if (impl_ == nullptr || (id & kAnimeArtIdTag) == 0) {
        return nullptr;
    }
    const std::uint32_t idx = id & ~kAnimeArtIdTag;
    if (idx == 0 || idx > impl_->animeMaterials.size()) {
        return nullptr;
    }
    return &impl_->animeMaterials[idx - 1U];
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

std::size_t ArtStore::textureCount() const noexcept {
    return impl_ != nullptr ? impl_->textures.size() : 0U;
}

std::size_t ArtStore::materialCount() const noexcept {
    return impl_ != nullptr ? (impl_->openPbrMaterials.size() + impl_->animeMaterials.size()) : 0U;
}

std::uint32_t ArtStore::addVectorArt(VectorArtNode vectorArt) {
    if (!impl_) throw std::logic_error("ArtStore::addVectorArt: moved-from store");
    impl_->vectorArts.push_back(std::move(vectorArt));
    return kVectorArtIdTag | static_cast<std::uint32_t>(impl_->vectorArts.size());
}

std::uint32_t ArtStore::addCustomShaderArt(CustomShaderArtNode customArt) {
    if (!impl_) throw std::logic_error("ArtStore::addCustomShaderArt: moved-from store");
    impl_->customShaderArts.push_back(std::move(customArt));
    return kCustomShaderArtIdTag | static_cast<std::uint32_t>(impl_->customShaderArts.size());
}

std::uint32_t ArtStore::addArt(ArtPayload payload) {
    return std::visit(
        [this](auto&& node) -> std::uint32_t {
            using T = std::decay_t<decltype(node)>;
            if constexpr (std::is_same_v<T, OpenPbrMaterialNode>) {
                return addOpenPbrMaterial(std::forward<decltype(node)>(node));
            } else if constexpr (std::is_same_v<T, AnimeMaterialNode>) {
                return addAnimeMaterial(std::forward<decltype(node)>(node));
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
    if (!impl_ || (id & kVectorArtIdTag) == 0) {
        return nullptr;
    }
    const std::uint32_t idx = id & ~kVectorArtIdTag;
    if (idx == 0 || idx > impl_->vectorArts.size()) {
        return nullptr;
    }
    return &impl_->vectorArts[idx - 1U];
}

const CustomShaderArtNode* ArtStore::findCustomShaderArt(std::uint32_t id) const noexcept {
    if (!impl_ || (id & kCustomShaderArtIdTag) == 0) {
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
    if ((id & kOpenPbrArtIdTag) != 0U) {
        if (const auto* om = findOpenPbrMaterial(id); om != nullptr) {
            return ArtPayload{*om};
        }
        return std::nullopt;
    }
    if ((id & kAnimeArtIdTag) != 0U) {
        if (const auto* am = findAnimeMaterial(id); am != nullptr) {
            return ArtPayload{*am};
        }
        return std::nullopt;
    }
    if ((id & kVolumeArtIdTag) != 0) {
        if (const auto* vm = findVolumeMaterial(id); vm != nullptr) {
            return ArtPayload{*vm};
        }
        return std::nullopt;
    }
    return std::nullopt;
}

std::size_t ArtStore::vectorArtCount() const noexcept {
    return impl_ ? impl_->vectorArts.size() : 0U;
}

VectorArtNode lerpVectorArt(const VectorArtNode& a, const VectorArtNode& b, float t) noexcept {
    const float u = std::clamp(t, 0.0f, 1.0f);
    const auto mixF = [u](float x, float y) noexcept { return x + (y - x) * u; };
    const auto mixC = [u](const std::array<float, 4>& x, const std::array<float, 4>& y) noexcept {
        return std::array<float, 4>{
            x[0] + (y[0] - x[0]) * u,
            x[1] + (y[1] - x[1]) * u,
            x[2] + (y[2] - x[2]) * u,
            x[3] + (y[3] - x[3]) * u,
        };
    };
    VectorArtNode out = (u < 0.5f) ? a : b;
    out.primaryColor = mixC(a.primaryColor, b.primaryColor);
    out.secondaryColor = mixC(a.secondaryColor, b.secondaryColor);
    out.accentColor = mixC(a.accentColor, b.accentColor);
    out.strokeWidthPx = mixF(a.strokeWidthPx, b.strokeWidthPx);
    out.aaFeatherPx = mixF(a.aaFeatherPx, b.aaFeatherPx);
    out.glowIntensity = mixF(a.glowIntensity, b.glowIntensity);
    out.ringThicknessRatio = mixF(a.ringThicknessRatio, b.ringThicknessRatio);
    out.outlineWidthPx = mixF(a.outlineWidthPx, b.outlineWidthPx);
    out.dashPeriodPx = mixF(a.dashPeriodPx, b.dashPeriodPx);
    out.dashDuty = mixF(a.dashDuty, b.dashDuty);
    out.dashPhase = mixF(a.dashPhase, b.dashPhase);
    out.pulsePhase = mixF(a.pulsePhase, b.pulsePhase);
    out.pulseWidth = mixF(a.pulseWidth, b.pulseWidth);
    out.pulseIntensity = mixF(a.pulseIntensity, b.pulseIntensity);
    out.ambientStrength = mixF(a.ambientStrength, b.ambientStrength);
    out.diffuseStrength = mixF(a.diffuseStrength, b.diffuseStrength);
    out.specularStrength = mixF(a.specularStrength, b.specularStrength);
    out.shininess = mixF(a.shininess, b.shininess);
    out.emissiveIntensity = mixF(a.emissiveIntensity, b.emissiveIntensity);
    out.backlightWrap = mixF(a.backlightWrap, b.backlightWrap);
    out.fresnelStrength = mixF(a.fresnelStrength, b.fresnelStrength);
    out.fresnelPower = mixF(a.fresnelPower, b.fresnelPower);
    out.gridScale = mixF(a.gridScale, b.gridScale);
    out.contourSpacingMeters = mixF(a.contourSpacingMeters, b.contourSpacingMeters);
    out.contourLineWidthPx = mixF(a.contourLineWidthPx, b.contourLineWidthPx);
    return out;
}

VectorArtNode VectorArtNode::lerpTo(this VectorArtNode self, const VectorArtNode& target, float t) noexcept {
    return lerpVectorArt(self, target, t);
}

OpenPbrMaterialNode lerpOpenPbrMaterial(const OpenPbrMaterialNode& a, const OpenPbrMaterialNode& b, float t) noexcept {
    const float u = std::clamp(t, 0.0f, 1.0f);
    const auto mixF = [u](float x, float y) noexcept { return x + (y - x) * u; };
    const auto mix3 = [u](const std::array<float, 3>& x, const std::array<float, 3>& y) noexcept {
        return std::array<float, 3>{x[0] + (y[0] - x[0]) * u, x[1] + (y[1] - x[1]) * u, x[2] + (y[2] - x[2]) * u};
    };
    const auto mix4 = [u](const std::array<float, 4>& x, const std::array<float, 4>& y) noexcept {
        return std::array<float, 4>{x[0] + (y[0] - x[0]) * u, x[1] + (y[1] - x[1]) * u, x[2] + (y[2] - x[2]) * u, x[3] + (y[3] - x[3]) * u};
    };
    OpenPbrMaterialNode out = (u < 0.5f) ? a : b;
    out.baseColor = mix4(a.baseColor, b.baseColor);
    out.metallic = mixF(a.metallic, b.metallic);
    out.roughness = mixF(a.roughness, b.roughness);
    out.ior = mixF(a.ior, b.ior);
    out.coatWeight = mixF(a.coatWeight, b.coatWeight);
    out.coatRoughness = mixF(a.coatRoughness, b.coatRoughness);
    out.transmissionWeight = mixF(a.transmissionWeight, b.transmissionWeight);
    out.subsurfaceWeight = mixF(a.subsurfaceWeight, b.subsurfaceWeight);
    out.emissionColor = mix3(a.emissionColor, b.emissionColor);
    out.emissionLuminance = mixF(a.emissionLuminance, b.emissionLuminance);
    out.opacity = mixF(a.opacity, b.opacity);
    out.specularWeight = mixF(a.specularWeight, b.specularWeight);
    out.specularColor = mix3(a.specularColor, b.specularColor);
    out.coatColor = mix3(a.coatColor, b.coatColor);
    out.fuzzWeight = mixF(a.fuzzWeight, b.fuzzWeight);
    out.fuzzColor = mix3(a.fuzzColor, b.fuzzColor);
    out.subsurfaceColor = mix3(a.subsurfaceColor, b.subsurfaceColor);
    return out;
}

OpenPbrMaterialNode OpenPbrMaterialNode::lerpTo(this OpenPbrMaterialNode self, const OpenPbrMaterialNode& target, float t) noexcept {
    return lerpOpenPbrMaterial(self, target, t);
}

AnimeMaterialNode lerpAnimeMaterial(const AnimeMaterialNode& a, const AnimeMaterialNode& b, float t) noexcept {
    const float u = std::clamp(t, 0.0f, 1.0f);
    const auto mixF = [u](float x, float y) noexcept { return x + (y - x) * u; };
    const auto mix3 = [u](const std::array<float, 3>& x, const std::array<float, 3>& y) noexcept {
        return std::array<float, 3>{x[0] + (y[0] - x[0]) * u, x[1] + (y[1] - x[1]) * u, x[2] + (y[2] - x[2]) * u};
    };
    AnimeMaterialNode out = (u < 0.5f) ? a : b;
    out.baseColor = mix3(a.baseColor, b.baseColor);
    out.shadowColor = mix3(a.shadowColor, b.shadowColor);
    out.deepShadowColor = mix3(a.deepShadowColor, b.deepShadowColor);
    out.threshold = mixF(a.threshold, b.threshold);
    out.opacity = mixF(a.opacity, b.opacity);
    out.sssColor = mix3(a.sssColor, b.sssColor);
    out.sssIntensity = mixF(a.sssIntensity, b.sssIntensity);
    out.metalness = mixF(a.metalness, b.metalness);
    out.roughness = mixF(a.roughness, b.roughness);
    out.specularColor = mix3(a.specularColor, b.specularColor);
    out.specularIntensity = mixF(a.specularIntensity, b.specularIntensity);
    out.rimColor = mix3(a.rimColor, b.rimColor);
    out.rimIntensity = mixF(a.rimIntensity, b.rimIntensity);
    out.outlineColor = mix3(a.outlineColor, b.outlineColor);
    out.outlineWidth = mixF(a.outlineWidth, b.outlineWidth);
    out.emissionColor = mix3(a.emissionColor, b.emissionColor);
    out.emissionIntensity = mixF(a.emissionIntensity, b.emissionIntensity);
    return out;
}

AnimeMaterialNode AnimeMaterialNode::lerpTo(this AnimeMaterialNode self, const AnimeMaterialNode& target, float t) noexcept {
    return lerpAnimeMaterial(self, target, t);
}

VolumeMaterialNode lerpVolumeMaterial(const VolumeMaterialNode& a, const VolumeMaterialNode& b, float t) noexcept {
    const float u = std::clamp(t, 0.0f, 1.0f);
    const auto mixF = [u](float x, float y) noexcept { return x + (y - x) * u; };
    const auto mix3 = [u](const std::array<float, 3>& x, const std::array<float, 3>& y) noexcept {
        return std::array<float, 3>{x[0] + (y[0] - x[0]) * u, x[1] + (y[1] - x[1]) * u, x[2] + (y[2] - x[2]) * u};
    };
    const auto mix4 = [u](const std::array<float, 4>& x, const std::array<float, 4>& y) noexcept {
        return std::array<float, 4>{x[0] + (y[0] - x[0]) * u, x[1] + (y[1] - x[1]) * u, x[2] + (y[2] - x[2]) * u, x[3] + (y[3] - x[3]) * u};
    };
    VolumeMaterialNode out = (u < 0.5f) ? a : b;
    out.scatteringColorLinearRgb = mix4(a.scatteringColorLinearRgb, b.scatteringColorLinearRgb);
    out.absorptionColorLinearRgb = mix3(a.absorptionColorLinearRgb, b.absorptionColorLinearRgb);
    out.densityPerMeter = mixF(a.densityPerMeter, b.densityPerMeter);
    out.henyeyGreensteinG = mixF(a.henyeyGreensteinG, b.henyeyGreensteinG);
    out.emissionIntensityScale = mixF(a.emissionIntensityScale, b.emissionIntensityScale);
    out.emissionColorLinearRgb = mix3(a.emissionColorLinearRgb, b.emissionColorLinearRgb);
    out.blackbodyEmissionScale = mixF(a.blackbodyEmissionScale, b.blackbodyEmissionScale);
    out.temperatureScaleKelvin = mixF(a.temperatureScaleKelvin, b.temperatureScaleKelvin);
    out.temperatureOffsetKelvin = mixF(a.temperatureOffsetKelvin, b.temperatureOffsetKelvin);
    out.noiseStrength01 = mixF(a.noiseStrength01, b.noiseStrength01);
    return out;
}

VolumeMaterialNode VolumeMaterialNode::lerpTo(this VolumeMaterialNode self, const VolumeMaterialNode& target, float t) noexcept {
    return lerpVolumeMaterial(self, target, t);
}

OpenPbrMaterialNode makeOpenPbrMaterial(OpenPbrPrincipledDesc d) {
    OpenPbrMaterialNode m{};
    m.baseColor = d.baseColor;
    m.metallic = std::clamp(d.metallic, 0.0f, 1.0f);
    m.roughness = std::clamp(d.roughness, 0.0f, 1.0f);
    m.ior = std::max(1.0f, d.ior);
    m.coatWeight = std::clamp(d.clearCoat, 0.0f, 1.0f);
    m.coatRoughness = std::clamp(d.clearCoatRoughness, 0.0f, 1.0f);
    m.coatIor = std::max(1.0f, d.coatIor);
    m.transmissionWeight = std::clamp(d.transmissionWeight, 0.0f, 1.0f);
    m.dispersionScale = std::max(0.0f, d.dispersionScale);
    m.subsurfaceWeight = std::clamp(d.subsurfaceWeight, 0.0f, 1.0f);
    m.thinFilmThicknessNm = std::max(0.0f, d.thinFilmThicknessNm);
    m.thinFilmWeight = (m.thinFilmThicknessNm > 0.0f) ? 1.0f : 0.0f;
    m.thinFilmIor = std::max(1.0f, d.thinFilmIor);
    m.emissionColor = d.emissive;
    m.emissionLuminance = std::max(0.0f, d.emissiveIntensity);
    m.doubleSided = d.doubleSided;
    m.alphaBlend = d.alphaBlend;
    m.baseColorMapId = d.baseColorMapId;
    m.roughnessMapId = d.roughnessMapId;
    m.metallicMapId = d.metallicMapId;
    m.normalMapId = d.normalMapId;
    m.emissiveMapId = d.emissiveMapId;
    m.baseWeight = std::max(0.0f, d.baseWeight);
    m.diffuseRoughness = std::clamp(d.diffuseRoughness, 0.0f, 1.0f);
    m.specularWeight = std::max(0.0f, d.specularWeight);
    m.specularColor = d.specularColor;
    m.anisotropy = std::clamp(d.anisotropy, 0.0f, 1.0f);
    m.anisotropyRotation = d.anisotropyRotation;
    m.coatColor = d.coatColor;
    m.coatDarkening = std::clamp(d.coatDarkening, 0.0f, 1.0f);
    m.coatRoughnessAnisotropy = std::clamp(d.coatRoughnessAnisotropy, 0.0f, 1.0f);
    m.coatAnisotropyRotation = d.coatAnisotropyRotation;
    m.coatNormalScale = d.coatNormalScale;
    m.fuzzWeight = std::clamp(d.fuzzWeight, 0.0f, 1.0f);
    m.fuzzColor = d.fuzzColor;
    m.fuzzRoughness = std::clamp(d.fuzzRoughness, 0.0f, 1.0f);
    m.subsurfaceColor = d.subsurfaceColor;
    m.subsurfaceRadius = std::max(0.0f, d.subsurfaceRadius);
    m.subsurfaceRadiusScale = d.subsurfaceRadiusScale;
    m.subsurfaceAnisotropy = std::clamp(d.subsurfaceAnisotropy, -0.99f, 0.99f);
    m.transmissionColor = d.transmissionColor;
    m.transmissionDepth = std::max(0.0f, d.transmissionDepth);
    m.transmissionScatter = d.transmissionScatter;
    m.transmissionAnisotropy = std::clamp(d.transmissionAnisotropy, -0.99f, 0.99f);
    m.dispersionAbbeNumber = std::max(1.0f, d.dispersionAbbeNumber);
    m.thinFilmWeight = (d.thinFilmWeight > 0.0f)
        ? std::clamp(d.thinFilmWeight, 0.0f, 1.0f)
        : ((d.thinFilmThicknessNm > 0.0f) ? 1.0f : 0.0f);
    m.thinFilmThicknessMinNm = std::max(0.0f, d.thinFilmThicknessMinNm);
    m.opacity = std::clamp(d.opacity, 0.0f, 1.0f);
    m.thinWalled = d.thinWalled;
    m.unlit = d.unlit;
    m.diffuseTransmissionWeight = std::clamp(d.diffuseTransmissionWeight, 0.0f, 1.0f);
    m.diffuseTransmissionColor = d.diffuseTransmissionColor;
    m.occlusionStrength = std::clamp(d.occlusionStrength, 0.0f, 1.0f);
    m.alphaMask = d.alphaMask;
    m.alphaCutoff = std::clamp(d.alphaCutoff, 0.0f, 1.0f);
    m.normalScale = d.normalScale;
    m.uvScaleX = d.uvScaleX;
    m.uvScaleY = d.uvScaleY;
    m.uvOffsetX = d.uvOffsetX;
    m.uvOffsetY = d.uvOffsetY;
    m.uvRotationRad = d.uvRotationRad;
    m.uvSet = d.uvSet;
    m.roughnessMapChannel = d.roughnessMapChannel;
    m.metallicMapChannel = d.metallicMapChannel;
    m.transmissionMapId = d.transmissionMapId;
    m.coatNormalMapId = d.coatNormalMapId;
    m.occlusionMapId = d.occlusionMapId;
    m.baseWeightMapId = d.baseWeightMapId;
    m.specularWeightMapId = d.specularWeightMapId;
    m.specularColorMapId = d.specularColorMapId;
    m.specularAnisotropyMapId = d.specularAnisotropyMapId;
    m.coatWeightMapId = d.coatWeightMapId;
    m.coatRoughnessMapId = d.coatRoughnessMapId;
    m.fuzzWeightMapId = d.fuzzWeightMapId;
    m.fuzzColorMapId = d.fuzzColorMapId;
    m.fuzzRoughnessMapId = d.fuzzRoughnessMapId;
    m.transmissionColorMapId = d.transmissionColorMapId;
    m.thinFilmWeightMapId = d.thinFilmWeightMapId;
    m.thinFilmThicknessMapId = d.thinFilmThicknessMapId;
    m.diffuseTransmissionWeightMapId = d.diffuseTransmissionWeightMapId;
    m.diffuseTransmissionColorMapId = d.diffuseTransmissionColorMapId;
    return m;
}

OpenPbrMaterialNode makeGlassMaterial(GlassMaterialDesc desc) {
    OpenPbrMaterialNode m{};
    m.baseColor = {std::clamp(desc.color[0], 0.0f, 1.0f),
                   std::clamp(desc.color[1], 0.0f, 1.0f),
                   std::clamp(desc.color[2], 0.0f, 1.0f),
                   1.0f};
    m.metallic = 0.0f;
    m.roughness = std::clamp(desc.roughness, 0.0f, 1.0f);
    m.ior = std::max(1.0f, desc.ior);
    m.transmissionWeight = 1.0f;
    m.transmissionColor = {m.baseColor[0], m.baseColor[1], m.baseColor[2]};
    m.dispersionScale = std::max(0.0f, desc.dispersionScale);
    return m;
}

OpenPbrMaterialNode makeIridescentMaterial(IridescentMaterialDesc desc) {
    OpenPbrMaterialNode m{};
    m.baseColor = desc.baseColor;
    m.metallic = 0.85f;
    m.roughness = 0.14f;
    m.coatWeight = 0.6f;
    m.coatRoughness = 0.04f;
    m.thinFilmWeight = 1.0f;
    m.thinFilmThicknessNm = std::max(0.0f, desc.thinFilmThicknessNm);
    m.thinFilmIor = std::max(1.0f, desc.thinFilmIor);
    return m;
}

OpenPbrMaterialNode makeSubsurfaceWaxMaterial(SubsurfaceWaxDesc desc) {
    OpenPbrMaterialNode m{};
    m.baseColor = desc.baseColor;
    m.metallic = 0.0f;
    m.roughness = 0.35f;
    m.ior = 1.44f;
    m.subsurfaceWeight = std::clamp(desc.subsurfaceWeight, 0.0f, 1.0f);
    m.subsurfaceColor = {desc.baseColor[0], desc.baseColor[1], desc.baseColor[2]};
    m.subsurfaceRadius = std::max(0.001f, desc.subsurfaceRadius);
    m.subsurfaceRadiusScale = {1.0f, 0.35f, 0.18f};
    return m;
}

VolumeMaterialNode makeSmokeVolume(SmokeVolumeDesc desc) {
    VolumeMaterialNode v{};
    v.kind = VolumeKind::Heterogeneous;
    v.scatteringColorLinearRgb = desc.scatteringColorLinearRgb;
    v.absorptionColorLinearRgb = desc.absorptionColorLinearRgb;
    v.densityPerMeter = std::max(0.0f, desc.densityPerMeter);
    v.henyeyGreensteinG = std::clamp(desc.henyeyGreensteinG, -0.99f, 0.99f);
    v.emissionIntensityScale = std::max(0.0f, desc.emissionIntensityScale);
    v.emissionColorLinearRgb = desc.emissionColorLinearRgb;
    v.blackbodyTemperatureEnabled = desc.blackbodyTemperatureEnabled;
    v.blackbodyEmissionScale = std::max(0.0f, desc.blackbodyEmissionScale);
    v.temperatureScaleKelvin = std::max(0.0f, desc.temperatureScaleKelvin);
    v.temperatureOffsetKelvin = std::max(0.0f, desc.temperatureOffsetKelvin);
    v.noiseStrength01 = std::clamp(desc.noiseStrength01, 0.0f, 1.0f);
    v.noiseFrequencyPerMeter = std::max(0.01f, desc.noiseFrequencyPerMeter);
    v.noiseOctaves = desc.noiseOctaves;
    v.heightFalloffPerMeter = std::max(0.0f, desc.heightFalloffPerMeter);
    v.baseHeightMeters = desc.baseHeightMeters;
    v.multiScatterBoostFactor = std::clamp(desc.multiScatterBoostFactor, 0.0f, 1.0f);
    v.rayleighPhaseMixWeight = std::clamp(desc.rayleighPhaseMixWeight, 0.0f, 1.0f);
    return v;
}

VolumeMaterialNode makeFireVolume(FireVolumeDesc desc) {
    VolumeMaterialNode v{};
    v.kind = VolumeKind::Heterogeneous;
    v.scatteringColorLinearRgb = desc.scatteringColorLinearRgb;
    v.absorptionColorLinearRgb = desc.absorptionColorLinearRgb;
    v.densityPerMeter = std::max(0.0f, desc.densityPerMeter);
    v.henyeyGreensteinG = std::clamp(desc.henyeyGreensteinG, -0.99f, 0.99f);
    v.emissionIntensityScale = std::max(0.0f, desc.emissionIntensityScale);
    v.emissionColorLinearRgb = desc.emissionColorLinearRgb;
    v.blackbodyTemperatureEnabled = desc.blackbodyTemperatureEnabled;
    v.blackbodyEmissionScale = std::max(0.0f, desc.blackbodyEmissionScale);
    v.temperatureScaleKelvin = std::max(100.0f, desc.temperatureScaleKelvin);
    v.temperatureOffsetKelvin = std::max(0.0f, desc.temperatureOffsetKelvin);
    v.noiseStrength01 = std::clamp(desc.noiseStrength01, 0.0f, 1.0f);
    v.noiseFrequencyPerMeter = std::max(0.01f, desc.noiseFrequencyPerMeter);
    v.noiseOctaves = desc.noiseOctaves;
    v.heightFalloffPerMeter = std::max(0.0f, desc.heightFalloffPerMeter);
    v.baseHeightMeters = desc.baseHeightMeters;
    v.multiScatterBoostFactor = std::clamp(desc.multiScatterBoostFactor, 0.0f, 1.0f);
    v.rayleighPhaseMixWeight = std::clamp(desc.rayleighPhaseMixWeight, 0.0f, 1.0f);
    return v;
}

// ============================================================================
// TextureCanvas Implementation
// ============================================================================

// Two-level tile table: a left-value FBIP edit shares the canvas, then copies
// only the table rows and 64x64 tiles it actually touches.
struct TextureCanvas::Storage {
    static constexpr std::size_t side = 64;
    using Tile = std::array<std::uint8_t, side * side * 4>;
    using Row = std::vector<std::shared_ptr<Tile>>;
    std::vector<std::shared_ptr<Row>> rows;
    mutable std::mutex cacheMutex;
    mutable std::vector<std::uint8_t> bytes;

    Storage(std::uint32_t w, std::uint32_t h, const std::array<float, 4>& color) {
        auto tile = std::make_shared<Tile>();
        const std::array<std::uint8_t, 4> pixel{
            floatToByte(color[0]), floatToByte(color[1]), floatToByte(color[2]), floatToByte(color[3])};
        for (std::size_t i = 0; i < tile->size(); i += 4)
            std::memcpy(tile->data() + i, pixel.data(), 4);
        auto row = std::make_shared<Row>((w + side - 1) / side, tile);
        rows.assign((h + side - 1) / side, row);
    }

    // Never copy the flattened readback cache into a new branch.
    Storage(const Storage& other) : rows(other.rows) {}

    static std::size_t offset(std::uint32_t x, std::uint32_t y) noexcept {
        return ((y % side) * side + x % side) * 4;
    }

    const std::uint8_t* read(std::uint32_t x, std::uint32_t y) const noexcept {
        return (*rows[y / side])[x / side]->data() + offset(x, y);
    }

    std::uint8_t* write(std::uint32_t x, std::uint32_t y) {
        bytes.clear();
        auto& row = rows[y / side];
        if (row.use_count() != 1) row = std::make_shared<Row>(*row);
        auto& tile = (*row)[x / side];
        if (tile.use_count() != 1) tile = std::make_shared<Tile>(*tile);
        return tile->data() + offset(x, y);
    }

    void flatten(std::vector<std::uint8_t>& dst, std::uint32_t w, std::uint32_t h) const {
        dst.resize(static_cast<std::size_t>(w) * h * 4);
        auto* out = dst.data();
        for (std::uint32_t y = 0; y < h; ++y) {
            for (std::size_t x = 0; x < w; x += side) {
                const auto n = std::min(side, w - x) * 4;
                std::memcpy(out, read(static_cast<std::uint32_t>(x), y), n);
                out += n;
            }
        }
    }
};

TextureCanvas::TextureCanvas(std::uint32_t widthPx, std::uint32_t heightPx, std::array<float, 4> clearRgba)
    : width_(std::max(1U, widthPx)),
      height_(std::max(1U, heightPx)),
      storage_(std::make_shared<Storage>(width_, height_, clearRgba)) {}

const std::vector<std::uint8_t>& TextureCanvas::rgbaBytes() const noexcept {
    static const std::vector<std::uint8_t> empty;
    if (!storage_) return empty;
    std::lock_guard lock(storage_->cacheMutex);
    if (storage_->bytes.empty()) storage_->flatten(storage_->bytes, width_, height_);
    return storage_->bytes;
}

std::uint8_t* TextureCanvas::writePixel(std::uint32_t x, std::uint32_t y) {
    if (storage_.use_count() != 1) storage_ = std::make_shared<Storage>(*storage_);
    return storage_->write(x, y);
}

void TextureCanvas::blendPixel(int x, int y, const std::array<float, 4>& rgba) {
    if (!storage_ || x < 0 || y < 0 || static_cast<std::uint32_t>(x) >= width_ || static_cast<std::uint32_t>(y) >= height_) {
        return;
    }
    auto* pixel = writePixel(static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y));
    const float sa = std::clamp(rgba[3], 0.0f, 1.0f);
    const float invA = 1.0f - sa;
    const float dr = static_cast<float>(pixel[0U]) / 255.0f;
    const float dg = static_cast<float>(pixel[1U]) / 255.0f;
    const float db = static_cast<float>(pixel[2U]) / 255.0f;
    const float da = static_cast<float>(pixel[3U]) / 255.0f;
    pixel[0U] = floatToByte(rgba[0] * sa + dr * invA);
    pixel[1U] = floatToByte(rgba[1] * sa + dg * invA);
    pixel[2U] = floatToByte(rgba[2] * sa + db * invA);
    pixel[3U] = floatToByte(sa + da * invA);
}

TextureCanvas TextureCanvas::fill(this TextureCanvas self, std::array<float, 4> rgba) {
    if (self.storage_) self.storage_ = std::make_shared<Storage>(self.width_, self.height_, rgba);
    return self;
}

TextureCanvas TextureCanvas::fillRect(this TextureCanvas self, float xPx, float yPx, float widthPx, float heightPx, std::array<float, 4> rgba) {
    const int x0 = std::max(0, static_cast<int>(std::floor(xPx)));
    const int y0 = std::max(0, static_cast<int>(std::floor(yPx)));
    const int x1 = std::min(static_cast<int>(self.width_), static_cast<int>(std::ceil(xPx + widthPx)));
    const int y1 = std::min(static_cast<int>(self.height_), static_cast<int>(std::ceil(yPx + heightPx)));
    for (int y = y0; y < y1; ++y) {
        for (int x = x0; x < x1; ++x) {
            self.blendPixel(x, y, rgba);
        }
    }
    return self;
}

TextureCanvas TextureCanvas::strokeRect(this TextureCanvas self, float xPx, float yPx, float widthPx, float heightPx, float thicknessPx, std::array<float, 4> rgba) {
    const float t = std::max(1.0f, thicknessPx);
    self = std::move(self).fillRect(xPx, yPx, widthPx, t, rgba);
    self = std::move(self).fillRect(xPx, yPx + heightPx - t, widthPx, t, rgba);
    self = std::move(self).fillRect(xPx, yPx + t, t, std::max(0.0f, heightPx - 2.0f * t), rgba);
    self = std::move(self).fillRect(xPx + widthPx - t, yPx + t, t, std::max(0.0f, heightPx - 2.0f * t), rgba);
    return self;
}

TextureCanvas TextureCanvas::fillCircle(this TextureCanvas self, float cxPx, float cyPx, float radiusPx, std::array<float, 4> rgba) {
    const float r = std::max(0.5f, radiusPx);
    const int x0 = std::max(0, static_cast<int>(std::floor(cxPx - r - 1.0f)));
    const int y0 = std::max(0, static_cast<int>(std::floor(cyPx - r - 1.0f)));
    const int x1 = std::min(static_cast<int>(self.width_), static_cast<int>(std::ceil(cxPx + r + 1.0f)));
    const int y1 = std::min(static_cast<int>(self.height_), static_cast<int>(std::ceil(cyPx + r + 1.0f)));
    for (int y = y0; y < y1; ++y) {
        for (int x = x0; x < x1; ++x) {
            const float dx = (static_cast<float>(x) + 0.5f) - cxPx;
            const float dy = (static_cast<float>(y) + 0.5f) - cyPx;
            const float dist = std::sqrt(dx * dx + dy * dy);
            const float cov = std::clamp(r + 0.5f - dist, 0.0f, 1.0f);
            if (cov > 0.0f) {
                self.blendPixel(x, y, {rgba[0], rgba[1], rgba[2], rgba[3] * cov});
            }
        }
    }
    return self;
}

TextureCanvas TextureCanvas::drawLine(this TextureCanvas self, float x0Px, float y0Px, float x1Px, float y1Px, float thicknessPx, std::array<float, 4> rgba) {
    const float halfW = std::max(0.5f, thicknessPx * 0.5f);
    const int minX = std::max(0, static_cast<int>(std::floor(std::min(x0Px, x1Px) - halfW - 1.0f)));
    const int minY = std::max(0, static_cast<int>(std::floor(std::min(y0Px, y1Px) - halfW - 1.0f)));
    const int maxX = std::min(static_cast<int>(self.width_), static_cast<int>(std::ceil(std::max(x0Px, x1Px) + halfW + 1.0f)));
    const int maxY = std::min(static_cast<int>(self.height_), static_cast<int>(std::ceil(std::max(y0Px, y1Px) + halfW + 1.0f)));
    const float abx = x1Px - x0Px;
    const float aby = y1Px - y0Px;
    const float abLen2 = std::max(1e-6f, abx * abx + aby * aby);
    for (int y = minY; y < maxY; ++y) {
        for (int x = minX; x < maxX; ++x) {
            const float px = static_cast<float>(x) + 0.5f;
            const float py = static_cast<float>(y) + 0.5f;
            const float t = std::clamp(((px - x0Px) * abx + (py - y0Px) * aby) / abLen2, 0.0f, 1.0f);
            const float dx = px - (x0Px + abx * t);
            const float dy = py - (y0Px + aby * t);
            const float d = std::sqrt(dx * dx + dy * dy);
            const float cov = std::clamp(halfW + 0.5f - d, 0.0f, 1.0f);
            if (cov > 0.0f) {
                self.blendPixel(x, y, {rgba[0], rgba[1], rgba[2], rgba[3] * cov});
            }
        }
    }
    return self;
}

TextureCanvas TextureCanvas::fillGradientY(this TextureCanvas self, std::array<float, 4> topRgba, std::array<float, 4> bottomRgba) {
    for (std::uint32_t y = 0; y < self.height_; ++y) {
        const float t = (self.height_ > 1U) ? static_cast<float>(y) / static_cast<float>(self.height_ - 1U) : 0.0f;
        const std::array<float, 4> col{
            topRgba[0] + (bottomRgba[0] - topRgba[0]) * t,
            topRgba[1] + (bottomRgba[1] - topRgba[1]) * t,
            topRgba[2] + (bottomRgba[2] - topRgba[2]) * t,
            topRgba[3] + (bottomRgba[3] - topRgba[3]) * t,
        };
        for (std::uint32_t x = 0; x < self.width_; ++x) {
            self.blendPixel(static_cast<int>(x), static_cast<int>(y), col);
        }
    }
    return self;
}

TextureCanvas TextureCanvas::fillNoise(this TextureCanvas self,
                                       float scale,
                                       std::uint32_t octaves,
                                       std::uint32_t seed,
                                       std::array<float, 4> lowRgba,
                                       std::array<float, 4> highRgba) {
    auto hash2 = [seed](int ix, int iy) noexcept -> float {
        std::uint32_t h = static_cast<std::uint32_t>(ix) * 374761393U
                        + static_cast<std::uint32_t>(iy) * 668265263U
                        + seed * 1442695041U;
        h = (h ^ (h >> 13U)) * 1274126177U;
        h ^= (h >> 16U);
        return static_cast<float>(h & 0x00FFFFFFU) / static_cast<float>(0x01000000U);
    };
    auto noise2 = [&](float x, float y) noexcept -> float {
        const int ix = static_cast<int>(std::floor(x));
        const int iy = static_cast<int>(std::floor(y));
        const float fx = x - static_cast<float>(ix);
        const float fy = y - static_cast<float>(iy);
        const float ux = fx * fx * (3.0f - 2.0f * fx);
        const float uy = fy * fy * (3.0f - 2.0f * fy);
        const float a = hash2(ix, iy);
        const float b = hash2(ix + 1, iy);
        const float c = hash2(ix, iy + 1);
        const float d = hash2(ix + 1, iy + 1);
        const float ab = a + (b - a) * ux;
        const float cd = c + (d - c) * ux;
        return ab + (cd - ab) * uy;
    };
    const std::uint32_t oct = std::clamp(octaves, 1U, 8U);
    const float sc = std::max(1e-4f, scale);
    for (std::uint32_t y = 0; y < self.height_; ++y) {
        const float fy = static_cast<float>(y) / static_cast<float>(self.height_);
        for (std::uint32_t x = 0; x < self.width_; ++x) {
            const float fx = static_cast<float>(x) / static_cast<float>(self.width_);
            float sum = 0.0f, amp = 0.5f, norm = 0.0f, freq = sc;
            for (std::uint32_t o = 0; o < oct; ++o) {
                sum += amp * noise2(fx * freq, fy * freq);
                norm += amp;
                freq *= 2.0f;
                amp *= 0.5f;
            }
            const float t = (norm > 1e-6f) ? (sum / norm) : 0.0f;
            self.blendPixel(static_cast<int>(x), static_cast<int>(y), {
                lowRgba[0] + (highRgba[0] - lowRgba[0]) * t,
                lowRgba[1] + (highRgba[1] - lowRgba[1]) * t,
                lowRgba[2] + (highRgba[2] - lowRgba[2]) * t,
                lowRgba[3] + (highRgba[3] - lowRgba[3]) * t,
            });
        }
    }
    return self;
}

TextureCanvas TextureCanvas::setPixel(this TextureCanvas self, std::uint32_t x, std::uint32_t y, std::array<float, 4> rgba) {
    if (self.storage_ && x < self.width_ && y < self.height_) {
        auto* pixel = self.writePixel(x, y);
        pixel[0U] = floatToByte(rgba[0]);
        pixel[1U] = floatToByte(rgba[1]);
        pixel[2U] = floatToByte(rgba[2]);
        pixel[3U] = floatToByte(rgba[3]);
    }
    return self;
}

std::array<float, 4> TextureCanvas::sampleBilinear(float u, float v) const noexcept {
    if (width_ == 0U || height_ == 0U || !storage_) {
        return {0.0f, 0.0f, 0.0f, 1.0f};
    }
    const float uu = u - std::floor(u);
    const float vv = v - std::floor(v);
    const float fx = uu * static_cast<float>(width_ - 1U);
    const float fy = vv * static_cast<float>(height_ - 1U);
    const std::uint32_t x0 = static_cast<std::uint32_t>(fx);
    const std::uint32_t y0 = static_cast<std::uint32_t>(fy);
    const std::uint32_t x1 = std::min(width_ - 1U, x0 + 1U);
    const std::uint32_t y1 = std::min(height_ - 1U, y0 + 1U);
    const float tx = fx - static_cast<float>(x0);
    const float ty = fy - static_cast<float>(y0);
    auto at = [&](std::uint32_t x, std::uint32_t y) -> std::array<float, 4> {
        const auto* pixel = storage_->read(x, y);
        return {
            static_cast<float>(pixel[0U]) / 255.0f,
            static_cast<float>(pixel[1U]) / 255.0f,
            static_cast<float>(pixel[2U]) / 255.0f,
            static_cast<float>(pixel[3U]) / 255.0f,
        };
    };
    const auto c00 = at(x0, y0), c10 = at(x1, y0), c01 = at(x0, y1), c11 = at(x1, y1);
    std::array<float, 4> out{};
    for (std::size_t c = 0; c < 4U; ++c) {
        const float top = c00[c] + (c10[c] - c00[c]) * tx;
        const float bot = c01[c] + (c11[c] - c01[c]) * tx;
        out[c] = top + (bot - top) * ty;
    }
    return out;
}

TextureRgba8Desc TextureCanvas::toRgba8Desc(bool srgb, TextureWrap wrap) const {
    std::vector<std::uint8_t> rgba;
    if (storage_) storage_->flatten(rgba, width_, height_);
    return TextureRgba8Desc{
        .width = width_,
        .height = height_,
        .rgba = std::move(rgba),
        .srgb = srgb,
        .wrapU = wrap,
        .wrapV = wrap,
    };
}

std::uint32_t ArtStore::addTextureCanvas(const TextureCanvas& canvas, bool srgb, TextureWrap wrap) {
    return addTextureRgba8(canvas.toRgba8Desc(srgb, wrap));
}

} // namespace stucanvas::art
