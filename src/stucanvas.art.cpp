module;

#include "cycles_graph_wire.h"
#include "utils/cow_pool.hpp"
#include "utils/pinned_vector.hpp"
#include <boost/pfr.hpp>
#include <boost/unordered/unordered_flat_map.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

module stucanvas.art;

namespace stucanvas::art {

namespace {

inline constexpr std::uint32_t kVectorArtIdTag = 0x80000000U;
inline constexpr std::uint32_t kCustomShaderArtIdTag = 0x40000000U;
inline constexpr std::uint32_t kCyclesArtIdTag = 0x20000000U;
inline constexpr std::uint32_t kVolumeArtIdTag = 0x08000000U;

std::uint8_t floatToByte(float v) noexcept {
    const float clamped = std::clamp(v, 0.0f, 1.0f);
    return static_cast<std::uint8_t>(std::lround(clamped * 255.0f));
}

std::array<std::uint8_t, 4> colorFloatToByte(const std::array<float, 4>& c) noexcept {
    return {floatToByte(c[0]), floatToByte(c[1]), floatToByte(c[2]), floatToByte(c[3])};
}

template <typename T>
struct ArtCowSlot {
    StuCanvas::utils::CowArc<T> cow{};
    std::uint32_t prototypeId{0U};
};

template <typename T>
struct MaterialCowSlot : ArtCowSlot<T> {
    // Only aliases need a separate public view; their payload remains shared.
    std::unique_ptr<T> idView{};

    MaterialCowSlot(StuCanvas::utils::CowArc<T> payload, std::uint32_t id, std::uint32_t sourceId = 0U)
        : ArtCowSlot<T>{.cow = std::move(payload), .prototypeId = sourceId} {
        if (this->cow.read().id != id) {
            idView = std::make_unique<T>(this->cow.read());
            idView->id = id;
        }
    }

    [[nodiscard]] const T* get() const noexcept {
        return idView ? idView.get() : this->cow.get();
    }
};

template <typename T>
[[nodiscard]] std::uint64_t hashIgnoringId(const T& v) noexcept {
    std::uint64_t h = 0x9E3779B97F4A7C15ULL;
    boost::pfr::for_each_field(v, [&h](const auto& field, auto index) {
        using F = std::decay_t<decltype(field)>;
        if constexpr (decltype(index)::value == 0U) {
            return;
        } else if constexpr (std::is_same_v<F, std::string>) {
            h = StuCanvas::utils::xxh3HashPod(field.size(), h);
            h = StuCanvas::utils::xxh3HashBytes(field.data(), field.size(), h);
        } else if constexpr (std::is_same_v<F, std::vector<std::uint32_t>>) {
            h = StuCanvas::utils::xxh3HashPod(field.size(), h);
            if (!field.empty()) {
                h = StuCanvas::utils::xxh3HashBytes(field.data(), field.size() * sizeof(std::uint32_t), h);
            }
        } else if constexpr (std::is_aggregate_v<F> && !std::has_unique_object_representations_v<F> &&
                      !std::is_floating_point_v<F>) {
            boost::pfr::for_each_field(field, [&h](const auto& sub) {
                h = StuCanvas::utils::xxh3HashPod(sub, h);
            });
        } else {
            static_assert(std::is_trivially_copyable_v<F>);
            h = StuCanvas::utils::xxh3HashPod(field, h);
        }
    });
    return h;
}

template <typename T>
[[nodiscard]] bool equalIgnoringId(const T& a, const T& b) noexcept {
    return [&]<std::size_t... I>(std::index_sequence<I...>) {
        return ((boost::pfr::get<I + 1U>(a) == boost::pfr::get<I + 1U>(b)) && ...);
    }(std::make_index_sequence<boost::pfr::tuple_size_v<T> - 1U>{});
}

struct TextureHash {
    std::uint64_t operator()(const TextureAsset& t) const noexcept {
        std::uint64_t h = t.contentHash;
        if (h == 0ULL) {
            h = StuCanvas::utils::xxh3HashPod(t.width, 1ULL);
            h = StuCanvas::utils::xxh3HashPod(t.height, h);
            h = StuCanvas::utils::xxh3HashPod(t.format, h);
            h = StuCanvas::utils::xxh3HashPod(t.wrapU, h);
            h = StuCanvas::utils::xxh3HashPod(t.wrapV, h);
            if (!t.floatPixels.empty()) {
                h = StuCanvas::utils::xxh3HashBytes(t.floatPixels.data(), t.floatPixels.size() * sizeof(float), h);
            } else if (!t.rgbaBytes.empty()) {
                h = StuCanvas::utils::xxh3HashBytes(t.rgbaBytes.data(), t.rgbaBytes.size(), h);
            }
        }
        return h;
    }
};

struct TextureEq {
    bool operator()(const TextureAsset& a, const TextureAsset& b) const noexcept {
        return a.width == b.width && a.height == b.height && a.format == b.format &&
               a.wrapU == b.wrapU && a.wrapV == b.wrapV &&
               a.minFilter == b.minFilter && a.magFilter == b.magFilter &&
               a.rgbaBytes == b.rgbaBytes && a.floatPixels == b.floatPixels;
    }
};

template <typename T>
struct PodIgnoreIdHash {
    std::uint64_t operator()(const T& v) const noexcept { return hashIgnoringId(v); }
};

template <typename T>
struct PodIgnoreIdEq {
    bool operator()(const T& a, const T& b) const noexcept { return equalIgnoringId(a, b); }
};

struct CyclesMaterialHash {
    std::uint64_t operator()(const CyclesMaterialNode& material) const {
        const auto bytes = cycles_graph::encode(material.graph);
        auto h = StuCanvas::utils::xxh3HashBytes(bytes.data(), bytes.size());
        h = StuCanvas::utils::xxh3HashPod(material.displacementMethod, h);
        return StuCanvas::utils::xxh3HashPod(material.materialPassId, h);
    }
};

struct CyclesMaterialEq {
    bool operator()(const CyclesMaterialNode& a, const CyclesMaterialNode& b) const {
        return a.displacementMethod == b.displacementMethod &&
               a.materialPassId == b.materialPassId &&
               a.graph == b.graph;
    }
};

struct VectorArtHash {
    std::uint64_t operator()(const VectorArtNode& v) const noexcept {
        std::uint64_t h = 0x517CC1B727220A95ULL;
        boost::pfr::for_each_field(v, [&h](const auto& field) {
            h = StuCanvas::utils::xxh3HashPod(field, h);
        });
        return h;
    }
};

struct VectorArtEq {
    bool operator()(const VectorArtNode& a, const VectorArtNode& b) const noexcept {
        return a == b;
    }
};

struct CustomShaderHash {
    std::uint64_t operator()(const CustomShaderArtNode& v) const noexcept {
        std::uint64_t h = StuCanvas::utils::xxh3HashBytes(v.slangSource.data(), v.slangSource.size(), 17ULL);
        h = StuCanvas::utils::xxh3HashPod(v.fullModule, h);
        h = StuCanvas::utils::xxh3HashPod(v.params, h);
        h = StuCanvas::utils::xxh3HashPod(v.primaryColor, h);
        h = StuCanvas::utils::xxh3HashPod(v.secondaryColor, h);
        h = StuCanvas::utils::xxh3HashPod(v.timeSec, h);
        h = StuCanvas::utils::xxh3HashPod(v.depthTest, h);
        h = StuCanvas::utils::xxh3HashPod(v.depthWrite, h);
        h = StuCanvas::utils::xxh3HashPod(v.alphaBlend, h);
        return h;
    }
};

struct CustomShaderEq {
    bool operator()(const CustomShaderArtNode& a, const CustomShaderArtNode& b) const noexcept {
        return a.slangSource == b.slangSource && a.fullModule == b.fullModule &&
               a.params == b.params && a.primaryColor == b.primaryColor &&
               a.secondaryColor == b.secondaryColor && a.timeSec == b.timeSec &&
               a.depthTest == b.depthTest && a.depthWrite == b.depthWrite &&
               a.alphaBlend == b.alphaBlend;
    }
};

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
    if constexpr (std::is_same_v<T, CyclesPrincipledDesc>) {
        finiteArray(material.subsurfaceRadius, defaults.subsurfaceRadius);
        finiteArray(material.specularTint, defaults.specularTint);
        finiteArray(material.coatTint, defaults.coatTint);
        finite(material.subsurfaceScale, defaults.subsurfaceScale);
        finite(material.thinFilmThicknessNm, defaults.thinFilmThicknessNm);
        finite(material.thinFilmIor, defaults.thinFilmIor);
        finite(material.dispersionScale, defaults.dispersionScale);
        finite(material.dispersionAbbeNumber, defaults.dispersionAbbeNumber);
        finite(material.coatIor, defaults.coatIor);
        finite(material.anisotropicRotation, defaults.anisotropicRotation);
        finite(material.bumpDistance, defaults.bumpDistance);
        material.specularLevel = bounded(material.specularLevel, 0.0f, 1.0f, defaults.specularLevel);
        material.sheenWeight = bounded(material.sheenWeight, 0.0f, 1.0f, defaults.sheenWeight);
        material.bumpStrength = bounded(material.bumpStrength, 0.0f, 1.0f, defaults.bumpStrength);
        material.ior = std::isfinite(material.ior) ? std::max(1.0f, material.ior) : defaults.ior;
        material.emissiveIntensity = std::isfinite(material.emissiveIntensity)
            ? std::max(0.0f, material.emissiveIntensity) : defaults.emissiveIntensity;
        material.transmissionWeight = bounded(material.transmissionWeight, 0.0f, 1.0f, defaults.transmissionWeight);
        material.alpha = bounded(material.alpha, 0.0f, 1.0f, defaults.alpha);
        material.diffuseRoughness = bounded(material.diffuseRoughness, 0.0f, 1.0f, defaults.diffuseRoughness);
        material.subsurfaceIor = std::isfinite(material.subsurfaceIor)
            ? std::max(1.0f, material.subsurfaceIor) : defaults.subsurfaceIor;
        material.subsurfaceAnisotropy = bounded(material.subsurfaceAnisotropy, 0.0f, 0.95f,
                                                defaults.subsurfaceAnisotropy);
    }
}

void validateVolumeMaterial(VolumeMaterialNode& material) {
    const VolumeMaterialNode defaults{};
    auto atLeast = [](float value, float lo, float fallback) {
        return std::isfinite(value) ? std::max(lo, value) : fallback;
    };
    material.densityScale = atLeast(material.densityScale, 0.0f, defaults.densityScale);
    material.anisotropy = std::isnan(material.anisotropy)
        ? defaults.anisotropy : std::clamp(material.anisotropy, -0.95f, 0.95f);
    material.emissionStrength = atLeast(material.emissionStrength, 0.0f, defaults.emissionStrength);
    material.blackbodyIntensity = atLeast(material.blackbodyIntensity, 0.0f, defaults.blackbodyIntensity);
    material.temperatureScaleKelvin = atLeast(material.temperatureScaleKelvin, 0.0f, defaults.temperatureScaleKelvin);
    material.stepSize = atLeast(material.stepSize, 0.002f, defaults.stepSize);
    auto validateEnum = [](auto& value, auto last, auto fallback) {
        if (static_cast<std::uint8_t>(value) > static_cast<std::uint8_t>(last)) value = fallback;
    };
    validateEnum(material.mode, CyclesVolumeMode::NativePrincipled, defaults.mode);
    validateEnum(material.densitySource, CyclesVolumeDensitySource::Uniform, defaults.densitySource);
    validateEnum(material.temperatureSource, CyclesVolumeTemperatureSource::GridTimesScaleKelvin, defaults.temperatureSource);
    validateEnum(material.emissionSource, CyclesVolumeEmissionSource::FlameGrid, defaults.emissionSource);
    validateEnum(material.sampling, CyclesVolumeSampling::Equiangular, defaults.sampling);
    validateEnum(material.interpolation, CyclesVolumeInterpolation::Linear, defaults.interpolation);
    material.temperatureKelvin = atLeast(material.temperatureKelvin, 0.0f, defaults.temperatureKelvin);
    material.stepSizeMeters = atLeast(material.stepSizeMeters, 0.0f, defaults.stepSizeMeters);
    material.stepRate = atLeast(material.stepRate, 0.001f, defaults.stepRate);
    auto validateColor = [&](auto& color, const auto& fallback) {
        for (std::size_t i = 0; i < color.size(); ++i) color[i] = atLeast(color[i], 0.0f, fallback[i]);
    };
    validateColor(material.scatteringColor, defaults.scatteringColor);
    validateColor(material.absorptionColor, defaults.absorptionColor);
    validateColor(material.emissionColor, defaults.emissionColor);
    validateColor(material.blackbodyTint, defaults.blackbodyTint);
}

using CanonicalMaterialIds = boost::unordered_flat_map<const void*, std::uint32_t>;

template <typename T, typename Pool>
void storeMaterialMutation(MaterialCowSlot<T>& slot, T material, Pool& pool, CanonicalMaterialIds& ids) {
    if (equalIgnoringId(*slot.get(), material)) return;
    if (slot.prototypeId != 0U) {
        slot.cow.write() = material;
    } else {
        auto next = pool.intern(material);
        std::unique_ptr<T> nextView;
        if (!slot.idView && next.read().id != material.id) {
            nextView = std::make_unique<T>(material);
        }
        ids.try_emplace(next.identity(), material.id);
        if (next.identity() != slot.cow.identity()) {
            auto previous = ids.find(slot.cow.identity());
            if (previous != ids.end() && previous->second == material.id) ids.erase(previous);
        }
        slot.cow = std::move(next);
        if (nextView) slot.idView = std::move(nextView);
    }
    if (slot.idView) *slot.idView = material;
}

} // namespace

struct ArtStore::Impl {
    StuCanvas::utils::PinnedVector<ArtCowSlot<TextureAsset>, 1> textures;
    StuCanvas::utils::PinnedVector<MaterialNode, 1> materials;
    StuCanvas::utils::PinnedVector<MaterialCowSlot<FilamentMaterialNode>, 1> filamentMaterials;
    StuCanvas::utils::PinnedVector<MaterialCowSlot<CyclesMaterialNode>, 1> cyclesMaterials;
    StuCanvas::utils::PinnedVector<MaterialCowSlot<VolumeMaterialNode>, 1> volumeMaterials;
    StuCanvas::utils::PinnedVector<ArtCowSlot<VectorArtNode>, 1> vectorArts;
    StuCanvas::utils::PinnedVector<ArtCowSlot<CustomShaderArtNode>, 1> customShaderArts;
    StuCanvas::utils::PinnedVector<LightNode, 1> lights;
    EnvironmentNode environment{};
    boost::unordered_flat_map<std::uint32_t, std::uint32_t> geometryBindings;

    StuCanvas::utils::ContentMergePool<TextureAsset, TextureHash, TextureEq> texturePool;
    StuCanvas::utils::ContentMergePool<FilamentMaterialNode, PodIgnoreIdHash<FilamentMaterialNode>, PodIgnoreIdEq<FilamentMaterialNode>> filamentPool;
    StuCanvas::utils::ContentMergePool<CyclesMaterialNode, CyclesMaterialHash, CyclesMaterialEq> cyclesPool;
    StuCanvas::utils::ContentMergePool<VolumeMaterialNode, PodIgnoreIdHash<VolumeMaterialNode>, PodIgnoreIdEq<VolumeMaterialNode>> volumePool;
    StuCanvas::utils::ContentMergePool<VectorArtNode, VectorArtHash, VectorArtEq> vectorPool;
    StuCanvas::utils::ContentMergePool<CustomShaderArtNode, CustomShaderHash, CustomShaderEq> customShaderPool;
    boost::unordered_flat_map<const void*, std::uint32_t> canonicalTextureIds;
    boost::unordered_flat_map<const void*, std::uint32_t> canonicalMaterialIds;
    boost::unordered_flat_map<const void*, std::uint32_t> canonicalCyclesIds;
    boost::unordered_flat_map<const void*, std::uint32_t> canonicalVolumeIds;
    std::size_t cowForkCount{0U};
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
    auto cow = impl_->texturePool.intern(std::move(tex));
    if (const auto it = impl_->canonicalTextureIds.find(cow.identity()); it != impl_->canonicalTextureIds.end()) {
        return it->second;
    }
    const std::uint32_t outId = static_cast<std::uint32_t>(impl_->textures.size() + 1U);
    const_cast<TextureAsset&>(cow.read()).id = outId;
    impl_->textures.push_back(ArtCowSlot<TextureAsset>{cow, 0U});
    impl_->canonicalTextureIds.emplace(cow.identity(), outId);
    return outId;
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
    auto cow = impl_->texturePool.intern(std::move(tex));
    if (const auto it = impl_->canonicalTextureIds.find(cow.identity()); it != impl_->canonicalTextureIds.end()) {
        return it->second;
    }
    const std::uint32_t outId = static_cast<std::uint32_t>(impl_->textures.size() + 1U);
    const_cast<TextureAsset&>(cow.read()).id = outId;
    impl_->textures.push_back(ArtCowSlot<TextureAsset>{cow, 0U});
    impl_->canonicalTextureIds.emplace(cow.identity(), outId);
    return outId;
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

std::uint32_t ArtStore::addNoiseTexture(std::uint32_t width,
                                        std::uint32_t height,
                                        std::array<std::uint8_t, 4> colorA,
                                        std::array<std::uint8_t, 4> colorB,
                                        float scale,
                                        std::uint32_t octaves,
                                        std::uint32_t seed,
                                        TextureWrap wrapU,
                                        TextureWrap wrapV) {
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
    return addTextureRgba8(width, height, std::move(rgba), true, wrapU, wrapV);
}

std::uint32_t ArtStore::addVoronoiTexture(std::uint32_t width,
                                          std::uint32_t height,
                                          std::array<std::uint8_t, 4> colorA,
                                          std::array<std::uint8_t, 4> colorB,
                                          float scale,
                                          float randomness,
                                          std::uint32_t seed,
                                          TextureWrap wrapU,
                                          TextureWrap wrapV) {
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
    return addTextureRgba8(width, height, std::move(rgba), true, wrapU, wrapV);
}

std::uint32_t ArtStore::addWaveTexture(std::uint32_t width,
                                       std::uint32_t height,
                                       std::array<std::uint8_t, 4> colorA,
                                       std::array<std::uint8_t, 4> colorB,
                                       float scale,
                                       float distortion,
                                       bool rings,
                                       TextureWrap wrapU,
                                       TextureWrap wrapV) {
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
    return addTextureRgba8(width, height, std::move(rgba), true, wrapU, wrapV);
}

std::uint32_t ArtStore::addBrickTexture(std::uint32_t width,
                                        std::uint32_t height,
                                        std::array<std::uint8_t, 4> brickColor,
                                        std::array<std::uint8_t, 4> mortarColor,
                                        std::uint32_t rows,
                                        std::uint32_t cols,
                                        float mortarThickness,
                                        TextureWrap wrapU,
                                        TextureWrap wrapV) {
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
    return addTextureRgba8(width, height, std::move(rgba), true, wrapU, wrapV);
}

std::uint32_t ArtStore::addMaterial(MaterialNode material) {
    if (impl_ == nullptr) {
        throw std::runtime_error("ArtStore::addMaterial: null store");
    }
    return addFilamentMaterial(FilamentMaterialNode::fromMaterialNode(material));
}

std::uint32_t ArtStore::addFilamentMaterial(FilamentMaterialNode material) {
    if (impl_ == nullptr) {
        throw std::runtime_error("ArtStore::addFilamentMaterial: null store");
    }
    validateSurfaceMaterial(material);
    const auto nextSize = impl_->filamentMaterials.size() + 1U;
    material.id = static_cast<std::uint32_t>(nextSize);
    auto cow = impl_->filamentPool.intern(material);
    if (const auto it = impl_->canonicalMaterialIds.find(cow.identity()); it != impl_->canonicalMaterialIds.end()) {
        return it->second;
    }
    MaterialCowSlot slot(cow, material.id);
    impl_->materials.reserve(nextSize);
    impl_->filamentMaterials.reserve(nextSize);
    impl_->canonicalMaterialIds.emplace(cow.identity(), material.id);
    impl_->materials.push_back(material.toMaterialNode());
    impl_->filamentMaterials.push_back(std::move(slot));
    return material.id;
}

std::uint32_t ArtStore::addCyclesMaterial(CyclesMaterialNode material) {
    if (impl_ == nullptr) {
        throw std::runtime_error("ArtStore::addCyclesMaterial: null store");
    }
    if (material.graph.nodes.empty()) throw std::invalid_argument("ArtStore: empty Cycles material graph");
    const auto nextSize = impl_->cyclesMaterials.size() + 1U;
    material.id = kCyclesArtIdTag | static_cast<std::uint32_t>(nextSize);
    auto cow = impl_->cyclesPool.intern(material);
    if (const auto it = impl_->canonicalCyclesIds.find(cow.identity()); it != impl_->canonicalCyclesIds.end()) {
        return it->second;
    }
    MaterialCowSlot slot(cow, material.id);
    impl_->cyclesMaterials.reserve(nextSize);
    impl_->canonicalCyclesIds.emplace(cow.identity(), material.id);
    impl_->cyclesMaterials.push_back(std::move(slot));
    return material.id;
}

std::uint32_t ArtStore::addVolumeMaterial(VolumeMaterialNode material) {
    if (impl_ == nullptr) {
        throw std::runtime_error("ArtStore::addVolumeMaterial: null store");
    }
    validateVolumeMaterial(material);
    const auto nextSize = impl_->volumeMaterials.size() + 1U;
    material.id = kVolumeArtIdTag | static_cast<std::uint32_t>(nextSize);
    auto cow = impl_->volumePool.intern(material);
    if (const auto it = impl_->canonicalVolumeIds.find(cow.identity()); it != impl_->canonicalVolumeIds.end()) {
        return it->second;
    }
    MaterialCowSlot slot(cow, material.id);
    impl_->volumeMaterials.reserve(nextSize);
    impl_->canonicalVolumeIds.emplace(cow.identity(), material.id);
    impl_->volumeMaterials.push_back(std::move(slot));
    return material.id;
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
    return impl_->textures[id - 1U].cow.get();
}

const MaterialNode* ArtStore::findMaterial(std::uint32_t id) const noexcept {
    if (impl_ == nullptr || id == 0) {
        return nullptr;
    }
    if ((id & kCyclesArtIdTag) != 0) return nullptr;
    if ((id & (kVectorArtIdTag | kCustomShaderArtIdTag | kVolumeArtIdTag)) != 0 || id > impl_->materials.size()) {
        return nullptr;
    }
    return &impl_->materials[id - 1U];
}

const FilamentMaterialNode* ArtStore::findFilamentMaterial(std::uint32_t id) const noexcept {
    if (impl_ == nullptr || id == 0 ||
        (id & (kVectorArtIdTag | kCustomShaderArtIdTag | kCyclesArtIdTag | kVolumeArtIdTag)) != 0 ||
        id > impl_->filamentMaterials.size()) {
        return nullptr;
    }
    return impl_->filamentMaterials[id - 1U].get();
}

const CyclesMaterialNode* ArtStore::findCyclesMaterial(std::uint32_t id) const noexcept {
    if (impl_ == nullptr || (id & kCyclesArtIdTag) == 0) {
        return nullptr;
    }
    const std::uint32_t idx = id & ~kCyclesArtIdTag;
    if (idx == 0 || idx > impl_->cyclesMaterials.size()) {
        return nullptr;
    }
    return impl_->cyclesMaterials[idx - 1U].get();
}

const VolumeMaterialNode* ArtStore::findVolumeMaterial(std::uint32_t id) const noexcept {
    if (impl_ == nullptr || (id & kVolumeArtIdTag) == 0) {
        return nullptr;
    }
    const std::uint32_t idx = id & ~kVolumeArtIdTag;
    if (idx == 0 || idx > impl_->volumeMaterials.size()) {
        return nullptr;
    }
    return impl_->volumeMaterials[idx - 1U].get();
}

std::span<const LightNode> ArtStore::lights() const noexcept {
    if (impl_ == nullptr) {
        return {};
    }
    return {impl_->lights.data(), impl_->lights.size()};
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
    if (!impl_) throw std::logic_error("ArtStore::addVectorArt: moved-from store");
    impl_->vectorArts.push_back(
        ArtCowSlot<VectorArtNode>{impl_->vectorPool.intern(std::move(vectorArt)), 0U});
    return kVectorArtIdTag | static_cast<std::uint32_t>(impl_->vectorArts.size());
}

std::uint32_t ArtStore::addCustomShaderArt(CustomShaderArtNode customArt) {
    if (!impl_) throw std::logic_error("ArtStore::addCustomShaderArt: moved-from store");
    impl_->customShaderArts.push_back(
        ArtCowSlot<CustomShaderArtNode>{impl_->customShaderPool.intern(std::move(customArt)), 0U});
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
    return impl_->vectorArts[idx - 1U].cow.get();
}

const CustomShaderArtNode* ArtStore::findCustomShaderArt(std::uint32_t id) const noexcept {
    if (!impl_ || (id & kCustomShaderArtIdTag) == 0) {
        return nullptr;
    }
    const std::uint32_t idx = id & ~kCustomShaderArtIdTag;
    if (idx == 0 || idx > impl_->customShaderArts.size()) {
        return nullptr;
    }
    return impl_->customShaderArts[idx - 1U].cow.get();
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
    return impl_ ? impl_->vectorArts.size() : 0U;
}

std::uint32_t ArtStore::cowFork(std::uint32_t artId) {
    if (impl_ == nullptr || artId == 0U) {
        throw std::invalid_argument("ArtStore::cowFork: invalid artId 0");
    }
    if ((artId & kVectorArtIdTag) != 0U) {
        const std::uint32_t idx = artId & ~kVectorArtIdTag;
        if (idx == 0U || idx > impl_->vectorArts.size()) {
            throw std::out_of_range("ArtStore::cowFork: vectorArt id out of range");
        }
        impl_->vectorArts.push_back(ArtCowSlot<VectorArtNode>{impl_->vectorArts[idx - 1U].cow, artId});
        ++impl_->cowForkCount;
        return kVectorArtIdTag | static_cast<std::uint32_t>(impl_->vectorArts.size());
    }
    if ((artId & kCustomShaderArtIdTag) != 0U) {
        const std::uint32_t idx = artId & ~kCustomShaderArtIdTag;
        if (idx == 0U || idx > impl_->customShaderArts.size()) {
            throw std::out_of_range("ArtStore::cowFork: customShaderArt id out of range");
        }
        impl_->customShaderArts.push_back(
            ArtCowSlot<CustomShaderArtNode>{impl_->customShaderArts[idx - 1U].cow, artId});
        ++impl_->cowForkCount;
        return kCustomShaderArtIdTag | static_cast<std::uint32_t>(impl_->customShaderArts.size());
    }
    if ((artId & kCyclesArtIdTag) != 0U) {
        const std::uint32_t idx = artId & ~kCyclesArtIdTag;
        if (idx == 0U || idx > impl_->cyclesMaterials.size()) {
            throw std::out_of_range("ArtStore::cowFork: cyclesMaterial id out of range");
        }
        const auto nextSize = impl_->cyclesMaterials.size() + 1U;
        const auto id = kCyclesArtIdTag | static_cast<std::uint32_t>(nextSize);
        MaterialCowSlot slot(impl_->cyclesMaterials[idx - 1U].cow, id, artId);
        impl_->cyclesMaterials.reserve(nextSize);
        impl_->cyclesMaterials.push_back(std::move(slot));
        ++impl_->cowForkCount;
        return id;
    }
    if ((artId & kVolumeArtIdTag) != 0U) {
        const std::uint32_t idx = artId & ~kVolumeArtIdTag;
        if (idx == 0U || idx > impl_->volumeMaterials.size()) {
            throw std::out_of_range("ArtStore::cowFork: volumeMaterial id out of range");
        }
        const auto id = kVolumeArtIdTag | static_cast<std::uint32_t>(impl_->volumeMaterials.size() + 1U);
        impl_->volumeMaterials.emplace_back(impl_->volumeMaterials[idx - 1U].cow, id, artId);
        ++impl_->cowForkCount;
        return id;
    }
    if (artId > impl_->filamentMaterials.size() || artId > impl_->materials.size()) {
        throw std::out_of_range("ArtStore::cowFork: filamentMaterial id out of range");
    }
    const auto nextSize = impl_->filamentMaterials.size() + 1U;
    const auto id = static_cast<std::uint32_t>(nextSize);
    MaterialCowSlot slot(impl_->filamentMaterials[artId - 1U].cow, id, artId);
    impl_->materials.reserve(nextSize);
    impl_->filamentMaterials.reserve(nextSize);
    impl_->materials.push_back(slot.get()->toMaterialNode());
    impl_->filamentMaterials.push_back(std::move(slot));
    ++impl_->cowForkCount;
    return id;
}

void ArtStore::cowMutate(std::uint32_t artId, const std::function<void(ArtPayload&)>& mutator) {
    if (impl_ == nullptr || artId == 0U || !mutator) {
        throw std::invalid_argument("ArtStore::cowMutate: invalid argument");
    }
    if ((artId & kVectorArtIdTag) != 0U) {
        const std::uint32_t idx = artId & ~kVectorArtIdTag;
        if (idx == 0U || idx > impl_->vectorArts.size()) {
            throw std::out_of_range("ArtStore::cowMutate: vectorArt id out of range");
        }
        auto& slot = impl_->vectorArts[idx - 1U];
        ArtPayload payload{slot.cow.read()};
        mutator(payload);
        if (!std::holds_alternative<VectorArtNode>(payload)) {
            throw std::invalid_argument("ArtStore::cowMutate: cannot change VectorArtNode variant kind");
        }
        slot.cow.write() = std::get<VectorArtNode>(std::move(payload));
        return;
    }
    if ((artId & kCustomShaderArtIdTag) != 0U) {
        const std::uint32_t idx = artId & ~kCustomShaderArtIdTag;
        if (idx == 0U || idx > impl_->customShaderArts.size()) {
            throw std::out_of_range("ArtStore::cowMutate: customShaderArt id out of range");
        }
        auto& slot = impl_->customShaderArts[idx - 1U];
        ArtPayload payload{slot.cow.read()};
        mutator(payload);
        if (!std::holds_alternative<CustomShaderArtNode>(payload)) {
            throw std::invalid_argument("ArtStore::cowMutate: cannot change CustomShaderArtNode variant kind");
        }
        slot.cow.write() = std::get<CustomShaderArtNode>(std::move(payload));
        return;
    }
    if ((artId & kCyclesArtIdTag) != 0U) {
        const std::uint32_t idx = artId & ~kCyclesArtIdTag;
        if (idx == 0U || idx > impl_->cyclesMaterials.size()) {
            throw std::out_of_range("ArtStore::cowMutate: cyclesMaterial id out of range");
        }
        auto& slot = impl_->cyclesMaterials[idx - 1U];
        ArtPayload payload{*slot.get()};
        mutator(payload);
        if (!std::holds_alternative<CyclesMaterialNode>(payload)) {
            throw std::invalid_argument("ArtStore::cowMutate: cannot change CyclesMaterialNode variant kind");
        }
        auto& material = std::get<CyclesMaterialNode>(payload);
        material.id = artId;
        if (material.graph.nodes.empty()) throw std::invalid_argument("ArtStore: empty Cycles material graph");
        storeMaterialMutation(slot, material, impl_->cyclesPool, impl_->canonicalCyclesIds);
        return;
    }
    if ((artId & kVolumeArtIdTag) != 0U) {
        const std::uint32_t idx = artId & ~kVolumeArtIdTag;
        if (idx == 0U || idx > impl_->volumeMaterials.size()) {
            throw std::out_of_range("ArtStore::cowMutate: volumeMaterial id out of range");
        }
        auto& slot = impl_->volumeMaterials[idx - 1U];
        ArtPayload payload{*slot.get()};
        mutator(payload);
        if (!std::holds_alternative<VolumeMaterialNode>(payload)) {
            throw std::invalid_argument("ArtStore::cowMutate: cannot change VolumeMaterialNode variant kind");
        }
        auto& material = std::get<VolumeMaterialNode>(payload);
        material.id = artId;
        validateVolumeMaterial(material);
        storeMaterialMutation(slot, material, impl_->volumePool, impl_->canonicalVolumeIds);
        return;
    }
    if (artId > impl_->filamentMaterials.size() || artId > impl_->materials.size()) {
        throw std::out_of_range("ArtStore::cowMutate: filamentMaterial id out of range");
    }
    auto& slot = impl_->filamentMaterials[artId - 1U];
    ArtPayload payload{*slot.get()};
    mutator(payload);
    if (!std::holds_alternative<FilamentMaterialNode>(payload)) {
        throw std::invalid_argument("ArtStore::cowMutate: cannot change FilamentMaterialNode variant kind");
    }
    auto& material = std::get<FilamentMaterialNode>(payload);
    material.id = artId;
    validateSurfaceMaterial(material);
    storeMaterialMutation(slot, material, impl_->filamentPool, impl_->canonicalMaterialIds);
    impl_->materials[artId - 1U] = material.toMaterialNode();
}

std::uint32_t ArtStore::prototypeOf(std::uint32_t artId) const noexcept {
    if (impl_ == nullptr || artId == 0U) return 0U;
    if ((artId & kVectorArtIdTag) != 0U) {
        const std::uint32_t idx = artId & ~kVectorArtIdTag;
        return (idx > 0U && idx <= impl_->vectorArts.size()) ? impl_->vectorArts[idx - 1U].prototypeId : 0U;
    }
    if ((artId & kCustomShaderArtIdTag) != 0U) {
        const std::uint32_t idx = artId & ~kCustomShaderArtIdTag;
        return (idx > 0U && idx <= impl_->customShaderArts.size()) ? impl_->customShaderArts[idx - 1U].prototypeId : 0U;
    }
    if ((artId & kCyclesArtIdTag) != 0U) {
        const std::uint32_t idx = artId & ~kCyclesArtIdTag;
        return (idx > 0U && idx <= impl_->cyclesMaterials.size()) ? impl_->cyclesMaterials[idx - 1U].prototypeId : 0U;
    }
    if ((artId & kVolumeArtIdTag) != 0U) {
        const std::uint32_t idx = artId & ~kVolumeArtIdTag;
        return (idx > 0U && idx <= impl_->volumeMaterials.size()) ? impl_->volumeMaterials[idx - 1U].prototypeId : 0U;
    }
    return artId <= impl_->filamentMaterials.size() ? impl_->filamentMaterials[artId - 1U].prototypeId : 0U;
}

bool ArtStore::isCowShared(std::uint32_t artId) const noexcept {
    if (impl_ == nullptr || artId == 0U) return false;
    if ((artId & kVectorArtIdTag) != 0U) {
        const std::uint32_t idx = artId & ~kVectorArtIdTag;
        return (idx > 0U && idx <= impl_->vectorArts.size()) && impl_->vectorArts[idx - 1U].cow.isShared();
    }
    if ((artId & kCustomShaderArtIdTag) != 0U) {
        const std::uint32_t idx = artId & ~kCustomShaderArtIdTag;
        return (idx > 0U && idx <= impl_->customShaderArts.size()) && impl_->customShaderArts[idx - 1U].cow.isShared();
    }
    if ((artId & kCyclesArtIdTag) != 0U) {
        const std::uint32_t idx = artId & ~kCyclesArtIdTag;
        return (idx > 0U && idx <= impl_->cyclesMaterials.size()) && impl_->cyclesMaterials[idx - 1U].cow.isShared();
    }
    if ((artId & kVolumeArtIdTag) != 0U) {
        const std::uint32_t idx = artId & ~kVolumeArtIdTag;
        return (idx > 0U && idx <= impl_->volumeMaterials.size()) && impl_->volumeMaterials[idx - 1U].cow.isShared();
    }
    return artId <= impl_->filamentMaterials.size() && impl_->filamentMaterials[artId - 1U].cow.isShared();
}

ArtMemoryStats ArtStore::memoryStats() const noexcept {
    if (impl_ == nullptr) return {};
    ArtMemoryStats stats;
    stats.totalSlots = impl_->textures.size() + impl_->filamentMaterials.size() +
                       impl_->cyclesMaterials.size() + impl_->volumeMaterials.size() +
                       impl_->vectorArts.size() + impl_->customShaderArts.size();
    stats.uniquePayloads = impl_->texturePool.uniqueCount() + impl_->filamentPool.uniqueCount() +
                           impl_->cyclesPool.uniqueCount() + impl_->volumePool.uniqueCount() +
                           impl_->vectorPool.uniqueCount() + impl_->customShaderPool.uniqueCount();
    stats.mergedHits = impl_->texturePool.mergedHits() + impl_->filamentPool.mergedHits() +
                       impl_->cyclesPool.mergedHits() + impl_->volumePool.mergedHits() +
                       impl_->vectorPool.mergedHits() + impl_->customShaderPool.mergedHits();
    stats.cowForks = impl_->cowForkCount;
    return stats;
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

CyclesMaterialNode makeCyclesPrincipled(CyclesPrincipledDesc d) {
    validateSurfaceMaterial(d);
    CyclesMaterialNode m;
    auto& g = m.graph;
    const auto shader = g.addNode({.type = "principled_bsdf", .inputs = {
        {.socket = "Base Color", .value = std::array{d.baseColor[0], d.baseColor[1], d.baseColor[2]}},
        {.socket = "Metallic", .value = d.metallic}, {.socket = "Roughness", .value = d.roughness},
        {.socket = "IOR", .value = d.ior}, {.socket = "Diffuse Roughness", .value = d.diffuseRoughness},
        {.socket = "Subsurface IOR", .value = d.subsurfaceIor},
        {.socket = "Subsurface Anisotropy", .value = d.subsurfaceAnisotropy},
        {.socket = "Thin Wall", .value = std::int32_t(d.thinWall)},
        {.socket = "Coat Weight", .value = d.clearCoat}, {.socket = "Coat Roughness", .value = d.clearCoatRoughness},
        {.socket = "Coat IOR", .value = d.coatIor}, {.socket = "Coat Tint", .value = d.coatTint},
        {.socket = "Specular IOR Level", .value = d.specularLevel}, {.socket = "Specular Tint", .value = d.specularTint},
        {.socket = "Alpha", .value = d.alpha}, {.socket = "Anisotropic", .value = d.anisotropy},
        {.socket = "Anisotropic Rotation", .value = d.anisotropicRotation},
        {.socket = "Sheen Weight", .value = d.sheenWeight}, {.socket = "Sheen Roughness", .value = d.sheenRoughness},
        {.socket = "Sheen Tint", .value = d.sheenColor}, {.socket = "Subsurface Weight", .value = d.subsurfaceWeight},
        {.socket = "Subsurface Scale", .value = d.subsurfaceScale}, {.socket = "Subsurface Radius", .value = d.subsurfaceRadius},
        {.socket = "Thin Film Thickness", .value = d.thinFilmThicknessNm}, {.socket = "Thin Film IOR", .value = d.thinFilmIor},
        {.socket = "Transmission Weight", .value = d.transmissionWeight},
        {.socket = "Transmission Dispersion Scale", .value = d.dispersionScale},
        {.socket = "Transmission Dispersion Abbe Number", .value = d.dispersionAbbeNumber},
        {.socket = "Emission Color", .value = d.emissive}, {.socket = "Emission Strength", .value = d.emissiveIntensity},
    }});
    const auto link = [&](std::uint32_t from, std::string out, std::uint32_t to, std::string in) {
        g.connect({.fromNode = from, .output = std::move(out), .toNode = to, .input = std::move(in)});
    };
    std::uint32_t mapping = 0;
    const bool explicitUv = d.mappingMode == TextureMappingMode::ExplicitUV;
    const auto image = [&](std::uint32_t texture) {
        if (mapping == 0) {
            const auto coord = g.addNode({.type = "texture_coordinate"});
            mapping = g.addNode({.type = "mapping", .inputs = {
                {.socket = "Location", .value = std::array{d.uvOffsetX, d.uvOffsetY, 0.0f}},
                {.socket = "Rotation", .value = std::array{0.0f, 0.0f, d.uvRotationRad}},
                {.socket = "Scale", .value = std::array{d.uvScaleX, d.uvScaleY, d.uvScaleX}},
            }});
            link(coord, explicitUv ? "UV" : "Object", mapping, "Vector");
        }
        const char* projection = d.mappingMode == TextureMappingMode::Cylindrical ? "tube" :
            d.mappingMode == TextureMappingMode::Spherical ? "sphere" :
            d.mappingMode >= TextureMappingMode::PlanarXY ? "flat" : "box";
        const auto tex = g.addNode({.type = "image_texture", .inputs = {
            {.socket = "projection", .value = std::string(projection)},
            {.socket = "Projection Blend", .value = std::min(1.0f, 1.2f / std::max(1.2f, d.triplanarSharpness))},
            {.socket = "Extension", .value = std::string("periodic")},
        }, .textureId = texture});
        link(mapping, "Vector", tex, "Vector");
        return tex;
    };
    if (d.baseColorMapId) link(image(d.baseColorMapId), "Color", shader, "Base Color");
    if (d.emissiveMapId) link(image(d.emissiveMapId), "Color", shader, "Emission Color");
    if (d.alphaMapId) {
        const auto alpha = g.addNode({.type = "math", .inputs = {
            {.socket = "Type", .value = std::string("multiply")}, {.socket = "Value2", .value = d.alpha},
        }});
        link(image(d.alphaMapId), "Color", alpha, "Value1");
        link(alpha, "Value", shader, "Alpha");
    }
    if (d.metallicRoughnessMapId) {
        const auto split = g.addNode({.type = "separate_color"});
        link(image(d.metallicRoughnessMapId), "Color", split, "Color");
        link(split, "Green", shader, "Roughness");
        link(split, "Blue", shader, "Metallic");
    }
    const auto normal = [&](std::uint32_t texture) {
        const auto n = g.addNode({.type = "normal_map", .inputs = {
            {.socket = "Strength", .value = d.normalScale}, {.socket = "Space", .value = std::string(explicitUv ? "tangent" : "object")},
            {.socket = "Convention", .value = std::string(d.normalMapDirectX ? "directx" : "opengl")},
        }});
        link(image(texture), "Color", n, "Color");
        return n;
    };
    if (d.coatNormalMapId) link(normal(d.coatNormalMapId), "Normal", shader, "Coat Normal");
    auto surfaceNormal = d.normalMapId ? normal(d.normalMapId) : 0U;
    if (d.bumpMapId) {
        const auto bump = g.addNode({.type = "bump", .inputs = {
            {.socket = "Strength", .value = d.bumpStrength}, {.socket = "Distance", .value = d.bumpDistance},
        }});
        link(image(d.bumpMapId), "Color", bump, "Height");
        if (surfaceNormal) link(surfaceNormal, "Normal", bump, "Normal");
        surfaceNormal = bump;
    }
    if (surfaceNormal) link(surfaceNormal, "Normal", shader, "Normal");
    link(shader, "BSDF", CyclesShaderGraph::outputNode, "Surface");
    return m;
}

CyclesMaterialNode makeCyclesGlass(std::array<float, 3> color,
                                     float roughness,
                                     float ior,
                                     float dispersionScale) {
    CyclesPrincipledDesc m{};
    m.baseColor = {std::clamp(color[0], 0.0f, 1.0f),
                   std::clamp(color[1], 0.0f, 1.0f),
                   std::clamp(color[2], 0.0f, 1.0f),
                   1.0f};
    m.metallic = 0.0f;
    m.roughness = std::clamp(roughness, 0.0f, 1.0f);
    m.ior = std::max(1.0f, ior);
    m.transmissionWeight = 1.0f;
    m.dispersionScale = std::max(0.0f, dispersionScale);
    return makeCyclesPrincipled(m);
}

CyclesMaterialNode makeCyclesIridescent(std::array<float, 4> baseColor,
                                          float thinFilmThicknessNm,
                                          float thinFilmIor) {
    CyclesPrincipledDesc m{};
    m.baseColor = baseColor;
    m.metallic = 0.85f;
    m.roughness = 0.14f;
    m.clearCoat = 0.6f;
    m.clearCoatRoughness = 0.04f;
    m.thinFilmThicknessNm = std::max(0.0f, thinFilmThicknessNm);
    m.thinFilmIor = std::max(1.0f, thinFilmIor);
    return makeCyclesPrincipled(m);
}

CyclesMaterialNode makeCyclesSubsurfaceWax(std::array<float, 4> baseColor,
                                             float subsurfaceWeight,
                                             float subsurfaceScale) {
    CyclesPrincipledDesc m{};
    m.baseColor = baseColor;
    m.metallic = 0.0f;
    m.roughness = 0.35f;
    m.ior = 1.44f;
    m.subsurfaceWeight = std::clamp(subsurfaceWeight, 0.0f, 1.0f);
    m.subsurfaceScale = std::max(0.001f, subsurfaceScale);
    m.subsurfaceRadius = {1.0f, 0.35f, 0.18f};
    m.subsurfaceIor = 1.44f;
    return makeCyclesPrincipled(m);
}

CyclesMaterialNode makeCyclesProceduralMarble(std::array<float, 3> veinColor,
                                                std::array<float, 3> baseColor,
                                                float scale,
                                                float roughness) {
    CyclesMaterialNode m;
    auto& graph = m.graph;
    const auto wave = graph.addNode({.type = "wave_texture", .inputs = {
        {.socket = "scale", .value = std::max(0.05f, scale)},
        {.socket = "Distortion", .value = 6.0f},
        // A nonzero detail scale makes the distortion vary spatially.
        {.socket = "Detail Scale", .value = 1.0f}, {.socket = "Detail", .value = 4.0f},
    }});
    const auto mix = graph.addNode({.type = "mix_color", .inputs = {
        {.socket = "A", .value = baseColor}, {.socket = "B", .value = veinColor},
    }});
    const auto shader = graph.addNode({.type = "principled_bsdf", .inputs = {
        {.socket = "Roughness", .value = std::clamp(roughness, 0.0f, 1.0f)},
        {.socket = "IOR", .value = 1.5f}, {.socket = "Coat Weight", .value = 0.25f},
    }});
    graph.connect({.fromNode = wave, .output = "Fac", .toNode = mix, .input = "Factor"});
    graph.connect({.fromNode = mix, .output = "Result", .toNode = shader, .input = "Base Color"});
    graph.connect({.fromNode = shader, .output = "BSDF", .input = "Surface"});
    return m;
}

VolumeMaterialNode makeCyclesNativeSmoke(float densityScale,
                                         std::array<float, 4> scatteringColor,
                                         float anisotropy) {
    VolumeMaterialNode v{};
    v.mode = CyclesVolumeMode::NativePrincipled;
    v.densitySource = CyclesVolumeDensitySource::Grid;
    v.temperatureSource = CyclesVolumeTemperatureSource::ConstantKelvin;
    v.emissionSource = CyclesVolumeEmissionSource::Uniform;
    v.sampling = CyclesVolumeSampling::MultipleImportance;
    v.interpolation = CyclesVolumeInterpolation::Cubic;
    v.objectSpace = true;
    v.scatteringColor = scatteringColor;
    v.absorptionColor = {0.18f, 0.19f, 0.21f};
    v.densityScale = std::max(0.0f, densityScale);
    v.anisotropy = std::clamp(anisotropy, -0.99f, 0.99f);
    v.emissionStrength = 0.0f;
    v.blackbodyIntensity = 0.0f;
    v.stepSizeMeters = 0.0f;
    v.stepRate = 1.0f;
    return v;
}

VolumeMaterialNode makeCyclesNativeFire(float densityScale,
                                        float blackbodyIntensity,
                                        float temperatureScaleKelvin) {
    VolumeMaterialNode v{};
    v.mode = CyclesVolumeMode::NativePrincipled;
    v.densitySource = CyclesVolumeDensitySource::Grid;
    v.temperatureSource = CyclesVolumeTemperatureSource::GridTimesScaleKelvin;
    v.emissionSource = CyclesVolumeEmissionSource::FlameGrid;
    v.sampling = CyclesVolumeSampling::MultipleImportance;
    v.interpolation = CyclesVolumeInterpolation::Cubic;
    v.objectSpace = true;
    v.scatteringColor = {0.55f, 0.55f, 0.58f, 1.0f};
    v.absorptionColor = {0.20f, 0.18f, 0.16f};
    v.densityScale = std::max(0.0f, densityScale);
    v.anisotropy = 0.15f;
    v.emissionStrength = 0.25f;
    v.emissionColor = {1.0f, 0.48f, 0.10f};
    v.blackbodyIntensity = std::max(0.0f, blackbodyIntensity);
    v.blackbodyTint = {1.0f, 0.88f, 0.72f};
    v.temperatureScaleKelvin = std::max(100.0f, temperatureScaleKelvin);
    v.temperatureKelvin = 1200.0f;
    v.stepSizeMeters = 0.0f;
    v.stepRate = 1.0f;
    return v;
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
    if (std::ranges::any_of(links_, [&](const ArtNodeLink& link) {
            return link.toNode == toNode && link.toSocket == toSocket;
        })) {
        throw std::invalid_argument("ArtNodeGraph::connect: input already connected");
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

    std::vector<std::uint8_t> visiting(nodes_.size(), 0);
    auto evalColorOrTexture = [&](auto& self, std::uint32_t nodeId) -> std::uint32_t {
        if (nodeId == 0 || nodeId > nodes_.size()) {
            throw std::out_of_range("ArtNodeGraph::compileToMaterial: invalid node id");
        }
        if (visiting[nodeId - 1U] != 0U) {
            throw std::runtime_error("ArtNodeGraph::compileToMaterial: cycle detected in shader node graph");
        }
        visiting[nodeId - 1U] = 1U;
        struct VisitingGuard {
            std::uint8_t& flag;
            ~VisitingGuard() { flag = 0U; }
        } guard{visiting[nodeId - 1U]};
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
            case ArtShaderNodeKind::NoiseTexture:
                return store.addNoiseTexture(
                    proceduralTexRes, proceduralTexRes,
                    colorFloatToByte(n.colorA), colorFloatToByte(n.colorB),
                    n.scalarA > 0.0f ? n.scalarA : 6.0f,
                    std::max(1U, n.integerA), std::max(1U, n.integerB));
            case ArtShaderNodeKind::VoronoiTexture:
                return store.addVoronoiTexture(
                    proceduralTexRes, proceduralTexRes,
                    colorFloatToByte(n.colorA), colorFloatToByte(n.colorB),
                    n.scalarA > 0.0f ? n.scalarA : 6.0f,
                    std::clamp(n.scalarB, 0.0f, 1.0f), std::max(1U, n.integerA));
            case ArtShaderNodeKind::WaveTexture:
                return store.addWaveTexture(
                    proceduralTexRes, proceduralTexRes,
                    colorFloatToByte(n.colorA), colorFloatToByte(n.colorB),
                    n.scalarA > 0.0f ? n.scalarA : 6.0f,
                    n.scalarB, n.integerA != 0U);
            case ArtShaderNodeKind::BrickTexture:
                return store.addBrickTexture(
                    proceduralTexRes, proceduralTexRes,
                    colorFloatToByte(n.colorA), colorFloatToByte(n.colorB),
                    std::max(1U, n.integerA), std::max(1U, n.integerB),
                    n.scalarA > 0.0f ? n.scalarA : 0.06f);
            case ArtShaderNodeKind::InvertColor: {
                std::uint32_t srcId = 0;
                if (const auto* l = findIncoming(nodeId, ArtSocket::ColorA)) srcId = self(self, l->fromNode);
                const TextureAsset* ta = store.findTexture(srcId);
                if (ta != nullptr && !ta->rgbaBytes.empty()) {
                    std::vector<std::uint8_t> inv = ta->rgbaBytes;
                    for (std::size_t i = 0; i + 3 < inv.size(); i += 4U) {
                        inv[i + 0] = static_cast<std::uint8_t>(255U - inv[i + 0]);
                        inv[i + 1] = static_cast<std::uint8_t>(255U - inv[i + 1]);
                        inv[i + 2] = static_cast<std::uint8_t>(255U - inv[i + 2]);
                    }
                    return store.addTextureRgba8(ta->width, ta->height, std::move(inv), ta->format == TextureFormat::Rgba8Srgb);
                }
                return store.addTextureRgba8(1, 1, {
                    static_cast<std::uint8_t>(255U - floatToByte(n.colorA[0])),
                    static_cast<std::uint8_t>(255U - floatToByte(n.colorA[1])),
                    static_cast<std::uint8_t>(255U - floatToByte(n.colorA[2])),
                    floatToByte(n.colorA[3])}, true);
            }
            case ArtShaderNodeKind::BrightnessContrast:
            case ArtShaderNodeKind::HueSaturationValue: {
                std::uint32_t srcId = 0;
                if (const auto* l = findIncoming(nodeId, ArtSocket::ColorA)) srcId = self(self, l->fromNode);
                const TextureAsset* ta = store.findTexture(srcId);
                const float gain = (n.kind == ArtShaderNodeKind::BrightnessContrast) ? std::max(0.0f, 1.0f + n.scalarA) : std::max(0.0f, n.scalarB > 0.0f ? n.scalarB : 1.0f);
                const float bias = (n.kind == ArtShaderNodeKind::BrightnessContrast) ? n.scalarB : 0.0f;
                if (ta != nullptr && !ta->rgbaBytes.empty()) {
                    std::vector<std::uint8_t> out = ta->rgbaBytes;
                    for (std::size_t i = 0; i + 3 < out.size(); i += 4U) {
                        for (std::size_t c = 0; c < 3U; ++c) {
                            const float v = (static_cast<float>(out[i + c]) / 255.0f) * gain + bias;
                            out[i + c] = floatToByte(v);
                        }
                    }
                    return store.addTextureRgba8(ta->width, ta->height, std::move(out), ta->format == TextureFormat::Rgba8Srgb);
                }
                return store.addTextureRgba8(1, 1, {
                    floatToByte(n.colorA[0] * gain + bias),
                    floatToByte(n.colorA[1] * gain + bias),
                    floatToByte(n.colorA[2] * gain + bias),
                    floatToByte(n.colorA[3])}, true);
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

namespace {

std::array<float, 3> cyclesRgb(const std::array<float, 4>& c) {
    return {c[0], c[1], c[2]};
}

std::string nativeCyclesNodeType(ArtShaderNodeKind kind) {
    switch (kind) {
    case ArtShaderNodeKind::PrincipledBSDF:
    case ArtShaderNodeKind::ThinFilmBSDF:
    case ArtShaderNodeKind::GlassBSDF:
    case ArtShaderNodeKind::SubsurfaceBSDF:
        return "principled_bsdf";
    case ArtShaderNodeKind::EmissionShader:
        return "emission";
    case ArtShaderNodeKind::ImageTexture:
        return "image_texture";
    case ArtShaderNodeKind::CheckerTexture:
        return "checker_texture";
    case ArtShaderNodeKind::BrushedMetalTexture:
    case ArtShaderNodeKind::NoiseTexture:
        return "noise_texture";
    case ArtShaderNodeKind::GradientTexture:
        return "gradient_texture";
    case ArtShaderNodeKind::NormalMap:
        return "normal_map";
    case ArtShaderNodeKind::Mapping:
        return "mapping";
    case ArtShaderNodeKind::ColorRamp:
        return "rgb_ramp";
    case ArtShaderNodeKind::MixColor:
        return "mix_color";
    case ArtShaderNodeKind::VoronoiTexture:
        return "voronoi_texture";
    case ArtShaderNodeKind::WaveTexture:
        return "wave_texture";
    case ArtShaderNodeKind::BrickTexture:
        return "brick_texture";
    case ArtShaderNodeKind::BumpMap:
        return "bump";
    case ArtShaderNodeKind::HueSaturationValue:
        return "hsv";
    case ArtShaderNodeKind::InvertColor:
        return "invert";
    case ArtShaderNodeKind::BrightnessContrast:
        return "brightness_contrast";
    case ArtShaderNodeKind::AOVOutput:
        return "aov_output";
    }
    return {};
}

std::string nativeCyclesOutputSocket(ArtShaderNodeKind kind, ArtSocket socket) {
    switch (kind) {
    case ArtShaderNodeKind::PrincipledBSDF:
    case ArtShaderNodeKind::ThinFilmBSDF:
    case ArtShaderNodeKind::GlassBSDF:
    case ArtShaderNodeKind::SubsurfaceBSDF:
        return "BSDF";
    case ArtShaderNodeKind::EmissionShader:
        return "Emission";
    case ArtShaderNodeKind::Mapping:
        return "Vector";
    case ArtShaderNodeKind::NormalMap:
    case ArtShaderNodeKind::BumpMap:
        return "Normal";
    case ArtShaderNodeKind::MixColor:
        return "Result";
    case ArtShaderNodeKind::NoiseTexture:
    case ArtShaderNodeKind::BrushedMetalTexture:
    case ArtShaderNodeKind::CheckerTexture:
    case ArtShaderNodeKind::WaveTexture:
    case ArtShaderNodeKind::BrickTexture:
    case ArtShaderNodeKind::GradientTexture:
        return socket == ArtSocket::Factor ? "Fac" : "Color";
    case ArtShaderNodeKind::VoronoiTexture:
        return socket == ArtSocket::Factor ? "Distance" : "Color";
    default:
        return "Color";
    }
}

std::string nativeCyclesInputSocket(ArtShaderNodeKind kind, ArtSocket socket) {
    if (kind == ArtShaderNodeKind::ColorRamp && socket == ArtSocket::Factor) {
        return "Fac";
    }
    if (kind == ArtShaderNodeKind::Mapping) {
        return "Vector";
    }
    if (kind == ArtShaderNodeKind::MixColor) {
        if (socket == ArtSocket::Factor) return "Factor";
        if (socket == ArtSocket::ColorB) return "B";
        return "A";
    }
    if (kind == ArtShaderNodeKind::BumpMap) {
        if (socket == ArtSocket::Normal) return "Normal";
        return "Height";
    }
    if (kind == ArtShaderNodeKind::NormalMap ||
        kind == ArtShaderNodeKind::InvertColor ||
        kind == ArtShaderNodeKind::HueSaturationValue ||
        kind == ArtShaderNodeKind::BrightnessContrast) {
        return "Color";
    }
    if (kind == ArtShaderNodeKind::AOVOutput) {
        return socket == ArtSocket::Factor ? "Value" : "Color";
    }
    if (kind == ArtShaderNodeKind::ImageTexture ||
        kind == ArtShaderNodeKind::CheckerTexture ||
        kind == ArtShaderNodeKind::NoiseTexture ||
        kind == ArtShaderNodeKind::BrushedMetalTexture ||
        kind == ArtShaderNodeKind::VoronoiTexture ||
        kind == ArtShaderNodeKind::WaveTexture ||
        kind == ArtShaderNodeKind::BrickTexture ||
        kind == ArtShaderNodeKind::GradientTexture) {
        if (socket == ArtSocket::UV) return "Vector";
        if (socket == ArtSocket::ColorA) return "Color1";
        if (socket == ArtSocket::ColorB) return "Color2";
        return "Vector";
    }
    if (kind == ArtShaderNodeKind::EmissionShader) {
        return "Color";
    }
    switch (socket) {
    case ArtSocket::BaseColor:
    case ArtSocket::ColorA:
    case ArtSocket::ColorB:
        return "Base Color";
    case ArtSocket::Metallic:
        return "Metallic";
    case ArtSocket::Roughness:
        return "Roughness";
    case ArtSocket::ClearCoat:
        return "Coat Weight";
    case ArtSocket::Normal:
    case ArtSocket::Bump:
        return "Normal";
    case ArtSocket::Emissive:
        return "Emission Color";
    case ArtSocket::Subsurface:
        return "Subsurface Weight";
    case ArtSocket::Transmission:
        return "Transmission Weight";
    case ArtSocket::AO:
        return "Alpha";
    case ArtSocket::Factor:
        return "Factor";
    case ArtSocket::UV:
        return "Vector";
    case ArtSocket::Output:
        return "Base Color";
    }
    return "Base Color";
}

} // namespace

std::uint32_t ArtNodeGraph::compileToCyclesMaterial(ArtStore& store,
                                                            std::uint32_t shaderNodeId) const {
    if (shaderNodeId == 0 || shaderNodeId > nodes_.size()) {
        throw std::out_of_range("ArtNodeGraph::compileToCyclesMaterial: invalid shader node id");
    }
    const ArtShaderNode& root = nodes_[shaderNodeId - 1U];
    if (root.kind != ArtShaderNodeKind::PrincipledBSDF &&
        root.kind != ArtShaderNodeKind::GlassBSDF &&
        root.kind != ArtShaderNodeKind::EmissionShader &&
        root.kind != ArtShaderNodeKind::SubsurfaceBSDF &&
        root.kind != ArtShaderNodeKind::ThinFilmBSDF) {
        throw std::runtime_error("ArtNodeGraph::compileToCyclesMaterial: target node must be a BSDF or Emission shader");
    }

    // Traverse upstream from the surface and AOV outputs, without recursing on user-sized graphs.
    std::vector<std::vector<const ArtNodeLink*>> incoming(nodes_.size());
    for (const auto& link : links_) {
        if (link.toNode == 0 || link.toNode > nodes_.size() || link.fromNode == 0 || link.fromNode > nodes_.size()) {
            throw std::out_of_range("ArtNodeGraph::compileToCyclesMaterial: invalid linked node id");
        }
        incoming[link.toNode - 1U].push_back(&link);
    }
    std::vector<std::uint8_t> visitState(nodes_.size(), 0U);
    std::vector<std::uint32_t> order;
    struct Visit { std::uint32_t nodeId; std::size_t nextInput; };
    std::vector<Visit> stack;
    const auto visit = [&](std::uint32_t rootId) {
        if (visitState[rootId - 1U] == 2U) return;
        stack.push_back(Visit{.nodeId = rootId, .nextInput = 0});
        visitState[rootId - 1U] = 1U;
        while (!stack.empty()) {
            auto& frame = stack.back();
            const auto index = frame.nodeId - 1U;
            if (frame.nextInput == incoming[index].size()) {
                visitState[index] = 2U;
                order.push_back(frame.nodeId);
                stack.pop_back();
                continue;
            }
            const auto source = incoming[index][frame.nextInput++]->fromNode;
            auto& state = visitState[source - 1U];
            if (state == 1U) {
                throw std::runtime_error("ArtNodeGraph::compileToCyclesMaterial: cycle detected in shader graph");
            }
            if (state == 0U) {
                state = 1U;
                stack.push_back(Visit{.nodeId = source, .nextInput = 0});
            }
        }
    };
    visit(shaderNodeId);
    for (std::size_t i = 0; i < nodes_.size(); ++i) {
        if (nodes_[i].kind == ArtShaderNodeKind::AOVOutput) {
            visit(static_cast<std::uint32_t>(i + 1U));
        }
    }

    CyclesMaterialNode material;
    auto& graph = material.graph;
    std::vector<std::uint32_t> ids(nodes_.size());
    std::vector<std::uint32_t> gradientColors(nodes_.size());
    const auto link = [&](std::uint32_t from, std::string out, std::uint32_t to, std::string in) {
        graph.connect({.fromNode = from, .output = std::move(out), .toNode = to, .input = std::move(in)});
    };
    const auto checkTexture = [&](std::uint32_t texture) {
        if (!store.findTexture(texture)) throw std::invalid_argument("Cycles shader graph: unknown texture ID");
        return texture;
    };
    for (const auto nodeId : order) {
        const auto i = nodeId - 1U;
        const auto& n = nodes_[i];
        CyclesShaderNode node{.type = nativeCyclesNodeType(n.kind)};
        const auto set = [&](std::string socket, CyclesShaderValue value) {
            node.inputs.push_back({.socket = std::move(socket), .value = std::move(value)});
        };
        switch (n.kind) {
        case ArtShaderNodeKind::PrincipledBSDF:
        case ArtShaderNodeKind::ThinFilmBSDF:
        case ArtShaderNodeKind::GlassBSDF:
        case ArtShaderNodeKind::SubsurfaceBSDF: {
            auto d = CyclesPrincipledDesc::fromMaterialNode(n.baseMaterial);
            if (n.kind == ArtShaderNodeKind::ThinFilmBSDF) {
                d.thinFilmThicknessNm = n.scalarA > 0.0f ? n.scalarA : 380.0f;
                d.thinFilmIor = n.scalarB > 1.0f ? n.scalarB : 1.38f;
            } else if (n.kind == ArtShaderNodeKind::GlassBSDF) {
                d.baseColor = n.colorA;
                d.transmissionWeight = 1.0f;
                d.roughness = n.scalarA;
                d.ior = n.scalarB > 1.0f ? n.scalarB : 1.5f;
                d.dispersionScale = std::max(0.0f, n.scalarC);
            } else if (n.kind == ArtShaderNodeKind::SubsurfaceBSDF) {
                d.baseColor = n.colorA;
                d.subsurfaceWeight = std::clamp(n.scalarA, 0.0f, 1.0f);
                d.subsurfaceScale = std::max(0.001f, n.scalarB > 0.0f ? n.scalarB : 0.05f);
                d.subsurfaceRadius = cyclesRgb(n.colorB);
            }
            // The ArtNodeGraph expresses texture dependencies as links, not fields of its base material.
            d.baseColorMapId = d.normalMapId = d.metallicRoughnessMapId = d.emissiveMapId = 0U;
            node = std::move(makeCyclesPrincipled(d).graph.nodes.front());
            break;
        }
        case ArtShaderNodeKind::EmissionShader:
            set("Color", cyclesRgb(n.colorA)); set("Strength", std::max(0.0f, n.scalarA)); break;
        case ArtShaderNodeKind::ImageTexture: node.textureId = checkTexture(n.textureId); break;
        case ArtShaderNodeKind::CheckerTexture:
        case ArtShaderNodeKind::BrickTexture:
            set("Color1", cyclesRgb(n.colorA)); set("Color2", cyclesRgb(n.colorB));
            set("scale", n.kind == ArtShaderNodeKind::CheckerTexture ? std::max(0.1f, float(n.integerA)) : std::max(0.05f, n.scalarA));
            break;
        case ArtShaderNodeKind::NoiseTexture:
        case ArtShaderNodeKind::BrushedMetalTexture:
            set("scale", std::max(0.05f, n.scalarA)); set("Detail", std::clamp(float(n.integerA), 0.0f, 15.0f));
            set("Roughness", std::clamp(n.scalarB > 0.0f ? n.scalarB : 0.5f, 0.0f, 1.0f)); break;
        case ArtShaderNodeKind::VoronoiTexture:
            set("scale", std::max(0.05f, n.scalarA)); set("Randomness", std::clamp(n.scalarB > 0.0f ? n.scalarB : 1.0f, 0.0f, 1.0f)); break;
        case ArtShaderNodeKind::WaveTexture:
            set("scale", std::max(0.05f, n.scalarA)); set("Distortion", std::max(0.0f, n.scalarB)); set("Detail Scale", 1.0f); break;
        case ArtShaderNodeKind::Mapping:
            set("Location", std::array{n.uvOffset[0], n.uvOffset[1], 0.0f});
            set("Rotation", std::array{0.0f, 0.0f, n.uvRotationRad});
            set("Scale", std::array{n.uvScale[0], n.uvScale[1], 1.0f}); break;
        case ArtShaderNodeKind::NormalMap: set("Strength", std::clamp(n.scalarA, 0.0f, 2.0f)); break;
        case ArtShaderNodeKind::BumpMap:
            set("Strength", std::clamp(n.scalarA, 0.0f, 1.0f));
            set("Distance", std::max(1e-4f, n.scalarB > 0.0f ? n.scalarB : 0.02f)); break;
        case ArtShaderNodeKind::MixColor:
            set("Factor", std::clamp(n.scalarA, 0.0f, 1.0f)); set("A", cyclesRgb(n.colorA)); set("B", cyclesRgb(n.colorB)); break;
        case ArtShaderNodeKind::InvertColor: set("Fac", std::clamp(n.scalarA, 0.0f, 1.0f)); break;
        case ArtShaderNodeKind::HueSaturationValue:
            set("Hue", std::clamp(n.scalarA, 0.0f, 1.0f));
            set("Saturation", std::clamp(n.scalarB > 0.0f ? n.scalarB : 1.0f, 0.0f, 2.0f));
            set("Value", std::clamp(n.scalarC > 0.0f ? n.scalarC : 1.0f, 0.0f, 2.0f)); break;
        case ArtShaderNodeKind::BrightnessContrast: set("Bright", n.scalarA); set("Contrast", n.scalarB); break;
        case ArtShaderNodeKind::ColorRamp:
            set("ramp", std::vector{cyclesRgb(n.colorA), cyclesRgb(n.colorB)});
            set("ramp_alpha", std::vector{n.colorA[3], n.colorB[3]}); break;
        case ArtShaderNodeKind::AOVOutput:
            set("AOV Name", n.textParam.empty() ? std::string("aov") : n.textParam);
            if (n.scalarA != 0.0f) set("Value", n.scalarA);
            break;
        case ArtShaderNodeKind::GradientTexture: break;
        }
        ids[i] = graph.addNode(std::move(node));
        if (n.kind == ArtShaderNodeKind::GradientTexture) {
            gradientColors[i] = graph.addNode({.type = "mix_color", .inputs = {
                {.socket = "A", .value = cyclesRgb(n.colorA)}, {.socket = "B", .value = cyclesRgb(n.colorB)},
            }});
            link(ids[i], "Fac", gradientColors[i], "Factor");
        }
        if (n.kind == ArtShaderNodeKind::BumpMap && n.textureId != 0U &&
            std::ranges::none_of(incoming[i], [](const auto* edge) { return edge->toSocket != ArtSocket::Normal; })) {
            const auto tex = graph.addNode({.type = "image_texture", .textureId = checkTexture(n.textureId)});
            link(tex, "Color", ids[i], "Height");
        }
    }
    for (const auto& edge : links_) {
        const auto source = edge.fromNode - 1U;
        const auto target = edge.toNode - 1U;
        if (!ids[source] || !ids[target]) continue;
        const bool color = gradientColors[source] && edge.fromSocket != ArtSocket::Factor;
        link(color ? gradientColors[source] : ids[source],
             color ? "Result" : nativeCyclesOutputSocket(nodes_[source].kind, edge.fromSocket),
             ids[target], nativeCyclesInputSocket(nodes_[target].kind, edge.toSocket));
    }
    link(ids[shaderNodeId - 1U], nativeCyclesOutputSocket(root.kind, ArtSocket::Output), CyclesShaderGraph::outputNode, "Surface");
    return store.addCyclesMaterial(std::move(material));
}

} // namespace stucanvas::art
