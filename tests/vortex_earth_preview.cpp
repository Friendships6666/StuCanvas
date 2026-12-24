#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#if defined(__clang__)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wsign-conversion"
#pragma clang diagnostic ignored "-Wimplicit-int-conversion"
#pragma clang diagnostic ignored "-Wmissing-field-initializers"
#pragma clang diagnostic ignored "-Wimplicit-int-float-conversion"
#elif defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#pragma GCC diagnostic ignored "-Wunused-function"
#endif
#define STB_IMAGE_IMPLEMENTATION
#include <stb_image.h>
#if defined(__clang__)
#pragma clang diagnostic pop
#elif defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

import stucanvas;

using namespace stucanvas::art;
using namespace stucanvas::modeling;
using namespace stucanvas::graphics;

namespace {

struct ImageData {
    int w{};
    int h{};
    std::vector<std::uint8_t> rgba;
};

ImageData loadImageRgba(const std::string& path) {
    int w = 0;
    int h = 0;
    int ch = 0;
    unsigned char* raw = stbi_load(path.c_str(), &w, &h, &ch, 4);
    if (!raw || w <= 0 || h <= 0) {
        if (raw) stbi_image_free(raw);
        throw std::runtime_error("Failed to load texture: " + path);
    }
    const std::size_t nBytes = static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 4U;
    ImageData out{w, h, std::vector<std::uint8_t>(raw, raw + nBytes)};
    stbi_image_free(raw);
    return out;
}

std::uint32_t uploadTextureRgba8(ArtStore& art,
                                 const ImageData& img,
                                 bool srgb,
                                 bool luminanceToAlpha = false) {
    const std::size_t nPix = static_cast<std::size_t>(img.w) * static_cast<std::size_t>(img.h);
    std::vector<std::uint8_t> rgba(nPix * 4U);
    if (luminanceToAlpha) {
        for (std::size_t i = 0; i < nPix; ++i) {
            const std::uint8_t lum = img.rgba[i * 4U];
            rgba[i * 4U + 0U] = 255U;
            rgba[i * 4U + 1U] = 255U;
            rgba[i * 4U + 2U] = 255U;
            rgba[i * 4U + 3U] = lum;
        }
    } else {
        rgba = img.rgba;
    }

    return art.addTextureRgba8({
        .width = static_cast<std::uint32_t>(img.w),
        .height = static_cast<std::uint32_t>(img.h),
        .rgba = std::move(rgba),
        .srgb = srgb,
        .wrapU = TextureWrap::Repeat,
        .wrapV = TextureWrap::ClampToEdge,
        .minFilter = TextureFilter::Linear,
        .magFilter = TextureFilter::Linear,
    });
}

// Rotate a unit vector by Euler Y then Euler Z (matching Mesh3d::rotate({0, yawDeg, 0}).rotate({0, 0, tiltDeg}))
std::array<double, 3> rotateYThenZ(double x, double y, double z, double yawDeg, double tiltDeg) {
    constexpr double kDegToRad = std::numbers::pi_v<double> / 180.0;
    const double cy = std::cos(yawDeg * kDegToRad);
    const double sy = std::sin(yawDeg * kDegToRad);
    const double x1 = x * cy + z * sy;
    const double y1 = y;
    const double z1 = -x * sy + z * cy;

    const double cz = std::cos(tiltDeg * kDegToRad);
    const double sz = std::sin(tiltDeg * kDegToRad);
    return {
        x1 * cz - y1 * sz,
        x1 * sz + y1 * cz,
        z1,
    };
}

double smoothstep(double edge0, double edge1, double x) {
    const double t = std::clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

// Mask nightlights so city lights only glow on the night hemisphere and fade smoothly across the terminator
void maskNightlightsToDarkSide(ImageData& nightImg,
                               double yawDeg,
                               double tiltDeg,
                               const std::array<double, 3>& sunTravelDir) {
    constexpr double kPi = std::numbers::pi_v<double>;
    const double sx = -sunTravelDir[0];
    const double sy = -sunTravelDir[1];
    const double sz = -sunTravelDir[2];
    const double sLen = std::sqrt(sx * sx + sy * sy + sz * sz);
    const double lx = sx / sLen;
    const double ly = sy / sLen;
    const double lz = sz / sLen;

    for (int iy = 0; iy < nightImg.h; ++iy) {
        const double v = (static_cast<double>(iy) + 0.5) / static_cast<double>(nightImg.h);
        const double lat = v * kPi;
        const double sinLat = std::sin(lat);
        const double cosLat = std::cos(lat);
        for (int ix = 0; ix < nightImg.w; ++ix) {
            const double u = (static_cast<double>(ix) + 0.5) / static_cast<double>(nightImg.w);
            const double lon = (u - 0.5) * 2.0 * kPi;
            const double nx = sinLat * std::sin(lon);
            const double ny = cosLat;
            const double nz = sinLat * std::cos(lon);
            const auto nw = rotateYThenZ(nx, ny, nz, yawDeg, tiltDeg);
            const double ndotl = nw[0] * lx + nw[1] * ly + nw[2] * lz;
            // 1.0 on deep night side (ndotl <= -0.10), fading to 0.0 by ndotl >= 0.06
            const double nightMask = 1.0 - smoothstep(-0.10, 0.06, ndotl);
            const std::size_t idx = (static_cast<std::size_t>(iy) * static_cast<std::size_t>(nightImg.w) +
                                     static_cast<std::size_t>(ix)) * 4U;
            nightImg.rgba[idx + 0U] = static_cast<std::uint8_t>(nightImg.rgba[idx + 0U] * nightMask);
            nightImg.rgba[idx + 1U] = static_cast<std::uint8_t>(nightImg.rgba[idx + 1U] * nightMask);
            nightImg.rgba[idx + 2U] = static_cast<std::uint8_t>(nightImg.rgba[idx + 2U] * nightMask);
        }
    }
}

Mesh3d makeUvSphere(double radius,
                    int lonSegs,
                    int latSegs,
                    double yawDeg,
                    double tiltDeg,
                    std::vector<float>& outUvs,
                    std::vector<float>& outNormals,
                    const ImageData* topoImg = nullptr,
                    double dispScale = 0.0) {
    std::vector<double> positions;
    std::vector<std::uint32_t> indices;
    const std::size_t vCount = static_cast<std::size_t>(lonSegs + 1) * static_cast<std::size_t>(latSegs + 1);
    positions.reserve(vCount * 3U);
    outUvs.clear();
    outUvs.reserve(vCount * 2U);
    outNormals.clear();
    outNormals.reserve(vCount * 3U);
    indices.reserve(static_cast<std::size_t>(lonSegs) * static_cast<std::size_t>(latSegs) * 6U);

    constexpr double kPi = std::numbers::pi_v<double>;
    for (int iy = 0; iy <= latSegs; ++iy) {
        const double v = static_cast<double>(iy) / static_cast<double>(latSegs);
        const double lat = v * kPi;
        const double sinLat = std::sin(lat);
        const double cosLat = std::cos(lat);

        for (int ix = 0; ix <= lonSegs; ++ix) {
            const double u = static_cast<double>(ix) / static_cast<double>(lonSegs);
            const double lon = (u - 0.5) * 2.0 * kPi;
            double r = radius;
            if (topoImg && dispScale != 0.0) {
                const int tx = std::clamp(static_cast<int>(u * (topoImg->w - 1)), 0, topoImg->w - 1);
                const int ty = std::clamp(static_cast<int>(v * (topoImg->h - 1)), 0, topoImg->h - 1);
                const double h = static_cast<double>(
                    topoImg->rgba[(static_cast<std::size_t>(ty) * static_cast<std::size_t>(topoImg->w) +
                                   static_cast<std::size_t>(tx)) * 4U]) / 255.0;
                r += h * dispScale;
            }
            const double nx = sinLat * std::sin(lon);
            const double ny = cosLat;
            const double nz = sinLat * std::cos(lon);

            const auto nw = rotateYThenZ(nx, ny, nz, yawDeg, tiltDeg);
            positions.push_back(r * nw[0]);
            positions.push_back(r * nw[1]);
            positions.push_back(r * nw[2]);
            outUvs.push_back(static_cast<float>(u));
            outUvs.push_back(static_cast<float>(v));
            outNormals.push_back(static_cast<float>(nw[0]));
            outNormals.push_back(static_cast<float>(nw[1]));
            outNormals.push_back(static_cast<float>(nw[2]));
        }
    }

    const int stride = lonSegs + 1;
    for (int iy = 0; iy < latSegs; ++iy) {
        for (int ix = 0; ix < lonSegs; ++ix) {
            const auto i00 = static_cast<std::uint32_t>(iy * stride + ix);
            const auto i10 = static_cast<std::uint32_t>((iy + 1) * stride + ix);
            const auto i11 = static_cast<std::uint32_t>((iy + 1) * stride + ix + 1);
            const auto i01 = static_cast<std::uint32_t>(iy * stride + ix + 1);

            if (iy > 0) {
                indices.push_back(i00);
                indices.push_back(i10);
                indices.push_back(i11);
            }
            if (iy + 1 < latSegs) {
                indices.push_back(i00);
                indices.push_back(i11);
                indices.push_back(i01);
            }
        }
    }

    return Mesh3d::fromRaw(std::move(positions), std::move(indices));
}

Volume3d makeAtmosphereVolume(std::uint32_t dim, double innerR, double outerR) {
    const double extent = outerR + 0.03;
    std::vector<float> density(static_cast<std::size_t>(dim) * dim * dim, 0.0f);
    for (std::uint32_t z = 0; z < dim; ++z) {
        const double pz = -extent + (2.0 * extent) * (static_cast<double>(z) + 0.5) / static_cast<double>(dim);
        for (std::uint32_t y = 0; y < dim; ++y) {
            const double py = -extent + (2.0 * extent) * (static_cast<double>(y) + 0.5) / static_cast<double>(dim);
            for (std::uint32_t x = 0; x < dim; ++x) {
                const double px = -extent + (2.0 * extent) * (static_cast<double>(x) + 0.5) / static_cast<double>(dim);
                const double r = std::sqrt(px * px + py * py + pz * pz);
                if (r > innerR - 0.02 && r < outerR) {
                    const double innerFade = smoothstep(innerR - 0.02, innerR + 0.025, r);
                    const double h = std::max(0.0, (r - innerR) / (outerR - innerR));
                    const double falloff = std::exp(-h * 3.5) * (1.0 - h);
                    density[(static_cast<std::size_t>(z) * dim + y) * dim + x] =
                        static_cast<float>(innerFade * falloff);
                }
            }
        }
    }
    return Volume3d::grid(
        dim, dim, dim,
        {-extent, -extent, -extent},
        {extent, extent, extent},
        VolumeFieldKind::Fog,
        std::move(density));
}

} // namespace

int main(int argc, char** argv) {
    const std::string outputPath = (argc > 1)
        ? std::string(argv[1])
        : std::string("/home/friendships666/StuCanvas-Reborn/vortex_earth_2k.png");
    const float densityScale = (argc > 2) ? std::stof(argv[2]) : 2.0f;
    const float anisotropy = (argc > 3) ? std::stof(argv[3]) : 0.0f;
    const float rayleighWeight = (argc > 4) ? std::stof(argv[4]) : 1.0f;
    const float exposureEv = (argc > 5) ? std::stof(argv[5]) : 0.25f;
    const std::uint32_t renderWidth = (argc > 6) ? static_cast<std::uint32_t>(std::stoul(argv[6])) : 2560U;
    const std::uint32_t renderHeight = (argc > 7) ? static_cast<std::uint32_t>(std::stoul(argv[7])) : 1440U;
    const std::uint32_t samples = (argc > 8) ? static_cast<std::uint32_t>(std::stoul(argv[8])) : 128U;

    constexpr double kEarthYawDeg = -108.0; // Focus on India / Middle East / Southeast Asia / East Asia
    constexpr double kEarthTiltDeg = -18.0;
    constexpr std::array<double, 3> kSunDir = {-0.70, -0.32, 0.64}; // Narrower twilight crescent matching Blender

    ArtStore art;

    // 1. Load & prepare Earth textures
    const auto colorImg = loadImageRgba("/tmp/earth_color_4k.png");
    const auto roughImg = loadImageRgba("/tmp/earth_roughness_4k.png");
    const auto cloudImg = loadImageRgba("/tmp/earth_clouds_4k.png");
    auto nightImg = loadImageRgba("/tmp/earth_nightlights_4k.png");
    maskNightlightsToDarkSide(nightImg, kEarthYawDeg, kEarthTiltDeg, kSunDir);

    const auto colorTexId = uploadTextureRgba8(art, colorImg, true, false);
    const auto roughTexId = uploadTextureRgba8(art, roughImg, false, false);
    const auto nightTexId = uploadTextureRgba8(art, nightImg, true, false);
    const auto cloudTexId = uploadTextureRgba8(art, cloudImg, false, true);

    // 2. Bind OpenPBR + Volumetric Rayleigh Atmosphere materials
    const auto earthMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {1.0f, 1.06f, 0.94f, 1.0f},
        .metallic = 0.0f,
        .roughness = 1.0f,
        .ior = 1.36f,
        .emissive = {1.0f, 0.72f, 0.36f},
        .emissiveIntensity = 3.2f,
        .baseColorMapId = colorTexId,
        .roughnessMapId = roughTexId,
        .emissiveMapId = nightTexId,
    }));

    const auto cloudMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {1.0f, 1.0f, 1.0f, 1.0f},
        .metallic = 0.0f,
        .roughness = 0.90f,
        .alphaBlend = true,
        .baseColorMapId = cloudTexId,
    }));

    // Blender reference uses a pure-scattering Volume Scatter shell at density 0.05;
    // the finite 160^3 shell here is normalized to a comparable faint optical depth.
    const auto atmoMat = art.addVolumeMaterial(VolumeMaterialNode{
        .kind = VolumeKind::Heterogeneous,
        .scatteringColorLinearRgb = {0.0975f, 0.2507f, 0.8008f, 1.0f},
        .absorptionColorLinearRgb = {0.0f, 0.0f, 0.0f},
        .densityPerMeter = densityScale,
        .henyeyGreensteinG = anisotropy,
        .multiScatterBoostFactor = 0.0f,
        .rayleighPhaseMixWeight = rayleighWeight,
    });

    // 3. Deep Space Environment & Crescent Sunlight (global Graphics SceneSettings)
    SceneSettings3D sceneSettings{};
    sceneSettings.environment = SceneEnvironment3D{
        .kind = EnvironmentKind::ConstantColor,
        .zenithColorLinearRgb = {0.0005f, 0.001f, 0.002f},
        .environmentIntensityScale = 0.01f,
    };
    sceneSettings.lights = {
        SceneLight3D{
            .id = 1U,
            .kind = LightKind::Directional,
            .travelDirection = kSunDir,
            .colorLinearRgb = {1.0f, 0.97f, 0.92f},
            .intensityInSelectedUnit = 9.0,
        },
    };

    // 4. Model Earth Surface (with topographic relief + smooth normals), Cloud Shell, and Volumetric Atmosphere
    std::vector<float> earthUvs, earthNormals;
    std::vector<float> cloudUvs, cloudNormals;
    const Mesh3d earthMesh = makeUvSphere(1.0, 1024, 512, kEarthYawDeg, kEarthTiltDeg, earthUvs, earthNormals)
        .withMaterial(earthMat);

    const Mesh3d cloudMesh = makeUvSphere(1.010, 768, 384, kEarthYawDeg + 4.0, kEarthTiltDeg, cloudUvs, cloudNormals)
        .withMaterial(cloudMat);

    const Volume3d atmoVol = makeAtmosphereVolume(160, 1.000, 1.055)
        .withMaterial(atmoMat);

    // 5. Render 2K (2560x1440) with Vortex
    GraphicsHub hub;
    const GpuImageHandle img = hub.cmdDraw(DrawRequest{
        .width = renderWidth,
        .height = renderHeight,
        .art = &art,
        .items = {
            {.geometry = earthMesh, .customUvs = std::move(earthUvs), .customNormals = std::move(earthNormals)},
            {.geometry = cloudMesh, .castShadows = false, .customUvs = std::move(cloudUvs), .customNormals = std::move(cloudNormals)},
            {.geometry = atmoVol, .castShadows = false},
        },
        .camera = {
            .eyePositionMeters = {0.0, 0.15, 3.15},
            .targetPositionMeters = {0.0, 0.0, 0.0},
            .upDirection = {0.0, 1.0, 0.0},
            .verticalFovDegrees = 42.0,
            .exposureOffsetEv = exposureEv,
        },
        .rayTraceSamplesPerPixelOverride = samples,
        .rayTraceMaxTotalBouncesOverride = 8,
        .rayTraceDenoiseEnabledOverride = true,
        .sceneSettings = sceneSettings,
    });

    hub.exportPng(img, outputPath);
    std::cout << "Rendered StuCanvas+Vortex Earth 2K image to: " << outputPath << '\n';
    return 0;
}
