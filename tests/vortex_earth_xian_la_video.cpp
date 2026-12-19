#include <algorithm>
#include <array>
#include <chrono>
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
using namespace stucanvas::geometry;
using namespace stucanvas::graphics;

namespace {

struct ImageData {
    int w{};
    int h{};
    std::vector<std::uint8_t> rgba;
};

ImageData loadImageRgba(const std::string& path) {
    int w = 0, h = 0, ch = 0;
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

inline float earthSrgbToLinear(const float c) {
    const float v = std::clamp(c, 0.0f, 1.0f);
    return (v <= 0.04045f) ? (v / 12.92f) : std::pow((v + 0.055f) / 1.055f, 2.4f);
}

inline std::uint8_t earthByteFromLinear(const float v) {
    return static_cast<std::uint8_t>(std::clamp(v, 0.0f, 1.0f) * 255.0f + 0.5f);
}

inline std::uint8_t earthSrgbByteFromLinear(const float v) {
    const float c = std::clamp(v, 0.0f, 1.0f);
    const float s = (c <= 0.0031308f) ? (c * 12.92f) : (1.055f * std::pow(c, 1.0f / 2.4f) - 0.055f);
    return static_cast<std::uint8_t>(std::clamp(s, 0.0f, 1.0f) * 255.0f + 0.5f);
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

// Cubic Bezier easing solver: P0=(0,0), P1=(x1,y1), P2=(x2,y2), P3=(1,1)
double cubicBezierEase(double u, double x1, double y1, double x2, double y2) {
    u = std::clamp(u, 0.0, 1.0);
    auto evalX = [&](double t) {
        const double it = 1.0 - t;
        return 3.0 * it * it * t * x1 + 3.0 * it * t * t * x2 + t * t * t;
    };
    auto evalY = [&](double t) {
        const double it = 1.0 - t;
        return 3.0 * it * it * t * y1 + 3.0 * it * t * t * y2 + t * t * t;
    };
    double lo = 0.0, hi = 1.0;
    for (int i = 0; i < 24; ++i) {
        const double mid = 0.5 * (lo + hi);
        if (evalX(mid) < u) lo = mid;
        else hi = mid;
    }
    return evalY(0.5 * (lo + hi));
}

double smoothstep(double edge0, double edge1, double x) {
    const double t = std::clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

Mat4dColMajor makeRotationYThenZColMajor(double yawDeg, double tiltDeg) {
    constexpr double kDegToRad = std::numbers::pi_v<double> / 180.0;
    const double cy = std::cos(yawDeg * kDegToRad);
    const double sy = std::sin(yawDeg * kDegToRad);
    const double cz = std::cos(tiltDeg * kDegToRad);
    const double sz = std::sin(tiltDeg * kDegToRad);

    // Rz(tilt) * Ry(yaw) in column-major order
    Mat4dColMajor m = Mat4dColMajor::identity();
    m.cols[0]  =  cz * cy; m.cols[1]  =  sz * cy; m.cols[2]  = -sy;
    m.cols[4]  = -sz;      m.cols[5]  =  cz;      m.cols[6]  =  0.0;
    m.cols[8]  =  cz * sy; m.cols[9]  =  sz * sy; m.cols[10] =  cy;
    return m;
}

// Precomputed spherical coordinates for fast per-frame night-light masking.
struct NightMaskTables {
    int w{};
    int h{};
    std::vector<double> sinLat;
    std::vector<double> cosLat;
    std::vector<double> sinLon;
    std::vector<double> cosLon;
};

[[maybe_unused]] NightMaskTables makeNightMaskTables(int w, int h) {
    NightMaskTables t{};
    t.w = w;
    t.h = h;
    t.sinLat.resize(static_cast<std::size_t>(h));
    t.cosLat.resize(static_cast<std::size_t>(h));
    t.sinLon.resize(static_cast<std::size_t>(w));
    t.cosLon.resize(static_cast<std::size_t>(w));
    constexpr double kPi = std::numbers::pi_v<double>;
    for (int iy = 0; iy < h; ++iy) {
        const double lat = ((static_cast<double>(iy) + 0.5) / static_cast<double>(h)) * kPi;
        t.sinLat[static_cast<std::size_t>(iy)] = std::sin(lat);
        t.cosLat[static_cast<std::size_t>(iy)] = std::cos(lat);
    }
    for (int ix = 0; ix < w; ++ix) {
        const double lon = (((static_cast<double>(ix) + 0.5) / static_cast<double>(w)) - 0.5) * 2.0 * kPi;
        t.sinLon[static_cast<std::size_t>(ix)] = std::sin(lon);
        t.cosLon[static_cast<std::size_t>(ix)] = std::cos(lon);
    }
    return t;
}

[[maybe_unused]] void buildMaskedNightlights(const ImageData& baseNight,
                            const NightMaskTables& tables,
                            double yawDeg,
                            double tiltDeg,
                            const std::array<double, 3>& sunTravelDir,
                            ImageData& out) {
    constexpr double kDegToRad = std::numbers::pi_v<double> / 180.0;
    const double cy = std::cos(yawDeg * kDegToRad);
    const double sy = std::sin(yawDeg * kDegToRad);
    const double cz = std::cos(tiltDeg * kDegToRad);
    const double sz = std::sin(tiltDeg * kDegToRad);
    const double sx = -sunTravelDir[0];
    const double syv = -sunTravelDir[1];
    const double szv = -sunTravelDir[2];
    const double sLen = std::sqrt(sx * sx + syv * syv + szv * szv);
    const double lx = sx / sLen, ly = syv / sLen, lz = szv / sLen;

    out = baseNight;
    for (int iy = 0; iy < out.h; ++iy) {
        const double sinLat = tables.sinLat[static_cast<std::size_t>(iy)];
        const double cosLat = tables.cosLat[static_cast<std::size_t>(iy)];
        for (int ix = 0; ix < out.w; ++ix) {
            const double sinLon = tables.sinLon[static_cast<std::size_t>(ix)];
            const double cosLon = tables.cosLon[static_cast<std::size_t>(ix)];
            const double nx = sinLat * sinLon;
            const double ny = cosLat;
            const double nz = sinLat * cosLon;
            // World normal: Rz(tilt) * Ry(yaw) * n
            const double x1 = nx * cy + nz * sy;
            const double z1 = -nx * sy + nz * cy;
            const double xw = x1 * cz - ny * sz;
            const double yw = x1 * sz + ny * cz;
            const double ndotl = xw * lx + yw * ly + z1 * lz;
            const double mask = 1.0 - smoothstep(-0.10, 0.06, ndotl);
            const std::size_t idx = (static_cast<std::size_t>(iy) * static_cast<std::size_t>(out.w) + static_cast<std::size_t>(ix)) * 4U;
            out.rgba[idx + 0U] = static_cast<std::uint8_t>(baseNight.rgba[idx + 0U] * mask);
            out.rgba[idx + 1U] = static_cast<std::uint8_t>(baseNight.rgba[idx + 1U] * mask);
            out.rgba[idx + 2U] = static_cast<std::uint8_t>(baseNight.rgba[idx + 2U] * mask);
        }
    }
}

Mesh3d makeUvSphere(double radius,
                    int lonSegs,
                    int latSegs,
                    std::vector<float>& outUvs,
                    std::vector<float>& outNormals) {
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
            const double nx = sinLat * std::sin(lon);
            const double ny = cosLat;
            const double nz = sinLat * std::cos(lon);
            positions.push_back(radius * nx);
            positions.push_back(radius * ny);
            positions.push_back(radius * nz);
            outUvs.push_back(static_cast<float>(u));
            outUvs.push_back(static_cast<float>(v));
            outNormals.push_back(static_cast<float>(nx));
            outNormals.push_back(static_cast<float>(ny));
            outNormals.push_back(static_cast<float>(nz));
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
    const std::string outVideoPath = (argc > 1)
        ? std::string(argv[1])
        : std::string("/home/friendships666/StuCanvas-Reborn/vortex_earth_xian_la_dlss_2k.mp4");
    const std::string dlssMode = (argc > 2) ? std::string(argv[2]) : std::string("rr");
    const std::uint32_t requestedSpp = (argc > 3) ? static_cast<std::uint32_t>(std::stoul(argv[3])) : 0U;
    const std::uint32_t requestedFrames = (argc > 4) ? static_cast<std::uint32_t>(std::stoul(argv[4])) : 96U;

    constexpr std::uint32_t kWidth = 2560;
    constexpr std::uint32_t kHeight = 1440;
    constexpr std::uint32_t kFps = 24;

    // Earth model matches vortex_earth_final2.png (tests/vortex_earth_preview.cpp defaults).
    constexpr double kEarthTiltDeg = -18.0;
    constexpr std::array<double, 3> kSunDir = {-0.70, -0.32, 0.64};

    // Geographic targets: Xi'an, China -> Los Angeles, USA (earth yaw that centers each city).
    constexpr double kYawXian = -108.94;
    constexpr double kYawLA = -241.76;

    // Load the 4K Earth textures directly (matching the Cycles reference; the old
    // nearest-2x2 decimation to 2K was one cause of the blurry surface).
    // NOTE: /tmp/earth_roughness_4k.png is the land/ocean mask (1 = ocean), NOT a
    // roughness map. It drives the same material logic as the Blender reference:
    //   base color = colour * (1 - mask) (ocean black diffuse, land textured)
    //   roughness  = mapRange(mask, 0..1 -> 1.0..0.1) = 1 - 0.9 * mask
    //   clouds     : alpha = sRGB-linearised luminance
    //   nightlights: raw (non-sRGB) texture * Blackbody(3500 K), no geographic mask
    const ImageData colorSrc = loadImageRgba("/tmp/earth_color_4k.png");
    const ImageData landOceanSrc = loadImageRgba("/tmp/earth_roughness_4k.png");
    const ImageData cloudSrc = loadImageRgba("/tmp/earth_clouds_4k.png");
    const ImageData nightImg = loadImageRgba("/tmp/earth_nightlights_4k.png");
    ImageData colorImg = colorSrc;
    ImageData roughImg = landOceanSrc;
    ImageData cloudImg = cloudSrc;
    {
        const std::size_t nPix = static_cast<std::size_t>(colorSrc.w) * static_cast<std::size_t>(colorSrc.h);
        for (std::size_t i = 0; i < nPix; ++i) {
            const float mask = static_cast<float>(landOceanSrc.rgba[i * 4U]) / 255.0f;
            for (std::size_t c = 0; c < 3U; ++c) {
                const float lin = earthSrgbToLinear(static_cast<float>(colorSrc.rgba[i * 4U + c]) / 255.0f) * (1.0f - mask);
                colorImg.rgba[i * 4U + c] = earthSrgbByteFromLinear(lin);
                const std::uint8_t rb = earthByteFromLinear(1.0f - 0.9f * mask);
                roughImg.rgba[i * 4U + c] = rb;
                const float cloud_lin = earthSrgbToLinear(static_cast<float>(cloudSrc.rgba[i * 4U]) / 255.0f);
                cloudImg.rgba[i * 4U + c] = earthByteFromLinear(cloud_lin);
            }
        }
    }

    // Build reusable high-resolution geometry once (Earth model from vortex_earth_final2.png).
    std::vector<float> earthUvs, earthNormals;
    std::vector<float> cloudUvs, cloudNormals;
    const Mesh3d earthMesh = makeUvSphere(1.0, 1024, 512, earthUvs, earthNormals);
    const Mesh3d cloudMesh = makeUvSphere(1.00314, 768, 384, cloudUvs, cloudNormals);
    const Volume3d atmoVol = makeAtmosphereVolume(160, 1.000, 1.055);

    SceneSettings3D sceneSettings{};
    sceneSettings.environment = SceneEnvironment3D{
        .kind = EnvironmentKind::ConstantColor,
        .zenithColorLinearRgb = {0.004f, 0.008f, 0.020f},
        .environmentIntensityScale = 0.15f,
    };
    sceneSettings.lights = {
        SceneLight3D{
            .id = 1U,
            .kind = LightKind::Directional,
            .travelDirection = kSunDir,
            .colorLinearRgb = {1.0f, 0.97f, 0.92f},
            .intensityInSelectedUnit = 14.0,
        },
    };

    std::uint32_t spp = requestedSpp;
    if (dlssMode == "raw") {
        // Pure path tracer, no denoiser, no DLSS: raw N-spp reference for unified comparison.
        if (spp == 0U) spp = 16U;
        sceneSettings.denoiser.enabled = false;
        sceneSettings.denoiser.backend = DenoiserBackend::None;
    } else if (dlssMode == "off" || dlssMode == "off_ng" || dlssMode == "off_ag" || dlssMode == "off_nn") {
        if (spp == 0U) spp = 16U;
        sceneSettings.denoiser.enabled = true;
        sceneSettings.denoiser.backend = DenoiserBackend::OptiX;
        // Normal guide is lossless; the diffuse-albedo guide is kept experimental for
        // this scene (opt-in via off_ag) because noisy volume/alpha guides hurt OptiX.
        sceneSettings.denoiser.guides.albedoGuideEnabled = false;
        sceneSettings.denoiser.guides.normalGuideEnabled = true;
        if (dlssMode == "off_ng") {
            sceneSettings.denoiser.guides.normalGuideEnabled = false;
        } else if (dlssMode == "off_ag") {
            sceneSettings.denoiser.guides.albedoGuideEnabled = true;
            sceneSettings.denoiser.guides.normalGuideEnabled = false;
        }
    } else if (dlssMode == "sr") {
        if (spp == 0U) spp = 16U;
        sceneSettings.denoiser.enabled = true;
        sceneSettings.denoiser.backend = DenoiserBackend::OptiX;
        sceneSettings.dlss.enabled = true;
        sceneSettings.dlss.mode = DlssMode::SuperResolution;
        sceneSettings.dlss.quality = DlssQuality::Performance;
        sceneSettings.dlss.controls.modelPreset = DlssPreset::TransformerGen2;
        sceneSettings.dlss.controls.autoExposureEnabled = false;
        sceneSettings.dlss.controls.preExposureScale = 1.0f;
        sceneSettings.dlss.controls.showDebugWatermarkEnabled = false;
    } else {
        // Default: official NVIDIA DLSS 4.5 Ray Reconstruction (denoise + upscale).
        if (spp == 0U) spp = 8U;
        sceneSettings.denoiser.enabled = false;
        sceneSettings.denoiser.backend = DenoiserBackend::None;
        sceneSettings.dlss.enabled = true;
        sceneSettings.dlss.mode = DlssMode::RayReconstruction;
        sceneSettings.dlss.quality = DlssQuality::Performance;
        sceneSettings.dlss.controls.modelPreset = DlssPreset::TransformerGen2;
        sceneSettings.dlss.controls.autoExposureEnabled = false;
        sceneSettings.dlss.controls.preExposureScale = 1.0f;
        sceneSettings.dlss.controls.showDebugWatermarkEnabled = false;
    }

    const std::uint32_t totalFrames = std::max(1U, requestedFrames);
    std::cout << "Earth Xi'an -> Los Angeles video: " << totalFrames << " frames @ " << kFps
              << "fps, " << kWidth << 'x' << kHeight << ", DLSS=" << dlssMode
              << ", spp=" << spp << "\n" << std::flush;

    GraphicsHub hub;
    const VideoEncoder encoder = hub.createVideoEncoder(VideoEncodeConfig{
        .outputPath = outVideoPath,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 26000000,
        .gopSize = 30,
        .codec = VideoCodecKind::H264,
    });

    std::string stillPrefix = outVideoPath;
    if (stillPrefix.size() > 4U && stillPrefix.substr(stillPrefix.size() - 4U) == ".mp4") {
        stillPrefix.resize(stillPrefix.size() - 4U);
    }

    const auto startClock = std::chrono::steady_clock::now();
    for (std::uint32_t f = 0; f < totalFrames; ++f) {
        const double u = (totalFrames > 1U)
            ? static_cast<double>(f) / static_cast<double>(totalFrames - 1U)
            : 0.0;
        // Bezier S-curve easing for Earth rotation (slow start over Xi'an -> fast cruise -> gentle settle at LA)
        const double easeRot = cubicBezierEase(u, 0.42, 0.0, 0.18, 1.0);
        // Symmetric Bezier bell curve for camera pull-back arc over the Pacific
        const double arc = std::sin(std::numbers::pi_v<double> * cubicBezierEase(u, 0.45, 0.0, 0.55, 1.0));

        const double yawDeg = kYawXian + (kYawLA - kYawXian) * easeRot;
        const double cloudYawDeg = yawDeg + 6.0 * easeRot;

        const auto frameStart = std::chrono::steady_clock::now();
        ArtStore art;
        const auto colorTexId = uploadTextureRgba8(art, colorImg, true, false);
        const auto roughTexId = uploadTextureRgba8(art, roughImg, false, false);
        const auto cloudTexId = uploadTextureRgba8(art, cloudImg, false, true);
        const auto nightTexId = uploadTextureRgba8(art, nightImg, false, false);

        const auto earthMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
            .baseColor = {1.0f, 1.0f, 1.0f, 1.0f},
            .metallic = 0.0f,
            .roughness = 1.0f,
            .ior = 1.45f,
            // Blackbody(3500 K) linear RGB; raw nightlights texture drives strength.
            .emissive = {1.564f, 0.892f, 0.406f},
            .emissiveIntensity = 1.0f,
            .baseColorMapId = colorTexId,
            .roughnessMapId = roughTexId,
            .emissiveMapId = nightTexId,
        }));
        const auto cloudMat = art.addOpenPbrMaterial(makeOpenPbrMaterial({
            .baseColor = {0.8f, 0.8f, 0.8f, 1.0f},
            .metallic = 0.0f,
            .roughness = 1.0f,
            .alphaBlend = true,
            .baseColorMapId = cloudTexId,
        }));
        const auto atmoMat = art.addVolumeMaterial(VolumeMaterialNode{
            .kind = VolumeKind::Heterogeneous,
            .scatteringColorLinearRgb = {0.0975f, 0.2507f, 0.8008f, 1.0f},
            .absorptionColorLinearRgb = {0.0f, 0.0f, 0.0f},
            .densityPerMeter = 2.0f,
            .henyeyGreensteinG = 0.0f,
            .multiScatterBoostFactor = 0.0f,
            .rayleighPhaseMixWeight = 1.0f,
        });

        // Camera animation: close-up over Xi'an -> pull-back over Pacific -> zoom-in to Los Angeles
        const double camX = 0.22 * arc;
        const double camY = 0.68 + 0.18 * arc - 0.04 * easeRot;
        const double camZ = 2.05 + 1.15 * arc - 0.10 * easeRot;
        const double tgtY = 0.40 * (1.0 - arc);
        const double tgtZ = 0.22 * (1.0 - arc);
        const double fovDeg = 37.0 + 6.0 * arc - 1.5 * easeRot;

        const GpuImageHandle img = hub.cmdDraw(DrawRequest{
            .width = kWidth,
            .height = kHeight,
            .art = &art,
            .items = {
                {
                    .geometry = earthMesh,
                    .modelMatrixColMajor = makeRotationYThenZColMajor(yawDeg, kEarthTiltDeg),
                    .overrideMaterialId = earthMat,
                    .customUvs = earthUvs,
                    .customNormals = earthNormals,
                },
                {
                    .geometry = cloudMesh,
                    .modelMatrixColMajor = makeRotationYThenZColMajor(cloudYawDeg, kEarthTiltDeg),
                    .overrideMaterialId = cloudMat,
                    .customUvs = cloudUvs,
                    .customNormals = cloudNormals,
                },
                {
                    .geometry = atmoVol,
                    .overrideMaterialId = atmoMat,
                },
            },
            .camera = {
                .eyePositionMeters = {camX, camY, camZ},
                .targetPositionMeters = {0.0, tgtY, tgtZ},
                .upDirection = {0.0, 1.0, 0.0},
                .verticalFovDegrees = fovDeg,
                .exposureOffsetEv = 1.05,
            },
            .rayTraceSamplesPerPixelOverride = spp,
            .rayTraceMaxTotalBouncesOverride = 8,
            .sceneSettings = sceneSettings,
        });
        hub.cmdEncodeVideoFrame(encoder, img, static_cast<std::int64_t>(f));
        if (f == 0U || f == totalFrames / 2U || f + 1U == totalFrames) {
            const std::string suffix = (f == 0U) ? "_start" : ((f + 1U == totalFrames) ? "_end" : "_mid");
            hub.exportPng(img, stillPrefix + suffix + ".png");
        }
        hub.submitAndReclaim();
        const auto frameEnd = std::chrono::steady_clock::now();
        const double frameMs = std::chrono::duration<double, std::milli>(frameEnd - frameStart).count();
        if (f % 8U == 0U || f + 1U == totalFrames) {
            const double elapsedSec = std::chrono::duration<double>(frameEnd - startClock).count();
            std::cout << "Frame " << (f + 1U) << "/" << totalFrames
                      << " (yaw=" << yawDeg << ", " << frameMs << " ms, elapsed " << elapsedSec << " s)\n" << std::flush;
        }
    }

    const double totalSec = std::chrono::duration<double>(std::chrono::steady_clock::now() - startClock).count();
    std::cout << "Rendered Earth Xi'an->LA DLSS video to: " << outVideoPath
              << " (total " << totalSec << " s, avg " << (totalSec * 1000.0 / static_cast<double>(totalFrames))
              << " ms/frame)\n";
    return 0;
}
