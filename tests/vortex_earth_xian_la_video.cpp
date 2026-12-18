import stucanvas;

#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wsign-conversion"
#pragma clang diagnostic ignored "-Wimplicit-int-conversion"
#pragma clang diagnostic ignored "-Wmissing-field-initializers"
#pragma clang diagnostic ignored "-Wimplicit-int-float-conversion"
#define STB_IMAGE_IMPLEMENTATION
#include <stb_image.h>
#pragma clang diagnostic pop

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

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

ImageData downsampleHalf(const ImageData& src) {
    const int nw = std::max(1, src.w / 2);
    const int nh = std::max(1, src.h / 2);
    ImageData dst{nw, nh, std::vector<std::uint8_t>(static_cast<std::size_t>(nw) * static_cast<std::size_t>(nh) * 4U)};
    for (int y = 0; y < nh; ++y) {
        const int sy = std::min(y * 2, src.h - 1);
        for (int x = 0; x < nw; ++x) {
            const int sx = std::min(x * 2, src.w - 1);
            const std::size_t si = (static_cast<std::size_t>(sy) * static_cast<std::size_t>(src.w) + static_cast<std::size_t>(sx)) * 4U;
            const std::size_t di = (static_cast<std::size_t>(y) * static_cast<std::size_t>(nw) + static_cast<std::size_t>(x)) * 4U;
            dst.rgba[di + 0U] = src.rgba[si + 0U];
            dst.rgba[di + 1U] = src.rgba[si + 1U];
            dst.rgba[di + 2U] = src.rgba[si + 2U];
            dst.rgba[di + 3U] = src.rgba[si + 3U];
        }
    }
    return dst;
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
    for (int i = 0; i < 20; ++i) {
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

std::array<double, 3> rotateYThenZ(double x, double y, double z, double yawDeg, double tiltDeg) {
    constexpr double kDegToRad = std::numbers::pi_v<double> / 180.0;
    const double cy = std::cos(yawDeg * kDegToRad);
    const double sy = std::sin(yawDeg * kDegToRad);
    const double x1 = x * cy + z * sy;
    const double y1 = y;
    const double z1 = -x * sy + z * cy;

    const double cz = std::cos(tiltDeg * kDegToRad);
    const double sz = std::sin(tiltDeg * kDegToRad);
    return {x1 * cz - y1 * sz, x1 * sz + y1 * cz, z1};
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

ImageData buildMaskedNightlights(const ImageData& baseNight,
                                 double yawDeg,
                                 double tiltDeg,
                                 const std::array<double, 3>& sunTravelDir) {
    ImageData out = baseNight;
    constexpr double kPi = std::numbers::pi_v<double>;
    const double sx = -sunTravelDir[0];
    const double sy = -sunTravelDir[1];
    const double sz = -sunTravelDir[2];
    const double sLen = std::sqrt(sx * sx + sy * sy + sz * sz);
    const double lx = sx / sLen, ly = sy / sLen, lz = sz / sLen;

    for (int iy = 0; iy < out.h; ++iy) {
        const double v = (static_cast<double>(iy) + 0.5) / static_cast<double>(out.h);
        const double lat = v * kPi;
        const double sinLat = std::sin(lat);
        const double cosLat = std::cos(lat);
        for (int ix = 0; ix < out.w; ++ix) {
            const double u = (static_cast<double>(ix) + 0.5) / static_cast<double>(out.w);
            const double lon = (u - 0.5) * 2.0 * kPi;
            const auto nw = rotateYThenZ(sinLat * std::sin(lon), cosLat, sinLat * std::cos(lon), yawDeg, tiltDeg);
            const double ndotl = nw[0] * lx + nw[1] * ly + nw[2] * lz;
            const double mask = 1.0 - smoothstep(-0.10, 0.06, ndotl);
            const std::size_t idx = (static_cast<std::size_t>(iy) * static_cast<std::size_t>(out.w) + static_cast<std::size_t>(ix)) * 4U;
            out.rgba[idx + 0U] = static_cast<std::uint8_t>(out.rgba[idx + 0U] * mask);
            out.rgba[idx + 1U] = static_cast<std::uint8_t>(out.rgba[idx + 1U] * mask);
            out.rgba[idx + 2U] = static_cast<std::uint8_t>(out.rgba[idx + 2U] * mask);
        }
    }
    return out;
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
        : std::string("/home/friendships666/StuCanvas-Reborn/vortex_earth_xian_la.mp4");

    constexpr std::uint32_t kWidth = 1920;
    constexpr std::uint32_t kHeight = 1080;
    constexpr std::uint32_t kFps = 24;
    constexpr std::uint32_t kTotalFrames = 96; // 4.0 seconds @ 24fps

    // Geographic coordinates:
    // Xi'an, China: 34.34 N, 108.94 E -> yaw = -108.94 deg
    // Los Angeles, USA: 34.05 N, 118.24 W (241.76 E) -> yaw = -241.76 deg (crosses Pacific)
    constexpr double kYawXian = -108.94;
    constexpr double kYawLA   = -241.76;
    constexpr double kEarthTiltDeg = -14.0;
    constexpr std::array<double, 3> kSunDir = {-0.72, -0.32, 0.62};

    // Load & downsample textures to 2K once in host memory for fast multi-frame upload
    const auto colorImg = downsampleHalf(loadImageRgba("/tmp/earth_color_4k.png"));
    const auto roughImg = downsampleHalf(loadImageRgba("/tmp/earth_roughness_4k.png"));
    const auto cloudImg = downsampleHalf(loadImageRgba("/tmp/earth_clouds_4k.png"));
    const auto nightBaseImg = downsampleHalf(loadImageRgba("/tmp/earth_nightlights_4k.png"));

    // Build reusable high-resolution geometry once
    std::vector<float> earthUvs, earthNormals;
    std::vector<float> cloudUvs, cloudNormals;
    const Mesh3d earthMesh = makeUvSphere(1.0, 384, 192, earthUvs, earthNormals);
    const Mesh3d cloudMesh = makeUvSphere(1.010, 320, 160, cloudUvs, cloudNormals);
    const Volume3d atmoVol = makeAtmosphereVolume(96, 1.000, 1.055);

    GraphicsHub hub;
    const VideoEncoder encoder = hub.createVideoEncoder(VideoEncodeConfig{
        .outputPath = outVideoPath,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 18000000,
        .gopSize = 30,
        .codec = VideoCodecKind::H264,
    });

    for (std::uint32_t f = 0; f < kTotalFrames; ++f) {
        const double u = static_cast<double>(f) / static_cast<double>(kTotalFrames - 1U);
        // Bezier S-curve easing for Earth rotation (slow start over Xi'an -> fast cruise -> gentle settle at LA)
        const double easeRot = cubicBezierEase(u, 0.42, 0.0, 0.18, 1.0);
        // Symmetric Bezier bell curve for camera pull-back arc over the Pacific
        const double arc = std::sin(std::numbers::pi_v<double> * cubicBezierEase(u, 0.45, 0.0, 0.55, 1.0));

        const double yawDeg = kYawXian + (kYawLA - kYawXian) * easeRot;
        const double cloudYawDeg = yawDeg + 6.0 * easeRot;

        // Per-frame ArtStore so city lights dynamically follow rotation & mask to night hemisphere
        ArtStore art;
        const auto colorTexId = uploadTextureRgba8(art, colorImg, true, false);
        const auto roughTexId = uploadTextureRgba8(art, roughImg, false, false);
        const auto cloudTexId = uploadTextureRgba8(art, cloudImg, false, true);
        const auto nightMasked = buildMaskedNightlights(nightBaseImg, yawDeg, kEarthTiltDeg, kSunDir);
        const auto nightTexId = uploadTextureRgba8(art, nightMasked, true, false);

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
        const auto atmoMat = art.addVolumeMaterial(makeSmokeVolume({
            .densityScale = 10.0f,
            .scatteringColor = {0.16f, 0.56f, 1.0f, 1.0f},
            .anisotropy = 0.45f,
        }));

        art.setEnvironment(EnvironmentNode{
            .kind = EnvironmentKind::ConstantColor,
            .skyColor = {0.0005f, 0.001f, 0.002f},
            .iblIntensity = 0.01f,
        });
        art.addLight(LightNode{
            .kind = LightKind::Directional,
            .direction = kSunDir,
            .color = {1.0f, 0.97f, 0.92f},
            .intensity = 9.0,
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
                    .castShadows = false,
                    .overrideMaterialId = cloudMat,
                    .customUvs = cloudUvs,
                    .customNormals = cloudNormals,
                },
                {
                    .geometry = atmoVol,
                    .castShadows = false,
                    .overrideMaterialId = atmoMat,
                },
            },
            .camera = {
                .eye = {camX, camY, camZ},
                .target = {0.0, tgtY, tgtZ},
                .up = {0.0, 1.0, 0.0},
                .fovDegrees = fovDeg,
            },
            .rayTraceSamples = 16,
            .rayTraceMaxBounces = 6,
            .rayTraceDenoise = true,
            .vortexConfig = VortexRenderConfig{.exposureEv = 0.25f},
        });

        hub.cmdEncodeVideoFrame(encoder, img, static_cast<std::int64_t>(f));
        hub.submitAndReclaim();
        if (f % 15U == 0U || f + 1U == kTotalFrames) {
            std::cout << "Frame " << (f + 1U) << "/" << kTotalFrames << " (yaw=" << yawDeg << ")\n" << std::flush;
        }
    }

    std::cout << "Rendered Earth Xi'an->LA video to: " << outVideoPath << '\n';
    return 0;
}
